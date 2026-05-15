// =============================================================
// MAZE SOLVER - FAST VERSION (سرعة مرفوعة)
// SPEED_BASE: 60 → 90 | SPEED_MAX: 80 → 130
// SPEED_MIN: 50 → 65  | SPEED_TURN: 110 → 150
// SPEED_TURN_SLOW: 70 → 100
// =============================================================

const int ENA = 10;
const int IN1 = 9; 
const int IN2 = 8; 

const int ENB = 5;
const int IN3 = 7; 
const int IN4 = 6;

const int TRIG_LEFT  = A4,  ECHO_LEFT  = A5;
const int TRIG_FRONT = A0,  ECHO_FRONT = A1;
const int TRIG_RIGHT = A2, ECHO_RIGHT = A3;

const int START_BTN = 12;

// --- TUNING PARAMETERS ---
const int WALL_DIST     = 8;   
const int WALL_DEADBAND = 1;

const int FRONT_STOP    = 10;  
const int FRONT_SLOW    = 20;  
const int FRONT_CLEAR   = 35;  

const int OPEN_GAP      = 16;  
const int LOST_WALL     = 35;
const int WEDGED_DIST   = 5;   

// *** السرعات المرفوعة ***
const int SPEED_BASE      = 90;
const int SPEED_MAX       = 130;
const int SPEED_MIN       = 65; 
const int SPEED_TURN      = 255; 
const int SPEED_TURN_SLOW = 160;

const int KICK_PWM        = 255; 
const int KICK_MS         = 60;
const int KICK_SETTLE_MS  = 20;

const float KP          = 3.5;
const float KI          = 0.04;
const float KD          = 1.2;
const float D_LPF_ALPHA = 0.4;
const float I_CLAMP     = 35.0;
const float CORR_CLAMP  = 20.0;

const int JUNCTION_CONFIRM = 2; 

const int BUF_SIZE = 3;
int front_buf[BUF_SIZE] = {999, 999, 999};
int right_buf[BUF_SIZE] = {999, 999, 999};
int left_buf [BUF_SIZE] = {999, 999, 999};
int buf_idx = 0;

float pid_i      = 0;
float pid_prev_e = 0;
float pid_prev_d = 0;
int   open_right_count = 0;

int last_left_pwm  = 0;
int last_right_pwm = 0;

void setup() {
  Serial.begin(9600);

  pinMode(ENA, OUTPUT); pinMode(ENB, OUTPUT);
  pinMode(IN1, OUTPUT); pinMode(IN2, OUTPUT);
  pinMode(IN3, OUTPUT); pinMode(IN4, OUTPUT);

  pinMode(TRIG_LEFT,  OUTPUT); pinMode(ECHO_LEFT,  INPUT);
  pinMode(TRIG_FRONT, OUTPUT); pinMode(ECHO_FRONT, INPUT);
  pinMode(TRIG_RIGHT, OUTPUT); pinMode(ECHO_RIGHT, INPUT);

  pinMode(START_BTN, INPUT_PULLUP);
  stopMotors();

  Serial.println("Ready. Press START.");
  while (digitalRead(START_BTN) == HIGH) delay(10);
  delay(800);

  for (int i = 0; i < BUF_SIZE; i++) {
    updateAllSensors();
    delay(30);
  }
  Serial.println("GO!");
}

void updateAllSensors() {
  front_buf[buf_idx] = pingFast(TRIG_FRONT, ECHO_FRONT);
  delayMicroseconds(800);
  right_buf[buf_idx] = pingFast(TRIG_RIGHT, ECHO_RIGHT);
  delayMicroseconds(800);
  left_buf [buf_idx] = pingFast(TRIG_LEFT,  ECHO_LEFT );
  buf_idx = (buf_idx + 1) % BUF_SIZE;
}

int median3(int *buf) {
  int a = buf[0], b = buf[1], c = buf[2];
  if (a > b) { int t = a; a = b; b = t; }
  if (b > c) { int t = b; b = c; c = t; }
  if (a > b) { int t = a; a = b; b = t; }
  return b;
}

int frontDist() { return median3(front_buf); }
int rightDist() { return median3(right_buf); }
int leftDist () { return median3(left_buf ); }

int pingFast(int trigPin, int echoPin) {
  digitalWrite(trigPin, LOW);
  delayMicroseconds(2);
  digitalWrite(trigPin, HIGH);
  delayMicroseconds(10);
  digitalWrite(trigPin, LOW);
  long dur = pulseIn(echoPin, HIGH, 20000);
  return (dur == 0) ? 999 : (int)(dur * 0.034 / 2);
}

void loop() {
  updateAllSensors();

  int front = frontDist();
  int right = rightDist();
  int left  = leftDist();

  if (front < WEDGED_DIST && right < WEDGED_DIST && left < WEDGED_DIST) {
    backUp(300);
    resetPID();
    return;
  }

  // STATE A: WALL IN FRONT
  if (front < FRONT_STOP) {
    stopMotors();
    delay(80);
    resetPID();

    bool right_open = (right > OPEN_GAP);
    bool left_open  = (left  > OPEN_GAP);

    if (right_open) {         
      turnRight90();
    } else if (left_open) {   
      turnLeft90();
    } else {                  
      uTurn();
    }

    creep(120);
    resetPID();
    open_right_count = 0;
    return;
  }

  // STATE B: DOORWAY ON RIGHT
  if (right > OPEN_GAP && right < 80) {
    open_right_count++;
    if (open_right_count >= JUNCTION_CONFIRM) {
      resetPID();
      creep(250);             
      turnRight90(); 
      
      creep(120);
      resetPID();
      open_right_count = 0;
    } else {
      driveForward(SPEED_BASE, SPEED_BASE);
      delay(20);
    }
    return;
  }
  open_right_count = 0;

  // STATE C: PID WALL FOLLOW
  int base = adaptiveSpeed(front);

  if (right > LOST_WALL) {
    driveForward(base, base);
    delay(20);
    return;
  }

  float target = WALL_DIST;
  if (left < LOST_WALL && right < LOST_WALL) {
    target = (float)(right + left) / 2.0; 
    if (target < 5) target = 5;
    if (target > 12) target = 12;
  }

  float e = (float)right - target;
  if      (e >  WALL_DEADBAND) e -= WALL_DEADBAND;
  else if (e < -WALL_DEADBAND) e += WALL_DEADBAND;
  else                         e  = 0.0;

  if (e > -6.0 && e < 6.0) pid_i += e;
  pid_i = constrain(pid_i, -I_CLAMP, I_CLAMP);

  float d_raw  = e - pid_prev_e;
  float d_filt = D_LPF_ALPHA * d_raw + (1.0 - D_LPF_ALPHA) * pid_prev_d;
  pid_prev_d   = d_filt;
  pid_prev_e   = e;

  float corr = (KP * e) + (KI * pid_i) + (KD * d_filt);
  corr = constrain(corr, -CORR_CLAMP, CORR_CLAMP);

  driveForward(base + (int)corr, base - (int)corr);
  delay(20);
}

int adaptiveSpeed(int front_cm) {
  if (front_cm >= FRONT_CLEAR) return SPEED_MAX;
  if (front_cm <= FRONT_SLOW)  return SPEED_BASE;
  int span = FRONT_CLEAR - FRONT_SLOW;
  int over = front_cm   - FRONT_SLOW;
  int add  = ((SPEED_MAX - SPEED_BASE) * over) / span;
  return SPEED_BASE + add;
}

void turnRight90() {
  spinRight(SPEED_TURN);
  delay(220);  // مقلل عشان السرعة 255
  
  unsigned long deadline = millis() + 1500;
  while (millis() < deadline) {
    updateAllSensors();
    int f = frontDist();
    int r = rightDist();
    
    if (f > FRONT_STOP + 8 && r < OPEN_GAP) break;
    if (f > FRONT_CLEAR) break; 
    delay(8);
  }
  spinRight(SPEED_TURN_SLOW);
  delay(50);  // قلل شوية
  stopMotors();
  delay(120);
}

void turnLeft90() {
  spinLeft(SPEED_TURN);
  delay(220);  // مقلل عشان السرعة 255
  
  unsigned long deadline = millis() + 1500;
  while (millis() < deadline) {
    updateAllSensors();
    int f = frontDist();
    int l = leftDist();
    
    if (f > FRONT_STOP + 8 && l < OPEN_GAP) break;
    if (f > FRONT_CLEAR) break; 
    delay(8);
  }
  spinLeft(SPEED_TURN_SLOW);
  delay(50);  // قلل شوية
  stopMotors();
  delay(120);
}

void uTurn() {
  spinLeft(SPEED_TURN);
  delay(380);  // مقلل من 500 عشان السرعة 255
  
  unsigned long deadline = millis() + 2000;
  while (millis() < deadline) {
    updateAllSensors();
    int f = frontDist();
    int r = rightDist();
    int l = leftDist();
    
    if (f > OPEN_GAP && r < OPEN_GAP) break;
    if (f > OPEN_GAP && (r < OPEN_GAP || l < OPEN_GAP)) break;
    delay(8);
  }
  spinLeft(SPEED_TURN_SLOW);
  delay(70);  // قلل شوية
  stopMotors();
  delay(150);
}

void driveForward(int leftSpd, int rightSpd) {
  leftSpd  = constrain(leftSpd,  SPEED_MIN, 255);
  rightSpd = constrain(rightSpd, SPEED_MIN, 255);

  digitalWrite(IN1, HIGH);  digitalWrite(IN2, LOW);  
  digitalWrite(IN3, LOW);   digitalWrite(IN4, HIGH); 

  if (last_left_pwm == 0 || last_right_pwm == 0) {
    analogWrite(ENA, KICK_PWM);
    analogWrite(ENB, KICK_PWM);
    delay(KICK_MS);
    analogWrite(ENA, SPEED_BASE);
    analogWrite(ENB, SPEED_BASE);
    delay(KICK_SETTLE_MS);
    for(int i=0; i<BUF_SIZE; i++){ front_buf[i]=999; right_buf[i]=999; left_buf[i]=999; }
  }
  analogWrite(ENA, rightSpd); 
  analogWrite(ENB, leftSpd);  
  last_left_pwm  = leftSpd;
  last_right_pwm = rightSpd;
}

void spinRight(int spd) {
  digitalWrite(IN1, LOW);   digitalWrite(IN2, HIGH); 
  digitalWrite(IN3, LOW);   digitalWrite(IN4, HIGH); 
  
  if (last_left_pwm == 0 || last_right_pwm == 0) {
    analogWrite(ENA, KICK_PWM); analogWrite(ENB, KICK_PWM); delay(KICK_MS);
    for(int i=0; i<BUF_SIZE; i++){ front_buf[i]=999; right_buf[i]=999; left_buf[i]=999; }
  }
  analogWrite(ENA, spd); 
  analogWrite(ENB, spd);
  last_left_pwm = spd; last_right_pwm = spd;
}

void spinLeft(int spd) {
  digitalWrite(IN1, HIGH);  digitalWrite(IN2, LOW);  
  digitalWrite(IN3, HIGH);  digitalWrite(IN4, LOW);  
  
  if (last_left_pwm == 0 || last_right_pwm == 0) {
    analogWrite(ENA, KICK_PWM); analogWrite(ENB, KICK_PWM); delay(KICK_MS);
    for(int i=0; i<BUF_SIZE; i++){ front_buf[i]=999; right_buf[i]=999; left_buf[i]=999; }
  }
  analogWrite(ENA, spd); 
  analogWrite(ENB, spd);
  last_left_pwm = spd; last_right_pwm = spd;
}

void backUp(int ms) {
  digitalWrite(IN1, LOW);   digitalWrite(IN2, HIGH); 
  digitalWrite(IN3, HIGH);  digitalWrite(IN4, LOW);  
  
  if (last_left_pwm == 0 || last_right_pwm == 0) {
    analogWrite(ENA, KICK_PWM); analogWrite(ENB, KICK_PWM); delay(KICK_MS);
    for(int i=0; i<BUF_SIZE; i++){ front_buf[i]=999; right_buf[i]=999; left_buf[i]=999; }
  }
  analogWrite(ENA, SPEED_BASE); 
  analogWrite(ENB, SPEED_BASE);
  delay(ms);
  stopMotors();
  delay(80);
}

void creep(int ms) {
  driveForward(SPEED_BASE, SPEED_BASE);
  delay(ms);
  stopMotors();
  delay(60);
}

void stopMotors() {
  digitalWrite(IN1, LOW); digitalWrite(IN2, LOW);
  digitalWrite(IN3, LOW); digitalWrite(IN4, LOW);
  analogWrite(ENA, 0); analogWrite(ENB, 0);
  last_left_pwm = 0; last_right_pwm = 0;
}

void resetPID() {
  pid_i = 0; pid_prev_e = 0; pid_prev_d = 0;
}
