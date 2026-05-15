# 🤖 Autonomous ATmega2560 Maze Solver Robot

![Platform](https://img.shields.io/badge/Platform-ATmega2560-blue)
![Language](https://img.shields.io/badge/Language-C%2B%2B%20%2F%20Arduino-green)
![Status](https://img.shields.io/badge/Status-Complete-brightgreen)

## 📌 Project Overview

The goal of this project is to build an autonomous robot capable of navigating through a maze and finding the **fastest path** to the exit — without any human control. The robot uses **ultrasonic sensors** and a **PID controller** to follow walls, detect junctions, and make real-time turning decisions.

---

## 🧠 How It Works

The robot operates through three main states in its control loop:

**State A — Wall in Front:** If an obstacle is detected ahead, the robot stops, checks left and right openings, then turns accordingly (right → left → U-turn).

**State B — Doorway on the Right:** If an opening is detected on the right side and confirmed over multiple readings, the robot creeps forward and turns right to explore that path.

**State C — PID Wall Following:** When no junction is detected, the robot follows the right wall using a PID controller that continuously corrects its trajectory based on distance error.

---

## ⚙️ Hardware Components

| Component | Description |
|---|---|
| **Microcontroller** | ATmega2560 (Arduino Mega) |
| **Motors** | 2× DC Motors with PWM speed control |
| **Motor Driver** | L298N (ENA/ENB + IN1–IN4) |
| **Ultrasonic Sensors** | 3× HC-SR04 (Front, Left, Right) |
| **Start Button** | Push button on pin 12 (INPUT_PULLUP) |

---

## 📐 Pin Configuration

| Signal | Pin |
|---|---|
| ENA (Right Motor Speed) | 10 |
| IN1 / IN2 (Right Motor Dir) | 9 / 8 |
| ENB (Left Motor Speed) | 5 |
| IN3 / IN4 (Left Motor Dir) | 7 / 6 |
| TRIG_FRONT / ECHO_FRONT | A0 / A1 |
| TRIG_RIGHT / ECHO_RIGHT | A2 / A3 |
| TRIG_LEFT / ECHO_LEFT | A4 / A5 |
| Start Button | 12 |

---

## 🎛️ PID Controller

The robot uses a **PID (Proportional-Integral-Derivative)** controller to maintain a target distance from the right wall.

```
Error (e) = rightDist() - target_distance
Correction = KP × e + KI × ∫e + KD × Δe
```

| Parameter | Value |
|---|---|
| KP | 3.5 |
| KI | 0.04 |
| KD | 1.2 |
| Integral Clamp | ±35.0 |
| Correction Clamp | ±20.0 |
| Derivative LPF Alpha | 0.4 |

A **low-pass filter** is applied to the derivative term to reduce sensor noise.

---

## 🚀 Speed Configuration (Fast Mode)

This is the **optimized fast version** of the firmware with elevated speed parameters:

| Parameter | Value |
|---|---|
| SPEED_BASE | 90 |
| SPEED_MAX | 130 |
| SPEED_MIN | 65 |
| SPEED_TURN | 255 |
| SPEED_TURN_SLOW | 160 |
| KICK_PWM | 255 |

Speed adapts dynamically based on the distance to the front obstacle using `adaptiveSpeed()`.

---

## 📡 Sensor Filtering

All three ultrasonic sensors use a **rolling median filter** (buffer size = 3) to eliminate noisy readings:

```cpp
int median3(int *buf); // Returns the median of the last 3 readings
```

Sensors are fired with small delays between them (`delayMicroseconds(800)`) to avoid cross-interference.

---

## 🗂️ Repository Structure

```
Embedded_System_Project/
│
├── maze_solver_fast.ino              # Main Arduino source code (fast version)
├── Autonomous_ATmega2560_Maze_Robot.pdf   # Project documentation
├── Final Project - Embedded System.pdf   # Final report
├── Maze_Solver_Final_Report.pdf          # Detailed maze solver report
└── WhatsApp Video 2026-05-15 ...mp4      # Demo video
```

---

## ▶️ How to Run

1. Wire the hardware according to the pin configuration above.
2. Open `maze_solver_fast.ino` in the **Arduino IDE**.
3. Select **Board: Arduino Mega 2560** and the correct COM port.
4. Upload the sketch.
5. Place the robot at the maze entrance and press the **Start Button**.
6. The robot will initialize the sensors and begin navigating automatically.

---

## 📄 Reports & Documentation

Detailed technical documentation is available in the PDF files included in this repository:

- `Autonomous_ATmega2560_Maze_Robot.pdf` — Hardware overview and system architecture
- `Final Project - Embedded System.pdf` — Full project report
- `Maze_Solver_Final_Report.pdf` — Algorithm analysis and results

---

## 👥 Contributors

- **Marawan Khaled** — [marawankhaled77](https://github.com/marawankhaled77)

---

## 📜 License

This project is open-source and available for educational purposes.
