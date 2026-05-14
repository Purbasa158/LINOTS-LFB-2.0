# LINOTS × LFB 2.0 — Advanced Line Following Robot

## 📌 Overview

LINOTS×LFB 2.0 is a high-speed autonomous line following robot designed for robotics competitions and intelligent path tracking applications.

This upgraded version features a 16-channel IR sensor array integrated using a multiplexer, PID-based motion control, lightweight Y-based chassis, and optimized tracking algorithms for enhanced speed and precision.

---

## 🚀 Features

- 16-channel IR sensor array
- Multiplexer-based sensor management
- PID controlled motion system
- High-speed line tracking
- Intersection handling logic
- Lightweight foam-board chassis
- Double-deck ergonomic PCB
- Sharp curve optimization
- Left/right path recovery mechanism

---

## 🧠 Technologies Used

- Arduino Nano
- Embedded C
- PID Control Algorithm
- Multiplexer Sensor Interface
- Robotics Motion Control
- PWM Motor Driving

---

## ⚙️ Hardware Components

| Component | Description |
|---|---|
| Arduino Nano | Main microcontroller |
| IR Sensor Array | 16-channel line detection |
| Multiplexer | Channel selection |
| N20 Motors | High-speed geared motors |
| Motor Driver | PWM motor control |
| Custom PCB | Compact circuit integration |

---

## 🧮 PID Control Logic

The robot continuously calculates positional error and derivative correction.

```cpp
correction = (error * kp) + (derivative * kd);
```

This allows smooth navigation and accurate line tracking even at high speed.

---

## 🔍 Sensor Processing

Sensor values are:
1. Read using multiplexer
2. Converted from analog to digital
3. Weighted to determine line position
4. Used for PID correction

---

## 📸 Robot Images

### Robot Prototype

![Robot](robot1.jpg)

### Competition Track

![Track](robot2.jpg)

---

## 🔌 Circuit Diagram

![Circuit](circuit_diagram.png)

---

## 📊 Performance Improvements

| Parameter | Previous Version | LFB 2.0 |
|---|---|---|
| Sensors | 8 | 16 |
| Tracking Accuracy | Medium | High |
| Speed Optimization | Moderate | Improved |
| Chassis Weight | Heavy | Lightweight |

---

## 🏆 Applications

- Robotics competitions
- Autonomous navigation
- Embedded systems learning
- Industrial path tracking
- Smart robotic systems

---

## 🔮 Future Improvements

- Machine vision integration
- Adaptive PID tuning
- AI-based path optimization
- Wireless telemetry monitoring

---

## 👥 Contributors

- Purbasha Pani
- Team Spectrum

---

## 📜 License

This project is licensed under the MIT License.