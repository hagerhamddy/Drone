# 🚁 DIY ESP32 Quadcopter with Onboard Battery-Time Prediction

A custom-built 450mm X-frame quadcopter with a dedicated handheld ground controller, powered by ESP32 microcontrollers.

Unlike traditional drone projects that rely on ready-made flight controllers such as Pixhawk or Betaflight, this project implements its own flight-control system from scratch using C++, ESP32, and FreeRTOS.

The system integrates real-time flight stabilization, wireless communication, battery monitoring, flight-time estimation, and onboard data logging.

---

## 📌 Project Overview

The project consists of two interconnected systems:

- **Drone System:** Handles flight stabilization, sensor processing, motor control, battery monitoring, and data logging.
- **Ground Controller:** Provides manual flight control through analog joysticks, wireless communication, and real-time telemetry displayed on an OLED screen.

Both systems communicate using ESP-NOW, enabling direct wireless communication without requiring a Wi-Fi router.

---

## ✨ Key Features

- Custom 500 Hz flight-control loop.
- MPU-6050 IMU sensor integration.
- Complementary filter for attitude estimation.
- Cascaded Angle-P and Rate-PID control.
- Dual-core processing using ESP32 and FreeRTOS.
- Bidirectional ESP-NOW communication.
- Custom handheld controller with dual analog joysticks.
- Real-time OLED telemetry display.
- Battery voltage and current monitoring.
- Remaining flight-time prediction using regression and Coulomb counting.
- MicroSD flight-data logging in CSV format.
- Multiple safety mechanisms and failsafe conditions.

---

## 🏗️ System Architecture

The system uses two ESP32-based boards.

### 1. Drone – ESP32-S3

Responsible for:
- Reading IMU sensor data.
- Estimating drone orientation.
- Executing PID stabilization.
- Generating PWM signals for the four ESCs.
- Monitoring battery voltage and current.
- Estimating remaining flight time.
- Logging flight data to a MicroSD card.

### 2. Ground Controller – ESP32-WROOM-32U

Responsible for:
- Reading joystick inputs.
- Processing throttle, yaw, pitch, and roll commands.
- Handling the arming switch.
- Sending control packets through ESP-NOW.
- Receiving drone telemetry.
- Displaying flight information on an OLED screen.

### Communication

The two boards communicate through ESP-NOW:

- Control commands: 50 Hz.
- Telemetry updates: 5 Hz.
- Communication channel: 2.4 GHz, Wi-Fi channel 1.

---

## 🔩 Hardware Components

### Drone Hardware

| Component | Model |
|---|---|
| Frame | F450 X-Frame |
| Flight Controller | ESP32-S3-DevKitC-1U |
| IMU Sensor | MPU-6050 |
| Motors | 4 × A2212 1000KV BLDC |
| ESCs | 4 × 30A |
| Propellers | 1045 |
| Battery | 3S 11.1V 2200mAh LiPo |
| Current Sensor | ACS712 30A |
| Storage | MicroSD SPI Module |
| Voltage Regulator | 5V Buck Converter |

### Ground Controller Hardware

| Component | Model |
|---|---|
| Microcontroller | ESP32-WROOM-32U |
| Joysticks | 2 × Dual-Axis Analog Joysticks |
| Display | SSD1306 OLED 128×64 |
| Arm Switch | MTS-102 SPDT |

---

## 💻 Software & Technologies

| Technology | Purpose |
|---|---|
| C++ | Firmware development |
| Arduino IDE | Development and uploading |
| ESP32 Arduino Core 3.x | Microcontroller framework |
| FreeRTOS | Task scheduling and multitasking |
| ESP-NOW | Wireless communication |
| PID Control | Flight stabilization |
| I2C | IMU and OLED communication |
| SPI | MicroSD communication |
| PWM | ESC motor control |
| CSV | Flight-data storage |

---

## ⚙️ Flight Control & Real-Time Processing

The drone uses a custom flight-control implementation.

The MPU-6050 provides gyroscope and accelerometer measurements, which are processed using a complementary filter to estimate the drone's attitude.

A cascaded control architecture combines:

- Angle-P control for attitude correction.
- Rate-PID control for rotational stabilization.
- X-frame motor mixing to distribute control outputs across the four motors.

The main flight loop operates at 500 Hz.

### Dual-Core Architecture

The ESP32-S3 uses its two cores to separate time-critical flight operations from background activities.

- **Core 1:** Flight-control task at 500 Hz.
- **Core 0:** Power monitoring, communication, telemetry, and SD-card logging.

This separation helps prevent slower operations from interfering with real-time motor updates.

---

## 🔋 Battery Monitoring & Flight-Time Prediction

One of the project's main features is onboard battery monitoring and remaining flight-time estimation.

The system monitors:

- Battery voltage.
- Current consumption.
- Power consumption in watts.
- Consumed battery capacity in mAh.

### Prediction Approach

The system combines two estimation methods:

1. **Coulomb Counting:** Estimates remaining battery capacity based on accumulated current consumption.
2. **Linear Regression:** Estimates remaining capacity using battery voltage, average current, and consumed capacity.

The two estimates are blended to calculate the predicted remaining flight time until the configured low-voltage cutoff.

The current regression coefficients are preliminary placeholders and are intended to be replaced with coefficients trained using real discharge data.

---

## 📊 Flight Data Logging

The drone records flight information to a FAT32 MicroSD card.

The CSV log includes:

- Timestamp.
- Battery voltage.
- Current consumption.
- Consumed capacity.
- Throttle.
- Pitch.
- Roll.
- Yaw.

Logging operates at 10 Hz while the drone is armed.

The collected data can later be analyzed using Python to train and evaluate improved battery-time prediction models.

---

## 🛡️ Safety Systems

The project implements multiple safety mechanisms:

- Multi-condition arming interlock.
- Wireless link-loss failsafe.
- IMU fault detection.
- Crash-angle disarming.
- Low-battery warning.
- Controller boot-lock protection.
- DRY_RUN mode for safe bench testing.

**Important:** This is an experimental flight-control system. PID gains and flight behavior require proper testing and tuning.

Always remove propellers during initial motor tests and follow the documented safety procedures.

---

## 📂 Repository Structure

```text
Drone/
│
├── Controller/
│   └── Ground controller firmware
│
├── Drone code/
│   └── Drone flight firmware
│
├── docs/
│   └── Technical documentation and presentation
│
├── media/
│   └── Project demonstration and recordings
│
└── README.md
```

---

## 📖 Documentation & Demonstration

- [Technical Documentation & Presentation](docs/)
- [Project Videos & Demonstrations](media/)

---

## 🚀 Project Status

### Completed
- Hardware assembly and wiring.
- Drone and ground-controller firmware development.
- ESP-NOW wireless communication.
- Dual-core task architecture.
- Joystick calibration.
- OLED telemetry interface.
- Battery monitoring.
- MicroSD data logging.
- Initial battery-time estimation implementation.

### Future Improvements
- Complete flight-control bench verification.
- PID tuning and tethered
