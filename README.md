# Hardware_Hackathon4.0_SpindleGuard
Low-cost IoT-based spindle condition monitoring and diagnostics system
# SpindleGuard
### Smart Spindle Condition Monitoring System

SpindleGuard is an IoT-based monitoring system designed to observe spindle operating conditions and identify abnormal behaviour using sensor data.

## Problem Statement
Unexpected spindle faults and abnormal operating conditions can lead to machine downtime, maintenance costs and reduced productivity.

## Our Solution
SpindleGuard monitors spindle conditions using an ESP32-based system, vibration sensing and current monitoring. It provides a web dashboard to visualise operating data and support condition monitoring.

## Key Features
- Vibration monitoring using MPU6050.
- Motor current monitoring using ACS712.
- ESP32-based data processing.
- Wi-Fi-enabled web dashboard.
- Motor control and operating status monitoring.
- Fault indication based on configured thresholds and baseline data.

## Hardware Components
- ESP32 development board
- MPU6050 accelerometer/gyroscope
- ACS712 current sensor
- A4988 motor driver
- Stepper motor
- OLED display
- Power supply

## Repository Structure
```text
SpindleGuard/
├── README.md
├── Firmware/
│   ├── SpindleGuard.ino
│   └── README.md
├── PCB/
│   ├── README.md
│   ├── Source/
│   └── Gerber/
├── CAD/
├── FirmGen/
├── Images/
└── Demo/
```

## Working Principle
1. Sensors collect spindle operating data.
2. ESP32 processes vibration and current measurements.
3. The system evaluates operating conditions against configured baselines and thresholds.
4. Monitoring information is displayed on a Wi-Fi web dashboard.

## Getting Started
1. Open the firmware in Arduino IDE.
2. Select the correct ESP32 board and COM port.
3. Upload the firmware.
4. Connect to the Wi-Fi access point created by the ESP32.
5. Open `http://192.168.4.1` in a browser to access the dashboard.

## Project Documentation
- **Firmware:** See [`Firmware/README.md`](Firmware/README.md).
- **PCB Design:** See [`PCB/README.md`](PCB/README.md).
- **CAD Files:** See the `CAD` folder.
- **Project Images:** See the `Images` folder.
- **Demonstration:** See the `Demo` folder.

## Limitations
The monitoring results depend on sensor calibration, mounting conditions and configured thresholds. The system is a prototype and requires further testing and validation before industrial deployment.

## Future Improvements
- Advanced fault classification.
- Cloud-based monitoring and data storage.
- Predictive maintenance using machine learning.
- Improved enclosure and industrial-grade PCB.

## Team
**Team 71 – SpindleGuard**  
Hardware Hackathon 4.0 | PCB Cupid

---

*Designed to make spindle monitoring smarter and machine maintenance more proactive.*
