# 5-DOF Robotic Manipulator - IoT Standalone (ESP32-S3)

## Overview

This project implements a fully standalone control system for a 5-Degree-of-Freedom (5-DOF) robotic arm using an **ESP32-S3**. The goal is to eliminate the need for a tethered PC by hosting the control logic (Inverse Kinematics) and the user interface (Web App) directly on the microcontroller.

**Key Features:**
*   **Standalone Operation:** No PC required for runtime control.
*   **Onboard Inverse Kinematics:** Solves Damped Least Squares (DLS) algorithms in real-time (C++) on the ESP32.
*   **Web Interface:** Hosted directly on the ESP32 via WiFi, accessible from any smartphone or computer.
*   **Dual-Core Architecture:** Utilizes both cores of the ESP32-S3 for smooth performance (Core 0: WiFi/Web, Core 1: Motion Control).
*   **Wireless Control:** Low-latency WebSocket communication.

## Hardware Requirements

### Main Components
*   **Microcontroller:** ESP32-S3 DevKitC-1 (WROOM-1).
*   **Servo Driver:** PCA9685 (16-Channel 12-bit PWM Driver).
*   **Actuators:**
    *   4x MG996R (Base, Shoulder, Elbow, Wrist Pitch).
    *   1x SG90/MG90 (Gripper).
*   **Power Supply:** 5V 10A DC Power Supply (Critical for high-torque servos).
*   **Voltage Regulation:** Buck Converter (to step down voltage for logic if using >5V PSU, or to stabilize 5V for the ESP32).

### Wiring / Pinout

| ESP32-S3 Pin | Component | Function |
| :--- | :--- | :--- |
| **GPIO 8** | PCA9685 SDA | I2C Data |
| **GPIO 9** | PCA9685 SCL | I2C Clock |
| **VIN / 5V** | Buck Output | Logic Power (Avoid USB if external 5V is connected) |
| **GND** | Common Ground | **MUST** be shared with PCA9685 and PSU |

**PCA9685 Channel Mapping:**
*   **Channel 0:** Base (Waist)
*   **Channel 1:** Shoulder
*   **Channel 2:** Elbow
*   **Channel 3:** Wrist Pitch
*   **Channel 4:** Gripper

## Software Architecture

The firmware is built using **PlatformIO** and leverages the dual-core nature of the ESP32-S3:

### Core 0: Communication & UI
*   **WiFi Manager:** Handles connection to the local network.
*   **Async Web Server:** Serves the HTML/JS frontend (currently embedded in `WebInterface.cpp`).
*   **WebSocket Server:** Receives JSON commands from the client (Joystick/Sliders) and broadcasts robot status.

### Core 1: Real-Time Motion Control
*   **Inverse Kinematics (IK):** Calculates joint angles from Cartesian coordinates (X, Y, Z) using the Damped Least Squares method to handle singularities.
*   **Path Interpolation:** Smooths movements between target points.
*   **Servo Driver:** Updates the PCA9685 PWM registers via I2C.

## Installation & Setup

### Prerequisites
*   [VS Code](https://code.visualstudio.com/)
*   [PlatformIO IDE Extension](https://platformio.org/platformio-ide)
*   Python 3.x

### Build & Flash
1.  **Clone the repository:**
    ```bash
    git clone <repository_url>
    cd manipolatore-5dof
    ```
2.  **Open in PlatformIO:** Open the `firmware-esp32` folder as a project in PlatformIO.
3.  **Configure WiFi:**
    *   Open `firmware-esp32/src/main.cpp`.
    *   Edit `ssid` and `password` variables with your network credentials.
4.  **Build and Upload:**
    *   Connect the ESP32-S3 via USB.
    *   Run the "Upload" task in PlatformIO.
5.  **Monitor:**
    *   Open the Serial Monitor (115200 baud).
    *   Note the IP address printed on boot (e.g., `192.168.1.100`).

## Usage

1.  **Power Up:** Turn on the external 5V power supply for the servos.
2.  **Connect:** Ensure your device (Phone/PC) is on the same WiFi network.
3.  **Access UI:** Open a web browser and navigate to the IP address shown in the Serial Monitor (or `http://esp32-manipolatore` if mDNS works on your network).
4.  **Control:**
    *   **Left Joystick:** Move End-Effector in X-Y plane.
    *   **Right Joystick / Slider:** Control Z-height.
    *   **Sliders:** Control Wrist and Gripper manually.

## Directory Structure

*   `firmware-esp32/`: Main PlatformIO project folder containing source code and configuration.
    *   `src/`: C++ source files (`main.cpp`, `Kinematics.cpp`, `RobotController.cpp`, `WebInterface.cpp`).
    *   `include/`: Header files.
    *   `platformio.ini`: Project configuration and library dependencies.
*   `OLD/`: Legacy Python/STM32 code (deprecated).

## License

[MIT License](LICENSE) (or specify your license)

---
**Note:** This project is currently in active development. Features like 3D visualization in the web interface are experimental.
