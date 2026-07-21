# Wheel-bipedal-robot REXI

A two-wheel-legged self-balancing robot developed using the **STM32F407** microcontroller. This project focuses on developing a stable balancing controller using **PID control**, modular embedded software, and sensor feedback. The platform is designed to be expandable for future research, including **LQR control**, **ROS 2**, and autonomous navigation.

This is my senior year project REXI wheel bipedal robot. This robot was inspire by ascento and impulse wheel bipedal robot.
---

## Project Overview

The goal of this project is to design and implement a wheel-bipedal robot capable of maintaining balance while providing a flexible software architecture for future control algorithms and robotics research.

Current features include:

* PID balance controller
* STM32F407 embedded firmware
* BNO055 IMU integration
* Wheel encoder feedback
* ODrive motor communication
* CAN communication
* Bluetooth communication
* Modular software architecture

---

## Hardware Overview

### Main Controller

* STM32F407VGT6 Microcontroller

### Sensors

* BNO055 IMU
* Quadrature Wheel Encoder

### Motor System

* BLDC Motors
* ODrive Motor Controller

### Communication

* CAN Bus
* Bluetooth UART

### Additional Hardware

* WS2812 RGB LEDs
* Custom PCB and supporting electronics

---

## Software Overview

The firmware is written in **C** using **STM32CubeIDE** and the STM32 HAL libraries.

### Software Modules

| Module    | Description                             |
| --------- | --------------------------------------- |
| PID       | Balance controller                      |
| BNO055    | IMU driver and orientation measurement  |
| Encoder   | Wheel position and velocity measurement |
| ODrive    | Motor controller communication          |
| CAN       | CAN bus communication                   |
| Bluetooth | Wireless communication                  |
| Utility   | Common helper functions                 |

---

## Project Structure

```text
Core/
├── Inc/
└── Src/

customlib/
├── Inc/
│   ├── pid.h
│   ├── bno055.h
│   ├── odrive_function_code.h
│   └── ...
└── Src/
    ├── pid.c
    ├── bno055.c
    ├── odrive_function_code.c
    └── ...
```

---

## Control Architecture

```text
Target Angle
      │
      ▼
 PID Controller
      │
      ▼
 Motor Command
      │
      ▼
 ODrive Motor Controller
      │
      ▼
 BLDC Motors
      ▲
      │
Encoder + IMU Feedback
```

The robot estimates its orientation using the BNO055 IMU and wheel encoder feedback. The PID controller calculates the required motor command to maintain balance.

---

## Development Environment

* STM32CubeIDE
* STM32 HAL
* C Programming Language
* Git
* GitHub

---

## Current Status

* ✅ Embedded firmware implemented
* ✅ PID controller implemented
* ✅ IMU integration
* ✅ Encoder feedback
* ✅ CAN communication
* ✅ ODrive communication
* 🚧 LQR controller (planned)
* 🚧 ROS 2 integration (planned)
* 🚧 Autonomous navigation (planned)

---

## Future Improvements

* Implement LQR balancing controller
* Improve balance performance
* ROS 2 integration
* Raspberry Pi companion computer
* SLAM and autonomous navigation
* Vision-based control

---

## Author

**Terapat Charoenwattanalead**

If you have any questions or suggestions, feel free to open an Issue or submit a Pull Request.
