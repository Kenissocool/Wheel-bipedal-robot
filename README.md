# Wheel-Bipedal Robot (REXI)

<p align="center">
  <img src="images/wheelbipedal.png" width="700">
</p>

A two-wheel-legged self-balancing robot developed using the **STM32F407** microcontroller. REXI combines the speed and efficiency of wheeled locomotion with the terrain adaptability of legged robots. This project was developed as my senior-year Robotics Engineering project and was inspired by robots such as **Ascento** and **Impulse**.

---

# Project Overview

The objective of this project is to design and implement a wheel-bipedal robot capable of maintaining dynamic balance while providing a platform for advanced control research. The project also compares the performance of two closed-loop control algorithms: **PID** and **LQR**.

### Current Features

* PID balance controller
* STM32F407 embedded firmware
* BNO055 IMU integration
* AS5047P encoder feedback
* ODrive motor communication
* Bluetooth communication
* Modular software architecture

---

# Hardware Overview

The hardware architecture of **REXI** consists of a central controller, sensing devices, actuators, and supporting electronics. The STM32F407 collects sensor data, executes the balancing controller, and sends commands to the motor controllers in real time.

<p align="center">
  <img src="images/wheelbipedal_hardware_overview.png" width="800">
</p>

**Figure 1. Hardware architecture of the REXI wheel-bipedal robot.**

The main hardware components include:

* **STM32F407VGT6** – Main embedded controller.
* **BNO055 IMU** – Measures robot orientation.
* **AS5047P Magnetic Encoders** – Measure wheel position and velocity.
* **ODrive Motor Controller** – Controls the brushless hub motors.
* **Scooter Hub Motors** – Provide balancing and locomotion.
* **Dynamixel MX-106 Servos** – Control the leg joints.
* **Bluetooth Module** – Wireless monitoring and tuning.
* **WS2812 RGB LEDs** – System status indication.
* **Custom PCB** – Integrates peripherals and power distribution.

---

# Control Architecture

The balancing controller estimates the robot's orientation using IMU and encoder feedback. The PID controller computes the control effort required to stabilize the robot and sends motor commands through the ODrive controller.

<p align="center">
  <img src="images/control_architecture.png" width="700">
</p>

---

# Project Structure

```text
Wheel-Bipedal-Robot/
├── Core/
│   ├── Inc/
│   └── Src/
│
├── customlib/
│   ├── Inc/
│   └── Src/
│
├── Drivers/
│
├── images/
│   ├── rexi_robot.jpg
│   ├── hardware_overview.png
│   ├── software_overview.png
│   └── control_architecture.png
│
├── README.md
└── .gitignore
```

---

# Development Environment

* STM32CubeIDE
* STM32 HAL
* C Programming Language
* Git
* GitHub

---

# Current Status

| Feature                 |     Status     |
| ----------------------- | :------------: |
| Embedded Firmware       |        ✅       |
| PID Controller          |        ✅       |
| IMU Integration         |        ✅       |
| Encoder Feedback        |        ✅       |
| ODrive Communication    |        ✅       |
| Bluetooth Communication |        ✅       |
| LQR Controller          | 🚧 In Progress |
| ROS 2 Integration       |   📅 Planned   |
| Autonomous Navigation   |   📅 Planned   |

---

# Future Work

Future development of REXI will focus on:

* Implementing an LQR balancing controller
* Improving dynamic stability and disturbance rejection
* ROS 2 integration
* Raspberry Pi companion computer
* Vision-based perception
* SLAM and autonomous navigation
* Dynamic walking and terrain adaptation

---

# Gallery

<p align="center">
  <img src="images/rexi_balancing.jpg" width="45%">
  <img src="images/rexi_side.jpg" width="45%">
</p>

---

# Acknowledgements

This project was inspired by the development of modern wheel-legged robots, particularly **Ascento** and **Impulse**, while being independently designed and implemented as an academic robotics engineering project.

---

# Author

**Terapat Charoenwattanalead**

Robotics Engineering

If you have any questions, suggestions, or feedback, feel free to open an Issue or submit a Pull Request.
