# 🤖 REXI - Wheel-Bipedal Robot

<p align="center">
  <img src="images/wheelbipedal.png" width="750">
</p>

<p align="center">

![STM32](https://img.shields.io/badge/MCU-STM32F407-blue)
![Language](https://img.shields.io/badge/Language-C-success)
![IDE](https://img.shields.io/badge/IDE-STM32CubeIDE-orange)
![Control](https://img.shields.io/badge/Control-PID-blueviolet)
![Status](https://img.shields.io/badge/Status-Active-brightgreen)

</p>

**REXI** is a two-wheel-legged self-balancing robot developed as a senior-year Robotics Engineering project. Inspired by robots such as **Ascento** and **Impulse**, the project explores balancing control, embedded system design, and wheel-legged locomotion using an STM32-based control system.

---

# 🚀 Highlights

* 🤖 Two-wheel-legged self-balancing robot
* ⚙️ STM32F407 embedded controller
* 🎯 PID balance controller
* 📐 Platform for PID and LQR control comparison
* 🛞 ODrive motor controller with BLDC hub motors
* 📡 Bluetooth monitoring and tuning
* 🧭 BNO055 IMU + AS5047P magnetic encoder feedback
* 🔧 Modular embedded firmware written in C

---

# 📖 Project Overview

The objective of REXI is to design and develop a wheel-bipedal robot capable of maintaining dynamic balance while providing a flexible research platform for advanced control algorithms.

Unlike conventional wheeled robots, wheel-legged robots combine the speed and energy efficiency of wheels with the terrain adaptability of legged systems. This project investigates balancing performance using a PID controller and is designed for future implementation of an LQR controller, ROS 2 integration, and autonomous navigation.

Current features include:

* PID balance controller
* STM32F407 embedded firmware
* BNO055 IMU integration
* AS5047P encoder feedback
* ODrive motor communication
* Bluetooth communication
* Modular software architecture

---

# 🔧 Hardware Overview

The hardware architecture of **REXI** consists of four major subsystems: computation, sensing, actuation, and supporting electronics. The STM32F407 acts as the central controller, collecting sensor data, executing the balancing algorithm, and sending commands to the motor controllers in real time.

<p align="center">
  <img src="images/wheelbipedal_hardware_overview.png" width="850">
</p>

**Figure 1. Hardware architecture of the REXI wheel-bipedal robot.**

The hardware consists of:

* **STM32F407VGT6** – Main embedded controller
* **BNO055 IMU** – Orientation estimation
* **AS5047P Magnetic Encoder** – Wheel position and velocity feedback
* **ODrive Motor Controller** – BLDC motor control
* **Scooter Hub Motors** – Robot locomotion
* **Dynamixel MX-106** – Leg joint actuation
* **Bluetooth Module** – Wireless debugging and tuning
* **WS2812 RGB LEDs** – System status indication
* **Custom PCB** – Peripheral and power integration

---

# 🎯 Control Architecture

The robot estimates its body orientation using the IMU and wheel encoder feedback. A PID controller computes the balancing command, which is transmitted to the ODrive motor controller to regulate the hub motors and maintain stability.

<p align="center">
  <img src="images/control_architecture.png" width="700">
</p>

---

# 📂 Project Structure

```text
Wheel-Bipedal-Robot/
├── Core/
├── customlib/
├── Drivers/
├── images/
├── README.md
└── .gitignore
```

---

# 🛠 Development Environment

* STM32CubeIDE
* STM32 HAL
* C Programming Language
* Git
* GitHub

---

# 📊 Current Status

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

# 🚀 Future Work

Future development of REXI will focus on:

* Implementing an LQR balancing controller
* Improving disturbance rejection and stability
* ROS 2 integration
* Raspberry Pi companion computer
* Vision-based perception
* SLAM and autonomous navigation
* Dynamic walking and terrain adaptation

---

# 📷 Gallery

<p align="center">
  <img src="images/rexi_balancing.jpg" width="45%">
  <img src="images/rexi_side.jpg" width="45%">
</p>

---

# 🙏 Acknowledgements

This project was inspired by the development of modern wheel-legged robots, particularly **Ascento** and **Impulse**, while being independently designed and implemented as an academic Robotics Engineering project.

---

# 👨‍💻 Author

**Terapat Charoenwattanalead**

Robotics Engineering

If you have any questions, suggestions, or feedback, feel free to open an Issue or submit a Pull Request.
