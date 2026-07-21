# 🤖 REXI - Wheel-Bipedal Robot

<p align="center">
  <img src="images/wheelbipedal.png" width="750">
</p>

<p align="center">

![MCU](https://img.shields.io/badge/MCU-STM32F407-blue)
![Language](https://img.shields.io/badge/Language-C-success)
![IDE](https://img.shields.io/badge/IDE-STM32CubeIDE-orange)
![Control](https://img.shields.io/badge/Control-Cascade_PID-blueviolet)
![Status](https://img.shields.io/badge/Status-Active-brightgreen)

</p>

REXI is a two-wheel-legged self-balancing robot developed as a senior-year Robotics Engineering project. Inspired by robots such as **Ascento** and **Impulse**, this project explores embedded control systems, wheel-legged locomotion, and balancing algorithms using an STM32-based real-time control platform.

---

# 🚀 Highlights

* 🤖 Two-wheel-legged self-balancing robot
* ⚙️ STM32F407 real-time embedded controller
* 🎯 Cascade PID balancing controller
* 🛞 ODrive-controlled BLDC hub motors
* 🧭 BNO055 IMU and AS5047P magnetic encoder feedback
* 📡 Bluetooth monitoring and parameter tuning
* 🔧 Modular firmware written entirely in C
* 📈 Designed as a platform for future PID and LQR controller comparison

---

# 📖 Project Overview

Wheel-legged robots combine the speed and energy efficiency of wheeled locomotion with the terrain adaptability of legged robots. Compared to conventional mobile robots, this configuration enables efficient movement on flat surfaces while maintaining the capability to negotiate uneven terrain.

The objective of REXI is to design and develop a wheel-bipedal robot capable of maintaining dynamic balance while serving as a research platform for advanced control algorithms. The current implementation focuses on a cascade PID controller, while future work will investigate LQR control, ROS 2 integration, and autonomous navigation.

### Current Features

* Cascade PID balancing controller
* STM32F407 embedded firmware
* BNO055 IMU integration
* AS5047P magnetic encoder feedback
* ODrive motor communication
* Bluetooth communication
* Modular software architecture

---

# 🔧 Hardware Overview

The hardware architecture of REXI consists of four major subsystems: computation, sensing, actuation, and supporting electronics. The STM32F407 microcontroller acts as the central controller by acquiring sensor data, executing the balancing controller, and transmitting commands to the motor controller in real time.

<p align="center">
  <img src="images/wheelbipedal_hardware_overview.png" width="850">
</p>

<p align="center">
<b>Figure 1.</b> Hardware architecture of the REXI wheel-bipedal robot.
</p>

The robot hardware consists of the following main components:

| Component                    | Description                                                                                          |
| ---------------------------- | ---------------------------------------------------------------------------------------------------- |
| **STM32F407VGT6**            | Main embedded controller responsible for sensor acquisition, control computation, and communication. |
| **BNO055 IMU**               | Provides robot orientation for balancing control.                                                    |
| **AS5047P Magnetic Encoder** | Measures wheel position and rotational velocity.                                                     |
| **ODrive Motor Controller**  | Performs closed-loop BLDC motor control.                                                             |
| **Scooter Hub Motors**       | Generate driving torque for balancing and locomotion.                                                |
| **Dynamixel MX-106**         | Controls the robot's leg joints.                                                                     |
| **Bluetooth Module**         | Wireless monitoring and controller tuning.                                                           |
| **WS2812 RGB LEDs**          | Display system status and debugging information.                                                     |

---

# 🎯 Control Architecture

The control system is divided into two independent subsystems: the **stabilizing controller** and the **leg controller**.

## 1. Stabilizing Controller

<p align="center">
  <img src="images/wheelbipedal_pid_stabilizing.png" width="750">
</p>

<p align="center">
<b>Figure 2.</b> Cascade PID balancing controller.
</p>

The stabilizing controller adopts a **cascade PID architecture** consisting of two feedback loops.

The **inner-loop PID controller** regulates the robot's body angle using feedback from the BNO055 IMU. This loop is responsible for maintaining the robot's upright balance.

The **outer-loop PID controller** regulates the robot's linear velocity using wheel encoder feedback. Instead of directly controlling the motors, it generates the desired body angle for the inner loop. This prevents the robot from continuously drifting forward or backward while balancing.

Together, the cascade controller enables stable balancing while maintaining the robot's position.

---

## 2. Leg Controller

<p align="center">
  <img src="images/wheelbipedal_leg_controller.png" width="750">
</p>

<p align="center">
<b>Figure 3.</b> Leg control architecture.
</p>

The leg controller regulates the position of the Dynamixel MX-106 servos to control the robot's leg mechanism. During the current stage of development, the controller maintains the desired leg posture while balancing. Future work will integrate dynamic leg motion for terrain adaptation and walking.

---

# 📂 Project Structure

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
│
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

# 📊 System Specifications

| Item                 | Specification           |
| -------------------- | ----------------------- |
| Microcontroller      | STM32F407VGT6           |
| Programming Language | C                       |
| IDE                  | STM32CubeIDE            |
| IMU                  | BNO055                  |
| Wheel Encoder        | AS5047P                 |
| Motor Driver         | ODrive                  |
| Drive Motor          | Scooter Hub Motor       |
| Leg Actuator         | Dynamixel MX-106        |
| Communication        | CAN Bus, UART Bluetooth |

---

# 📈 Current Status

| Feature                  |     Status     |
| ------------------------ | :------------: |
| Embedded Firmware        |   ✅ Complete   |
| Cascade PID Controller   |   ✅ Complete   |
| IMU Integration          |   ✅ Complete   |
| Encoder Feedback         |   ✅ Complete   |
| ODrive Communication     |   ✅ Complete   |
| Bluetooth Communication  |   ✅ Complete   |
| Hardware Prototype       |   ✅ Complete   |
| LQR Controller           | 🚧 In Progress |
| ROS 2 Integration        |   📅 Planned   |
| Raspberry Pi Integration |   📅 Planned   |
| Autonomous Navigation    |   📅 Planned   |

---

# 📷 Gallery

<p align="center">
  <img src="images/rexi_balancing.jpg" width="45%">
  <img src="images/rexi_side.jpg" width="45%">
</p>

<p align="center">
Balancing experiment (left) and completed hardware prototype (right).
</p>

---

# 🚀 Future Work

Future development will focus on:

* Implementing an LQR balancing controller
* Comparing PID and LQR performance
* Improving disturbance rejection
* ROS 2 integration
* Raspberry Pi companion computer
* Vision-based perception
* SLAM and autonomous navigation
* Dynamic walking and terrain adaptation

---

# 🙏 Acknowledgements

This project was inspired by the development of modern wheel-legged robots, particularly **Ascento** and **Impulse**. The hardware, firmware, and control algorithms were independently designed and implemented as part of a senior Robotics Engineering project.

---

# 👨‍💻 Author

**Terapat Charoenwattanalead**

Robotics Engineering

If you have any questions, suggestions, or feedback, feel free to open an Issue or submit a Pull Request.
