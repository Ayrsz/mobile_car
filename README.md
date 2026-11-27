# 🤖 Autonomous Mobile Robot Navigation (ROS2 & VFH)

[![ROS2](https://img.shields.io/badge/ROS2-Humble%20%2F%20Foxy-22314E.svg)](https://docs.ros.org/)
[![Python](https://img.shields.io/badge/Python-3.8+-blue.svg)](https://www.python.org/downloads/)
[![C++](https://img.shields.io/badge/C++-17-00599C.svg)](https://isocpp.org/)
[![Hardware](https://img.shields.io/badge/Hardware-Raspberry%20Pi%20%7C%202D%20LiDAR-red.svg)](.)

## 📋 Overview
This project implements an **end-to-end autonomous navigation and obstacle avoidance stack** for a differential-drive mobile robot using **ROS2**, **C++**, and **Python**.  

The system integrates a **C++ 2D LiDAR driver node** with a custom **Vector Field Histogram (VFH)** reactive path planner and a **closed-loop encoder-based motor controller** running on a Raspberry Pi via `lgpio`.

---


1. **LiDAR Acquisition Node (`C++`):** Interfaces directly with the 2D LiDAR hardware over serial/USB, publishing real-time distance scans (`sensor_msgs/LaserScan`) to the `/scan_grupo1` topic.
2. **VFH Obstacle Avoidance Node (`processor` - Python):** Subscribes to `/scan_grupo1`, builds a polar obstacle density histogram across a $120^\circ$ frontal cone, identifies the widest navigable gap, and publishes target linear and angular velocities (`VEL_LINEAR|VEL_ANGULAR`) to `/driver_topic`.
3. **Closed-Loop Motor Driver Node (`driver` - Python):** Translates differential-drive kinematics into individual left/right wheel target speeds and regulates PWM duty cycles using hardware interrupts from quadrature wheel encoders.

---

## 🧠 Navigation & Control Algorithms

### 1. Vector Field Histogram (VFH) Planner
- **Coordinate Alignment:** Applies a $+118^\circ$ angular offset and sign inversion to align the LiDAR frame with the robot's forward heading ($0^\circ$ front, positive counter-clockwise).
- **Polar Histogram Construction:** Discretizes a **$120^\circ$ frontal field of view** ($[-60^\circ, +60^\circ]$) into **24 angular sectors** ($5^\circ$ resolution) within a $0.40\text{ m}$ detection radius.
- **Obstacle Density & Gap Selection:** Computes weighted obstacle density per sector, thresholds free vs. blocked sectors, and finds the longest contiguous sequence of obstacle-free sectors.
- **Steering & Safety Stop:** Steers toward the midpoint of the widest free arc ($\omega = 2\theta_{\text{target}} + \text{offset}$). If no safe corridor exists ($\le 2$ contiguous free sectors), the robot immediately halts (`0|0`).

### 2. Differential Drive Kinematics & Encoder Feedback
- **Kinematics:** Converts target linear ($v$) and angular ($\omega$) velocities into left and right wheel velocities using track width $L = 0.2185\text{ m}$ and wheel radius $R = 0.034\text{ m}$:
  $$v_R = v + \frac{L}{2}\omega, \qquad v_L = v - \frac{L}{2}\omega$$
- **Closed-Loop Speed Control:** Reads rising-edge interrupts (`lgpio.callback`) from quadrature encoders ($56 \times 11$ pulses/rev) every $t = 0.3\text{ s}$ and dynamically adjusts `1 kHz` PWM signals via proportional error feedback ($K = 10$).

---

## 🔌 Hardware & GPIO Pinout (Raspberry Pi)

| Component | Signal / Pin Role | BCM GPIO Pin |
| :--- | :--- | :---: |
| **Motor Driver** | Standby (`STBY`) | `GPIO 27` |
| **Left Motor (A)** | `PWMA` / `AIN1` / `AIN2` | `GPIO 13` / `24` / `22` |
| **Right Motor (B)** | `PWMB` / `BIN1` / `BIN2` | `GPIO 12` / `16` / `17` |
| **Left Encoder** | Yellow (`ENC_AMR_ESQ`) / Green (`ENC_VRD_ESQ`) | `GPIO 5` / `6` |
| **Right Encoder** | Yellow (`ENC_AMR_DIR`) / Green (`ENC_VRD_DIR`) | `GPIO 26` / `23` |

---

## 📂 Project Structure
```text
📁 mobile_car/
├── 📁 lidar_ws/src/lidar/src/       # C++ ROS2 package for 2D LiDAR acquisition
    ├── lidar_csv_saver.cpp
    ├── lidar_listener.cpp
    └── lidar_teste.cpp
├── 📁 car_ws/src/carrinho1/carrinho1/       # Python ROS2 package for VFH & motor control
│       ├── 📄 processor.py        # VFH obstacle avoidance node
│       └── 📄 driver.py           # Closed-loop PWM & encoder driver node
└── 📄 README.md               # Project documentation
```

---

## 🚀 Running the Project

### 1. Build the ROS2 Workspace
```bash
cd ~/ros2_ws/src
git clone https://github.com/Ayrsz/mobile_car.git
cd ~/ros2_ws
colcon build
source install/setup.bash
```

### 2. Launch the Nodes
Run each component in separate terminals (or via a ROS2 launch file):
```bash
# Terminal 1: Start the C++ LiDAR node
ros2 run <lidar_package_name> <lidar_node_executable>

# Terminal 2: Start the VFH obstacle avoidance processor
ros2 run <robot_package_name> processor

# Terminal 3: Start the hardware motor & encoder driver (requires GPIO permissions)
ros2 run <robot_package_name> driver
```

---

## 🛠️ Tech Stack
- **Middleware:** ROS2 (`rclpy`, `rclcpp`, `sensor_msgs`, `std_msgs`)
- **Languages:** C++, Python 3
- **Hardware Interface:** `lgpio` (Raspberry Pi GPIO, Hardware PWM & Interrupts)
- **Libraries:** NumPy, Multithreading

