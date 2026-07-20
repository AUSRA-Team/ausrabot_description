# Ausrabot Description

![ROS 2 Humble](https://img.shields.io/badge/ROS_2-Humble-blue.svg)
![Build](https://img.shields.io/badge/Build-ament_cmake-green.svg)
![Simulation](https://img.shields.io/badge/Simulation-Gazebo_Classic-orange.svg)

This package contains the core URDF (Unified Robot Description Format) models, 3D mesh assets, Gazebo Classic physics plugins, and controller configurations for the **AUSRA 3-wheel omnidirectional mobile robot**. It serves as the physical model definition, TF frame publisher, and hardware interface for both **Gazebo Classic simulation** and **physical hardware operation**.

---

## 📸 Physical & Simulation Overview

<p align="center">
  <img src="docs/images/vertical_exploded_view.jpg" width="45%" alt="3-Layer Physical Mechanical Assembly"/>
  &nbsp;&nbsp;&nbsp;&nbsp;
  <img src="docs/images/Robot_gazebo1.png" width="45%" alt="AUSRA Robot Spawned in Gazebo Classic"/>
</p>
<p align="center">
  <i>Left: 3-Layer physical mechanical stack architecture. Right: High-fidelity URDF model spawned in Gazebo Classic.</i>
</p>

---

## 📂 Repository Structure

```text
ausrabot_description/
├── CMakeLists.txt
├── package.xml
├── README.md
├── config/
│   ├── hardware_params.yaml          # Real hardware kinematics & frame configurations
│   ├── robot.rviz                    # Default RViz display configuration
│   ├── robot_controller.yaml         # ros2_control & omnidirectional driver parameters
│   └── robot_controller.yaml.template# Template for custom joint prefixes
├── docs/
│   └── images/                       # CAD schematics, TF trees, and simulation screenshots
├── launch/
│   ├── display.launch.py             # Visualizes URDF in RViz with joint_state_publisher_gui
│   ├── gazebo.launch.py              # Spawns robot in Gazebo Classic with controllers & driver
│   └── hardware.launch.py            # Real robot deployment launch with teleop & driver
├── meshes/
│   ├── base_link.STL                 # Chassis mesh
│   ├── lidar.STL                     # LiDAR sensor mesh
│   ├── oak_camera.STL                # OAK depth camera mesh
│   └── wheel_1.STL..wheel_3.STL      # Omni wheel meshes
└── urdf/
    ├── robot.urdf.xacro              # Main entry-point Xacro file
    ├── robot_core.xacro              # Base link & 3-wheel omni joints/links
    ├── sensors.xacro                 # LiDAR, OAK camera, and IMU frame definitions
    └── gazebo_classic.xacro          # Gazebo ros2_control & sensor plugins
```

---

## 🏗️ Mechanical Design & Layer Decomposition

The physical robot follows a **stackable 3-layer modular architecture**, isolating high-current actuation from sensitive logic and perception:

<p align="center">
  <img src="docs/images/Locomotion_and_Power_Drive_Base_Plate_exploded_view.jpg" width="80%" alt="Base Actuation Assembly"/>
</p>

1. **Locomotion & Actuation Base (Layer 1):** Acrylic base plate anchoring 3 JGY-370 worm gear motors (98 RPM) placed at precise 120° radial intervals. Houses Cytron motor drivers and high-current power distribution to minimize EMI crosstalk.
2. **Control & Power Hub (Layer 2):** Intermediate tier carrying the heavy 20V battery centrally to maintain a low center of gravity (CoG), alongside the ESP32-S3 microcontroller.
3. **Perception & Compute Top (Layer 3):** NVIDIA Jetson Orin Nano, OAK-D camera, and 2D RPLIDAR. The IMU is mounted **directly on the vertical axis of rotation** ($x=0, y=0$) to eliminate centripetal acceleration distortion during rapid rotations.
4. **Rotational Invariance:** A circular chassis geometry (30 cm diameter) ensures a constant sweep radius in 2D space, allowing spin turns without changing the boundary footprint in SLAM and path planning.

---

## 📐 Kinematics & Physical Specifications

The platform employs a holonomic **3-wheel omnidirectional drive system** with 120° radial joint separation.

<p align="center">
  <img src="docs/images/Omni_kinematics.png" width="55%" alt="3-Wheel Omnidirectional Kinematics Vector Decomposition"/>
</p>

| Parameter | Value | Description |
| :--- | :--- | :--- |
| **Drive Type** | 3-Wheel Omnidirectional | 3-DOF Holonomic motion ($v_x, v_y, \omega_z$) |
| **Chassis Sweep Diameter**| `0.30 m` (30 cm) | Rotationally invariant circular boundary |
| **Robot Radius ($R$)** | `0.124 m` (12.4 cm) | Center-to-wheel contact radius |
| **Wheel Radius ($r$)** | `0.0325 m` (3.25 cm) | Omni wheel radius |
| **Wheel Mounting Angles**| `[270.0°, 30.0°, 150.0°]` | Joint mounting orientations (`joint_1`, `joint_2`, `joint_3`) |
| **Base Frame ID** | `ausrabot_robot_footprint` | Ground projection link frame |
| **Odom Frame ID** | `ausrabot_odom` | Kinematic odometry reference frame |

---

## 🛠️ URDF & Kinematic Tree Construction

The URDF model was generated from high-fidelity SolidWorks CAD models using `sw2urdf` with pre-processed coordinate frames:

<p align="center">
  <img src="docs/images/Frames_gazebo_v2.png" width="45%" alt="Wheel Frame Alignment"/>
  &nbsp;&nbsp;&nbsp;&nbsp;
  <img src="docs/images/Frames_gazebo_v4.png" width="45%" alt="Complete TF Tree in RViz/Gazebo"/>
</p>

- **Joint Frame Pre-processing:** Reference coordinate frames were established at the geometric center of each motor shaft and sensor mount. For every omni-wheel, the joint **Z-axis** is perpendicular to the wheel face (rotation axis), while the **X-axis** aligns with the forward-roll direction.
- **Link Properties:** Inertial tensors (`ixx`, `iyy`, `izz`) and mass center coordinates were directly computed from CAD mass properties.
- **Parent/Child Structure:** `ausrabot_base_link` acts as the root parent, with continuous joints (`joint_1..3`) connecting wheel links and fixed joints connecting sensors.

---

## 📡 Sensor Definitions & Gazebo Physics Plugins

<p align="center">
  <img src="docs/images/lidar_rays_gazebo.png" width="65%" alt="LiDAR Ray Simulation in Gazebo"/>
</p>

| Sensor | Link Frame | ROS 2 Topic | Gazebo Plugin / Hardware |
| :--- | :--- | :--- | :--- |
| **2D LiDAR** | `ausrabot_lidar` | `/scan` (`sensor_msgs/LaserScan`) | `libgazebo_ros_ray_sensor.so` (360° FOV) |
| **Depth Camera** | `ausrabot_oak_camera` | `/camera/image_raw` (`sensor_msgs/Image`) | `libgazebo_ros_camera.so` |
| **IMU** | `ausrabot_imu_link` | `/imu/data` (`sensor_msgs/Imu`) | `libgazebo_ros_imu_sensor.so` |
| **Joint States** | `ausrabot_joint_1..3` | `/joint_states` (`sensor_msgs/JointState`) | `gazebo_ros2_control` |

---

## 🛠️ Control Flow Architecture

```mermaid
graph LR
    A["/cmd_vel (Twist)"] --> B[omnidirectional_driver]
    B -->|Joint Velocity Commands| C["/joint_group_velocity_controller/commands"]
    C --> D[gazebo_ros2_control / ESP32 Hardware]
    D -->|Wheel Velocities| E[Robot Motion]
```

---

## 📦 Prerequisites & Installation

Ensure you are running **ROS 2 Humble** on Ubuntu 22.04 LTS:

```bash
sudo apt update
sudo apt install ros-humble-xacro \
                 ros-humble-gazebo-ros2-control \
                 ros-humble-joint-state-publisher-gui \
                 ros-humble-robot-state-publisher \
                 ros-humble-velocity-controllers
```

---

## 🔨 Build Instructions

Clone into your workspace source directory (e.g., `~/ausra_ws/src`) and build:

```bash
cd ~/ausra_ws
colcon build --packages-select ausrabot_description --symlink-install
source install/setup.bash
```

---

## 🚀 Workflows & Launch Files

### 1. Model Visualization (RViz)
Inspect URDF geometry, link frames, and test joint motions interactively:
```bash
ros2 launch ausrabot_description display.launch.py
```

### 2. Gazebo Classic Simulation
Spawn the robot inside Gazebo with automated controller sequencing (`joint_state_broadcaster`, `joint_group_velocity_controller`, and `omnidirectional_driver`):
```bash
ros2 launch ausrabot_description gazebo.launch.py
```

**Launch Arguments:**
* `world:=<path>`: Path to custom Gazebo world file (default: empty world).
* `use_sim_time:=true|false`: Use simulation clock (default: `true`).

### 3. Physical Hardware Operation
Launch state publisher, hardware driver, and numpad teleoperation node on physical hardware:
```bash
ros2 launch ausrabot_description hardware.launch.py
```

---

## ⚙️ Configuration Files

* **`config/robot_controller.yaml`**: Configures `ros2_control` update rate (20 Hz), joint velocity controllers, and kinematics parameters for simulation.
* **`config/hardware_params.yaml`**: Contains wheel geometry and frame ID bindings for real physical hardware integration (ESP32 firmware matching).
