# Ausrabot Description

This package contains the core URDF (Unified Robot Description Format), meshes, and controller configurations for the AUSRA omnidirectional robot. It serves as the physical model and hardware interface definition for Gazebo Classic simulation and RViz visualization.

## Package Overview

*   **URDF Models**: Defines the robot's physical structure, joints, and sensor placements (`urdf/robot.urdf.xacro`).
*   **Gazebo Plugins**: Integrates `gazebo_ros2_control` and sensor plugins (LiDAR, Camera, IMU) via `urdf/gazebo_classic.xacro`.
*   **Controllers**: Configures the joint state and velocity controllers in `config/robot_controller.yaml`.

## Dependencies & Prerequisites

Ensure the following ROS 2 packages are installed before building:
```bash
sudo apt update
sudo apt install ros-humble-xacro \
                 ros-humble-gazebo-ros2-control \
                 ros-humble-joint-state-publisher-gui \
                 ros-humble-robot-state-publisher \
                 ros-humble-velocity-controllers
```

## Build Instructions

To build this package:
```bash
cd ~/ausra_gp
colcon build --packages-select ausrabot_description --symlink-install
source install/setup.bash
```

## Running the Simulation (Workflow)

This package provides two primary launch files for standalone testing of the robot model, independent of the full autonomous navigation stack.

### 1. Visualization in RViz

To visualize the URDF model and test joint movements manually using a GUI:
```bash
ros2 launch ausrabot_description display.launch.py
```
This launches RViz with the robot model and a `joint_state_publisher_gui` to manipulate the wheels.

### 2. Spawning in Gazebo

To spawn the robot in an empty Gazebo world with its core controllers loaded (Joint State Broadcaster, Velocity Controller, and Omni-Driver):
```bash
ros2 launch ausrabot_description gazebo.launch.py
```
*Note: This does not launch the SLAM, Nav2, or Perception stacks. Use `AUSRA-Autonomous-System` for the full autonomy stack.*

## Key Parameters & Tuning

### Physical Dimensions (Xacro)

The physical properties of the robot are defined in `urdf/robot_core.xacro`. To tune the kinematics, adjust these properties (ensure they match `Omni-Directional-Driver` config):
*   `base_radius`: The radius of the main chassis.
*   `wheel_radius`: The physical radius of the omni wheels.
*   `wheel_offset_z`: Vertical offset of the wheels from the base.

### Controllers Configuration

The `config/robot_controller.yaml` defines the update rates and joint names for `ros2_control`:

*   **`joint_state_broadcaster`**: Publishes the state of all joints to `/joint_states`.
*   **`joint_group_velocity_controller`**: Receives velocity commands for `joint_1`, `joint_2`, `joint_3` and applies them to the simulated hardware.

If you change the joint names in the URDF, you must update this YAML file accordingly.
