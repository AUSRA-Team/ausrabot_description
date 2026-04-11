import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node
from launch.substitutions import Command
from launch_ros.parameter_descriptions import ParameterValue

def generate_launch_description():
    pkg_share = get_package_share_directory('ausrabot_description')
    
    # 1. Path to your hardware parameter file
    # (Assuming you saved the YAML above in your config folder)
    config_file = os.path.join(pkg_share, 'config', 'hardware_params.yaml')

    # 2. Robot State Publisher (Calculates TFs from your URDF)
    xacro_file = os.path.join(pkg_share, 'urdf', 'robot.urdf.xacro')
    robot_description = ParameterValue(Command(['xacro ', xacro_file]), value_type=str)

    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        parameters=[{'robot_description': robot_description, 'use_sim_time': False}]
    )

    # 3. Omnidirectional Driver Node
    # Takes cmd_vel -> Outputs joint_group_velocity_controller/commands
    omni_driver = Node(
        package='omnidirectional_driver',
        executable='omni_driver',
        name='omnidirectional_driver',
        output='screen',
        parameters=[config_file]
    )

    # 4. Numpad Teleop Node
    # Change 'teleop_package' and 'numpad_node' to your actual package/executable names
    numpad_teleop = Node(
        package='ausra_numpad_teleop', 
        executable='numpad_teleop',
        name='numpad_teleop',
        output='screen',
        remappings=[('/cmd_vel', '/cmd_vel')] # Ensure it targets the right topic
    )

    return LaunchDescription([
        robot_state_publisher,
        omni_driver,
        numpad_teleop
    ])