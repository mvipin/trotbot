#!/usr/bin/env python3
#
# SPDX-License-Identifier: Apache-2.0
#
# TrotBot Basic Launch File
# Unified launch for basic walking functionality combining Champ controllers and servo interface
# Replaces the two-step launch process with a single command
#
# JOYSTICK CONTROL OPTIONS:
# 1. Enable joystick via joy_teleop (recommended):
#    ros2 launch trotbot trotbot_basic.launch.py use_joystick:=true
# 2. Use dedicated joystick launch:
#    ros2 launch trotbot trotbot_joystick.launch.py
# 3. Use champ_teleop direct integration:
#    The champ_teleop node includes joy_callback for direct joystick integration
#
# CONTROL INTERFACES:
# - Keyboard: Always available via champ_teleop (xterm window)
# - Joystick: Optional via use_joystick:=true parameter
# - Both interfaces can run simultaneously for flexibility

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch.conditions import IfCondition
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
import os


def generate_launch_description():
    trotbot_package = FindPackageShare("trotbot")

    # Launch arguments
    use_sim_time = LaunchConfiguration("use_sim_time")
    use_sim_time_launch_arg = DeclareLaunchArgument(
        name="use_sim_time",
        default_value="False",
        description="Use simulation (Gazebo) clock if true",
    )

    has_imu = LaunchConfiguration("has_imu")
    has_imu_launch_arg = DeclareLaunchArgument(
        name="has_imu",
        default_value="false",
        description="Enable IMU sensor support (default: false for TrotBot)"
    )

    # Joystick control arguments
    use_joystick = LaunchConfiguration("use_joystick")
    use_joystick_launch_arg = DeclareLaunchArgument(
        name="use_joystick",
        default_value="false",
        description="Enable joystick/gamepad control (default: false, keyboard only)"
    )

    joystick_dev = LaunchConfiguration("joystick_dev")
    joystick_dev_launch_arg = DeclareLaunchArgument(
        name="joystick_dev",
        default_value="/dev/input/js0",
        description="Joystick device path (default: /dev/input/js0)"
    )

    # Include Champ controllers launch
    champ_controllers_launch_path = PathJoinSubstitution(
        [trotbot_package, "launch", "champ_controllers.launch.py"]
    )
    champ_controllers_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(champ_controllers_launch_path),
        launch_arguments={
            "use_sim_time": use_sim_time,
            "has_imu": has_imu
        }.items(),
    )

    # Include servo interface launch
    servo_interface_launch_path = PathJoinSubstitution(
        [trotbot_package, "launch", "servo_interface.launch.py"]
    )
    servo_interface_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(servo_interface_launch_path)
    )

    # Gamepad controller configuration path
    gamepad_config_path = PathJoinSubstitution(
        [trotbot_package, "config", "gamepad_controller.yaml"]
    )

    # Note: joy_node and joy_teleop are now handled by champ_teleop launch
    # This provides unified control with advanced features:
    # - Movement control (left stick)
    # - Strafe mode (L1 + left stick)
    # - Body pose control (right stick + triggers)
    # - Height adjustment (right trigger)
    # - All integrated in a single node for better performance

    # Champ teleop node for unified keyboard + joystick control
    # The champ_teleop.py has joy_callback for direct joystick integration with pose control
    # This provides both keyboard control AND advanced joystick features (pose, strafe, etc.)
    champ_teleop_launch_path = PathJoinSubstitution(
        [FindPackageShare("champ_teleop"), "launch", "teleop.launch.py"]
    )
    champ_teleop_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(champ_teleop_launch_path),
        launch_arguments={
            "use_sim_time": use_sim_time,
            "use_joy": use_joystick,  # Enable joystick when requested
            "dev": joystick_dev  # Pass through joystick device (note: parameter name is 'dev' not 'dev_port')
        }.items(),
    )

    return LaunchDescription([
        # Launch arguments
        use_sim_time_launch_arg,
        has_imu_launch_arg,
        use_joystick_launch_arg,
        joystick_dev_launch_arg,

        # Core TrotBot functionality
        champ_controllers_launch,    # Champ quadruped controller + state estimator
        servo_interface_launch,      # TrotBot servo interface (Pi 5 + PCA9685)

        # Control interface (unified keyboard + joystick)
        champ_teleop_launch,        # Unified teleop with keyboard + advanced joystick features
    ])
