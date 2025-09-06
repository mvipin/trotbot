#!/usr/bin/env python3
#
# SPDX-License-Identifier: Apache-2.0
#
# TrotBot Basic Launch File
# Minimal launch for core TrotBot functionality: quadruped controller, state estimator, and servo interface
# This launch file provides the essential components needed for TrotBot operation without teleop interfaces
#
# CORE COMPONENTS:
# - quadruped_controller: Champ-based quadruped walking controller
# - state_estimator: Robot state estimation and odometry
# - servo_interface: Hardware abstraction layer for Pi 5 + PCA9685 servo control
#
# CONTROL OPTIONS:
# - Direct ROS 2 topics: Publish to /cmd_vel for velocity control
# - Separate teleop launch: Use trotbot_joystick.launch.py for gamepad control
# - Manual champ_teleop: Launch champ_teleop separately for keyboard control
#
# USAGE:
#   ros2 launch trotbot trotbot_basic.launch.py
#   ros2 topic pub /cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.1}}" --once

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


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

    return LaunchDescription([
        # Launch arguments
        use_sim_time_launch_arg,
        has_imu_launch_arg,

        # Core TrotBot functionality
        champ_controllers_launch,    # Champ quadruped controller + state estimator
        servo_interface_launch,      # TrotBot servo interface (Pi 5 + PCA9685)
    ])
