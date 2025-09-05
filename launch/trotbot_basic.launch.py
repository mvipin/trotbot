#!/usr/bin/env python3
#
# SPDX-License-Identifier: Apache-2.0
#
# TrotBot Basic Launch File
# Unified launch for basic walking functionality combining Champ controllers and servo interface
# Replaces the two-step launch process with a single command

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
        use_sim_time_launch_arg,
        has_imu_launch_arg,
        champ_controllers_launch,
        servo_interface_launch,
    ])
