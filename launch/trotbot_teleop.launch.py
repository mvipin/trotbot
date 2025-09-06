#!/usr/bin/env python3
#
# SPDX-License-Identifier: Apache-2.0
#
# TrotBot Teleop Launch File
# Dedicated launch file for keyboard and joystick teleoperation of TrotBot
# This launch file provides the champ_teleop interface separately from the basic launch
#
# CONTROL INTERFACES:
# - Keyboard: Terminal-based keyboard control via champ_teleop
# - Joystick: Optional joystick integration with advanced pose control
# - Both interfaces can run simultaneously for flexibility
#
# USAGE:
#   Keyboard only:
#     ros2 launch trotbot trotbot_teleop.launch.py
#   
#   Keyboard + Joystick:
#     ros2 launch trotbot trotbot_teleop.launch.py use_joystick:=true
#   
#   Custom joystick device:
#     ros2 launch trotbot trotbot_teleop.launch.py use_joystick:=true joystick_dev:=/dev/input/js1
#
# NOTE: This launch file only provides the teleop interface. You must also run:
#   ros2 launch trotbot trotbot_basic.launch.py
# to start the core TrotBot functionality (quadruped_controller, servo_interface, etc.)

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    # Launch arguments
    use_sim_time = LaunchConfiguration("use_sim_time")
    use_sim_time_launch_arg = DeclareLaunchArgument(
        name="use_sim_time",
        default_value="False",
        description="Use simulation (Gazebo) clock if true",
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

    # Champ teleop launch for unified keyboard + joystick control
    champ_teleop_launch_path = PathJoinSubstitution(
        [FindPackageShare("champ_teleop"), "launch", "teleop.launch.py"]
    )
    champ_teleop_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(champ_teleop_launch_path),
        launch_arguments={
            "use_sim_time": use_sim_time,
            "use_joy": use_joystick,
            "dev": joystick_dev
        }.items(),
    )

    return LaunchDescription([
        # Launch arguments
        use_sim_time_launch_arg,
        use_joystick_launch_arg,
        joystick_dev_launch_arg,

        # Teleop interface
        champ_teleop_launch,
    ])
