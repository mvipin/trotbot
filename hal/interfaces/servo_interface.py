#!/usr/bin/env python3
#
# SPDX-License-Identifier: Apache-2.0
#
# Copyright (c) 2025 TrotBot Project
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.
# TrotBot Servo Interface - Hardware Abstraction Layer

import numpy as np
import rclpy
import time
from rclpy.node import Node
from trajectory_msgs.msg import JointTrajectory
from hal.hardware.hardware_interface import HardwareInterface


class ServoInterface(Node):
    def __init__(self):
        super().__init__('servo_interface')
        self.subscriber = self.create_subscription(
            JointTrajectory, 'joint_group_effort_controller/joint_trajectory',
            self.cmd_callback, 1)
        self.hardware_interface = HardwareInterface()

        # Debug output timing control (2-second intervals)
        self.last_debug_time = 0.0
        self.debug_interval = 2.0  # seconds

    def cmd_callback(self, msg):
        joint_positions = msg.points[0].positions
        lf1_position = joint_positions[0]
        lf2_position = joint_positions[1]
        lf3_position = joint_positions[2]
        rf1_position = joint_positions[3]
        rf2_position = joint_positions[4]
        rf3_position = joint_positions[5]
        lb1_position = joint_positions[6]
        lb2_position = joint_positions[7]
        lb3_position = joint_positions[8]
        rb1_position = joint_positions[9]
        rb2_position = joint_positions[10]
        rb3_position = joint_positions[11]

        joint_angles = np.array([
            [rf1_position, lf1_position, rb1_position, lb1_position],
            [rf2_position, lf2_position, rb2_position, lb2_position],
            [rf2_position + rf3_position, lf2_position + lf3_position,
             rb2_position + rb3_position, lb2_position + lb3_position]
        ])

        # DEBUG: Print servo commands being sent (throttled to every 2 seconds)
        current_time = time.time()
        if current_time - self.last_debug_time >= self.debug_interval:
            self.last_debug_time = current_time

            self.get_logger().info("🔧 SERVO INTERFACE - Joint Angles to Hardware:")
            leg_names = ["Front-Right", "Front-Left", "Back-Right", "Back-Left"]
            joint_names = ["Abduction", "Thigh", "Calf"]

            for leg_idx in range(4):
                leg_name = leg_names[leg_idx]
                self.get_logger().info(f"  {leg_name}:")
                for joint_idx in range(3):
                    angle_rad = joint_angles[joint_idx, leg_idx]
                    angle_deg = angle_rad * 180.0 / 3.14159
                    joint_name = joint_names[joint_idx]
                    self.get_logger().info(f"    {joint_name}: {angle_rad:.4f} rad ({angle_deg:.1f}°)")

        self.hardware_interface.set_actuator_postions(joint_angles)


def main(args=None):
    rclpy.init(args=args)
    servo_interface_node = ServoInterface()
    rclpy.spin(servo_interface_node)
    rclpy.shutdown()


if __name__ == "__main__":
    main()
