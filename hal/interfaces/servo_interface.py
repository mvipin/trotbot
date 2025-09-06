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
        self.startup_logged = False

        # Joint angle statistics for monitoring
        self.joint_angle_stats = {
            'min_angles': [float('inf')] * 12,
            'max_angles': [float('-inf')] * 12,
            'command_count': 0
        }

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

        # Update statistics
        self._update_joint_stats(joint_positions)

        # Comprehensive logging (throttled to every 2 seconds)
        current_time = time.time()
        if current_time - self.last_debug_time >= self.debug_interval:
            self.last_debug_time = current_time
            self._log_comprehensive_status(joint_angles, current_time)

        self.hardware_interface.set_actuator_postions(joint_angles)

    def _update_joint_stats(self, joint_positions):
        """Update joint angle statistics for monitoring"""
        self.joint_angle_stats['command_count'] += 1

        for i, angle in enumerate(joint_positions):
            if angle < self.joint_angle_stats['min_angles'][i]:
                self.joint_angle_stats['min_angles'][i] = angle
            if angle > self.joint_angle_stats['max_angles'][i]:
                self.joint_angle_stats['max_angles'][i] = angle

    def _log_comprehensive_status(self, joint_angles, current_time):
        """Comprehensive logging with configuration context and statistics"""

        # Startup banner (only once)
        if not self.startup_logged:
            self.get_logger().info("=" * 80)
            self.get_logger().info("🤖 TROTBOT SERVO INTERFACE - COMPREHENSIVE JOINT ANGLE MONITOR")
            self.get_logger().info("   Hardware: Raspberry Pi 5 + PCA9685 Servo Controller")
            self.get_logger().info("   Purpose: Final joint angles being sent to TrotBot servos")
            self.get_logger().info("   Data Flow: quadruped_controller → servo_interface → hardware")
            self.get_logger().info("=" * 80)
            self.startup_logged = True

        # Current joint angles with enhanced formatting
        self.get_logger().info(f"🔧 SERVO COMMANDS TO HARDWARE [Command #{self.joint_angle_stats['command_count']}]")
        self.get_logger().info(f"   Timestamp: {time.strftime('%H:%M:%S', time.localtime(current_time))}")

        leg_names = ["Front-Right", "Front-Left", "Back-Right", "Back-Left"]
        joint_names = ["Abduction", "Thigh", "Calf"]

        for leg_idx in range(4):
            leg_name = leg_names[leg_idx]
            self.get_logger().info(f"  {leg_name}:")
            for joint_idx in range(3):
                angle_rad = joint_angles[joint_idx, leg_idx]
                angle_deg = angle_rad * 180.0 / 3.14159
                joint_name = joint_names[joint_idx]

                # Add range indicators for context
                range_indicator = self._get_range_indicator(angle_deg)
                self.get_logger().info(f"    {joint_name}: {angle_rad:.4f} rad ({angle_deg:+6.1f}°) {range_indicator}")

        # Statistics summary every 10th log (every 20 seconds)
        if self.joint_angle_stats['command_count'] % 10 == 0:
            self._log_statistics_summary()

    def _get_range_indicator(self, angle_deg):
        """Get visual indicator for joint angle range"""
        abs_angle = abs(angle_deg)
        if abs_angle < 5.0:
            return "●"  # Near neutral
        elif abs_angle < 15.0:
            return "◐"  # Small angle
        elif abs_angle < 30.0:
            return "◑"  # Medium angle
        elif abs_angle < 45.0:
            return "◒"  # Large angle
        else:
            return "◓"  # Very large angle

    def _log_statistics_summary(self):
        """Log joint angle statistics summary"""
        self.get_logger().info("📊 JOINT ANGLE STATISTICS SUMMARY:")
        self.get_logger().info(f"   Total commands processed: {self.joint_angle_stats['command_count']}")

        joint_labels = [
            "LF_Hip", "LF_Thigh", "LF_Calf", "RF_Hip", "RF_Thigh", "RF_Calf",
            "LB_Hip", "LB_Thigh", "LB_Calf", "RB_Hip", "RB_Thigh", "RB_Calf"
        ]

        self.get_logger().info("   Joint Range Summary (degrees):")
        for i in range(12):
            min_deg = self.joint_angle_stats['min_angles'][i] * 180.0 / 3.14159
            max_deg = self.joint_angle_stats['max_angles'][i] * 180.0 / 3.14159
            range_deg = max_deg - min_deg
            self.get_logger().info(f"     {joint_labels[i]:8}: [{min_deg:+6.1f}° to {max_deg:+6.1f}°] Range: {range_deg:5.1f}°")


def main(args=None):
    rclpy.init(args=args)
    servo_interface_node = ServoInterface()
    rclpy.spin(servo_interface_node)
    rclpy.shutdown()


if __name__ == "__main__":
    main()
