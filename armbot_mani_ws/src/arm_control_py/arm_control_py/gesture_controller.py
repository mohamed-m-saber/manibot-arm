#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
Subscribes to /hand_number and moves the robotic arm to a
predefined joint-angle pose based on the number (1-5).

No IK — pure joint angle control via ServoControl.
"""

import math
import time
import rclpy
from rclpy.node import Node
from std_msgs.msg import Int32
from arm_control_py import ServoControl


# ─────────────────────────────────────────────────────────────────
#  Predefined poses: { number: [(servo_id, pulse), ...], move_time_ms }
#
#  Servo IDs:
#    1 = joint_one   (base rotation)
#    2 = joint_two   (shoulder)
#    3 = joint_three (elbow)
#    4 = joint_four  (wrist pitch)
#    5 = joint_five  (wrist roll)
#    6,7 = gripper
#
#  Pulse range: 0–1000, center = 500
#  500 pulse ≈ 0 rad  |  pulse_per_degree = 1000/240 ≈ 4.17
# ─────────────────────────────────────────────────────────────────

POSES = {
    # ── 1: Home / Rest ───────────────────────────────────────────
    1: {
        'name': 'One',
        'servos': [
            (1, 1000),   # base     →  0°
            (2, 500),   # shoulder →  0°
            (3, 500),   # elbow    → +52°  (π/2 mapped)
            (4, 500),   # wrist    → -50°  (-π/2 mapped)
            (5, 500),   # roll     →  0°
            (6, 550),   # gripper open
            (7, 550),
        ],
        'time_ms': 1500,
    },

    # ── 2: Reach Forward ────────────────────────────────────────
    2: {
        'name': 'Two',
        'servos': [
            (1, 500),   # base     →  0°
            (2, 1000),   # shoulder → +24°
            (3, 500),   # elbow    → +24°
            (4, 500),   # wrist    → -24°
            (5, 500),   # roll     →  0°
            (6, 340),   # gripper open
            (7, 340),
        ],
        'time_ms': 1500,
    },

    # ── 3: Reach Left ───────────────────────────────────────────
    3: {
        'name': 'Three',
        'servos': [
            (1, 500),   # base     → +36° left
            (2, 500),   # shoulder → +19°
            (3, 1000),   # elbow    → +29°
            (4, 500),   # wrist    → -19°
            (5, 500),   # roll     →  0°
            (6, 550),   # gripper open
            (7, 550),
        ],
        'time_ms': 1500,
    },

    # ── 4: Reach Right ──────────────────────────────────────────
    4: {
        'name': 'Four',
        'servos': [
            (1, 500),   # base     → -36° right
            (2, 500),   # shoulder → +19°
            (3, 500),   # elbow    → +29°
            (4, 1000),   # wrist    → -19°
            (5, 500),   # roll     →  0°
            (6, 340),   # gripper open
            (7, 340),
        ],
        'time_ms': 1500,
    },

    # ── 5: Grab / Close Gripper ─────────────────────────────────
    5: {
        'name': 'Five',
        'servos': [
            (1, 500),   # base     →  0°
            (2, 500),   # shoulder → +24°
            (3, 500),   # elbow    → +24°
            (4, 500),   # wrist    → -24°
            (5, 1000),   # roll     →  0°
            (6, 550),   # gripper closed
            (7, 550),
        ],
        'time_ms': 1500,
    },
}


class HandNumberArmController(Node):

    def __init__(self):
        super().__init__('hand_number_arm_controller')

        self._last_number = -1   # avoid repeating the same pose

        self.sub = self.create_subscription(
            Int32,
            '/hand_number',
            self.callback,
            10
        )

        self.get_logger().info('HandNumberArmController ready.')
        self.get_logger().info('Listening on /hand_number  (1–5 trigger a pose, -1 = no hand)')

    def callback(self, msg: Int32):
        number = msg.data

        # Ignore "no hand" and repeated same number
        if number == -1:
            return
        if number == self._last_number:
            return
        if number not in POSES:
            self.get_logger().warn(f'Received number {number} — no pose defined for it.')
            return

        self._last_number = number
        pose = POSES[number]

        self.get_logger().info(f'Hand gesture {number} → executing pose: "{pose["name"]}"')

        try:
            ServoControl.setMoreBusServoMove(pose['servos'], pose['time_ms'])
            self.get_logger().info(f'✅ Pose "{pose["name"]}" sent to servos.')
        except Exception as e:
            self.get_logger().error(f'❌ Servo error: {e}')


def main(args=None):
    rclpy.init(args=args)
    node = HandNumberArmController()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
