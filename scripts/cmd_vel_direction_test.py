#!/usr/bin/env python3
"""
Gentle /cmd_vel Direction & Odometry Verification Tool for POLEBOT-AMR-V2.
Publishes short, low-speed /cmd_vel pulses and logs /odom + Roboteq encoder deltas
so we can verify command_sign & feedback_sign before SLAM mapping!

Usage (inside ROS 2 Jazzy container):
  python3 scripts/cmd_vel_direction_test.py --action forward
  python3 scripts/cmd_vel_direction_test.py --action backward
  python3 scripts/cmd_vel_direction_test.py --action left
  python3 scripts/cmd_vel_direction_test.py --action right
  python3 scripts/cmd_vel_direction_test.py --action sequence
"""

import argparse
import json
import math
import time

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from std_msgs.msg import Bool, String


def yaw_from_quat(z: float, w: float) -> float:
    return math.degrees(2.0 * math.atan2(z, w))


class CmdVelTester(Node):
    def __init__(self):
        super().__init__('cmd_vel_direction_tester')
        self.pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.odom = None
        self.motor_status = {}
        self.plc_enable = None

        self.create_subscription(Odometry, '/odom', self._odom_cb, 10)
        self.create_subscription(String, '/polebot/roboteq_canopen_node/status', self._status_cb, 10)
        self.create_subscription(Bool, '/plc/motor_enable', self._plc_cb, 10)

    def _odom_cb(self, msg: Odometry):
        self.odom = msg

    def _status_cb(self, msg: String):
        try:
            self.motor_status = json.loads(msg.data)
        except Exception:
            pass

    def _plc_cb(self, msg: Bool):
        self.plc_enable = bool(msg.data)

    def spin_wait(self, sec: float):
        end = time.monotonic() + sec
        while time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.02)

    def snapshot(self):
        x = self.odom.pose.pose.position.x if self.odom else 0.0
        y = self.odom.pose.pose.position.y if self.odom else 0.0
        yaw = (
            yaw_from_quat(self.odom.pose.pose.orientation.z, self.odom.pose.pose.orientation.w)
            if self.odom
            else 0.0
        )
        return {
            'x': x,
            'y': y,
            'yaw': yaw,
            'l_enc': self.motor_status.get('left_enc', 0),
            'r_enc': self.motor_status.get('right_enc', 0),
            'bat': self.motor_status.get('battery_volts', 0.0),
            'fault': self.motor_status.get('fault_text', '?'),
            'enabled': self.motor_status.get('enabled', False),
        }

    def run_pulse(self, label: str, vx: float, wz: float, duration: float):
        self.spin_wait(0.3)
        before = self.snapshot()
        print(
            f"\n>>> [{label}] cmd_vel=(vx={vx:+.3f} m/s, wz={wz:+.3f} rad/s) for {duration:.2f}s "
            f"| plc_enable={self.plc_enable} | drive_enabled={before['enabled']} | bat={before['bat']:.1f}V"
        )
        if self.plc_enable is not None and not self.plc_enable:
            print("    [ABORT] PLC E-STOP aktif (D0=0)! Tekan tombol START (X2) dulu.")
            return False

        msg = Twist()
        msg.linear.x = float(vx)
        msg.angular.z = float(wz)

        end = time.monotonic() + duration
        while time.monotonic() < end:
            self.pub.publish(msg)
            rclpy.spin_once(self, timeout_sec=0.05)

        # Clean stop
        stop = Twist()
        stop_end = time.monotonic() + 0.6
        while time.monotonic() < stop_end:
            self.pub.publish(stop)
            rclpy.spin_once(self, timeout_sec=0.05)

        after = self.snapshot()
        dx = after['x'] - before['x']
        dy = after['y'] - before['y']
        dyaw = after['yaw'] - before['yaw']
        dl = after['l_enc'] - before['l_enc']
        dr = after['r_enc'] - before['r_enc']
        print(
            f"    RESULT [{label}]: dEnc=(L:{dl:+d}, R:{dr:+d}) | "
            f"dOdom=(dx:{dx:+.4f}m, dy:{dy:+.4f}m, dyaw:{dyaw:+.2f}deg) | "
            f"fault={after['fault']}"
        )
        return True


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument(
        '--action',
        choices=['forward', 'backward', 'left', 'right', 'sequence'],
        default='sequence',
    )
    ap.add_argument('--lin', type=float, default=0.06, help='Linear speed (m/s)')
    ap.add_argument('--ang', type=float, default=0.22, help='Angular speed (rad/s)')
    ap.add_argument('--duration', type=float, default=0.8, help='Pulse duration (s)')
    ap.add_argument('--pause', type=float, default=1.2, help='Pause between sequence steps (s)')
    args = ap.parse_args()

    rclpy.init()
    node = CmdVelTester()
    try:
        node.spin_wait(0.8)
        steps = {
            'forward':  [('MAJU (+x)',   +args.lin, 0.0)],
            'backward': [('MUNDUR (-x)', -args.lin, 0.0)],
            'left':     [('KIRI (+z)',    0.0, +args.ang)],
            'right':    [('KANAN (-z)',   0.0, -args.ang)],
            'sequence': [
                ('1. MAJU (+x)',   +args.lin, 0.0),
                ('2. MUNDUR (-x)', -args.lin, 0.0),
                ('3. KIRI (+z)',    0.0, +args.ang),
                ('4. KANAN (-z)',   0.0, -args.ang),
            ],
        }[args.action]

        for i, (label, vx, wz) in enumerate(steps):
            if not node.run_pulse(label, vx, wz, args.duration):
                break
            if i + 1 < len(steps):
                node.spin_wait(args.pause)
    finally:
        node.pub.publish(Twist())
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
