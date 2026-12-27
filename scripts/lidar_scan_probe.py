#!/usr/bin/env python3
"""
Standalone /scan quality probe for Autonics LSC (run inside the ROS 2 container).
Reports: publish rate, inter-scan jitter, angular coverage, valid-point ratio,
min/max range, and a 36-sector (10 deg) polar occupancy histogram so we can see
where the field of view is clipped or blocked (robot chassis / pole).

Usage:
  python3 scripts/lidar_scan_probe.py --seconds 6
"""
import argparse
import math
import statistics
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan


class Probe(Node):
    def __init__(self):
        super().__init__('lidar_scan_probe')
        self.stamps = []
        self.last = None
        self.create_subscription(LaserScan, '/scan', self.cb, qos_profile_sensor_data)

    def cb(self, m):
        self.stamps.append(time.monotonic())
        self.last = m


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--seconds', type=float, default=6.0)
    args = ap.parse_args()

    rclpy.init()
    n = Probe()
    end = time.monotonic() + args.seconds
    while time.monotonic() < end:
        rclpy.spin_once(n, timeout_sec=0.05)

    if len(n.stamps) < 2 or n.last is None:
        print('NO /scan received')
        return

    dts = [b - a for a, b in zip(n.stamps, n.stamps[1:])]
    hz = 1.0 / statistics.mean(dts)
    m = n.last
    deg = lambda r: math.degrees(r)
    total = len(m.ranges)
    valid = [(i, r) for i, r in enumerate(m.ranges) if math.isfinite(r) and m.range_min <= r <= m.range_max]

    print('=== SCAN PROBE ===')
    print(f'scans={len(n.stamps)} rate={hz:.2f} Hz  dt mean={statistics.mean(dts)*1000:.0f}ms '
          f'max={max(dts)*1000:.0f}ms min={min(dts)*1000:.0f}ms')
    print(f'frame={m.header.frame_id} points={total} valid={len(valid)} ({100.0*len(valid)/total:.1f}%)')
    print(f'angle_min={deg(m.angle_min):.1f} angle_max={deg(m.angle_max):.1f} '
          f'inc={deg(m.angle_increment):.3f} deg  span={deg(m.angle_max-m.angle_min):.1f} deg')
    print(f'range_min={m.range_min} range_max={m.range_max} time_increment={m.time_increment} scan_time={m.scan_time}')
    if valid:
        rs = [r for _, r in valid]
        print(f'measured range: min={min(rs):.2f} m  max={max(rs):.2f} m')

    # Polar histogram in 10 deg sectors of the LiDAR frame
    sectors = {}
    for i, r in valid:
        a = deg(m.angle_min + i * m.angle_increment)
        s = int(math.floor(a / 10.0) * 10)
        sectors.setdefault(s, []).append(r)
    print('\nsector(deg)  n   min    mean   (LiDAR frame, 0 deg = scanner +X)')
    lo = int(math.floor(deg(m.angle_min) / 10.0) * 10)
    hi = int(math.ceil(deg(m.angle_max) / 10.0) * 10)
    for s in range(lo, hi, 10):
        v = sectors.get(s, [])
        if v:
            print(f'{s:+5d}..{s+10:+4d}  {len(v):3d}  {min(v):5.2f}  {statistics.mean(v):5.2f}  ' + '#' * min(40, len(v)))
        else:
            print(f'{s:+5d}..{s+10:+4d}    0  --- (no returns / blocked)')
    n.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()


if __name__ == '__main__':
    main()
