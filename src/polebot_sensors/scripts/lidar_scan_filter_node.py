#!/usr/bin/env python3
"""
POLEBOT-AMR-V2 LiDAR De-Ghosting, Robot-Body Self-Filter & Wall Densifier
-------------------------------------------------------------------------
Filters & densifies Autonics LSC-C25CT3-ET scans (/scan_raw -> /scan) at 15 Hz:
  1. Near-field optical-dome backscatter rejection (< min_clean_range -> NaN).
     Uses NaN (not +inf) so SLAM Toolbox & Nav2 ignore corrupted beams instead
     of drawing phantom walls or falsely clearing real obstacles.
  2. 2D Robot-Footprint Self-Filter Box in `laser` frame + rear-wing grazing
     cutoff so the robot's own metal chassis, casters, and cables never appear
     in /scan, while keeping the full 270 deg room wall coverage intact.
  3. Adaptive motion-gated temporal recovery for rays flickering between dome
     glare (< min_clean_range) and true room walls (>= min_clean_range):
       - Stationary / slow crawl: holds up to `temporal_hold_scans` (default 6 = 400 ms)
       - Moving slowly: holds up to `temporal_hold_moving_scans` (default 2 = 133 ms)
       - Brisk rotation/motion (from /odom): disables hold (0) so turns stay crisp.
  4. Smart +-3 beam despeckle (removes isolated flying dots WITHOUT deleting
     real sparse wall points that have a 1-beam dropout beside them).
  5. 2D Cartesian chord-bounded wall gap-fill (`max_gap_beams <= 5`, Euclidean
     chord <= 0.25 m): turns dashed wall segments into solid straight lines for
     fast SLAM scan-matching while NEVER closing doorways or gaps > 25 cm.
"""

import math
from typing import List, Optional

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from sensor_msgs.msg import LaserScan
from nav_msgs.msg import Odometry


class LidarScanFilterNode(Node):
    def __init__(self) -> None:
        super().__init__('lidar_scan_filter')

        self.declare_parameter('input_topic', '/scan_raw')
        self.declare_parameter('output_topic', '/scan')
        self.declare_parameter('odom_topic', '/odom')

        # Optical dome glare sits strictly at 0.00..0.22 m on LSC-C25CT3-ET
        self.declare_parameter('min_clean_range', 0.26)
        self.declare_parameter('max_clean_range', 24.5)

        # 2D Robot chassis self-filter box in `laser` frame
        # (laser frame has yaw=-pi/2 vs base_link: +Y_laser = forward, +X_laser = right)
        self.declare_parameter('enable_self_box_filter', True)
        self.declare_parameter('self_box_min_x', -0.45)
        self.declare_parameter('self_box_max_x', 0.45)
        self.declare_parameter('self_box_min_y', -1.15)
        self.declare_parameter('self_box_max_y', 0.12)

        # Rear-wing grazing cutoff: for beams pointing behind the laser plane
        self.declare_parameter('rear_wing_right_deg', -5.0)
        self.declare_parameter('rear_wing_left_deg', 185.0)
        self.declare_parameter('rear_wing_min_range', 0.85)

        # Adaptive motion-gated temporal hold for flickering wall rays
        self.declare_parameter('temporal_hold_scans', 6)         # stationary/crawl (400 ms @ 15 Hz)
        self.declare_parameter('temporal_hold_moving_scans', 2)  # slow motion (133 ms @ 15 Hz)
        self.declare_parameter('slow_linear_vel', 0.05)          # m/s
        self.declare_parameter('slow_angular_vel', 0.05)         # rad/s
        self.declare_parameter('max_hold_linear_vel', 0.25)      # m/s
        self.declare_parameter('max_hold_angular_vel', 0.15)     # rad/s

        # Smart +-3 beam despeckle
        self.declare_parameter('enable_despeckle', True)
        self.declare_parameter('despeckle_window_beams', 3)
        self.declare_parameter('despeckle_jump_m', 0.35)

        # 2D Cartesian chord-bounded wall gap-fill
        self.declare_parameter('enable_gap_fill', True)
        self.declare_parameter('gap_fill_max_beams', 5)
        self.declare_parameter('gap_fill_max_chord_m', 0.25)

        # Optional hard angular window clipping (degrees in laser frame)
        self.declare_parameter('angle_clip_min_deg', -45.0)
        self.declare_parameter('angle_clip_max_deg', 225.0)

        self.input_topic = str(self.get_parameter('input_topic').value)
        self.output_topic = str(self.get_parameter('output_topic').value)
        self.odom_topic = str(self.get_parameter('odom_topic').value)

        self.min_clean_range = float(self.get_parameter('min_clean_range').value)
        self.max_clean_range = float(self.get_parameter('max_clean_range').value)

        self.enable_self_box = bool(self.get_parameter('enable_self_box_filter').value)
        self.box_min_x = float(self.get_parameter('self_box_min_x').value)
        self.box_max_x = float(self.get_parameter('self_box_max_x').value)
        self.box_min_y = float(self.get_parameter('self_box_min_y').value)
        self.box_max_y = float(self.get_parameter('self_box_max_y').value)

        self.rear_right_rad = math.radians(float(self.get_parameter('rear_wing_right_deg').value))
        self.rear_left_rad = math.radians(float(self.get_parameter('rear_wing_left_deg').value))
        self.rear_min_range = float(self.get_parameter('rear_wing_min_range').value)

        self.hold_static = max(0, int(self.get_parameter('temporal_hold_scans').value))
        self.hold_moving = max(0, int(self.get_parameter('temporal_hold_moving_scans').value))
        self.slow_lin = float(self.get_parameter('slow_linear_vel').value)
        self.slow_ang = float(self.get_parameter('slow_angular_vel').value)
        self.max_hold_lin = float(self.get_parameter('max_hold_linear_vel').value)
        self.max_hold_ang = float(self.get_parameter('max_hold_angular_vel').value)

        self.enable_despeckle = bool(self.get_parameter('enable_despeckle').value)
        self.despeckle_win = max(1, int(self.get_parameter('despeckle_window_beams').value))
        self.despeckle_jump_m = float(self.get_parameter('despeckle_jump_m').value)

        self.enable_gap_fill = bool(self.get_parameter('enable_gap_fill').value)
        self.gap_max_beams = max(0, int(self.get_parameter('gap_fill_max_beams').value))
        self.gap_max_chord = float(self.get_parameter('gap_fill_max_chord_m').value)

        self.clip_min_rad = math.radians(float(self.get_parameter('angle_clip_min_deg').value))
        self.clip_max_rad = math.radians(float(self.get_parameter('angle_clip_max_deg').value))

        # Per-beam state & trig LUT
        self._last_valid: List[float] = []
        self._last_valid_age: List[int] = []
        self._cos_lut: List[float] = []
        self._sin_lut: List[float] = []
        self._lut_key = None

        # Motion state from /odom (optional)
        self._lin_vel = 0.0
        self._ang_vel = 0.0

        sub_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=10,
            reliability=ReliabilityPolicy.BEST_EFFORT,
        )
        pub_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=10,
            reliability=ReliabilityPolicy.RELIABLE,
        )

        self._pub = self.create_publisher(LaserScan, self.output_topic, pub_qos)
        self._sub = self.create_subscription(LaserScan, self.input_topic, self._on_scan, sub_qos)
        self._odom_sub = self.create_subscription(Odometry, self.odom_topic, self._on_odom, sub_qos)

        self.get_logger().info(
            f'LiDAR filter+densifier active: {self.input_topic} -> {self.output_topic} | '
            f'range=[{self.min_clean_range:.2f}, {self.max_clean_range:.1f}] m | '
            f'hold={self.hold_static}/{self.hold_moving} | '
            f'gap_fill={self.enable_gap_fill}(<={self.gap_max_beams} beams, <={self.gap_max_chord:.2f}m)'
        )

    def _on_odom(self, msg: Odometry) -> None:
        self._lin_vel = abs(msg.twist.twist.linear.x)
        self._ang_vel = abs(msg.twist.twist.angular.z)

    def _ensure_lut(self, n: int, ang_min: float, ang_inc: float) -> None:
        key = (n, round(ang_min, 6), round(ang_inc, 6))
        if self._lut_key != key:
            self._cos_lut = [math.cos(ang_min + i * ang_inc) for i in range(n)]
            self._sin_lut = [math.sin(ang_min + i * ang_inc) for i in range(n)]
            self._last_valid = [math.nan] * n
            self._last_valid_age = [9999] * n
            self._lut_key = key

    def _is_robot_body(self, ang: float, r: float, c: float, s: float) -> bool:
        if self.rear_min_range > 0.0 and (ang < self.rear_right_rad or ang > self.rear_left_rad):
            if r < self.rear_min_range:
                return True
        if self.enable_self_box:
            x = r * c
            y = r * s
            if (self.box_min_x <= x <= self.box_max_x) and (self.box_min_y <= y <= self.box_max_y):
                return True
        return False

    def _current_hold_limit(self) -> int:
        if self._ang_vel > self.max_hold_ang or self._lin_vel > self.max_hold_lin:
            return 0
        if self._ang_vel > self.slow_ang or self._lin_vel > self.slow_lin:
            return self.hold_moving
        return self.hold_static

    def _on_scan(self, msg: LaserScan) -> None:
        raw = msg.ranges
        n = len(raw)
        if n == 0:
            return

        ang_min = msg.angle_min
        ang_inc = msg.angle_increment
        self._ensure_lut(n, ang_min, ang_inc)

        hold_limit = self._current_hold_limit()
        min_r = self.min_clean_range
        max_r = self.max_clean_range
        clip_min = self.clip_min_rad
        clip_max = self.clip_max_rad

        filtered: List[float] = [math.nan] * n
        last_valid = self._last_valid
        last_age = self._last_valid_age
        cos_lut = self._cos_lut
        sin_lut = self._sin_lut

        # 1. Range gate, robot self-filter, and adaptive temporal recovery
        for i in range(n):
            ang = ang_min + i * ang_inc
            if ang < clip_min or ang > clip_max:
                last_age[i] = 9999
                continue

            r = raw[i]
            if math.isfinite(r) and min_r <= r <= max_r:
                if self._is_robot_body(ang, r, cos_lut[i], sin_lut[i]):
                    last_age[i] = 9999
                    continue
                filtered[i] = r
                last_valid[i] = r
                last_age[i] = 0
            else:
                age = last_age[i] + 1
                last_age[i] = age
                if hold_limit > 0 and math.isfinite(r) and r < min_r and age <= hold_limit:
                    prev = last_valid[i]
                    if math.isfinite(prev):
                        filtered[i] = prev

        # 2. Smart +-W beam despeckle (preserves sparse wall points)
        if self.enable_despeckle and n >= 5:
            jump = self.despeckle_jump_m
            w = self.despeckle_win
            cleaned = list(filtered)
            for i in range(n):
                c = filtered[i]
                if not math.isfinite(c):
                    continue
                lo = max(0, i - w)
                hi = min(n, i + w + 1)
                has_neighbor = False
                for j in range(lo, hi):
                    if j == i:
                        continue
                    v = filtered[j]
                    if math.isfinite(v) and abs(c - v) <= jump:
                        has_neighbor = True
                        break
                if not has_neighbor:
                    cleaned[i] = math.nan
            filtered = cleaned

        # 3. 2D Cartesian chord-bounded wall gap-fill (never bridges doorways > max_chord)
        if self.enable_gap_fill and self.gap_max_beams > 0 and n >= 3:
            max_gap = self.gap_max_beams
            max_chord_sq = self.gap_max_chord * self.gap_max_chord
            filled = list(filtered)
            i = 0
            while i < n:
                if not math.isfinite(filtered[i]):
                    start = i
                    while i < n and not math.isfinite(filtered[i]):
                        i += 1
                    end = i
                    gap_len = end - start
                    if 1 <= gap_len <= max_gap and start > 0 and end < n:
                        rl = filtered[start - 1]
                        rr = filtered[end]
                        if math.isfinite(rl) and math.isfinite(rr):
                            xl = rl * cos_lut[start - 1]
                            yl = rl * sin_lut[start - 1]
                            xr = rr * cos_lut[end]
                            yr = rr * sin_lut[end]
                            dx = xr - xl
                            dy = yr - yl
                            if (dx * dx + dy * dy) <= max_chord_sq:
                                inv = 1.0 / (gap_len + 1)
                                for k in range(gap_len):
                                    t = (k + 1) * inv
                                    xk = xl + t * dx
                                    yk = yl + t * dy
                                    filled[start + k] = math.hypot(xk, yk)
                else:
                    i += 1
            filtered = filled

        out = LaserScan()
        out.header = msg.header
        out.angle_min = msg.angle_min
        out.angle_max = msg.angle_max
        out.angle_increment = msg.angle_increment
        out.time_increment = msg.time_increment
        out.scan_time = msg.scan_time
        out.range_min = float(min_r)
        out.range_max = float(max_r)
        out.ranges = filtered
        out.intensities = []

        self._pub.publish(out)


def main(args: Optional[List[str]] = None) -> None:
    rclpy.init(args=args)
    node = LidarScanFilterNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
