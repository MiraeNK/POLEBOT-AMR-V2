#!/usr/bin/env python3
"""
POLEBOT AMR V2 — Black-Box Flight Data Recorder (Gazebo / MuJoCo Replay Ready).

Records synchronized time-series data from ALL actuators, safety PLC, odometry,
localization, TF transforms, IMU (when present), and Autonics 2D LiDAR scans:
  - flight_timeseries.jsonl (10 Hz active / 1 Hz idle aligned state: cmd_vel,
    cmd_vel_nav, cmd_vel_gated, roboteq encoder/RPM/Amps/bus_V/faults, PLC FX5U
    registers, odom + raw odom_wheel pose/twist, amcl_pose + covariance,
    robot_pose_web, 6-DoF imu, plan_len, TF map->odom & odom->base_link)
  - lidar_scans.npz (5 Hz filtered /scan + 2 Hz raw /scan_raw with timestamps,
    chunked safely across restarts and beam-count changes so zero scans are lost)
  - recorder_meta.json (scan geometry, static base_link->laser & imu TF, schema)

Modes:
  --mode continuous : Runs quietly alongside the dashboard for the entire test day.
  --mode snapshot   : Captures a short live burst (default 4.0s) and exits cleanly.
"""

import argparse
import json
import math
import os
import re
import signal
import time
from typing import Any, Dict, List, Optional, Tuple

import numpy as np


_NPZ_PART_RE = re.compile(r'^lidar_scans_part(\d+)\.npz$')
_JSONL_PART_RE = re.compile(r'^flight_timeseries_part(\d+)\.jsonl$')


def _default_logs_root() -> str:
    return os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), 'logs')


def resolve_out_dir(out_dir: str, logs_root: Optional[str] = None, now_struct=None) -> str:
    if out_dir and out_dir != 'auto':
        return out_dir
    root = logs_root or _default_logs_root()
    today = time.strftime('%Y-%m-%d', now_struct or time.localtime())
    return os.path.join(root, f'flight_session_{today}')


def discover_next_chunk_idx(out_dir: str, pattern: re.Pattern) -> int:
    max_idx = -1
    if os.path.isdir(out_dir):
        for name in os.listdir(out_dir):
            m = pattern.match(name)
            if m:
                idx = int(m.group(1))
                if idx > max_idx:
                    max_idx = idx
    return max_idx + 1


def preserve_existing_active_npz(out_dir: str, next_chunk_idx: int) -> Tuple[int, Optional[str]]:
    """Preserve any non-empty lidar_scans.npz from a prior run as the next part file."""
    active_path = os.path.join(out_dir, 'lidar_scans.npz')
    if os.path.isfile(active_path) and os.path.getsize(active_path) > 0:
        dst = os.path.join(out_dir, f'lidar_scans_part{next_chunk_idx:03d}.npz')
        os.replace(active_path, dst)
        return next_chunk_idx + 1, dst
    return next_chunk_idx, None


def _quat_to_yaw(q) -> float:
    return math.atan2(
        2.0 * (q.w * q.z + q.x * q.y),
        1.0 - 2.0 * (q.y * q.y + q.z * q.z),
    )


def _create_recorder_node_class():
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped, Twist
    from nav_msgs.msg import Odometry, Path
    from sensor_msgs.msg import Imu, LaserScan
    from std_msgs.msg import String
    from tf2_ros import Buffer, TransformException, TransformListener

    class FlightRecorderNode(Node):
        def __init__(
            self,
            out_dir: str,
            mode: str = 'continuous',
            duration_s: float = 4.0,
            max_jsonl_mb: float = 100.0,
        ):
            super().__init__('polebot_flight_recorder')
            self.out_dir = out_dir
            self.mode = mode
            self.duration_s = duration_s
            self.max_jsonl_bytes = max(0, int(max_jsonl_mb * 1024 * 1024))
            os.makedirs(self.out_dir, exist_ok=True)

            self.start_wall = time.time()
            self.start_mono = time.monotonic()
            self.jsonl_path = os.path.join(self.out_dir, 'flight_timeseries.jsonl')
            self.npz_path = os.path.join(self.out_dir, 'lidar_scans.npz')
            self.meta_path = os.path.join(self.out_dir, 'recorder_meta.json')

            # Preserve prior chunks across restarts (CRITICAL: never overwrite old scans!)
            self.scan_chunk_idx = discover_next_chunk_idx(self.out_dir, _NPZ_PART_RE)
            self.jsonl_chunk_idx = discover_next_chunk_idx(self.out_dir, _JSONL_PART_RE)
            preserved_npz = None
            if self.mode == 'continuous':
                self.scan_chunk_idx, preserved_npz = preserve_existing_active_npz(
                    self.out_dir, self.scan_chunk_idx
                )
            if preserved_npz:
                self.get_logger().info(f'Preserved previous lidar_scans.npz -> {os.path.basename(preserved_npz)}')

            # Latest cached messages
            self.latest_cmd_vel: Optional[Dict[str, float]] = None
            self.latest_cmd_vel_nav: Optional[Dict[str, float]] = None
            self.latest_cmd_vel_gated: Optional[Dict[str, float]] = None
            self.latest_roboteq: Optional[Dict[str, Any]] = None
            self.latest_plc: Optional[Dict[str, Any]] = None
            self.latest_odom: Optional[Dict[str, float]] = None
            self.latest_odom_wheel: Optional[Dict[str, float]] = None
            self.latest_amcl: Optional[Dict[str, float]] = None
            self.latest_web_pose: Optional[Dict[str, float]] = None
            self.latest_imu: Optional[Dict[str, float]] = None
            self.latest_plan_len: int = 0
            self.scan_header: Optional[Dict[str, Any]] = None
            self.laser_tf: Optional[Dict[str, float]] = None
            self.imu_tf: Optional[Dict[str, float]] = None

            # Activity tracking for smart 10 Hz active / 1 Hz idle downsampling
            self._last_cmd_mono: float = -1e9
            self._last_write_mono: float = -1e9
            self._last_state_sig: Any = None

            # Ring/session buffers for LiDAR (chunked safely on size or beam-count change)
            self.scan_times: List[float] = []
            self.scan_frames: List[np.ndarray] = []
            self.scan_raw_times: List[float] = []
            self.scan_raw_frames: List[np.ndarray] = []
            self._last_scan_save = 0.0
            self._last_scan_raw_save = 0.0
            self._last_npz_flush = time.monotonic()
            self.ticks_written = 0

            # Open JSONL in append mode so restarts within the same day keep earlier runs!
            self._jsonl_file = open(self.jsonl_path, 'a', encoding='utf-8')

            # TF2
            self.tf_buffer = Buffer()
            self.tf_listener = TransformListener(self.tf_buffer, self)

            # Subscriptions
            self.create_subscription(Twist, '/cmd_vel', self._cmd_vel_cb, 10)
            self.create_subscription(Twist, '/cmd_vel_nav', self._cmd_vel_nav_cb, 10)
            self.create_subscription(Twist, '/polebot/cmd_vel_gated', self._cmd_vel_gated_cb, 10)
            self.create_subscription(String, '/polebot/roboteq_canopen_node/status', self._roboteq_cb, 10)
            self.create_subscription(String, '/plc/status', self._plc_cb, 10)
            self.create_subscription(Odometry, '/odom', self._odom_cb, 10)
            self.create_subscription(Odometry, '/odom_wheel', self._odom_wheel_cb, 10)
            self.create_subscription(PoseWithCovarianceStamped, '/amcl_pose', self._amcl_cb, 10)
            self.create_subscription(PoseStamped, '/robot_pose_web', self._web_pose_cb, 10)
            self.create_subscription(Path, '/plan', self._plan_cb, 10)
            self.create_subscription(Imu, '/imu/data', self._imu_cb, qos_profile_sensor_data)
            self.create_subscription(LaserScan, '/scan', self._scan_cb, qos_profile_sensor_data)
            self.create_subscription(LaserScan, '/scan_raw', self._scan_raw_cb, qos_profile_sensor_data)

            # 10 Hz synchronized time-series writer (downsamples to 1 Hz when completely idle)
            self.timer = self.create_timer(0.10, self._tick)
            self.get_logger().info(
                f'Flight Recorder ({mode}, schema v2) active -> {self.out_dir} '
                f'(next_npz_part={self.scan_chunk_idx:03d}, next_jsonl_part={self.jsonl_chunk_idx:03d})'
            )

        def _twist_dict(self, msg: Twist) -> Dict[str, float]:
            return {
                'vx': round(float(msg.linear.x), 4),
                'wz': round(float(msg.angular.z), 4),
                't': round(time.time(), 3),
            }

        def _odom_dict(self, msg: Odometry) -> Dict[str, float]:
            p = msg.pose.pose.position
            tw = msg.twist.twist
            return {
                'x': round(float(p.x), 4),
                'y': round(float(p.y), 4),
                'yaw': round(_quat_to_yaw(msg.pose.pose.orientation), 5),
                'vx': round(float(tw.linear.x), 4),
                'wz': round(float(tw.angular.z), 4),
            }

        def _cmd_vel_cb(self, msg: Twist):
            self.latest_cmd_vel = self._twist_dict(msg)
            self._last_cmd_mono = time.monotonic()

        def _cmd_vel_nav_cb(self, msg: Twist):
            self.latest_cmd_vel_nav = self._twist_dict(msg)
            self._last_cmd_mono = time.monotonic()

        def _cmd_vel_gated_cb(self, msg: Twist):
            self.latest_cmd_vel_gated = self._twist_dict(msg)
            self._last_cmd_mono = time.monotonic()

        def _roboteq_cb(self, msg: String):
            try:
                self.latest_roboteq = json.loads(msg.data)
            except Exception:
                pass

        def _plc_cb(self, msg: String):
            try:
                self.latest_plc = json.loads(msg.data)
            except Exception:
                pass

        def _odom_cb(self, msg: Odometry):
            self.latest_odom = self._odom_dict(msg)

        def _odom_wheel_cb(self, msg: Odometry):
            self.latest_odom_wheel = self._odom_dict(msg)

        def _amcl_cb(self, msg: PoseWithCovarianceStamped):
            p = msg.pose.pose.position
            cov = msg.pose.covariance
            self.latest_amcl = {
                'x': round(float(p.x), 4),
                'y': round(float(p.y), 4),
                'yaw': round(_quat_to_yaw(msg.pose.pose.orientation), 5),
                'cov_xx': round(float(cov[0]), 5),
                'cov_yy': round(float(cov[7]), 5),
                'cov_tt': round(float(cov[35]), 5),
            }

        def _web_pose_cb(self, msg: PoseStamped):
            p = msg.pose.position
            self.latest_web_pose = {
                'frame': msg.header.frame_id,
                'x': round(float(p.x), 4),
                'y': round(float(p.y), 4),
                'yaw': round(_quat_to_yaw(msg.pose.orientation), 5),
            }

        def _plan_cb(self, msg: Path):
            self.latest_plan_len = len(msg.poses)

        def _imu_cb(self, msg: Imu):
            self.latest_imu = {
                'yaw': round(_quat_to_yaw(msg.orientation), 5),
                'wx': round(float(msg.angular_velocity.x), 4),
                'wy': round(float(msg.angular_velocity.y), 4),
                'wz': round(float(msg.angular_velocity.z), 4),
                'ax': round(float(msg.linear_acceleration.x), 4),
                'ay': round(float(msg.linear_acceleration.y), 4),
                'az': round(float(msg.linear_acceleration.z), 4),
            }

        def _append_scan_frame(self, times_buf: List[float], frames_buf: List[np.ndarray], ranges, ts: float):
            arr = np.asarray(ranges, dtype=np.float32)
            # Rotate chunk if beam count changed so np.stack never crashes and drops scans
            if frames_buf and arr.shape != frames_buf[0].shape:
                self.get_logger().warn(
                    f'LiDAR beam count changed ({frames_buf[0].shape} -> {arr.shape}); rotating chunk.'
                )
                self._rotate_scan_chunk()
            times_buf.append(ts)
            frames_buf.append(arr)

        def _scan_cb(self, msg: LaserScan):
            now = time.monotonic()
            if self.scan_header is None or self.scan_header.get('num_beams') != len(msg.ranges):
                self.scan_header = {
                    'frame_id': msg.header.frame_id,
                    'angle_min': float(msg.angle_min),
                    'angle_max': float(msg.angle_max),
                    'angle_increment': float(msg.angle_increment),
                    'range_min': float(msg.range_min),
                    'range_max': float(msg.range_max),
                    'num_beams': len(msg.ranges),
                }
            min_dt = 0.08 if self.mode == 'snapshot' else 0.20  # 5 Hz continuous, ~12 Hz snapshot
            if now - self._last_scan_save >= min_dt:
                self._last_scan_save = now
                self._append_scan_frame(self.scan_times, self.scan_frames, msg.ranges, time.time())
                if len(self.scan_frames) >= 1800:
                    self._rotate_scan_chunk()

        def _scan_raw_cb(self, msg: LaserScan):
            now = time.monotonic()
            min_dt = 0.15 if self.mode == 'snapshot' else 0.50  # 2 Hz continuous
            if now - self._last_scan_raw_save >= min_dt:
                self._last_scan_raw_save = now
                self._append_scan_frame(self.scan_raw_times, self.scan_raw_frames, msg.ranges, time.time())
                if len(self.scan_raw_frames) >= 1200:
                    self._rotate_scan_chunk()

        def _lookup_tf_dict(self, parent: str, child: str) -> Optional[Dict[str, float]]:
            try:
                t = self.tf_buffer.lookup_transform(parent, child, rclpy.time.Time())
                return {
                    'x': round(float(t.transform.translation.x), 4),
                    'y': round(float(t.transform.translation.y), 4),
                    'yaw': round(_quat_to_yaw(t.transform.rotation), 5),
                }
            except TransformException:
                return None

        def _rotate_scan_chunk(self):
            """Write current chunk to disk and start a fresh buffer so RAM stays tiny."""
            if not self.scan_frames and not self.scan_raw_frames:
                return
            self.flush_npz(chunk_suffix=f'_part{self.scan_chunk_idx:03d}')
            self.scan_chunk_idx += 1
            self.scan_times.clear()
            self.scan_frames.clear()
            self.scan_raw_times.clear()
            self.scan_raw_frames.clear()

        def _maybe_rotate_jsonl(self):
            if self.mode != 'continuous' or self.max_jsonl_bytes <= 0:
                return
            try:
                self._jsonl_file.flush()
                if os.path.isfile(self.jsonl_path) and os.path.getsize(self.jsonl_path) >= self.max_jsonl_bytes:
                    self._jsonl_file.close()
                    rotated = os.path.join(self.out_dir, f'flight_timeseries_part{self.jsonl_chunk_idx:03d}.jsonl')
                    os.replace(self.jsonl_path, rotated)
                    self.jsonl_chunk_idx += 1
                    self._jsonl_file = open(self.jsonl_path, 'a', encoding='utf-8')
                    self.get_logger().info(f'Rotated JSONL -> {os.path.basename(rotated)}')
            except Exception as exc:
                self.get_logger().warn(f'Failed rotating JSONL: {exc}')

        def _is_moving(self) -> bool:
            for od in (self.latest_odom, self.latest_odom_wheel):
                if od is not None and (abs(od.get('vx', 0.0)) >= 0.002 or abs(od.get('wz', 0.0)) >= 0.002):
                    return True
            return False

        def _state_signature(self) -> Any:
            plc_sig = None
            if isinstance(self.latest_plc, dict):
                plc_sig = (
                    self.latest_plc.get('motor_enable'),
                    self.latest_plc.get('estop'),
                    self.latest_plc.get('soft_stop'),
                    self.latest_plc.get('D0'),
                    self.latest_plc.get('M10'),
                    self.latest_plc.get('M100'),
                    self.latest_plc.get('X1'),
                    self.latest_plc.get('X2'),
                )
            rob_sig = None
            if isinstance(self.latest_roboteq, dict):
                rob_sig = (
                    self.latest_roboteq.get('online'),
                    self.latest_roboteq.get('enabled'),
                    self.latest_roboteq.get('fault_flags'),
                    self.latest_roboteq.get('fault'),
                    self.latest_roboteq.get('plc_motor_enabled'),
                )
            amcl_sig = None
            if isinstance(self.latest_amcl, dict):
                amcl_sig = (
                    round(self.latest_amcl.get('x', 0.0), 2),
                    round(self.latest_amcl.get('y', 0.0), 2),
                    round(self.latest_amcl.get('yaw', 0.0), 2),
                )
            return (plc_sig, rob_sig, amcl_sig, self.latest_plan_len)

        def flush_npz(self, chunk_suffix: str = ''):
            if self.laser_tf is None:
                self.laser_tf = self._lookup_tf_dict('base_link', 'laser')
            if self.imu_tf is None:
                self.imu_tf = self._lookup_tf_dict('base_link', 'imu_link')
            target = self.npz_path if not chunk_suffix else os.path.join(
                self.out_dir, f'lidar_scans{chunk_suffix}.npz'
            )
            tmp = target + '.tmp.npz'
            try:
                np.savez_compressed(
                    tmp,
                    scan_times=np.asarray(self.scan_times, dtype=np.float64),
                    scans=np.stack(self.scan_frames) if self.scan_frames else np.zeros((0, 0), dtype=np.float32),
                    scan_raw_times=np.asarray(self.scan_raw_times, dtype=np.float64),
                    scans_raw=np.stack(self.scan_raw_frames) if self.scan_raw_frames else np.zeros((0, 0), dtype=np.float32),
                )
                os.replace(tmp, target)
            except Exception as exc:
                self.get_logger().warn(f'Failed flushing {target}: {exc}')

            meta = {
                'sim_ready_schema': 2,
                'mode': self.mode,
                'started_at': time.strftime('%Y-%m-%dT%H:%M:%S+07:00', time.localtime(self.start_wall)),
                'updated_at': time.strftime('%Y-%m-%dT%H:%M:%S+07:00'),
                'ticks_written': self.ticks_written,
                'scans_in_active_buf': len(self.scan_frames),
                'scans_raw_in_active_buf': len(self.scan_raw_frames),
                'completed_chunks': self.scan_chunk_idx,
                'completed_jsonl_chunks': self.jsonl_chunk_idx,
                'scan_header': self.scan_header,
                'base_link_to_laser_tf': self.laser_tf,
                'base_link_to_imu_tf': self.imu_tf,
            }
            try:
                with open(self.meta_path + '.tmp', 'w', encoding='utf-8') as f:
                    json.dump(meta, f, indent=2)
                os.replace(self.meta_path + '.tmp', self.meta_path)
            except Exception:
                pass

        def _tick(self):
            now_m = time.monotonic()
            if self.laser_tf is None:
                self.laser_tf = self._lookup_tf_dict('base_link', 'laser')
            if self.imu_tf is None:
                self.imu_tf = self._lookup_tf_dict('base_link', 'imu_link')

            has_any = any(
                x is not None
                for x in (
                    self.latest_odom,
                    self.latest_odom_wheel,
                    self.latest_roboteq,
                    self.latest_plc,
                    self.latest_cmd_vel,
                    self.latest_cmd_vel_gated,
                    self.latest_amcl,
                    self.latest_imu,
                )
            )
            if has_any:
                state_sig = self._state_signature()
                active = (
                    self.mode == 'snapshot'
                    or self._is_moving()
                    or (now_m - self._last_cmd_mono) <= 2.0
                    or state_sig != self._last_state_sig
                )
                if active or (now_m - self._last_write_mono) >= 1.0:
                    row = {
                        't': round(time.time(), 3),
                        'cmd_vel': self.latest_cmd_vel,
                        'cmd_vel_nav': self.latest_cmd_vel_nav,
                        'cmd_vel_gated': self.latest_cmd_vel_gated,
                        'roboteq': self.latest_roboteq,
                        'plc': self.latest_plc,
                        'odom': self.latest_odom,
                        'odom_wheel': self.latest_odom_wheel,
                        'amcl': self.latest_amcl,
                        'web_pose': self.latest_web_pose,
                        'imu': self.latest_imu,
                        'plan_len': self.latest_plan_len,
                        'tf_map_odom': self._lookup_tf_dict('map', 'odom'),
                        'tf_odom_base': self._lookup_tf_dict('odom', 'base_link'),
                    }
                    self._jsonl_file.write(json.dumps(row, separators=(',', ':')) + '\n')
                    self.ticks_written += 1
                    self._last_write_mono = now_m
                    self._last_state_sig = state_sig
                    if self.ticks_written % 20 == 0:
                        self._maybe_rotate_jsonl()

            # Periodic safe flush every 15 seconds in continuous mode
            if self.mode == 'continuous' and (now_m - self._last_npz_flush) >= 15.0:
                self._last_npz_flush = now_m
                self._maybe_rotate_jsonl()
                self.flush_npz()

            if self.mode == 'snapshot' and (now_m - self.start_mono) >= self.duration_s:
                self.close_clean()
                raise SystemExit(0)

        def close_clean(self):
            try:
                self._jsonl_file.flush()
                self._jsonl_file.close()
            except Exception:
                pass
            self.flush_npz()

    return rclpy, FlightRecorderNode


def main():
    parser = argparse.ArgumentParser(description='POLEBOT AMR V2 Flight Telemetry Recorder')
    parser.add_argument('--mode', choices=['continuous', 'snapshot'], default='continuous')
    parser.add_argument('--out-dir', default='auto', help="Output directory or 'auto' for <logs-root>/flight_session_YYYY-MM-DD")
    parser.add_argument('--logs-root', default=None, help='Root logs directory used when --out-dir=auto')
    parser.add_argument('--duration', type=float, default=4.0)
    parser.add_argument('--max-jsonl-mb', type=float, default=100.0, help='Rotate JSONL part file above this size in MB (0 disables)')
    args, ros_args = parser.parse_known_args()

    out_dir = resolve_out_dir(args.out_dir, logs_root=args.logs_root)
    rclpy, FlightRecorderNode = _create_recorder_node_class()

    rclpy.init(args=ros_args)
    node = FlightRecorderNode(
        out_dir,
        mode=args.mode,
        duration_s=args.duration,
        max_jsonl_mb=args.max_jsonl_mb,
    )

    def _handle_sig(_signum, _frame):
        raise KeyboardInterrupt()

    signal.signal(signal.SIGTERM, _handle_sig)
    signal.signal(signal.SIGINT, _handle_sig)

    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, SystemExit):
        pass
    finally:
        node.close_clean()
        try:
            node.destroy_node()
        except Exception:
            pass
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
