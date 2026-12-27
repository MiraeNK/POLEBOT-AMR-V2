#!/usr/bin/env python3
"""
POLEBOT AMR V2 — RP2040-Zero + Bosch GY-BMI160 100 Hz ROS 2 IMU Driver.

Features:
- Pure Python termios serial I/O (zero pyserial dependency) with automatic USB hot-plug reconnect
- Auto-discovers `/dev/serial/by-id/*MicroPython*` or `/dev/ttyACM*`
- Validates 8-bit XOR checksum (*XX) on every 100 Hz frame from RP2040-Zero
- Publishes standard `sensor_msgs/msg/Imu` on `/imu/data` (frame_id: `imu_link`)
  ready for `robot_localization` EKF fusion with Roboteq wheel odometry
- Publishes JSON diagnostics on `/imu/status` at 2 Hz
- Exposes `/imu/calibrate_gyro` (`std_srvs/srv/Trigger`) to re-zero gyro bias & yaw on demand
"""

import glob
import json
import math
import os
import select
import termios
import threading
import time
from typing import Optional

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Imu
from std_msgs.msg import String
from std_srvs.srv import Trigger


def _euler_to_quat(roll: float, pitch: float, yaw: float):
    cr = math.cos(roll * 0.5)
    sr = math.sin(roll * 0.5)
    cp = math.cos(pitch * 0.5)
    sp = math.sin(pitch * 0.5)
    cy = math.cos(yaw * 0.5)
    sy = math.sin(yaw * 0.5)
    return (
        sr * cp * cy - cr * sp * sy,
        cr * sp * cy + sr * cp * sy,
        cr * cp * sy - sr * sp * cy,
        cr * cp * cy + sr * sp * sy,
    )


def _verify_checksum(line: str) -> Optional[str]:
    if '*' not in line:
        return None
    payload, cs_hex = line.rsplit('*', 1)
    if len(cs_hex) != 2:
        return None
    cs = 0
    for ch in payload:
        cs ^= ord(ch)
    if f'{cs:02X}' != cs_hex.upper():
        return None
    return payload


class Bmi160ImuNode(Node):
    def __init__(self):
        super().__init__('bmi160_imu_node')

        self.declare_parameter('port', 'auto')
        self.declare_parameter('baudrate', 115200)
        self.declare_parameter('frame_id', 'imu_link')
        self.declare_parameter('imu_topic', '/imu/data')
        self.declare_parameter('yaw_mount_offset_deg', 0.0)
        self.declare_parameter('gyro_deadband_rad_s', 0.004)
        self.declare_parameter('accel_alpha', 0.08)

        self.port_param = str(self.get_parameter('port').value)
        self.frame_id = str(self.get_parameter('frame_id').value)
        self.imu_topic = str(self.get_parameter('imu_topic').value)
        self.mount_yaw = math.radians(float(self.get_parameter('yaw_mount_offset_deg').value))
        self.deadband = float(self.get_parameter('gyro_deadband_rad_s').value)
        self.accel_alpha = float(self.get_parameter('accel_alpha').value)

        self.imu_pub = self.create_publisher(Imu, self.imu_topic, 50)
        self.status_pub = self.create_publisher(String, '/imu/status', 10)
        self.cal_srv = self.create_service(Trigger, '/imu/calibrate_gyro', self._srv_calibrate)

        self._fd: Optional[int] = None
        self._fd_lock = threading.Lock()
        self._active_port = ''
        self._running = True

        # Orientation & telemetry state
        self._roll = 0.0
        self._pitch = 0.0
        self._yaw = 0.0
        self._last_t_ms: Optional[int] = None
        self._last_wz = 0.0
        self._temp_c = 0.0
        self._rx_count = 0
        self._bad_cs = 0
        self._last_rate_time = time.monotonic()
        self._last_rate_count = 0
        self._rate_hz = 0.0
        self._last_rx_wall = 0.0

        self._reader_thread = threading.Thread(target=self._serial_loop, daemon=True)
        self._reader_thread.start()
        self.status_timer = self.create_timer(0.5, self._publish_status)
        self.get_logger().info(
            f'BMI160 IMU driver started (port={self.port_param}, topic={self.imu_topic}, frame={self.frame_id})'
        )

    @staticmethod
    def _is_rp2040_tty(dev_path: str) -> bool:
        tty_name = os.path.basename(os.path.realpath(dev_path))
        cur = os.path.realpath(f'/sys/class/tty/{tty_name}/device')
        for _ in range(5):
            vid_f = os.path.join(cur, 'idVendor')
            prod_f = os.path.join(cur, 'product')
            if os.path.isfile(vid_f):
                try:
                    vid = open(vid_f, encoding='utf-8').read().strip().lower()
                    prod = open(prod_f, encoding='utf-8').read().strip().lower() if os.path.isfile(prod_f) else ''
                    return vid == '2e8a' or any(k in prod for k in ('micropython', 'rp2040', 'pico'))
                except OSError:
                    return False
            parent = os.path.dirname(cur)
            if parent == cur:
                break
            cur = parent
        return False

    def _find_port(self) -> Optional[str]:
        if self.port_param and self.port_param.lower() != 'auto':
            return self.port_param if os.path.exists(self.port_param) else None
        by_id = sorted(glob.glob('/dev/serial/by-id/*MicroPython*'))
        if by_id:
            return by_id[0]
        for dev in sorted(glob.glob('/dev/ttyACM*')):
            if self._is_rp2040_tty(dev):
                return dev
        return None

    def _open_port(self, path: str) -> Optional[int]:
        try:
            fd = os.open(path, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
            attrs = termios.tcgetattr(fd)
            attrs[0] = attrs[1] = attrs[3] = 0
            attrs[2] = termios.CS8 | termios.CREAD | termios.CLOCAL
            attrs[4] = attrs[5] = termios.B115200
            termios.tcsetattr(fd, termios.TCSANOW, attrs)
            return fd
        except Exception as exc:
            self.get_logger().warn(f'Cannot open IMU port {path}: {exc}')
            return None

    def _close_port(self):
        with self._fd_lock:
            if self._fd is not None:
                try:
                    os.close(self._fd)
                except Exception:
                    pass
                self._fd = None
                self._active_port = ''

    def _serial_loop(self):
        buf = b''
        while self._running:
            if self._fd is None:
                cand = self._find_port()
                if cand:
                    fd = self._open_port(cand)
                    if fd is not None:
                        with self._fd_lock:
                            self._fd = fd
                            self._active_port = cand
                        buf = b''
                        self._last_t_ms = None
                        self.get_logger().info(f'[IMU HOT-PLUG] Connected to RP2040 BMI160 on {cand}')
                        continue
                time.sleep(0.5)
                continue

            try:
                r, _, _ = select.select([self._fd], [], [], 0.2)
                if not r:
                    if self._last_rx_wall > 0 and (time.monotonic() - self._last_rx_wall) > 3.0:
                        self.get_logger().warn('[IMU] No data for >3s, reopening serial port...')
                        self._close_port()
                    continue
                chunk = os.read(self._fd, 4096)
                if not chunk:
                    self.get_logger().warn('[IMU HOT-PLUG] Serial EOF, waiting for reconnect...')
                    self._close_port()
                    continue
                buf += chunk
                while b'\n' in buf:
                    raw_line, buf = buf.split(b'\n', 1)
                    line = raw_line.decode('utf-8', errors='ignore').strip()
                    if line:
                        self._handle_line(line)
            except OSError:
                self.get_logger().warn('[IMU HOT-PLUG] Serial disconnected, waiting for replug...')
                self._close_port()
                time.sleep(0.4)
            except Exception:
                time.sleep(0.05)

    def _handle_line(self, line: str):
        if line.startswith('INFO,'):
            self.get_logger().info(f'[RP2040] {line}')
            return
        if line.startswith('ERR,'):
            self.get_logger().warn(f'[RP2040] {line}')
            return
        if not line.startswith('IMU,'):
            return

        payload = _verify_checksum(line)
        if payload is None:
            self._bad_cs += 1
            return

        parts = payload.split(',')
        if len(parts) != 9:
            return
        try:
            t_ms = int(parts[1])
            ax = float(parts[2])
            ay = float(parts[3])
            az = float(parts[4])
            gx = float(parts[5])
            gy = float(parts[6])
            gz = float(parts[7])
            temp_c = float(parts[8])
        except ValueError:
            return

        # Apply optional planar mounting yaw rotation around Z
        if abs(self.mount_yaw) > 1e-6:
            c = math.cos(self.mount_yaw)
            s = math.sin(self.mount_yaw)
            ax, ay = ax * c - ay * s, ax * s + ay * c
            gx, gy = gx * c - gy * s, gx * s + gy * c

        # Integrate yaw with tiny stationary zero-velocity deadband to eliminate parked drift
        if self._last_t_ms is not None:
            dt = (t_ms - self._last_t_ms) & 0x3FFFFFFF
            dt_s = dt * 1e-3
            if 0.001 <= dt_s <= 0.15:
                gz_eff = 0.0 if abs(gz) < self.deadband else gz
                self._yaw = math.atan2(
                    math.sin(self._yaw + gz_eff * dt_s),
                    math.cos(self._yaw + gz_eff * dt_s),
                )
        self._last_t_ms = t_ms

        # Complementary roll/pitch from accelerometer
        acc_roll = math.atan2(ay, az)
        acc_pitch = math.atan2(-ax, math.sqrt(ay * ay + az * az))
        a = self.accel_alpha
        self._roll = (1.0 - a) * self._roll + a * acc_roll
        self._pitch = (1.0 - a) * self._pitch + a * acc_pitch

        qx, qy, qz, qw = _euler_to_quat(self._roll, self._pitch, self._yaw)

        msg = Imu()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.frame_id
        msg.orientation.x = qx
        msg.orientation.y = qy
        msg.orientation.z = qz
        msg.orientation.w = qw
        msg.orientation_covariance = [
            0.002, 0.0, 0.0,
            0.0, 0.002, 0.0,
            0.0, 0.0, 0.005,
        ]
        msg.angular_velocity.x = gx
        msg.angular_velocity.y = gy
        msg.angular_velocity.z = gz
        msg.angular_velocity_covariance = [
            0.0004, 0.0, 0.0,
            0.0, 0.0004, 0.0,
            0.0, 0.0, 0.0004,
        ]
        msg.linear_acceleration.x = ax
        msg.linear_acceleration.y = ay
        msg.linear_acceleration.z = az
        msg.linear_acceleration_covariance = [
            0.04, 0.0, 0.0,
            0.0, 0.04, 0.0,
            0.0, 0.0, 0.04,
        ]
        self.imu_pub.publish(msg)

        self._last_wz = gz
        self._temp_c = temp_c
        self._rx_count += 1
        self._last_rx_wall = time.monotonic()

    def _srv_calibrate(self, _req, res):
        with self._fd_lock:
            fd = self._fd
        if fd is None:
            res.success = False
            res.message = 'RP2040 BMI160 tidak terhubung.'
            return res
        try:
            os.write(fd, b'CAL\n')
            self._yaw = 0.0
            res.success = True
            res.message = 'Kalibrasi bias gyro BMI160 dimulai (tahan robot diam 1.5 detik).'
        except Exception as exc:
            res.success = False
            res.message = f'Gagal mengirim perintah CAL: {exc}'
        return res

    def _publish_status(self):
        now = time.monotonic()
        dt = max(1e-3, now - self._last_rate_time)
        self._rate_hz = (self._rx_count - self._last_rate_count) / dt
        self._last_rate_time = now
        self._last_rate_count = self._rx_count
        online = (self._fd is not None) and (now - self._last_rx_wall < 1.5)

        st = {
            'sensor': 'bosch_bmi160_rp2040',
            'online': online,
            'port': self._active_port,
            'rate_hz': round(self._rate_hz, 1),
            'yaw_deg': round(math.degrees(self._yaw), 2),
            'pitch_deg': round(math.degrees(self._pitch), 2),
            'roll_deg': round(math.degrees(self._roll), 2),
            'wz_dps': round(math.degrees(self._last_wz), 2),
            'temp_c': round(self._temp_c, 1),
            'frames': self._rx_count,
            'bad_checksum': self._bad_cs,
        }
        m = String()
        m.data = json.dumps(st)
        self.status_pub.publish(m)

    def destroy_node(self):
        self._running = False
        self._close_port()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = Bmi160ImuNode()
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
