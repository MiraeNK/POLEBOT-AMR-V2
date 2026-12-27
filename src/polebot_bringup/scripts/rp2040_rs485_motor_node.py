#!/usr/bin/env python3
"""
POLEBOT AMR V2 — RP2040-Zero RS485 Motor Bridge + Unified IMU Node (ROS 2 Jazzy)

Replaces SocketCAN (can0) with USB-CDC -> Waveshare RP2040-Zero -> UART1 (GP4/GP5)
-> XY-017 Auto-Direction TTL-to-RS485 -> Roboteq FBLG2360T ASCII Serial/RS485
(!G / !EX / !MG / ?C / ?S / ?V / ?A / ?FF @ 115200 bps).

Drop-in compatible with POLEBOT NavDashboard (Engineer & Operator Mode),
cmd_vel_safety_gate, FX5U PLC interlock (/plc/motor_enable), Teleop, and Nav2:
  - Subscribes : /polebot/cmd_vel (remapped from /polebot/cmd_vel_gated or /cmd_vel)
                 /plc/motor_enable (std_msgs/Bool)
  - Publishes  : /odom (nav_msgs/Odometry) + TF odom -> base_link
                 /polebot/roboteq_canopen_node/status (std_msgs/String JSON)
                 /imu/data (sensor_msgs/Imu) & /imu/status when BMI160 is online on RP2040
  - Services   : /polebot/roboteq_canopen_node/enable       (std_srvs/Trigger)
                 /polebot/roboteq_canopen_node/disable      (std_srvs/Trigger)
                 /polebot/roboteq_canopen_node/zero         (std_srvs/Trigger)
                 /polebot/roboteq_canopen_node/reset_fault  (std_srvs/Trigger)

Uses pure Python standard-library termios/select (no external pyserial dependency).
"""

import glob
import json
import math
import os
import select
import termios
import time

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import TransformStamped, Twist
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu
from std_msgs.msg import Bool, String
from std_srvs.srv import Trigger
from tf2_ros import TransformBroadcaster


def clamp(v, lo, hi):
    return lo if v < lo else (hi if v > hi else v)


def decode_fault_flags(mask):
    if mask == 0:
        return "NONE"
    bits = [
        (0, "OVERHEAT"),
        (1, "OVERVOLT"),
        (2, "UNDERVOLT"),
        (3, "SHORT"),
        (4, "ESTOP"),
        (5, "SCRIPT_FAULT"),
        (6, "MOSFET_FAIL"),
        (7, "DEF_CONFIG"),
    ]
    names = [name for b, name in bits if (mask & (1 << b))]
    return "|".join(names) if names else f"FAULT_0x{mask:X}"


def verify_checksum(line):
    if "*" not in line:
        return None
    payload, cs_hex = line.rsplit("*", 1)
    if len(cs_hex) < 2:
        return None
    cs = 0
    for ch in payload:
        cs ^= ord(ch)
    try:
        if cs != int(cs_hex[:2], 16):
            return None
    except ValueError:
        return None
    return payload


class Rp2040Rs485MotorNode(Node):
    def __init__(self):
        super().__init__("rp2040_rs485_motor_node")

        # Serial & protocol parameters
        self.declare_parameter("serial_port", "auto")
        self.declare_parameter("baudrate", 115200)
        self.declare_parameter("control_hz", 25.0)
        self.declare_parameter("poll_hz", 5.0)
        self.declare_parameter("command_timeout_s", 0.5)

        # Kinematics (identical to roboteq_canopen_params.yaml)
        self.declare_parameter("wheel_radius", 0.079)
        self.declare_parameter("wheel_base", 0.5473)
        self.declare_parameter("gear_ratio", 31.77)
        self.declare_parameter("encoder_ppr", 1000)
        self.declare_parameter("max_motor_rpm", 3000.0)
        self.declare_parameter("max_go_command", 120)
        self.declare_parameter("left.channel", 2)
        self.declare_parameter("left.command_sign", 1)
        self.declare_parameter("left.feedback_sign", 1)
        self.declare_parameter("right.channel", 1)
        self.declare_parameter("right.command_sign", -1)
        self.declare_parameter("right.feedback_sign", -1)

        # Safety / PLC interlock
        self.declare_parameter("auto_enable", True)
        self.declare_parameter("require_plc_enable", False)
        self.declare_parameter("plc_enable_topic", "/plc/motor_enable")
        self.declare_parameter("plc_timeout_s", 0.6)

        # Frames / IMU
        self.declare_parameter("odom_frame_id", "odom")
        self.declare_parameter("base_frame_id", "base_link")
        self.declare_parameter("imu_frame_id", "imu_link")
        self.declare_parameter("publish_tf", True)

        self.port_param = str(self.get_parameter("serial_port").value)
        self.control_hz = float(self.get_parameter("control_hz").value)
        self.poll_hz = float(self.get_parameter("poll_hz").value)
        self.cmd_timeout_s = float(self.get_parameter("command_timeout_s").value)

        self.wheel_radius = float(self.get_parameter("wheel_radius").value)
        self.wheel_base = float(self.get_parameter("wheel_base").value)
        self.gear_ratio = float(self.get_parameter("gear_ratio").value)
        self.encoder_ppr = int(self.get_parameter("encoder_ppr").value)
        self.max_motor_rpm = float(self.get_parameter("max_motor_rpm").value)
        self.max_go_command = int(self.get_parameter("max_go_command").value)

        self.left_ch = int(self.get_parameter("left.channel").value)
        self.left_cmd_sign = int(self.get_parameter("left.command_sign").value)
        self.left_fb_sign = int(self.get_parameter("left.feedback_sign").value)
        self.right_ch = int(self.get_parameter("right.channel").value)
        self.right_cmd_sign = int(self.get_parameter("right.command_sign").value)
        self.right_fb_sign = int(self.get_parameter("right.feedback_sign").value)

        self.auto_enable = bool(self.get_parameter("auto_enable").value)
        self.require_plc_enable = bool(self.get_parameter("require_plc_enable").value)
        self.plc_topic = str(self.get_parameter("plc_enable_topic").value)
        self.plc_timeout_s = float(self.get_parameter("plc_timeout_s").value)

        self.odom_frame = str(self.get_parameter("odom_frame_id").value)
        self.base_frame = str(self.get_parameter("base_frame_id").value)
        self.imu_frame = str(self.get_parameter("imu_frame_id").value)
        self.publish_tf = bool(self.get_parameter("publish_tf").value)

        # Counts per wheel revolution (Roboteq quadrature 4x PPR * gear_ratio)
        self.counts_per_wheel_rev = max(1.0, float(self.encoder_ppr) * 4.0 * self.gear_ratio)

        # Serial state
        self.fd = None
        self.active_port = ""
        self.rx_buf = b""
        self.online = False
        self.last_rx_time = 0.0
        self.last_connect_try = 0.0
        self.last_ping_time = 0.0
        self.last_poll_time = 0.0

        # Motor & bridge state
        self.enabled = (self.auto_enable and not self.require_plc_enable)
        self.plc_allow = False
        self.plc_last_rx = 0.0
        self.cmd_vx = 0.0
        self.cmd_wz = 0.0
        self.last_cmd_time = 0.0
        self.left_go = 0
        self.right_go = 0
        self.rs485_tx = 0
        self.rs485_rx = 0
        self.last_roboteq_rx = 0.0
        self.imu_online = False
        self.rp2040_estop = False

        # Roboteq telemetry state
        self.battery_volts = 0.0
        self.fault_flags = 0
        self.left_rpm = 0.0
        self.right_rpm = 0.0
        self.left_amps = 0.0
        self.right_amps = 0.0
        self.left_enc = 0
        self.right_enc = 0
        self.enc_received = False
        self.prev_left_enc = None
        self.prev_right_enc = None
        self._last_imu_status_pub = 0.0

        # Odometry pose
        self.odom_x = 0.0
        self.odom_y = 0.0
        self.odom_yaw = 0.0
        self.odom_vx = 0.0
        self.odom_wz = 0.0
        self.last_odom_time = time.monotonic()

        # Publishers (exact drop-in topics for NavDashboard, Flight Recorder & Nav2)
        self.odom_pub = self.create_publisher(Odometry, "/odom", 10)
        self.status_pub = self.create_publisher(
            String, "/polebot/roboteq_canopen_node/status", 10
        )
        self.imu_pub = self.create_publisher(Imu, "/imu/data", 20)
        self.imu_status_pub = self.create_publisher(String, "/imu/status", 10)
        self.tf_broadcaster = TransformBroadcaster(self)

        # Subscribers
        self.create_subscription(Twist, "/polebot/cmd_vel", self._cmd_vel_cb, 10)
        self.create_subscription(Bool, self.plc_topic, self._plc_enable_cb, 10)

        # Services (exact match with NavDashboard buttons!)
        self.create_service(Trigger, "/polebot/roboteq_canopen_node/enable", self._srv_enable)
        self.create_service(Trigger, "/polebot/roboteq_canopen_node/disable", self._srv_disable)
        self.create_service(Trigger, "/polebot/roboteq_canopen_node/zero", self._srv_zero)
        self.create_service(
            Trigger, "/polebot/roboteq_canopen_node/reset_fault", self._srv_reset_fault
        )
        self.create_service(Trigger, "/imu/calibrate_gyro", self._srv_calibrate_imu)

        # Timers
        self.create_timer(1.0 / max(5.0, self.control_hz), self._control_loop)
        self.create_timer(0.01, self._serial_rx_loop)
        self.create_timer(0.2, self._publish_status)

        mode_str = (
            "PLC INTERLOCK (require_plc_enable=true)"
            if self.require_plc_enable
            else "BENCH MODE (require_plc_enable=false, auto_enable=%s)" % self.auto_enable
        )
        self.get_logger().info(
            f"RP2040 RS485 Motor Bridge started | {mode_str} | "
            f"wheel_r={self.wheel_radius}m, wheel_base={self.wheel_base}m, "
            f"max_go={self.max_go_command}, hz={self.control_hz}"
        )

    # ------------------------------------------------------------------
    # Serial Management (Pure termios, Hot-Plug Auto-Reconnect)
    # ------------------------------------------------------------------
    @staticmethod
    def _is_rp2040_tty(dev_path: str) -> bool:
        tty_name = os.path.basename(os.path.realpath(dev_path))
        cur = os.path.realpath(f"/sys/class/tty/{tty_name}/device")
        for _ in range(5):
            vid_f = os.path.join(cur, "idVendor")
            prod_f = os.path.join(cur, "product")
            if os.path.isfile(vid_f):
                try:
                    vid = open(vid_f, encoding="utf-8").read().strip().lower()
                    prod = open(prod_f, encoding="utf-8").read().strip().lower() if os.path.isfile(prod_f) else ""
                    return vid == "2e8a" or any(k in prod for k in ("micropython", "rp2040", "pico"))
                except OSError:
                    return False
            parent = os.path.dirname(cur)
            if parent == cur:
                break
            cur = parent
        return False

    def _discover_port(self):
        if self.port_param and self.port_param != "auto":
            return self.port_param if os.path.exists(self.port_param) else ""
        by_id = sorted(glob.glob("/dev/serial/by-id/*MicroPython*"))
        if by_id:
            return os.path.realpath(by_id[0])
        for dev in sorted(glob.glob("/dev/ttyACM*")):
            if self._is_rp2040_tty(dev):
                return dev
        return ""

    def _close_serial(self):
        if self.fd is not None:
            try:
                os.close(self.fd)
            except OSError:
                pass
        self.fd = None
        self.online = False
        self.rx_buf = b""
        self.enc_received = False
        self.prev_left_enc = None
        self.prev_right_enc = None

    def _ensure_serial(self):
        if self.fd is not None:
            return True
        now = time.monotonic()
        if now - self.last_connect_try < 1.0:
            return False
        self.last_connect_try = now

        port = self._discover_port()
        if not port:
            return False
        try:
            fd = os.open(port, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
            attrs = termios.tcgetattr(fd)
            attrs[0] = 0
            attrs[1] = 0
            attrs[2] = termios.CS8 | termios.CREAD | termios.CLOCAL
            attrs[3] = 0
            attrs[4] = termios.B115200
            attrs[5] = termios.B115200
            attrs[6][termios.VMIN] = 0
            attrs[6][termios.VTIME] = 0
            termios.tcsetattr(fd, termios.TCSANOW, attrs)
            termios.tcflush(fd, termios.TCIOFLUSH)
            self.fd = fd
            self.active_port = port
            self.online = True
            self.last_rx_time = now
            self.get_logger().info(f"Connected to RP2040-Zero RS485 bridge on {port} @ 115200 bps")
            self._send_line("PING")
            if self.enabled:
                self._send_line("RELEASE")
            else:
                self._send_line("ESTOP")
            return True
        except OSError as exc:
            self.get_logger().warn(f"Failed opening RP2040 port {port}: {exc}")
            self._close_serial()
            return False

    def _send_line(self, text):
        if self.fd is None:
            return False
        try:
            os.write(self.fd, (text + "\n").encode("ascii"))
            return True
        except OSError as exc:
            self.get_logger().warn(f"RP2040 serial write error (reconnecting): {exc}")
            self._close_serial()
            return False

    # ------------------------------------------------------------------
    # ROS 2 Callbacks & Services
    # ------------------------------------------------------------------
    def _cmd_vel_cb(self, msg: Twist):
        self.cmd_vx = float(msg.linear.x)
        self.cmd_wz = float(msg.angular.z)
        self.last_cmd_time = time.monotonic()

    def _plc_enable_cb(self, msg: Bool):
        now = time.monotonic()
        self.plc_last_rx = now
        new_allow = bool(msg.data)
        if self.require_plc_enable and new_allow != self.plc_allow:
            self.plc_allow = new_allow
            if new_allow:
                self.enabled = True
                self._send_line("RELEASE")
                self.get_logger().info("[PLC INTERLOCK] D0=1 -> Sent RELEASE (!MG) via RP2040 RS485")
            else:
                self.enabled = False
                self._send_line("ESTOP")
                self.get_logger().warn("[PLC INTERLOCK] D0=0 -> Sent ESTOP (!EX) via RP2040 RS485")
        else:
            self.plc_allow = new_allow

    def _srv_enable(self, _req, res):
        if self.require_plc_enable and not self.plc_allow:
            res.success = False
            res.message = "Blocked by FX5U PLC interlock (D0=0)"
            return res
        self.enabled = True
        self._send_line("RELEASE")
        res.success = True
        res.message = "RP2040 RS485 bridge ENABLED (!MG)"
        self.get_logger().info(res.message)
        return res

    def _srv_disable(self, _req, res):
        self.enabled = False
        self.cmd_vx = 0.0
        self.cmd_wz = 0.0
        self._send_line("ESTOP")
        res.success = True
        res.message = "RP2040 RS485 bridge DISABLED (!EX)"
        self.get_logger().warn(res.message)
        return res

    def _srv_zero(self, _req, res):
        self.cmd_vx = 0.0
        self.cmd_wz = 0.0
        self._send_line("MOT,0,0")
        res.success = True
        res.message = "Sent zero command (!G 1 0 / !G 2 0)"
        return res

    def _srv_reset_fault(self, _req, res):
        self.fault_flags = 0
        if self.enabled:
            self._send_line("RELEASE")
        res.success = True
        res.message = "Cleared fault flags & sent !MG"
        return res

    def _srv_calibrate_imu(self, _req, res):
        if not self.online:
            res.success = False
            res.message = "RP2040-Zero tidak terhubung."
            return res
        ok = self._send_line("CAL")
        res.success = ok
        res.message = "Kalibrasi bias gyro BMI160 dimulai (tahan robot diam 1.5s)." if ok else "Gagal mengirim CAL."
        return res

    # ------------------------------------------------------------------
    # Serial RX Parsing (Bridge ACKs + Roboteq R485 replies + BMI160 IMU)
    # ------------------------------------------------------------------
    def _serial_rx_loop(self):
        if self.fd is None:
            return
        try:
            r, _, _ = select.select([self.fd], [], [], 0.0)
            if not r:
                return
            chunk = os.read(self.fd, 4096)
            if not chunk:
                self._close_serial()
                return
            self.last_rx_time = time.monotonic()
            self.rx_buf += chunk
            if len(self.rx_buf) > 8192:
                self.rx_buf = self.rx_buf[-4096:]
            while b"\n" in self.rx_buf:
                raw_line, self.rx_buf = self.rx_buf.split(b"\n", 1)
                line = raw_line.decode("ascii", "ignore").strip()
                if line:
                    self._handle_serial_line(line)
        except BlockingIOError:
            pass
        except OSError as exc:
            self.get_logger().warn(f"RP2040 serial read error (reconnecting): {exc}")
            self._close_serial()

    def _handle_serial_line(self, line: str):
        if line.startswith("MOK,"):
            parts = line.split(",")
            if len(parts) >= 5:
                try:
                    self.rs485_tx = int(parts[3])
                    self.rs485_rx = int(parts[4])
                except ValueError:
                    pass
            return

        if line.startswith("MBLK,"):
            parts = line.split(",")
            self.rp2040_estop = True
            if len(parts) >= 4:
                try:
                    self.rs485_tx = int(parts[2])
                    self.rs485_rx = int(parts[3])
                except ValueError:
                    pass
            return

        if line.startswith("PONG,"):
            for tok in line.split(",")[1:]:
                if "=" not in tok:
                    continue
                k, v = tok.split("=", 1)
                if k == "imu":
                    self.imu_online = (v == "1")
                elif k == "estop":
                    self.rp2040_estop = (v == "1")
                elif k == "tx":
                    self.rs485_tx = int(v)
                elif k == "rx":
                    self.rs485_rx = int(v)
            return

        if line.startswith("INFO,"):
            if "ESTOP_ON" in line:
                self.rp2040_estop = True
            elif "ESTOP_OFF" in line:
                self.rp2040_estop = False
            elif "BMI160_OK" in line or "BMI160_RECOVERED" in line:
                self.imu_online = True
            elif "IMU_OFFLINE" in line:
                self.imu_online = False
            return

        if line.startswith("R485,"):
            self.last_roboteq_rx = time.monotonic()
            self._parse_roboteq_ascii(line[5:].strip())
            return

        if line.startswith("IMU,"):
            self._parse_imu_line(line)
            return

    def _parse_roboteq_ascii(self, text: str):
        # Roboteq FBLG2360T ASCII reply format:
        #   C=<ch1>:<ch2>  (encoder counts)
        #   S=<ch1>:<ch2>  (motor RPM)
        #   V=<volts*10>   (battery voltage from ?V 2)
        #   A=<ch1>:<ch2>  (motor amps * 10)
        #   FF=<bitmask>   (fault flags)
        if "=" not in text:
            return
        key, val = text.split("=", 1)
        key = key.strip().upper()
        val = val.strip()

        try:
            if key == "C" and ":" in val:
                c1, c2 = [int(x) for x in val.split(":", 1)]
                self.left_enc = (c2 if self.left_ch == 2 else c1) * self.left_fb_sign
                self.right_enc = (c1 if self.right_ch == 1 else c2) * self.right_fb_sign
                if not self.enc_received:
                    self.prev_left_enc = self.left_enc
                    self.prev_right_enc = self.right_enc
                    self.enc_received = True
            elif key == "S" and ":" in val:
                s1, s2 = [float(x) for x in val.split(":", 1)]
                l_mot = (s2 if self.left_ch == 2 else s1) * self.left_fb_sign
                r_mot = (s1 if self.right_ch == 1 else s2) * self.right_fb_sign
                self.left_rpm = l_mot / self.gear_ratio
                self.right_rpm = r_mot / self.gear_ratio
            elif key == "V":
                parts = val.split(":")
                v_raw = float(parts[1] if len(parts) >= 2 else parts[0])
                self.battery_volts = v_raw / 10.0
            elif key == "A" and ":" in val:
                a1, a2 = [float(x) for x in val.split(":", 1)]
                self.left_amps = (a2 if self.left_ch == 2 else a1) / 10.0
                self.right_amps = (a1 if self.right_ch == 1 else a2) / 10.0
            elif key == "FF":
                self.fault_flags = int(val)
        except ValueError:
            pass

    def _parse_imu_line(self, line: str):
        payload = verify_checksum(line)
        if not payload:
            return
        parts = payload.split(",")
        if len(parts) < 9:
            return
        try:
            ax, ay, az = float(parts[2]), float(parts[3]), float(parts[4])
            gx, gy, gz = float(parts[5]), float(parts[6]), float(parts[7])
            temp_c = float(parts[8])
        except ValueError:
            return

        self.imu_online = True
        msg = Imu()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.imu_frame
        msg.orientation_covariance[0] = -1.0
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

        now_m = time.monotonic()
        if (now_m - self._last_imu_status_pub) >= 0.5:
            self._last_imu_status_pub = now_m
            st = String()
            st.data = json.dumps({
                "online": True,
                "port": self.active_port,
                "temp_c": round(temp_c, 1),
                "via": "rp2040_rs485_bridge",
            })
            self.imu_status_pub.publish(st)

    # ------------------------------------------------------------------
    # Control Loop (Kinematics -> Roboteq !G ch1/ch2 via RP2040 UART1 RS485)
    # ------------------------------------------------------------------
    def _control_loop(self):
        now = time.monotonic()
        connected = self._ensure_serial()

        # Enforce PLC timeout if require_plc_enable=true
        if self.require_plc_enable:
            if (now - self.plc_last_rx) > self.plc_timeout_s or not self.plc_allow:
                if self.enabled:
                    self.enabled = False
                    self._send_line("ESTOP")

        # Command timeout watchdog
        if (now - self.last_cmd_time) > self.cmd_timeout_s:
            vx = 0.0
            wz = 0.0
        else:
            vx = self.cmd_vx
            wz = self.cmd_wz

        if not self.enabled:
            vx = 0.0
            wz = 0.0

        # Differential drive inverse kinematics (same sign conventions as roboteq_canopen_node)
        v_left = vx - (wz * self.wheel_base * 0.5)
        v_right = vx + (wz * self.wheel_base * 0.5)

        wheel_circ = 2.0 * math.pi * self.wheel_radius
        left_wheel_rpm = (v_left / wheel_circ) * 60.0
        right_wheel_rpm = (v_right / wheel_circ) * 60.0

        left_motor_rpm = left_wheel_rpm * self.gear_ratio
        right_motor_rpm = right_wheel_rpm * self.gear_ratio

        left_go = int(round((left_motor_rpm / self.max_motor_rpm) * 1000.0)) * self.left_cmd_sign
        right_go = int(round((right_motor_rpm / self.max_motor_rpm) * 1000.0)) * self.right_cmd_sign

        left_go = clamp(left_go, -self.max_go_command, self.max_go_command)
        right_go = clamp(right_go, -self.max_go_command, self.max_go_command)
        self.left_go = left_go
        self.right_go = right_go

        # Map left/right GO commands to Roboteq Channel 1 & Channel 2
        ch1_go = right_go if self.right_ch == 1 else left_go
        ch2_go = left_go if self.left_ch == 2 else right_go

        if connected:
            if self.enabled:
                self._send_line(f"MOT,{ch1_go},{ch2_go}")
            # Periodic telemetry poll to Roboteq over RS485
            if (now - self.last_poll_time) >= (1.0 / max(1.0, self.poll_hz)):
                self.last_poll_time = now
                self._send_line("POLL")
            # Periodic heartbeat PING to RP2040
            if (now - self.last_ping_time) >= 2.0:
                self.last_ping_time = now
                self._send_line("PING")

        # Update Odometry (real Roboteq encoders if replies arriving, else open-loop bench fallback)
        dt = now - self.last_odom_time
        self.last_odom_time = now
        if dt <= 0.0 or dt > 1.0:
            dt = 1.0 / max(5.0, self.control_hz)

        roboteq_live = (now - self.last_roboteq_rx) < 1.5
        if roboteq_live:
            if self.enc_received and self.prev_left_enc is not None and self.prev_right_enc is not None:
                dl_cnt = self.left_enc - self.prev_left_enc
                dr_cnt = self.right_enc - self.prev_right_enc
                max_plausible = self.counts_per_wheel_rev * 0.5
                if abs(dl_cnt) > max_plausible or abs(dr_cnt) > max_plausible:
                    self.get_logger().warn(
                        f"[ODOM GUARD] Ignored implausible RS485 encoder jump (dl={dl_cnt}, dr={dr_cnt}); re-baselined."
                    )
                    self.odom_vx = 0.0
                    self.odom_wz = 0.0
                else:
                    dl = (dl_cnt / self.counts_per_wheel_rev) * wheel_circ
                    dr = (dr_cnt / self.counts_per_wheel_rev) * wheel_circ
                    ds = 0.5 * (dl + dr)
                    dth = (dr - dl) / self.wheel_base
                    self.odom_x += ds * math.cos(self.odom_yaw + 0.5 * dth)
                    self.odom_y += ds * math.sin(self.odom_yaw + 0.5 * dth)
                    self.odom_yaw = math.atan2(math.sin(self.odom_yaw + dth), math.cos(self.odom_yaw + dth))
                    self.odom_vx = ds / dt
                    self.odom_wz = dth / dt
            if self.enc_received:
                self.prev_left_enc = self.left_enc
                self.prev_right_enc = self.right_enc
        else:
            self.enc_received = False
            self.prev_left_enc = None
            self.prev_right_enc = None
            # Bench test fallback: integrate commanded velocity smoothly so UI reflects teleop
            self.left_rpm = left_wheel_rpm
            self.right_rpm = right_wheel_rpm
            ds = vx * dt
            dth = wz * dt
            self.odom_x += ds * math.cos(self.odom_yaw + 0.5 * dth)
            self.odom_y += ds * math.sin(self.odom_yaw + 0.5 * dth)
            self.odom_yaw = math.atan2(math.sin(self.odom_yaw + dth), math.cos(self.odom_yaw + dth))
            self.odom_vx = vx
            self.odom_wz = wz

        self._publish_odom()

    def _publish_odom(self):
        stamp = self.get_clock().now().to_msg()
        qz = math.sin(self.odom_yaw * 0.5)
        qw = math.cos(self.odom_yaw * 0.5)

        odom = Odometry()
        odom.header.stamp = stamp
        odom.header.frame_id = self.odom_frame
        odom.child_frame_id = self.base_frame
        odom.pose.pose.position.x = self.odom_x
        odom.pose.pose.position.y = self.odom_y
        odom.pose.pose.orientation.z = qz
        odom.pose.pose.orientation.w = qw
        odom.twist.twist.linear.x = self.odom_vx
        odom.twist.twist.angular.z = self.odom_wz
        self.odom_pub.publish(odom)

        if self.publish_tf:
            tf_msg = TransformStamped()
            tf_msg.header.stamp = stamp
            tf_msg.header.frame_id = self.odom_frame
            tf_msg.child_frame_id = self.base_frame
            tf_msg.transform.translation.x = self.odom_x
            tf_msg.transform.translation.y = self.odom_y
            tf_msg.transform.rotation.z = qz
            tf_msg.transform.rotation.w = qw
            self.tf_broadcaster.sendTransform(tf_msg)

    def _publish_status(self):
        now = time.monotonic()
        roboteq_live = (now - self.last_roboteq_rx) < 1.5
        fault_str = decode_fault_flags(self.fault_flags)
        if not self.online:
            fault_str = "RP2040_DISCONNECTED"
        elif self.rp2040_estop or not self.enabled:
            fault_str = "ESTOP"
        elif not roboteq_live:
            fault_str = "BENCH_TX_ONLY" if not self.require_plc_enable else "NO_RS485_REPLY"

        payload = {
            "driver": "rp2040_rs485_bridge",
            "transport": "RP2040_RS485_115200",
            "port": self.active_port or "searching",
            "online": self.online,
            "roboteq_rx_live": roboteq_live,
            "enabled": self.enabled,
            "require_plc_enable": self.require_plc_enable,
            "battery_volts": round(self.battery_volts, 1),
            "fault_flags": self.fault_flags,
            "fault_text": fault_str,
            "left_rpm": round(self.left_rpm, 1),
            "right_rpm": round(self.right_rpm, 1),
            "left_amps": round(self.left_amps, 2),
            "right_amps": round(self.right_amps, 2),
            "left_enc": self.left_enc,
            "right_enc": self.right_enc,
            "left_go": self.left_go,
            "right_go": self.right_go,
            "rs485_tx": self.rs485_tx,
            "rs485_rx": self.rs485_rx,
            "imu_online": self.imu_online,
        }
        msg = String()
        msg.data = json.dumps(payload)
        self.status_pub.publish(msg)

    def destroy_node(self):
        self._send_line("MOT,0,0")
        self._close_serial()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = Rp2040Rs485MotorNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
