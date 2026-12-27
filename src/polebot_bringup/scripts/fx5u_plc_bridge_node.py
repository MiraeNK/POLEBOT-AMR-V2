#!/usr/bin/env python3
"""
Mitsubishi MELSEC iQ-F FX5U-32MR/DS SLMP 3E Binary (MC Protocol) ROS 2 Bridge Node.
Verified Hardware Contract (AMR-POLEBOT V2, 35-step MAIN ladder):
  - PLC IP / Port:  192.168.3.250 : 5007 (Primary SLMP 3E Binary TCP)
  - READ  D0:       1 = MOTOR ENABLE (CAN ALLOW), 0 = E-STOP ACTIVE (CAN SHUTDOWN)
  - READ  M100:     1 = MOTOR_EN latched ON
  - READ  M101:     1 = ESTOP_ACTIVE
  - READ  X1, X2:   Physical push buttons (X1 = STOP NO, X2 = START NO)
  - READ  Y0, Y1:   Output mirror (OUT 0 / OUT 1 -> future 24V STO1 / STO2)
  - WRITE M10:      1 = ROS 2 software/LiDAR stop (drops M100 & D0=0), 0 = allow X2 reset

Fail-Safe Rules:
  - Polls PLC at 25 Hz (configurable 20-50 Hz) with strict 0.2s socket timeout.
  - Whenever SLMP disconnects, times out, or D0 == 0 / M100 == 0:
      * /plc/motor_enable -> False
      * /plc/estop_active -> True
      * /cmd_vel_estop    -> Twist() zero (immediately blocks cmd_vel_safety_gate)
      * roboteq_canopen_node reacts by commanding 0 + CANopen SDO 0x200C:00 (!EX).
  - Pure Python stdlib (zero external dependencies; works natively in ROS 2 Jazzy container).
"""

import json
import socket
import struct
import time

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from std_msgs.msg import Bool, String


DEVICE_CODES = {
    'D': (0xA8, 10),
    'M': (0x90, 10),
    'X': (0x9C, 8),
    'Y': (0x9D, 8),
}


class Slmp3EBinaryClient:
    def __init__(self, host: str, port: int = 5007, timeout: float = 0.2):
        self.host = host
        self.port = port
        self.timeout = timeout
        self.sock = None

    def close(self):
        if self.sock is not None:
            try:
                self.sock.close()
            except OSError:
                pass
            self.sock = None

    def ensure_connected(self):
        if self.sock is not None:
            return
        s = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        s.settimeout(self.timeout)
        s.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        s.connect((self.host, self.port))
        self.sock = s

    def _recv_exact(self, n: int) -> bytes:
        buf = bytearray()
        while len(buf) < n:
            chunk = self.sock.recv(n - len(buf))
            if not chunk:
                raise ConnectionError('SLMP connection closed by PLC')
            buf.extend(chunk)
        return bytes(buf)

    @staticmethod
    def _parse_device(dev: str):
        prefix = dev[0].upper()
        code, base = DEVICE_CODES[prefix]
        return code, int(dev[1:], base)

    def _transact(self, body: bytes) -> bytes:
        self.ensure_connected()
        timer = struct.pack('<H', 0x0004)  # 4 * 250ms = 1.0s PLC-side timer
        payload = timer + body
        hdr = struct.pack('<HBBHBH', 0x0050, 0x00, 0xFF, 0x03FF, 0x00, len(payload))
        self.sock.sendall(hdr + payload)

        rhdr = self._recv_exact(9)
        sub, _net, _pc, _io, _sta, rlen = struct.unpack('<HBBHBH', rhdr)
        if sub != 0x00D0 or rlen < 2:
            raise IOError(f'Invalid SLMP frame (sub=0x{sub:04X}, len={rlen})')
        rbody = self._recv_exact(rlen)
        end_code = struct.unpack('<H', rbody[:2])[0]
        if end_code != 0x0000:
            raise IOError(f'SLMP PLC error end_code=0x{end_code:04X}')
        return rbody[2:]

    def read_words(self, head_device: str, count: int) -> list:
        code, addr = self._parse_device(head_device)
        body = struct.pack(
            '<HHBBBBH',
            0x0401, 0x0000,
            addr & 0xFF, (addr >> 8) & 0xFF, (addr >> 16) & 0xFF,
            code, count,
        )
        raw = self._transact(body)
        return [struct.unpack('<h', raw[2 * i : 2 * i + 2])[0] for i in range(count)]

    def read_bits(self, head_device: str, count: int) -> list:
        code, addr = self._parse_device(head_device)
        body = struct.pack(
            '<HHBBBBH',
            0x0401, 0x0001,
            addr & 0xFF, (addr >> 8) & 0xFF, (addr >> 16) & 0xFF,
            code, count,
        )
        raw = self._transact(body)
        return [
            ((raw[i // 2] >> 4) & 0x01) if (i % 2 == 0) else (raw[i // 2] & 0x01)
            for i in range(count)
        ]

    def write_bits(self, head_device: str, values: list):
        code, addr = self._parse_device(head_device)
        count = len(values)
        packed = bytearray((count + 1) // 2)
        for i, v in enumerate(values):
            if v:
                packed[i // 2] |= (0x10 if (i % 2 == 0) else 0x01)
        body = struct.pack(
            '<HHBBBBH',
            0x1401, 0x0001,
            addr & 0xFF, (addr >> 8) & 0xFF, (addr >> 16) & 0xFF,
            code, count,
        ) + bytes(packed)
        self._transact(body)


class Fx5uSlmpBridgeNode(Node):
    def __init__(self):
        super().__init__('fx5u_plc_bridge_node')

        self.declare_parameter('plc_ip', '192.168.3.250')
        self.declare_parameter('plc_port', 5007)
        self.declare_parameter('socket_timeout_s', 0.2)
        self.declare_parameter('poll_hz', 25.0)
        self.declare_parameter('reconnect_interval_s', 1.5)
        self.declare_parameter('mirror_safety_estop_to_m10', True)

        self.plc_ip = str(self.get_parameter('plc_ip').value)
        self.plc_port = int(self.get_parameter('plc_port').value)
        self.socket_timeout_s = float(self.get_parameter('socket_timeout_s').value)
        self.poll_hz = max(5.0, min(50.0, float(self.get_parameter('poll_hz').value)))
        self.reconnect_interval_s = float(self.get_parameter('reconnect_interval_s').value)
        self.mirror_safety_estop_to_m10 = bool(
            self.get_parameter('mirror_safety_estop_to_m10').value
        )

        self.client = Slmp3EBinaryClient(self.plc_ip, self.plc_port, self.socket_timeout_s)
        self.online = False
        self.last_connect_attempt = 0.0
        self.prev_motor_enable = None

        self.ros_soft_stop = False
        self.safety_estop = False
        self.last_written_m10 = None
        self.status_tick = 0

        # Subscribers
        self.create_subscription(Bool, '/ros/soft_stop', self._soft_stop_cb, 10)
        self.create_subscription(Bool, '/safety/estop', self._safety_estop_cb, 10)

        # Publishers (exact handoff contract + V2 compatibility)
        self.motor_enable_pub = self.create_publisher(Bool, '/plc/motor_enable', 10)
        self.estop_active_pub = self.create_publisher(Bool, '/plc/estop_active', 10)
        self.hw_estop_pub = self.create_publisher(Bool, '/plc/hw_estop', 10)
        self.status_pub = self.create_publisher(String, '/plc/status', 10)
        self.estop_cmd_pub = self.create_publisher(Twist, '/cmd_vel_estop', 10)

        self.create_timer(1.0 / self.poll_hz, self._poll_cb)

        self.get_logger().info(
            f'FX5U-32MR/DS SLMP 3E Binary Bridge started '
            f'({self.plc_ip}:{self.plc_port} @ {self.poll_hz:.1f} Hz, '
            f'timeout={self.socket_timeout_s:.2f}s)'
        )

    def _soft_stop_cb(self, msg: Bool):
        self.ros_soft_stop = bool(msg.data)

    def _safety_estop_cb(self, msg: Bool):
        if self.mirror_safety_estop_to_m10:
            self.safety_estop = bool(msg.data)

    def _desired_m10(self) -> int:
        return 1 if (self.ros_soft_stop or self.safety_estop) else 0

    def _publish_state(
        self,
        online: bool,
        motor_enable: bool,
        d0: int = 0,
        m100: int = 0,
        m101: int = 1,
        m10: int = 0,
        x1: int = 0,
        x2: int = 0,
        y0: int = 0,
        y1: int = 0,
        error_text: str = '',
    ):
        estop_active = not motor_enable
        edge = (self.prev_motor_enable != motor_enable)

        if edge:
            if motor_enable:
                self.get_logger().info(
                    f'[PLC STATE] ENABLE (CAN ALLOW) — D0={d0} M100={m100} Y0={y0} Y1={y1}'
                )
            else:
                reason = error_text if not online else f'D0={d0} M100={m100} X1={x1} M10={m10}'
                self.get_logger().warn(
                    f'[PLC STATE] E-STOP (CAN SHUTDOWN) — {reason}'
                )
            self.prev_motor_enable = motor_enable

        m_en = Bool()
        m_en.data = motor_enable
        self.motor_enable_pub.publish(m_en)

        e_act = Bool()
        e_act.data = estop_active
        self.estop_active_pub.publish(e_act)
        self.hw_estop_pub.publish(e_act)

        if estop_active:
            self.estop_cmd_pub.publish(Twist())

        # Publish rich JSON status immediately on state edge AND at ~5 Hz
        self.status_tick += 1
        if edge or (self.status_tick % max(1, int(self.poll_hz // 5))) == 0:
            payload = {
                'online': online,
                'plc': 'FX5U-32MR/DS',
                'protocol': 'SLMP_3E_BINARY',
                'ip': self.plc_ip,
                'port': self.plc_port,
                'motor_enable': motor_enable,
                'estop_active': estop_active,
                'state': 'ENABLE' if motor_enable else ('OFFLINE_ESTOP' if not online else 'ESTOP'),
                'd0': d0,
                'm100': m100,
                'm101': m101,
                'm10': m10,
                'x1_stop': x1,
                'x2_start': x2,
                'y0_sto1': y0,
                'y1_sto2': y1,
                'error': error_text,
            }
            sm = String()
            sm.data = json.dumps(payload)
            self.status_pub.publish(sm)

    def _poll_cb(self):
        now = time.monotonic()
        if not self.online and (now - self.last_connect_attempt) < self.reconnect_interval_s:
            self._publish_state(False, False, error_text='reconnecting')
            return

        self.last_connect_attempt = now
        try:
            # Write M10 on change (or first connect)
            want_m10 = self._desired_m10()
            if want_m10 != self.last_written_m10:
                self.client.write_bits('M10', [want_m10])
                self.last_written_m10 = want_m10

            # Read verified 35-step ladder devices
            d0 = self.client.read_words('D0', 1)[0]
            m100, m101 = self.client.read_bits('M100', 2)
            m10 = self.client.read_bits('M10', 1)[0]
            x1, x2 = self.client.read_bits('X1', 2)
            y0, y1 = self.client.read_bits('Y0', 2)

            if not self.online:
                self.get_logger().info(
                    f'Connected to Mitsubishi FX5U-32MR/DS SLMP ({self.plc_ip}:{self.plc_port})'
                )
            self.online = True

            motor_enable = (d0 == 1) and (m100 == 1)
            self._publish_state(True, motor_enable, d0, m100, m101, m10, x1, x2, y0, y1)
        except Exception as exc:
            self.client.close()
            self.online = False
            self.last_written_m10 = None
            self._publish_state(False, False, error_text=str(exc))


def main(args=None):
    rclpy.init(args=args)
    node = Fx5uSlmpBridgeNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.client.close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
