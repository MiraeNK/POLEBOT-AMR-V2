#!/usr/bin/env python3
"""
ROS 2 Driver Node for CUBEBATT LiFePO4 48V 100Ah Smart BMS (C48100GTS-303).
Detected hardware signature: JHB / 100Balance / Daly Smart Active-Balance BMS
  - BLE Service UUID: 0xFFF0 (Notify 0xFFF1, Write 0xFFF2)
  - RS-485 / UART:    9600 8N1 (supports 100Balance/JHB Modbus 0xD2 & Daly 0xA5)

Publishes (100% compatible with POLEBOT Safety Supervisor & Web Command Center):
  - /battery_state      (sensor_msgs/msg/BatteryState)
  - /battery/telemetry  (std_msgs/msg/String — JSON)
"""

import asyncio
import json
import os
import select
import struct
import termios
import threading
import time

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import BatteryState
from std_msgs.msg import String

try:
    from bleak import BleakClient, BleakScanner
    HAS_BLEAK = True
except ImportError:
    HAS_BLEAK = False


def modbus_crc16(data: bytes) -> int:
    crc = 0xFFFF
    for b in data:
        crc ^= b
        for _ in range(8):
            if crc & 0x0001:
                crc = (crc >> 1) ^ 0xA001
            else:
                crc >>= 1
    return crc


def build_jhb_read(reg_start: int, reg_count: int, addr: int = 0xD2) -> bytes:
    """100Balance / JHB Modbus-like read request (addr=0xD2, func=0x03)."""
    payload = struct.pack('>BBHH', addr, 0x03, reg_start, reg_count)
    return payload + struct.pack('<H', modbus_crc16(payload))


def build_daly_frame(cmd_id: int) -> bytes:
    """Classic Daly Smart BMS 13-byte request frame (0xA5 0x40 <cmd> 0x08 ...)."""
    body = bytes([0xA5, 0x40, cmd_id, 0x08, 0, 0, 0, 0, 0, 0, 0, 0])
    chk = sum(body) & 0xFF
    return body + bytes([chk])


def parse_daly_90(frame: bytes):
    """Parse Daly 0x90 (Pack Voltage, Current, SOC) 13-byte response."""
    if len(frame) < 13 or frame[0] != 0xA5 or frame[2] != 0x90:
        return None
    if (sum(frame[:12]) & 0xFF) != frame[12]:
        return None
    pack_v = struct.unpack('>H', frame[4:6])[0] * 0.1
    # Current offset 30000 -> 0.1 A (+charge / -discharge in Daly convention)
    current_a = (struct.unpack('>H', frame[8:10])[0] - 30000) * 0.1
    soc_pct = struct.unpack('>H', frame[10:12])[0] * 0.1
    return {'voltage': pack_v, 'current': current_a, 'soc_pct': max(0.0, min(100.0, soc_pct))}


def parse_jhb_status(frame: bytes):
    """Parse 100Balance/JHB 0xD2 0x03 status block if CRC matches."""
    if len(frame) < 7 or frame[0] != 0xD2 or frame[1] != 0x03:
        return None
    byte_len = frame[2]
    total = byte_len + 5
    if len(frame) < total:
        return None
    pkt = frame[:total]
    if modbus_crc16(pkt[:-2]) != struct.unpack('<H', pkt[-2:])[0]:
        return None
    regs = [struct.unpack('>H', pkt[3 + i : 5 + i])[0] for i in range(0, byte_len - 1, 2)]
    out = {}
    # Standard 100Balance register map (0x0000..0x003D):
    # regs[0..15]: cell voltages in mV (up to 32 cells in regs[0..31])
    # regs[40]: pack voltage (0.1V), regs[41]: current ((raw-30000)*0.1A), regs[42]: SOC (0.1%)
    if len(regs) >= 43:
        cells = [r * 0.001 for r in regs[:16] if 1500 <= r <= 4500]
        if cells:
            out['cell_voltages'] = cells
        out['voltage'] = regs[40] * 0.1
        out['current'] = (regs[41] - 30000) * 0.1
        out['soc_pct'] = max(0.0, min(100.0, regs[42] * 0.1))
        if len(regs) >= 35 and regs[32] > 0:
            out['temp_c'] = float(regs[32] - 40)
    return out if out else None


class CubebattBmsNode(Node):
    def __init__(self):
        super().__init__('cubebatt_bms_node')

        self.declare_parameter('transport', 'ble')  # "ble" or "rs485"
        self.declare_parameter('ble_address', '50:19:02:01:9F:42')
        self.declare_parameter('ble_name', 'C48100GTS-303')
        self.declare_parameter('ble_notify_uuid', '0000fff1-0000-1000-8000-00805f9b34fb')
        self.declare_parameter('ble_write_uuid', '0000fff2-0000-1000-8000-00805f9b34fb')
        self.declare_parameter('serial_port', '/dev/cubebatt_bms')
        self.declare_parameter('fallback_port', '/dev/ttyUSB0')
        self.declare_parameter('baudrate', 9600)
        self.declare_parameter('poll_hz', 0.5)
        self.declare_parameter('nominal_voltage', 51.2)
        self.declare_parameter('design_capacity_ah', 100.0)
        self.declare_parameter('warn_voltage', 49.6)
        self.declare_parameter('critical_voltage', 46.4)
        self.declare_parameter('frame_id', 'base_link')

        self.transport = str(self.get_parameter('transport').value).lower()
        self.ble_address = str(self.get_parameter('ble_address').value)
        self.ble_name = str(self.get_parameter('ble_name').value)
        self.ble_notify_uuid = str(self.get_parameter('ble_notify_uuid').value)
        self.ble_write_uuid = str(self.get_parameter('ble_write_uuid').value)
        self.serial_port = str(self.get_parameter('serial_port').value)
        self.fallback_port = str(self.get_parameter('fallback_port').value)
        self.poll_hz = max(0.2, float(self.get_parameter('poll_hz').value))
        self.nominal_voltage = float(self.get_parameter('nominal_voltage').value)
        self.design_capacity_ah = float(self.get_parameter('design_capacity_ah').value)
        self.warn_voltage = float(self.get_parameter('warn_voltage').value)
        self.critical_voltage = float(self.get_parameter('critical_voltage').value)
        self.frame_id = str(self.get_parameter('frame_id').value)

        self.batt_pub = self.create_publisher(BatteryState, '/battery_state', 10)
        self.tele_pub = self.create_publisher(String, '/battery/telemetry', 10)

        self._lock = threading.Lock()
        self._stop_evt = threading.Event()
        self._data = {
            'online': False,
            'voltage': 0.0,
            'current': 0.0,
            'soc_pct': 0.0,
            'temp_c': float('nan'),
            'cell_voltages': [],
            'protocol': 'unknown',
            'last_rx_monotonic': 0.0,
        }

        if self.transport == 'ble':
            if not HAS_BLEAK:
                self.get_logger().warn(
                    'Python package "bleak" is not installed; BLE BMS polling is inactive. '
                    'Install with "pip install bleak" or switch transport:=rs485.'
                )
            else:
                self._worker = threading.Thread(target=self._ble_thread_main, daemon=True)
                self._worker.start()
        else:
            self._worker = threading.Thread(target=self._rs485_thread_main, daemon=True)
            self._worker.start()

        self.create_timer(1.0 / self.poll_hz, self._publish_cb)
        self.get_logger().info(
            f'CUBEBATT LiFePO4 48V 100Ah BMS node started '
            f'(transport={self.transport}, ble={self.ble_address}/{self.ble_name}, '
            f'serial={self.serial_port})'
        )

    def destroy_node(self):
        self._stop_evt.set()
        super().destroy_node()

    def _update_data(self, parsed: dict, proto: str):
        with self._lock:
            self._data.update(parsed)
            self._data['online'] = True
            self._data['protocol'] = proto
            self._data['last_rx_monotonic'] = time.monotonic()

    def _ble_thread_main(self):
        asyncio.run(self._ble_loop())

    async def _ble_loop(self):
        rx_buf = bytearray()

        def on_notify(_sender, data: bytearray):
            rx_buf.extend(data)
            parsed = parse_jhb_status(bytes(rx_buf))
            if parsed:
                self._update_data(parsed, 'jhb_100balance_ble')
                rx_buf.clear()
                return
            if len(rx_buf) >= 13:
                for i in range(0, len(rx_buf) - 12):
                    if rx_buf[i] == 0xA5 and rx_buf[i + 2] == 0x90:
                        p90 = parse_daly_90(bytes(rx_buf[i : i + 13]))
                        if p90:
                            self._update_data(p90, 'daly_a5_ble')
                            rx_buf.clear()
                            return
            if len(rx_buf) > 512:
                rx_buf.clear()

        jhb_req = build_jhb_read(0x0000, 0x003E, addr=0xD2)
        daly_req = build_daly_frame(0x90)

        while not self._stop_evt.is_set():
            try:
                target = self.ble_address
                if not target:
                    dev = await BleakScanner.find_device_by_name(self.ble_name, timeout=5.0)
                    if not dev:
                        await asyncio.sleep(3.0)
                        continue
                    target = dev.address

                async with BleakClient(target, timeout=10.0) as client:
                    self.get_logger().info(f'Connected BLE to CUBEBATT BMS ({target})')
                    await client.start_notify(self.ble_notify_uuid, on_notify)
                    tick = 0
                    while client.is_connected and not self._stop_evt.is_set():
                        rx_buf.clear()
                        req = jhb_req if (tick % 2 == 0) else daly_req
                        await client.write_gatt_char(self.ble_write_uuid, req, response=False)
                        tick += 1
                        await asyncio.sleep(max(1.0, 1.0 / self.poll_hz))
            except Exception as exc:
                self.get_logger().warn(f'CUBEBATT BLE reconnect pending: {exc}')
                await asyncio.sleep(4.0)

    def _open_serial(self):
        for path in (self.serial_port, self.fallback_port):
            if path and os.path.exists(path):
                try:
                    fd = os.open(path, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
                    attrs = termios.tcgetattr(fd)
                    attrs[0] = 0
                    attrs[1] = 0
                    attrs[2] = termios.CS8 | termios.CREAD | termios.CLOCAL
                    attrs[3] = 0
                    attrs[4] = termios.B9600
                    attrs[5] = termios.B9600
                    termios.tcsetattr(fd, termios.TCSANOW, attrs)
                    return fd, path
                except OSError:
                    continue
        return None, None

    def _rs485_thread_main(self):
        fd = None
        jhb_req = build_jhb_read(0x0000, 0x003E, addr=0xD2)
        daly_req = build_daly_frame(0x90)
        tick = 0

        while not self._stop_evt.is_set():
            if fd is None:
                fd, active_path = self._open_serial()
                if fd is None:
                    time.sleep(3.0)
                    continue
                self.get_logger().info(f'Opened RS-485 CUBEBATT BMS on {active_path}')

            try:
                termios.tcflush(fd, termios.TCIFLUSH)
                os.write(fd, jhb_req if (tick % 2 == 0) else daly_req)
                tick += 1

                buf = bytearray()
                deadline = time.monotonic() + 0.5
                while time.monotonic() < deadline:
                    r, _, _ = select.select([fd], [], [], max(0.02, deadline - time.monotonic()))
                    if r:
                        chunk = os.read(fd, 256)
                        if chunk:
                            buf.extend(chunk)
                    elif buf:
                        break

                parsed = parse_jhb_status(bytes(buf))
                if parsed:
                    self._update_data(parsed, 'jhb_100balance_rs485')
                else:
                    p90 = parse_daly_90(bytes(buf))
                    if p90:
                        self._update_data(p90, 'daly_a5_rs485')
            except OSError:
                try:
                    os.close(fd)
                except OSError:
                    pass
                fd = None
            time.sleep(max(0.5, 1.0 / self.poll_hz))

        if fd is not None:
            try:
                os.close(fd)
            except OSError:
                pass

    def _publish_cb(self):
        now_m = time.monotonic()
        with self._lock:
            d = dict(self._data)
            cells = list(d['cell_voltages'])

        online = bool(d['online'] and (now_m - d['last_rx_monotonic']) < 10.0)
        voltage = float(d['voltage']) if online else 0.0
        current = float(d['current']) if online else 0.0
        soc_pct = float(d['soc_pct']) if online else 0.0
        temp_c = float(d['temp_c']) if online else float('nan')

        bs = BatteryState()
        bs.header.stamp = self.get_clock().now().to_msg()
        bs.header.frame_id = self.frame_id
        bs.voltage = voltage
        bs.current = current
        bs.percentage = soc_pct / 100.0
        bs.capacity = self.design_capacity_ah * (soc_pct / 100.0)
        bs.design_capacity = self.design_capacity_ah
        bs.temperature = temp_c
        bs.present = online
        bs.power_supply_technology = BatteryState.POWER_SUPPLY_TECHNOLOGY_LIFE
        bs.power_supply_status = (
            BatteryState.POWER_SUPPLY_STATUS_CHARGING
            if current > 0.2
            else (BatteryState.POWER_SUPPLY_STATUS_DISCHARGING if current < -0.2 else BatteryState.POWER_SUPPLY_STATUS_NOT_CHARGING)
        )
        bs.cell_voltage = cells
        self.batt_pub.publish(bs)

        state = 'OFFLINE'
        if online:
            if voltage <= self.critical_voltage:
                state = 'CRITICAL'
            elif voltage <= self.warn_voltage or soc_pct <= 15.0:
                state = 'LOW'
            else:
                state = 'OK'

        tele = {
            'online': online,
            'source': f'cubebatt_{self.transport}',
            'model': self.ble_name,
            'protocol': d['protocol'],
            'voltage': round(voltage, 2),
            'current': round(current, 2),
            'power': round(voltage * current, 1),
            'soc_pct': round(soc_pct, 1),
            'temp_c': None if (temp_c != temp_c) else round(temp_c, 1),
            'cell_count': len(cells),
            'cell_min_v': round(min(cells), 3) if cells else None,
            'cell_max_v': round(max(cells), 3) if cells else None,
            'cell_delta_mv': round((max(cells) - min(cells)) * 1000.0, 1) if cells else None,
            'state': state,
        }
        smsg = String()
        smsg.data = json.dumps(tele)
        self.tele_pub.publish(smsg)


def main(args=None):
    rclpy.init(args=args)
    node = CubebattBmsNode()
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
