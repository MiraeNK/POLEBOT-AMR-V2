#!/usr/bin/env python3
"""
Standalone CLI Diagnostic Monitor for Mitsubishi FX5U-32MR/DS via SLMP 3E Binary (MC Protocol).
Uses Secondary Port 5008 by default so it NEVER collides with the ROS 2 PLC bridge on port 5007!

Zero external dependencies (pure Python stdlib TCP socket).

Usage:
  python3 scripts/plc_slmp_monitor.py --once
  python3 scripts/plc_slmp_monitor.py --watch
  python3 scripts/plc_slmp_monitor.py --set-m10 1   # Trigger ROS software stop
  python3 scripts/plc_slmp_monitor.py --set-m10 0   # Release software stop permission
"""

import argparse
import socket
import struct
import sys
import time


DEVICE_CODES = {
    'D': (0xA8, 10),  # Data Register (decimal)
    'M': (0x90, 10),  # Internal Relay (decimal)
    'X': (0x9C, 8),   # Physical Input (octal on FX5U)
    'Y': (0x9D, 8),   # Physical Output (octal on FX5U)
}


class Slmp3EBinaryClient:
    """Pure-Python Mitsubishi MC Protocol / SLMP 3E Binary TCP client."""

    def __init__(self, host: str = '192.168.3.250', port: int = 5008, timeout: float = 0.25):
        self.host = host
        self.port = port
        self.timeout = timeout
        self.sock = None

    def connect(self):
        self.close()
        s = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        s.settimeout(self.timeout)
        s.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        s.connect((self.host, self.port))
        self.sock = s

    def close(self):
        if self.sock is not None:
            try:
                self.sock.close()
            except OSError:
                pass
            self.sock = None

    def _recv_exact(self, n: int) -> bytes:
        buf = bytearray()
        while len(buf) < n:
            chunk = self.sock.recv(n - len(buf))
            if not chunk:
                raise ConnectionError('SLMP socket closed by PLC')
            buf.extend(chunk)
        return bytes(buf)

    @staticmethod
    def _parse_device(dev: str):
        prefix = dev[0].upper()
        if prefix not in DEVICE_CODES:
            raise ValueError(f'Unsupported FX5U device: {dev}')
        code, base = DEVICE_CODES[prefix]
        addr = int(dev[1:], base)
        return code, addr

    def _transact(self, body: bytes) -> bytes:
        if self.sock is None:
            self.connect()
        # 3E Binary request header: Subheader 50 00, Net 00, PC FF, IO FF 03, Sta 00, Len, Timer
        timer = struct.pack('<H', 0x0008)  # 8 * 250ms = 2s PLC-side monitor timer
        payload = timer + body
        hdr = struct.pack('<HBBHBH', 0x0050, 0x00, 0xFF, 0x03FF, 0x00, len(payload))
        self.sock.sendall(hdr + payload)

        # 3E Binary response header: 9 bytes (Subheader 2 + Net 1 + PC 1 + IO 2 + Sta 1 + Len 2)
        rhdr = self._recv_exact(9)
        sub, _net, _pc, _io, _sta, rlen = struct.unpack('<HBBHBH', rhdr)
        if sub != 0x00D0:
            raise IOError(f'Invalid SLMP response subheader: 0x{sub:04X}')
        if rlen < 2:
            raise IOError(f'Short SLMP response length: {rlen}')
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
        if len(raw) < count * 2:
            raise IOError(f'Expected {count*2} word bytes, got {len(raw)}')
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
        expected_bytes = (count + 1) // 2
        if len(raw) < expected_bytes:
            raise IOError(f'Expected {expected_bytes} bit bytes, got {len(raw)}')
        bits = []
        for i in range(count):
            b = raw[i // 2]
            bit = (b >> 4) & 0x01 if (i % 2 == 0) else (b & 0x01)
            bits.append(bit)
        return bits

    def write_bits(self, head_device: str, values: list):
        code, addr = self._parse_device(head_device)
        count = len(values)
        packed = bytearray((count + 1) // 2)
        for i, v in enumerate(values):
            if v:
                if i % 2 == 0:
                    packed[i // 2] |= 0x10
                else:
                    packed[i // 2] |= 0x01
        body = struct.pack(
            '<HHBBBBH',
            0x1401, 0x0001,
            addr & 0xFF, (addr >> 8) & 0xFF, (addr >> 16) & 0xFF,
            code, count,
        ) + bytes(packed)
        self._transact(body)


def read_snapshot(plc: Slmp3EBinaryClient) -> dict:
    d0 = plc.read_words('D0', 1)[0]
    m100, m101 = plc.read_bits('M100', 2)
    m10 = plc.read_bits('M10', 1)[0]
    x1, x2 = plc.read_bits('X1', 2)
    y0, y1 = plc.read_bits('Y0', 2)
    return {
        'd0': d0, 'm100': m100, 'm101': m101, 'm10': m10,
        'x1': x1, 'x2': x2, 'y0': y0, 'y1': y1,
    }


def fmt_snapshot(s: dict) -> str:
    ts = time.strftime('%H:%M:%S')
    state = 'ENABLE (CAN ALLOW)' if (s['d0'] == 1 and s['m100'] == 1) else 'E-STOP (CAN SHUTDOWN)'
    return (
        f"[{ts}] X1(STOP)={s['x1']}  X2(START)={s['x2']} | "
        f"M10(ROS)={s['m10']}  M100={s['m100']}  M101={s['m101']}  D0={s['d0']} | "
        f"Y0={s['y0']}  Y1={s['y1']}  ==>  {state}"
    )


def main():
    ap = argparse.ArgumentParser(description='FX5U-32MR/DS SLMP 3E Binary Monitor')
    ap.add_argument('--ip', default='192.168.3.250')
    ap.add_argument('--port', type=int, default=5008, help='Default 5008 (secondary SLMP slot)')
    ap.add_argument('--once', action='store_true', help='Read one snapshot and exit')
    ap.add_argument('--watch', action='store_true', help='Continuously monitor at 10 Hz')
    ap.add_argument('--set-m10', type=int, choices=[0, 1], default=None, help='Write M10 soft-stop bit')
    args = ap.parse_args()

    plc = Slmp3EBinaryClient(args.ip, args.port, timeout=0.3)
    try:
        plc.connect()
        if args.set_m10 is not None:
            plc.write_bits('M10', [args.set_m10])
            print(f'Wrote M10 = {args.set_m10}')
            time.sleep(0.05)

        if args.watch and not args.once:
            last = None
            print(f'Monitoring FX5U SLMP {args.ip}:{args.port} (Ctrl+C to quit)...')
            while True:
                snap = read_snapshot(plc)
                if snap != last:
                    print(fmt_snapshot(snap), flush=True)
                    last = snap
                time.sleep(0.1)
        else:
            snap = read_snapshot(plc)
            print(fmt_snapshot(snap))
    except KeyboardInterrupt:
        pass
    finally:
        plc.close()


if __name__ == '__main__':
    main()
