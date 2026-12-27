#!/usr/bin/env python3
"""
Safe Keyboard Teleop Test for Roboteq FBLG2360T over Linux SocketCAN (CANopen).

SAFETY:
- LIFT BOTH WHEELS OFF THE GROUND before running!
- Dead-man watchdog: automatically sends 0,0 if no key is held for 0.35s.
- Default command starts at 100/1000 (10%), hard-capped at --max-cmd (default 300).
- Press SPACE to stop, 'x' for Roboteq E-Stop (!EX), 'r' to release (!MG), Ctrl+C to quit.
"""
import argparse
import select
import socket
import struct
import sys
import termios
import time
import tty


class RoboteqCAN:
    def __init__(self, iface: str, node_id: int):
        self.node_id = node_id
        self.tx_id = 0x600 + node_id
        self.rx_id = 0x580 + node_id
        self.sock = socket.socket(socket.AF_CAN, socket.SOCK_RAW, socket.CAN_RAW)
        self.sock.bind((iface,))

    def close(self):
        self.sock.close()

    def _drain(self):
        while select.select([self.sock], [], [], 0)[0]:
            self.sock.recv(16)

    def sdo_write(self, idx: int, sub: int, payload: bytes, timeout: float = 0.08):
        n = 4 - len(payload)
        ccs = 0x23 | (n << 2)
        padded = payload + b"\x00" * n
        self._drain()
        self.sock.send(
            struct.pack("=IB3x8s", self.tx_id, 8, struct.pack("<BHB4s", ccs, idx, sub, padded))
        )
        end = time.time() + timeout
        while time.time() < end:
            r, _, _ = select.select([self.sock], [], [], max(0.005, end - time.time()))
            if not r:
                break
            cid, _, d = struct.unpack("=IB3x8s", self.sock.recv(16))
            if (cid & 0x1FFFFFFF) == self.rx_id and not (cid & 0x20000000):
                r_idx, r_sub = struct.unpack("<HB", d[1:4])
                if r_idx == idx and r_sub == sub:
                    return d[0] == 0x60
        return False

    def sdo_read_int(self, idx: int, sub: int, signed: bool = True, timeout: float = 0.05):
        self._drain()
        self.sock.send(
            struct.pack("=IB3x8s", self.tx_id, 8, struct.pack("<BHB4s", 0x40, idx, sub, b"\0\0\0\0"))
        )
        end = time.time() + timeout
        while time.time() < end:
            r, _, _ = select.select([self.sock], [], [], max(0.005, end - time.time()))
            if not r:
                break
            cid, _, d = struct.unpack("=IB3x8s", self.sock.recv(16))
            if (cid & 0x1FFFFFFF) == self.rx_id and not (cid & 0x20000000):
                r_idx, r_sub = struct.unpack("<HB", d[1:4])
                if r_idx == idx and r_sub == sub:
                    if d[0] == 0x80:
                        return None
                    n = (d[0] >> 2) & 3 if (d[0] & 1) else 0
                    return int.from_bytes(d[4 : 8 - n], "little", signed=signed)
        return None

    def set_cmd(self, ch1: int, ch2: int):
        ok1 = self.sdo_write(0x2000, 1, struct.pack("<i", int(ch1)))
        ok2 = self.sdo_write(0x2000, 2, struct.pack("<i", int(ch2)))
        return ok1 and ok2

    def estop(self):
        self.set_cmd(0, 0)
        return self.sdo_write(0x200C, 0, struct.pack("<B", 1))

    def release_estop(self):
        return self.sdo_write(0x200D, 0, struct.pack("<B", 1))

    def read_telemetry(self):
        return {
            "enc1": self.sdo_read_int(0x2104, 1, True),
            "enc2": self.sdo_read_int(0x2104, 2, True),
            "rpm1": self.sdo_read_int(0x2103, 1, True),
            "rpm2": self.sdo_read_int(0x2103, 2, True),
            "amp1": self.sdo_read_int(0x2100, 1, True),
            "amp2": self.sdo_read_int(0x2100, 2, True),
            "bat": self.sdo_read_int(0x210D, 2, False),
            "ff": self.sdo_read_int(0x2112, 0, False),
            "fm1": self.sdo_read_int(0x2122, 1, False),
            "fm2": self.sdo_read_int(0x2122, 2, False),
        }


def main():
    ap = argparse.ArgumentParser(description="Safe Roboteq FBLG2360T CANopen Teleop Test")
    ap.add_argument("--iface", default="can0")
    ap.add_argument("--node", type=int, default=1)
    ap.add_argument("--cmd", type=int, default=30, help="Initial command magnitude (out of 1000)")
    ap.add_argument("--max-cmd", type=int, default=300, help="Hard safety cap (out of 1000)")
    ap.add_argument("--step", type=int, default=10, help="Speed adjustment step for +/-")
    ap.add_argument("--invert-ch1", action="store_true")
    ap.add_argument("--invert-ch2", action="store_true")
    ap.add_argument("--watchdog", type=float, default=0.35, help="Dead-man timeout in seconds")
    args = ap.parse_args()

    max_cmd = max(10, min(1000, abs(args.max_cmd)))
    step = max(1, min(100, abs(args.step)))
    level = max(10, min(max_cmd, abs(args.cmd)))
    s1 = -1 if args.invert_ch1 else 1
    s2 = -1 if args.invert_ch2 else 1

    can = RoboteqCAN(args.iface, args.node)
    can.set_cmd(0, 0)

    print("=========================================================================")
    print("  ROBOTEQ FBLG2360T SAFE TELEOP TEST (SocketCAN CANopen)")
    print("  PASTIKAN KEDUA RODA TERANGKAT (OFF THE GROUND) SEBELUM MENEKAN TOMBOL!")
    print("=========================================================================")
    print("  [w / s]  Maju / Mundur (tahan tombol; lepas = berhenti otomatis)")
    print("  [a / d]  Putar Kiri / Putar Kanan")
    print("  [1 / q]  Tes Motor Ch1 saja (+ / -)")
    print("  [2 / e]  Tes Motor Ch2 saja (+ / -)")
    print("  [i / o]  Toggle arah (invert) Ch1 / Ch2")
    print("  [+ / -]  Naik / turunkan level command (step %d, min 10, max %d)" % (step, max_cmd))
    print("  [SPACE]  STOP (0, 0)   |  [x] E-STOP (!EX)  |  [r] Release (!MG)")
    print("  [Ctrl+C / ESC] Keluar & paksa STOP (0, 0)")
    print("=========================================================================\n")

    fd = sys.stdin.fileno()
    old_settings = termios.tcgetattr(fd)
    cmd1, cmd2 = 0, 0
    last_key_time = 0.0
    last_send_time = 0.0
    last_telem_time = 0.0
    status_note = "READY"

    try:
        tty.setcbreak(fd)
        while True:
            now = time.time()
            r, _, _ = select.select([sys.stdin], [], [], 0.05)
            if r:
                ch = sys.stdin.read(1)
                if ch in ("\x03", "\x1b"):  # Ctrl+C or ESC
                    break
                elif ch == " ":
                    cmd1, cmd2 = 0, 0
                    last_key_time = 0.0
                    status_note = "STOP"
                elif ch == "w":
                    cmd1, cmd2 = s1 * level, s2 * level
                    last_key_time = now
                    status_note = "FWD"
                elif ch == "s":
                    cmd1, cmd2 = -s1 * level, -s2 * level
                    last_key_time = now
                    status_note = "REV"
                elif ch == "a":
                    cmd1, cmd2 = -s1 * level, s2 * level
                    last_key_time = now
                    status_note = "LEFT"
                elif ch == "d":
                    cmd1, cmd2 = s1 * level, -s2 * level
                    last_key_time = now
                    status_note = "RIGHT"
                elif ch == "1":
                    cmd1, cmd2 = s1 * level, 0
                    last_key_time = now
                    status_note = "CH1+"
                elif ch == "q":
                    cmd1, cmd2 = -s1 * level, 0
                    last_key_time = now
                    status_note = "CH1-"
                elif ch == "2":
                    cmd1, cmd2 = 0, s2 * level
                    last_key_time = now
                    status_note = "CH2+"
                elif ch == "e":
                    cmd1, cmd2 = 0, -s2 * level
                    last_key_time = now
                    status_note = "CH2-"
                elif ch in ("+", "="):
                    level = min(max_cmd, level + step)
                    status_note = f"LVL={level}"
                elif ch in ("-", "_"):
                    level = max(10, level - step)
                    status_note = f"LVL={level}"
                elif ch == "i":
                    s1 = -s1
                    status_note = f"INV_CH1={'ON' if s1 < 0 else 'OFF'}"
                elif ch == "o":
                    s2 = -s2
                    status_note = f"INV_CH2={'ON' if s2 < 0 else 'OFF'}"
                elif ch == "x":
                    cmd1, cmd2 = 0, 0
                    last_key_time = 0.0
                    can.estop()
                    status_note = "E-STOP(!EX)"
                elif ch == "r":
                    can.release_estop()
                    status_note = "RELEASE(!MG)"

            # Dead-man watchdog
            if (cmd1 != 0 or cmd2 != 0) and (now - last_key_time > args.watchdog):
                cmd1, cmd2 = 0, 0
                status_note = "IDLE(0,0)"

            # Send command at ~20 Hz
            if now - last_send_time >= 0.05:
                can.set_cmd(cmd1, cmd2)
                last_send_time = now

            # Poll telemetry at ~5 Hz
            if now - last_telem_time >= 0.20:
                t = can.read_telemetry()
                bat_v = f"{t['bat']/10.0:.1f}V" if t["bat"] is not None else "?"
                a1 = f"{t['amp1']/10.0:+.1f}A" if t["amp1"] is not None else "?"
                a2 = f"{t['amp2']/10.0:+.1f}A" if t["amp2"] is not None else "?"
                ff_s = f"0x{t['ff']:04X}" if t["ff"] is not None else "?"
                warn = " [FAULT!]" if (t["ff"] or 0) != 0 else ""
                line = (
                    f"\r[{status_note:12s}] lvl={level:3d} s=({s1:+d},{s2:+d}) "
                    f"CMD=({cmd1:+4d},{cmd2:+4d}) "
                    f"RPM=({str(t['rpm1']):>5s},{str(t['rpm2']):>5s}) "
                    f"ENC=({str(t['enc1']):>7s},{str(t['enc2']):>7s}) "
                    f"A=({a1},{a2}) BAT={bat_v} FF={ff_s}{warn}   "
                )
                sys.stdout.write(line)
                sys.stdout.flush()
                last_telem_time = now
    finally:
        termios.tcsetattr(fd, termios.TCSADRAIN, old_settings)
        can.set_cmd(0, 0)
        can.close()
        print("\n\nStopped safely (sent 0, 0 to Ch1 & Ch2).")


if __name__ == "__main__":
    main()
