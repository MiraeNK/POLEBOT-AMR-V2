#!/usr/bin/env python3
"""
Read-only CANopen SDO diagnostic probe for Roboteq FBLG2360T on SocketCAN.
Sends ONLY SDO Upload (read) requests — zero motion commands.
"""
import argparse
import select
import socket
import struct
import sys
import time


def sdo_upload(sock, node_id, index, subindex, timeout=0.4):
    tx_id = 0x600 + node_id
    rx_id = 0x580 + node_id

    # Drain stale frames
    while select.select([sock], [], [], 0)[0]:
        sock.recv(16)

    req = struct.pack("=IB3x8s", tx_id, 8, struct.pack("<BHB4s", 0x40, index, subindex, b"\x00\x00\x00\x00"))
    sock.send(req)

    deadline = time.time() + timeout
    while time.time() < deadline:
        r, _, _ = select.select([sock], [], [], max(0.01, deadline - time.time()))
        if not r:
            break
        raw = sock.recv(16)
        can_id, dlc, data = struct.unpack("=IB3x8s", raw)
        if (can_id & 0x1FFFFFFF) != rx_id or (can_id & 0x20000000):
            continue
        ccs = data[0]
        r_idx, r_sub = struct.unpack("<HB", data[1:4])
        if ccs == 0x80 and r_idx == index and r_sub == subindex:
            abort_code = struct.unpack("<I", data[4:8])[0]
            return None, f"ABORT 0x{abort_code:08X}"
        if (ccs & 0xE0) == 0x40 and r_idx == index and r_sub == subindex:
            expedited = bool(ccs & 0x02)
            size_ind = bool(ccs & 0x01)
            if expedited:
                n = (ccs >> 2) & 0x03 if size_ind else 0
                return data[4 : 8 - n], None
            # Segmented upload
            buf = bytearray()
            toggle = 0
            while True:
                seg_req = struct.pack("=IB3x8s", tx_id, 8, bytes([0x60 | (toggle << 4), 0, 0, 0, 0, 0, 0, 0]))
                sock.send(seg_req)
                s_deadline = time.time() + timeout
                got_seg = False
                while time.time() < s_deadline:
                    r2, _, _ = select.select([sock], [], [], max(0.01, s_deadline - time.time()))
                    if not r2:
                        break
                    raw2 = sock.recv(16)
                    cid2, _, d2 = struct.unpack("=IB3x8s", raw2)
                    if (cid2 & 0x1FFFFFFF) != rx_id or (cid2 & 0x20000000):
                        continue
                    scs = d2[0]
                    if scs == 0x80:
                        abort_code = struct.unpack("<I", d2[4:8])[0]
                        return None, f"SEG_ABORT 0x{abort_code:08X}"
                    if (scs & 0xE0) == 0x00:
                        n_unused = (scs >> 1) & 0x07
                        is_last = bool(scs & 0x01)
                        buf.extend(d2[1 : 8 - n_unused])
                        got_seg = True
                        toggle ^= 1
                        if is_last:
                            return bytes(buf), None
                        break
                if not got_seg:
                    return None, "SEG_TIMEOUT"
    return None, "TIMEOUT"


def fmt_val(raw, kind):
    if kind == "str":
        return raw.decode("ascii", errors="replace").rstrip("\x00")
    if kind == "u8" and len(raw) >= 1:
        return f"{raw[0]} (0x{raw[0]:02X})"
    if kind == "u16" and len(raw) >= 2:
        v = struct.unpack("<H", raw[:2])[0]
        return f"{v} (0x{v:04X})"
    if kind == "i16" and len(raw) >= 2:
        v = struct.unpack("<h", raw[:2])[0]
        return f"{v}"
    if kind == "u32" and len(raw) >= 4:
        v = struct.unpack("<I", raw[:4])[0]
        return f"{v} (0x{v:08X})"
    if kind == "i32" and len(raw) >= 4:
        v = struct.unpack("<i", raw[:4])[0]
        return f"{v}"
    return f"raw={raw.hex(' ')}"


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--iface", default="can0")
    ap.add_argument("--node", type=int, default=1)
    args = ap.parse_args()

    sock = socket.socket(socket.AF_CAN, socket.SOCK_RAW, socket.CAN_RAW)
    sock.setsockopt(socket.SOL_CAN_RAW, socket.CAN_RAW_ERR_FILTER, 0x1FFFFFFF)
    sock.bind((args.iface,))

    print(f"=== 1. PASSIVE LISTEN ON {args.iface} (1.5s) ===")
    seen = {}
    errs = 0
    t_end = time.time() + 1.5
    while time.time() < t_end:
        r, _, _ = select.select([sock], [], [], max(0.02, t_end - time.time()))
        if r:
            raw = sock.recv(16)
            cid, dlc, data = struct.unpack("=IB3x8s", raw)
            if cid & 0x20000000:
                errs += 1
            else:
                key = cid & 0x1FFFFFFF
                seen[key] = (seen.get(key, (0, ""))[0] + 1, data[:dlc].hex(" "))
    if seen:
        for cid in sorted(seen):
            cnt, last = seen[cid]
            print(f"  COB-ID 0x{cid:03X}: {cnt} frames (last: {last})")
    else:
        print("  (no passive frames during 1.5s — node may be Pre-Operational)")
    print(f"  CAN error frames: {errs}")

    probes = [
        ("CANopen Identity", [
            (0x1000, 0x00, "u32", "Device Type"),
            (0x1008, 0x00, "str", "Device Name"),
            (0x1009, 0x00, "str", "Hardware Version"),
            (0x100A, 0x00, "str", "Software Version"),
            (0x1017, 0x00, "u16", "Heartbeat Time (ms)"),
            (0x1018, 0x01, "u32", "Vendor ID"),
            (0x1018, 0x02, "u32", "Product Code"),
            (0x1018, 0x03, "u32", "Revision Number"),
            (0x1018, 0x04, "u32", "Serial Number"),
        ]),
        ("Roboteq Native Status & Sensors (Read-Only)", [
            (0x2111, 0x00, "u16", "Status Flags (?FS)"),
            (0x2112, 0x00, "u16", "Fault Flags (?FF)"),
            (0x2122, 0x01, "u16", "Runtime Status Ch1 (?FM 1)"),
            (0x2122, 0x02, "u16", "Runtime Status Ch2 (?FM 2)"),
            (0x210D, 0x01, "u16", "Internal Volts (0.1V)"),
            (0x210D, 0x02, "u16", "Battery Volts (0.1V)"),
            (0x210D, 0x03, "u16", "5V Output (mV)"),
            (0x210F, 0x01, "i16", "Temp MCU (C)"),
            (0x210F, 0x02, "i16", "Temp Ch1 (C)"),
            (0x2103, 0x01, "i16", "Encoder Speed Ch1 (?S 1)"),
            (0x2103, 0x02, "i16", "Encoder Speed Ch2 (?S 2)"),
            (0x2104, 0x01, "i32", "Abs Encoder Counter Ch1 (?C 1)"),
            (0x2104, 0x02, "i32", "Abs Encoder Counter Ch2 (?C 2)"),
            (0x2105, 0x01, "i32", "Abs Hall Counter Ch1 (?CB 1)"),
            (0x2105, 0x02, "i32", "Abs Hall Counter Ch2 (?CB 2)"),
            (0x2135, 0x01, "u16", "Hall Sensor State Ch1 (?HS 1)"),
            (0x2135, 0x02, "u16", "Hall Sensor State Ch2 (?HS 2)"),
        ]),
        ("CiA-402 (DS402) Probe", [
            (0x6041, 0x00, "u16", "DS402 Statusword Ch1"),
            (0x6061, 0x00, "u8",  "DS402 Mode Display Ch1"),
            (0x6841, 0x00, "u16", "DS402 Statusword Ch2"),
            (0x6861, 0x00, "u8",  "DS402 Mode Display Ch2"),
        ]),
    ]

    for section, items in probes:
        print(f"\n=== {section} ===")
        for idx, sub, kind, label in items:
            raw, err = sdo_upload(sock, args.node, idx, sub)
            if err:
                print(f"  0x{idx:04X}:{sub:02X} {label:32s} -> {err}")
            else:
                print(f"  0x{idx:04X}:{sub:02X} {label:32s} -> {fmt_val(raw, kind)}")

    print("\n=== PDO Configuration (TPDO1..4 & RPDO1..4) ===")
    for name, comm_base, map_base in [("TPDO", 0x1800, 0x1A00), ("RPDO", 0x1400, 0x1600)]:
        for i in range(4):
            cob, err = sdo_upload(sock, args.node, comm_base + i, 1)
            if err:
                print(f"  {name}{i+1}: {err}")
                continue
            cob_v = struct.unpack("<I", cob[:4])[0]
            tt, _ = sdo_upload(sock, args.node, comm_base + i, 2)
            et, _ = sdo_upload(sock, args.node, comm_base + i, 5)
            cnt_raw, _ = sdo_upload(sock, args.node, map_base + i, 0)
            n_map = cnt_raw[0] if cnt_raw else 0
            entries = []
            for m in range(1, n_map + 1):
                er, _ = sdo_upload(sock, args.node, map_base + i, m)
                if er and len(er) >= 4:
                    v = struct.unpack("<I", er[:4])[0]
                    entries.append(f"0x{(v>>16)&0xFFFF:04X}:{(v>>8)&0xFF:02X}({v&0xFF}b)")
            tt_s = tt[0] if tt else "?"
            et_s = struct.unpack("<H", et[:2])[0] if et and len(et) >= 2 else "?"
            disabled = "DISABLED" if (cob_v & 0x80000000) else "ENABLED"
            print(f"  {name}{i+1}: COB=0x{cob_v&0x7FF:03X} ({disabled}) type={tt_s} event={et_s}ms map=[{', '.join(entries)}]")

    sock.close()


if __name__ == "__main__":
    main()
