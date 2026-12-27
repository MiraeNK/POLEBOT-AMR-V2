#!/usr/bin/env bash
# Fast, gs_usb-safe scan of common CANopen bitrates on can0.
# Usage: sudo ./scripts/can_scan.sh [can0]
set -euo pipefail

IFACE="${1:-can0}"
BITRATES=(250000 500000 125000 1000000 800000 100000)

if [ "$(id -u)" -ne 0 ]; then
  echo "Jalankan dengan sudo: sudo $0 ${IFACE}"
  exit 1
fi

modprobe can can_raw gs_usb 2>/dev/null || true

for BR in "${BITRATES[@]}"; do
  ip link set "${IFACE}" down 2>/dev/null || true
  sleep 0.1
  MODE="listen-only"
  if ! ip link set "${IFACE}" type can bitrate "${BR}" listen-only on 2>/dev/null; then
    MODE="normal"
    ip link set "${IFACE}" type can bitrate "${BR}"
  fi
  ip link set "${IFACE}" up

  python3 - "${IFACE}" "${BR}" "${MODE}" <<'PY'
import sys, socket, struct, select, time

iface, br, mode = sys.argv[1], sys.argv[2], sys.argv[3]
s = socket.socket(socket.AF_CAN, socket.SOCK_RAW, socket.CAN_RAW)
s.setsockopt(socket.SOL_CAN_RAW, socket.CAN_RAW_ERR_FILTER, 0x1FFFFFFF)
s.bind((iface,))

valid = []
err_cnt = 0
err_types = set()
end = time.time() + 0.6
while time.time() < end and err_cnt < 250 and len(valid) < 10:
    r, _, _ = select.select([s], [], [], max(0.02, end - time.time()))
    if r:
        data = s.recv(16)
        can_id, dlc, payload = struct.unpack("=IB3x8s", data)
        if can_id & 0x20000000:
            err_cnt += 1
            err_types.add((can_id & 0x1FFFFFFF, payload[2]))
        else:
            valid.append((can_id & 0x1FFFFFFF, dlc, payload[:dlc].hex(" ")))
s.close()

status = "OK (VALID FRAMES!)" if valid else ("QUIET (NO TRAFFIC)" if err_cnt == 0 else "ERRORS ONLY")
print(f"[{int(br):>7d} bps | {mode:11s}] {status:19s} | valid={len(valid):3d} | err={err_cnt:3d} | err_types={sorted(err_types)}")
for cid, dlc, hx in valid[:5]:
    print(f"    RX 0x{cid:03X} [{dlc}] {hx}")
PY

  ip link set "${IFACE}" down 2>/dev/null || true
done
# Restore normal (non-listen-only) mode when leaving interface down
ip link set "${IFACE}" type can listen-only off 2>/dev/null || true
