#!/usr/bin/env bash
# Bring up SocketCAN interface on the Fedora host for LC_CANABLE_V1.1 -> Roboteq FBLG2360T.
# Usage: ./scripts/can0_up.sh [can0] [500000]
set -euo pipefail

IFACE="${1:-can0}"
BITRATE="${2:-250000}"

echo "[POLEBOT-AMR-V2 Host CAN] Loading SocketCAN kernel modules..."
sudo modprobe can can_raw gs_usb || true

echo "[POLEBOT-AMR-V2 Host CAN] Configuring ${IFACE} at ${BITRATE} bps (normal mode)..."
sudo ip link set "${IFACE}" down 2>/dev/null || true
sudo ip link set "${IFACE}" type can bitrate "${BITRATE}" listen-only off
sudo ip link set "${IFACE}" txqueuelen 1000
sudo ip link set "${IFACE}" up

ip -details link show "${IFACE}"
echo "[POLEBOT-AMR-V2 Host CAN] ${IFACE} is UP and ready for Roboteq FBLG2360T CANopen."
