#!/usr/bin/env bash
# Configure static IP on Fedora Ethernet interface for Autonics LSC-C25CT3-ET LiDAR
# without affecting Wi-Fi default internet route, then verify ping & TCP port 8000.
# Usage: ./scripts/lidar_net_up.sh [enp3s0] [192.168.3.10/24] [192.168.3.30]
set -euo pipefail

IFACE="${1:-enp3s0}"
HOST_IP="${2:-192.168.3.10/24}"
LIDAR_IP="${3:-192.168.3.30}"
LIDAR_PORT="${4:-8000}"
CONN_NAME="polebot-lidar"

echo "[POLEBOT-AMR-V2 LiDAR] Configuring ${IFACE} -> ${HOST_IP} (never-default)..."
if nmcli -t -f NAME connection show | grep -qx "${CONN_NAME}"; then
  nmcli connection modify "${CONN_NAME}" \
    connection.interface-name "${IFACE}" \
    ipv4.method manual \
    ipv4.addresses "${HOST_IP}" \
    ipv4.never-default yes \
    ipv6.method ignore
else
  nmcli connection add type ethernet ifname "${IFACE}" con-name "${CONN_NAME}" \
    ipv4.method manual \
    ipv4.addresses "${HOST_IP}" \
    ipv4.never-default yes \
    ipv6.method ignore
fi

nmcli connection up "${CONN_NAME}"
ip -br addr show dev "${IFACE}"

echo "[POLEBOT-AMR-V2 LiDAR] Pinging ${LIDAR_IP}..."
if ping -c 3 -W 1 "${LIDAR_IP}"; then
  echo "[OK] Ping ke Autonics LSC (${LIDAR_IP}) berhasil!"
else
  echo "[WARN] Ping ke ${LIDAR_IP} gagal — cek IP LiDAR atau power 24V."
  exit 1
fi

echo "[POLEBOT-AMR-V2 LiDAR] Testing TCP port ${LIDAR_PORT}..."
python3 - "${LIDAR_IP}" "${LIDAR_PORT}" <<'PY'
import socket, sys
ip, port = sys.argv[1], int(sys.argv[2])
s = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
s.settimeout(2.0)
try:
    s.connect((ip, port))
    print(f"[OK] TCP {ip}:{port} TERBUKA! Autonics LSC siap dibaca ROS 2 (lsc_ros2_driver).")
finally:
    s.close()
PY
