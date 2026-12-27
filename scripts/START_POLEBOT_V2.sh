#!/usr/bin/env bash
# ==============================================================================
# POLEBOT-AMR-V2 — One-Click System Terminal & Dashboard Launcher
# Launches inside Ptyxis terminal, brings up LAN + CAN0 (if plugged),
# starts Web Command Center V2 (:5050 / :9090 / :8000), and opens Dashboard.
# ==============================================================================
set -u

WS_DIR="/home/miraenk/Desktop/AMR-AGV-FMR TA POLMAN 2026/POLEBOT-AMR-V2"
SCRIPTS_DIR="${WS_DIR}/scripts"
DASHBOARD_LOCAL="http://127.0.0.1:5050/index.html"
TAILSCALE_IP="$(tailscale ip -4 2>/dev/null | head -n 1 || true)"
[ -n "${TAILSCALE_IP}" ] || TAILSCALE_IP="100.75.40.81"
DASHBOARD_MOBILE="http://${TAILSCALE_IP}:5050/index.html"

DISTROBOX="${HOME}/.local/bin/distrobox"
[ -x "${DISTROBOX}" ] || DISTROBOX="$(command -v distrobox)"

GREEN='\033[1;32m'
YELLOW='\033[1;33m'
CYAN='\033[1;36m'
RED='\033[1;31m'
NC='\033[0m'

clear
echo -e "${CYAN}================================================================${NC}"
echo -e "${CYAN}   POLEBOT AMR V2 — Industrial ROS 2 Jazzy Command Center       ${NC}"
echo -e "${CYAN}   Roboteq FBLG2360T | FX5U SLMP | Autonics LSC | NavDashboard  ${NC}"
echo -e "${CYAN}================================================================${NC}"
echo ""

# ── 1. Ensure PLC + LiDAR Ethernet Subnet (192.168.3.10/24) ───────────────────
echo -e "${CYAN}[1/4] Mengecek jaringan LAN PLC & LiDAR (192.168.3.0/24)...${NC}"
if ! ip -4 addr show 2>/dev/null | grep -q "192.168.3.10/"; then
  if nmcli -t -f NAME connection show 2>/dev/null | grep -qx "polebot-lidar"; then
    nmcli connection up polebot-lidar >/dev/null 2>&1 || true
  fi
fi

if ping -c 1 -W 1 192.168.3.250 >/dev/null 2>&1; then
  echo -e "  ${GREEN}[OK]${NC} PLC FX5U-32MR/DS (192.168.3.250) ONLINE"
else
  echo -e "  ${YELLOW}[WARN]${NC} PLC FX5U (192.168.3.250) belum merespon (cek kabel/power PLC)"
fi

if ping -c 1 -W 1 192.168.3.30 >/dev/null 2>&1; then
  echo -e "  ${GREEN}[OK]${NC} Autonics LiDAR LSC (192.168.3.30) ONLINE"
else
  echo -e "  ${YELLOW}[WARN]${NC} Autonics LiDAR (192.168.3.30) belum merespon (cek kabel/power LiDAR)"
fi

# ── 2. Check / Bring up SocketCAN can0 @ 250 kbps ─────────────────────────────
echo ""
echo -e "${CYAN}[2/4] Mengecek SocketCAN CANable (can0 @ 250000 bps)...${NC}"
if ip link show can0 >/dev/null 2>&1; then
  if ip -details link show can0 | grep -q "state UP"; then
    echo -e "  ${GREEN}[OK]${NC} can0 sudah UP"
  else
    echo -e "  ${YELLOW}[INFO]${NC} CANable terdeteksi (state DOWN). Mengaktifkan can0 @ 250 kbps..."
    echo -e "  ${YELLOW}(Masukkan password sudo Fedora untuk aktifkan can0)${NC}"
    if "${SCRIPTS_DIR}/can0_up.sh" can0 250000; then
      echo -e "  ${GREEN}[OK]${NC} can0 UP @ 250000 bps"
    else
      echo -e "  ${YELLOW}[WARN]${NC} can0 dilewati — bisa diaktifkan kapan saja lewat scripts/can0_up.sh"
    fi
  fi
else
  echo -e "  ${YELLOW}[INFO]${NC} CANable (can0) belum dicolok ke USB — lanjut membuka Dashboard."
fi

# ── 3. Clean up any stale Web Center processes on ports 5050/9090/8000 ────────
echo ""
echo -e "${CYAN}[3/4] Menyiapkan ROS 2 Jazzy Web Command Center V2...${NC}"
"${DISTROBOX}" enter amr-polebot-gpu -- bash -c "
  for p in \$(ps -eo pid,args | awk '/web_backend|rosbridge_websocket|rosapi_node|http\.server 8000/ && !/awk/ {print \$1}'); do
    kill -TERM \$p 2>/dev/null || true
  done
" >/dev/null 2>&1 || true
sleep 0.5

# ── 4. Auto-open Dashboard once port 5050 is ready ────────────────────────────
(
  for _ in $(seq 1 60); do
    if curl -fsS http://127.0.0.1:5050/api/status >/dev/null 2>&1; then
      sleep 0.4
      xdg-open "${DASHBOARD_LOCAL}" >/dev/null 2>&1 &
      exit 0
    fi
    sleep 0.5
  done
) &
OPEN_PID=$!

cleanup() {
  echo ""
  echo -e "${YELLOW}[POLEBOT V2] Menghentikan Web Command Center...${NC}"
  kill "${OPEN_PID}" 2>/dev/null || true
  if [ -n "${WEB_PID:-}" ]; then
    kill -INT "${WEB_PID}" 2>/dev/null || true
    wait "${WEB_PID}" 2>/dev/null || true
  fi
}
trap cleanup INT TERM EXIT

echo -e "${CYAN}[4/4] Menjalankan Dashboard & Rosbridge...${NC}"
echo -e "  ${GREEN}Laptop URL :${NC} ${DASHBOARD_LOCAL}"
echo -e "  ${GREEN}Mobile URL :${NC} ${DASHBOARD_MOBILE}  (Tailscale)"
echo -e "  ${GREEN}Login      :${NC} engineer / engineer123"
echo -e "  ${YELLOW}Tekan Ctrl+C di terminal ini untuk menghentikan sistem.${NC}"
echo -e "${CYAN}----------------------------------------------------------------${NC}"
echo ""

"${SCRIPTS_DIR}/start_web_center.sh" &
WEB_PID=$!
wait "${WEB_PID}"
EXIT_CODE=$?

if [ "${EXIT_CODE}" -ne 0 ] && [ "${EXIT_CODE}" -ne 130 ]; then
  echo ""
  echo -e "${RED}[ERROR] Web Command Center berhenti dengan kode ${EXIT_CODE}.${NC}"
  read -r -p "Tekan Enter untuk menutup terminal..."
fi
