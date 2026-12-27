#!/usr/bin/env bash
# Install permanent Fedora udev rule so CANable (gs_usb, 1d50:606f) ALWAYS
# auto-configures `can0 UP @ 250000 bps` on every USB plug-in / replug!
# Usage (run ONCE): sudo "/home/miraenk/Desktop/AMR-AGV-FMR TA POLMAN 2026/POLEBOT-AMR-V2/scripts/install_can0_autoup_udev.sh"
set -euo pipefail

if [ "$(id -u)" -ne 0 ]; then
  echo "Jalankan dengan sudo: sudo \"$0\""
  exit 1
fi

RULE_FILE="/etc/udev/rules.d/99-polebot-can0.rules"
cat > "${RULE_FILE}" <<'EOF'
# POLEBOT AMR V2 — Auto-configure SocketCAN can0 @ 250 kbps on USB CANable plug-in
ACTION=="add", SUBSYSTEM=="net", KERNEL=="can*", ATTRS{idVendor}=="1d50", ATTRS{idProduct}=="606f", RUN+="/usr/sbin/ip link set %k down", RUN+="/usr/sbin/ip link set %k type can bitrate 250000", RUN+="/usr/sbin/ip link set %k up"
EOF

udevadm control --reload-rules
udevadm trigger --subsystem-match=net --attr-match=type=280 || true

echo "[OK] Installed ${RULE_FILE}"
echo "Setiap kali USB CANable dicabut-colok di port mana pun, can0 otomatis UP @ 250 kbps!"
ip -br link show can0 2>&1 || true
