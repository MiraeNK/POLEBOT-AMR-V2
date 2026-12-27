#!/usr/bin/env bash
# Launch POLEBOT-AMR-V2 Unified Web Command Center (:5050 NavDashboard, :9090 rosbridge, :8000 teleop)
# Exports V2 maps dir and X11/NVIDIA env so SLAM/Nav2 RViz2 opens cleanly when started from mobile UI.
set -euo pipefail

WS_DIR="/home/miraenk/Desktop/AMR-AGV-FMR TA POLMAN 2026/POLEBOT-AMR-V2"
TODAY="$(date +%Y-%m-%d)"
DISTROBOX="${HOME}/.local/bin/distrobox"
[ -x "${DISTROBOX}" ] || DISTROBOX="$(command -v distrobox)"

if [ -n "${DISPLAY:-}" ] && command -v xhost >/dev/null 2>&1; then
  xhost +local: >/dev/null 2>&1 || true
fi

exec "${DISTROBOX}" enter amr-polebot-gpu -- bash -c "
  export POLEBOT_MAPS_DIR='${WS_DIR}/maps'
  export QT_QPA_PLATFORM=\${QT_QPA_PLATFORM:-xcb}
  export __NV_PRIME_RENDER_OFFLOAD=1
  export __GLX_VENDOR_LIBRARY_NAME=nvidia
  export __VK_LAYER_NV_optimus=NVIDIA_only
  source /opt/ros/jazzy/setup.bash
  source '${WS_DIR}/install/setup.bash'

  # Auto-start lightweight Black-Box Flight Recorder (10 Hz active / 1 Hz idle + 5 Hz LiDAR)
  FLIGHT_DIR='${WS_DIR}/logs/flight_session_${TODAY}'
  mkdir -p \"\${FLIGHT_DIR}\"
  python3 '${WS_DIR}/scripts/record_flight_telemetry.py' --mode continuous --out-dir \"\${FLIGHT_DIR}\" --logs-root '${WS_DIR}/logs' &
  REC_PID=\$!
  trap 'kill -INT \${REC_PID} 2>/dev/null || true; wait \${REC_PID} 2>/dev/null || true' EXIT INT TERM

  ros2 launch polebot_web_interface web_interface.launch.py
"
