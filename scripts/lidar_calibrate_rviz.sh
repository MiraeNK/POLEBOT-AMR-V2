#!/usr/bin/env bash
# Standalone LiDAR Calibration View for POLEBOT-AMR-V2:
# Runs ONLY robot_state_publisher (URDF) + Autonics LSC (15 Hz, 270 deg) + RViz2.
set -euo pipefail

WS_DIR="/home/miraenk/Desktop/AMR-AGV-FMR TA POLMAN 2026/POLEBOT-AMR-V2"
DISTROBOX="${HOME}/.local/bin/distrobox"
[ -x "${DISTROBOX}" ] || DISTROBOX="$(command -v distrobox)"

if [ -n "${DISPLAY:-}" ] && command -v xhost >/dev/null 2>&1; then
  xhost +local: >/dev/null 2>&1 || true
fi

exec "${DISTROBOX}" enter amr-polebot-gpu -- bash -c "
  export QT_QPA_PLATFORM=\${QT_QPA_PLATFORM:-xcb}
  export __NV_PRIME_RENDER_OFFLOAD=1
  export __GLX_VENDOR_LIBRARY_NAME=nvidia
  export __VK_LAYER_NV_optimus=NVIDIA_only
  source /opt/ros/jazzy/setup.bash
  source '${WS_DIR}/install/setup.bash'
  ros2 launch polebot_description display.launch.py use_sim_time:=false use_gui:=false &
  PID_DESC=\$!
  trap 'kill -INT \$PID_DESC 2>/dev/null || true' EXIT INT TERM
  sleep 1
  exec ros2 launch polebot_sensors lidar.launch.py lidar_ip:=192.168.3.30 rviz:=true
"
