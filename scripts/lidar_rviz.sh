#!/usr/bin/env bash
# Launch Autonics LSC-C25CT3-ET ROS 2 driver + RViz2 inside the amr-polebot-gpu container.
# Usage: ./scripts/lidar_rviz.sh [192.168.3.30]
set -euo pipefail

LIDAR_IP="${1:-192.168.3.30}"
WS_DIR="/home/miraenk/Desktop/AMR-AGV-FMR TA POLMAN 2026/POLEBOT-AMR-V2"
DISTROBOX="${HOME}/.local/bin/distrobox"
[ -x "${DISTROBOX}" ] || DISTROBOX="$(command -v distrobox)"

if [ -n "${DISPLAY:-}" ] && command -v xhost >/dev/null 2>&1; then
  xhost +local: >/dev/null 2>&1 || true
fi

exec "${DISTROBOX}" enter amr-polebot-gpu -- bash -c "
  set -e
  export QT_QPA_PLATFORM=\${QT_QPA_PLATFORM:-xcb}
  export __NV_PRIME_RENDER_OFFLOAD=1
  export __GLX_VENDOR_LIBRARY_NAME=nvidia
  export __VK_LAYER_NV_optimus=NVIDIA_only
  source /opt/ros/jazzy/setup.bash
  source '${WS_DIR}/install/setup.bash'
  exec ros2 launch lsc_ros2_driver lsc_ros2_driver_launch.py addr:=${LIDAR_IP} use_rviz:=true
"
