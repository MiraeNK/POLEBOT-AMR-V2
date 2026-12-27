#!/usr/bin/env bash
# POLEBOT AMR V2 — Launch 1:1 3D Ruang Kelas B206 Gazebo Harmonic Simulation + Nav2 + Web Dashboard
# Passes any extra ros2 launch arguments through (e.g., headless:=true launch_rviz:=false spawn_x:=1.0).
set -eo pipefail

WS_DIR="/home/miraenk/Desktop/AMR-AGV-FMR TA POLMAN 2026/POLEBOT-AMR-V2"
DISTROBOX="${HOME}/.local/bin/distrobox"
[ -x "${DISTROBOX}" ] || DISTROBOX="$(command -v distrobox)"

if [ -n "${DISPLAY:-}" ] && command -v xhost >/dev/null 2>&1; then
  xhost +local: >/dev/null 2>&1 || true
fi

EXTRA_ARGS=""
for arg in "$@"; do
  EXTRA_ARGS="${EXTRA_ARGS} $(printf '%q' "$arg")"
done

exec "${DISTROBOX}" enter amr-polebot-gpu -- bash -c "
  unset EGL_PLATFORM
  export GZ_IP=127.0.0.1
  export POLEBOT_SIM_MODE=1
  export POLEBOT_MAPS_DIR='${WS_DIR}/maps'
  export QT_QPA_PLATFORM=\${QT_QPA_PLATFORM:-xcb}
  export __NV_PRIME_RENDER_OFFLOAD=1
  export __GLX_VENDOR_LIBRARY_NAME=nvidia
  export __VK_LAYER_NV_optimus=NVIDIA_only
  source /opt/ros/jazzy/setup.bash
  source '${WS_DIR}/install/setup.bash'
  exec ros2 launch polebot_simulation sim_b206_nav.launch.py ${EXTRA_ARGS}
"
