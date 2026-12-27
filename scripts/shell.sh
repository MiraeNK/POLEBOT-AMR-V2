#!/usr/bin/env bash
# Enter the ROS 2 Jazzy Distrobox container with an isolated POLEBOT-AMR-V2 environment.
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
RC_FILE="${SCRIPT_DIR}/v2_bashrc"
CONTAINER_NAME="${POLEBOT_CONTAINER:-amr-polebot-gpu}"

DISTROBOX="${HOME}/.local/bin/distrobox"
[ -x "${DISTROBOX}" ] || DISTROBOX="$(command -v distrobox)"

# Ensure XWayland allows local container GUI apps (RViz2 / Gazebo)
if [ -n "${DISPLAY:-}" ] && command -v xhost >/dev/null 2>&1; then
  xhost +local: >/dev/null 2>&1 || true
fi

exec "${DISTROBOX}" enter "${CONTAINER_NAME}" -- bash --rcfile "${RC_FILE}" -i
