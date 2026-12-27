#!/usr/bin/env bash
# Install ROS 2 dependencies for POLEBOT-AMR-V2 (run inside ROS 2 Jazzy container)
# Usage: ./setup_workspace.sh
set -euo pipefail

WS_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
cd "${WS_DIR}"

echo "========================================="
echo "  POLEBOT-AMR-V2 Setup Script (ROS 2 Jazzy)"
echo "========================================="

echo "[1/3] Updating apt package lists..."
sudo apt-get update

echo "[2/3] Updating rosdep..."
rosdep update

echo "[3/3] Installing ROS 2 dependencies from src/..."
rosdep install --from-paths src --ignore-src -r -y

echo "========================================="
echo "  Setup Complete!"
echo "  Build with: colcon build --symlink-install"
echo "========================================="
