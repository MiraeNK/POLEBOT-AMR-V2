#!/usr/bin/env bash
# POLEBOT AMR V2 — One-Command Full Field-Test Session Capture (Gazebo / MuJoCo Ready)
# Usage: capture_field_session.sh [optional_label]
# Archives:
#   1. Continuous flight-recorder time-series (actuators, encoders, RPM, Amps, PLC, odom, AMCL, LiDAR, IMU)
#   2. Live instant telemetry & LiDAR snapshot (if ROS 2 stack is currently running)
#   3. SocketCAN can0 detailed statistics & error counters
#   4. All maps (.pgm/.yaml), tuned V2 configs (.yaml/.xml), and robot URDF/xacro
#   5. Dashboard mission_history & activity_log (JSONL + CSV)
#   6. Compressed ROS 2 node logs for today (~/.ros/log/)
set -euo pipefail

WS_DIR="/home/miraenk/Desktop/AMR-AGV-FMR TA POLMAN 2026/POLEBOT-AMR-V2"
DISTROBOX="${HOME}/.local/bin/distrobox"
[ -x "${DISTROBOX}" ] || DISTROBOX="$(command -v distrobox)"

TODAY="$(date +%Y-%m-%d)"
STAMP="$(date +%Y-%m-%d_%H%M%S)"
LABEL="${1:-FIELD_TEST}"
SAFE_LABEL="$(echo "${LABEL}" | tr ' /' '__' | tr -cd 'A-Za-z0-9_-')"
CAP_DIR="${WS_DIR}/test_captures/${STAMP}_${SAFE_LABEL}"

mkdir -p "${CAP_DIR}"/{flight_data,live_snapshot,maps,logs,configs,urdf,ros_logs,telemetry}

echo "================================================================"
echo "  POLEBOT AMR V2 — Capturing Full Field Test Data"
echo "  Output: ${CAP_DIR}"
echo "================================================================"

# 1. Host CAN bus & Web Backend status
ip -details -statistics link show can0 > "${CAP_DIR}/telemetry/can0_stats.txt" 2>&1 || true
curl -s --max-time 2 http://127.0.0.1:5050/api/status > "${CAP_DIR}/telemetry/web_api_status.json" 2>&1 || true

# 2. Copy continuous flight-recorder logs from today (if running or ran earlier today)
FLIGHT_SRC="${WS_DIR}/logs/flight_session_${TODAY}"
if [ -d "${FLIGHT_SRC}" ]; then
  cp -a "${FLIGHT_SRC}/"* "${CAP_DIR}/flight_data/" 2>/dev/null || true
  echo "[OK] Continuous flight data copied from ${FLIGHT_SRC}"
else
  echo "[INFO] No continuous flight_session_${TODAY} folder yet."
fi

# 3. Capture live ROS 2 sensor/actuator snapshot (4s) if ROS 2 is active
if curl -s --max-time 1 http://127.0.0.1:5050/api/status >/dev/null 2>&1 || pgrep -f "roboteq_canopen_node|rp2040_rs485_motor_node|autonics_lsc_lidar|bt_navigator" >/dev/null 2>&1; then
  echo "[INFO] Capturing 4s live ROS 2 sensor/actuator/TF snapshot..."
  "${DISTROBOX}" enter amr-polebot-gpu -- bash -lc "
    source /opt/ros/jazzy/setup.bash
    ros2 node list > '${CAP_DIR}/telemetry/ros2_nodes.txt' 2>&1 || true
    ros2 topic list -t > '${CAP_DIR}/telemetry/ros2_topics.txt' 2>&1 || true
    python3 '${WS_DIR}/scripts/record_flight_telemetry.py' --mode snapshot --duration 4.0 --out-dir '${CAP_DIR}/live_snapshot' 2>&1 || true
  "
else
  echo "[INFO] ROS 2 hardware stack not currently running; skipping live snapshot."
fi

# 4. Copy maps, dashboard history/activity logs (JSONL + CSV)
cp -a "${WS_DIR}/maps/"* "${CAP_DIR}/maps/" 2>/dev/null || true
for f in mission_history.jsonl activity_log.jsonl last_pose.json; do
  [ -f "${WS_DIR}/logs/${f}" ] && cp -a "${WS_DIR}/logs/${f}" "${CAP_DIR}/logs/" || true
done
curl -s --max-time 2 http://127.0.0.1:5050/api/history/missions/export.csv -o "${CAP_DIR}/logs/mission_history.csv" 2>/dev/null || true
curl -s --max-time 2 http://127.0.0.1:5050/api/history/logs/export.csv -o "${CAP_DIR}/logs/activity_log.csv" 2>/dev/null || true

# 5. Copy all tuned configs, behavior trees, and URDF for Gazebo/MuJoCo simulation
cp -a "${WS_DIR}/src/polebot_navigation/config/"*.yaml "${CAP_DIR}/configs/" 2>/dev/null || true
cp -a "${WS_DIR}/src/polebot_navigation/behavior_trees/"*.xml "${CAP_DIR}/configs/" 2>/dev/null || true
cp -a "${WS_DIR}/src/polebot_sensors/config/"*.yaml "${CAP_DIR}/configs/" 2>/dev/null || true
cp -a "${WS_DIR}/src/polebot_bringup/config/"*.yaml "${CAP_DIR}/configs/" 2>/dev/null || true
cp -a "${WS_DIR}/src/polebot_slam/config/"*.yaml "${CAP_DIR}/configs/" 2>/dev/null || true
cp -a "${WS_DIR}/src/polebot_description/urdf/"* "${CAP_DIR}/urdf/" 2>/dev/null || true
[ -f "${WS_DIR}/src/polebot_description/description/polebot_amr_description.sdf" ] && \
  cp -a "${WS_DIR}/src/polebot_description/description/polebot_amr_description.sdf" "${CAP_DIR}/urdf/" 2>/dev/null || true

# 6. Compress today's ROS 2 node logs (~/.ros/log/)
if [ -d "${HOME}/.ros/log" ]; then
  TODAY_LOGS="$(cd "${HOME}/.ros/log" && find . -maxdepth 1 -newermt "${TODAY} 00:00:00" -printf '%f\n' | grep -v '^\.$' || true)"
  if [ -n "${TODAY_LOGS}" ]; then
    (cd "${HOME}/.ros/log" && echo "${TODAY_LOGS}" | tar -czf "${CAP_DIR}/ros_logs/ros2_logs_${TODAY}.tar.gz" -T -) 2>/dev/null || true
  fi
fi

# 7. Generate quick CAPTURE_SUMMARY.md
FLIGHT_LINES=0
if compgen -G "${CAP_DIR}/flight_data/flight_timeseries*.jsonl" >/dev/null 2>&1; then
  FLIGHT_LINES="$(cat "${CAP_DIR}/flight_data/"flight_timeseries*.jsonl | wc -l)"
fi
SNAP_LINES=0
if compgen -G "${CAP_DIR}/live_snapshot/flight_timeseries*.jsonl" >/dev/null 2>&1; then
  SNAP_LINES="$(cat "${CAP_DIR}/live_snapshot/"flight_timeseries*.jsonl | wc -l)"
fi
MISSIONS_COUNT=0
[ -f "${CAP_DIR}/logs/mission_history.jsonl" ] && MISSIONS_COUNT="$(wc -l < "${CAP_DIR}/logs/mission_history.jsonl")"
ACTIVITY_COUNT=0
[ -f "${CAP_DIR}/logs/activity_log.jsonl" ] && ACTIVITY_COUNT="$(wc -l < "${CAP_DIR}/logs/activity_log.jsonl")"

cat > "${CAP_DIR}/CAPTURE_SUMMARY.md" <<EOF
# POLEBOT AMR V2 — Field Capture Summary (${STAMP})

- **Capture Directory:** \`${CAP_DIR}\`
- **Label:** \`${SAFE_LABEL}\`
- **Continuous Flight Recorder Rows (10 Hz):** \`${FLIGHT_LINES}\` rows (\`flight_data/flight_timeseries.jsonl\` + \`lidar_scans*.npz\`)
- **Live Snapshot Rows:** \`${SNAP_LINES}\` rows (\`live_snapshot/flight_timeseries.jsonl\` + \`lidar_scans.npz\`)
- **Mission History Records:** \`${MISSIONS_COUNT}\` (\`logs/mission_history.jsonl\` & \`.csv\`)
- **Activity Log Records:** \`${ACTIVITY_COUNT}\` (\`logs/activity_log.jsonl\` & \`.csv\`)
- **URDF & Configs Included:** \`urdf/\` & \`configs/\` (siap langsung dipakai di Gazebo / MuJoCo)
- **ROS 2 Logs:** \`ros_logs/ros2_logs_${TODAY}.tar.gz\`
EOF

echo "----------------------------------------------------------------"
echo "[DONE] Capture complete! Summary:"
cat "${CAP_DIR}/CAPTURE_SUMMARY.md"
echo "----------------------------------------------------------------"
