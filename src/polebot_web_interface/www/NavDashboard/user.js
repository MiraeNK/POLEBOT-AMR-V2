// ═══════════════════════════════════════════════════════
//  POLEBOT AMR — Operator / User Navigation Interface
//  Focused Role: Set Initial Pose (/initialpose) & Nav2 Goal (/navigate_to_pose)
// ═══════════════════════════════════════════════════════

const ROSBRIDGE_HOST = window.location.hostname || 'localhost';
const ROSBRIDGE_PORT = 9090;

let ws = null;
let wsConnected = false;

// Map & ROS state
let mapInfo = null;         // { width, height, resolution, origin: { position: {x, y} } }
let mapImageCanvas = null;  // Offscreen canvas for OccupancyGrid
let globalCostmapInfo = null;
let globalCostmapCanvas = null;
let localCostmapInfo = null;
let localCostmapCanvas = null;
let showCostmap = true;
let robotPose = null;       // { x, y, yaw } in map frame
let odomPose = null;        // { x, y, yaw } in odom frame (for exact local_costmap transform)
let laserScan = null;       // sensor_msgs/msg/LaserScan
let globalPath = [];        // [{ x, y }, ...]
let robotLinearVel = 0;

// Operator interaction state
let operatorMode = 'view';  // 'view' | 'initial_pose' | 'goal' | 'waypoints'
let goalSubTab = 'single';  // 'single' | 'multi'
let opWaypoints = [];       // [{ x, y, yaw }, ...]
let followRobot = false;
let pendingInitPose = null; // { x, y, yaw }
let pendingGoalPose = null; // { x, y, yaw }
let activeGoalPose = null;  // { x, y, yaw }
let activeActionId = null;
let activeActionName = '/navigate_to_pose';
let requestCounter = 0;

// Dragging state (panning or arrow placement)
let isPointerDown = false;
let dragStartScreen = null;
let dragCurrentScreen = null;
let dragStartWorld = null;
let dragStartOffset = null;

// Viewport camera (pixels per meter + canvas center offset)
let cam = {
  scale: 35,     // px per meter
  offsetX: 0,    // screen X of world (0,0)
  offsetY: 0     // screen Y of world (0,0)
};
let hasAutoFitted = false;

const canvas = document.getElementById('nav-canvas');
const ctx = canvas.getContext('2d');
const stage = document.getElementById('canvas-stage');

// ── Session Display ───────────────────────────────────

(function initSessionInfo() {
  try {
    const s = JSON.parse(localStorage.getItem('polebot_auth_session') || '{}');
    if (s.displayName) {
      document.getElementById('user-display-name').textContent = s.displayName;
    }
  } catch (e) {}
})();

function logoutUser() {
  localStorage.removeItem('polebot_auth_session');
  window.location.href = '/login.html';
}

// ── Toast Helper ──────────────────────────────────────

let toastTimer = null;
function showToast(msg) {
  const el = document.getElementById('toast');
  el.textContent = msg;
  el.classList.add('show');
  if (toastTimer) clearTimeout(toastTimer);
  toastTimer = setTimeout(() => el.classList.remove('show'), 3200);
}

// ── ROSBridge WebSocket ───────────────────────────────

function connectROS() {
  const url = `${location.protocol === 'https:' ? 'wss' : 'ws'}://${ROSBRIDGE_HOST}:${ROSBRIDGE_PORT}`;
  ws = new WebSocket(url);

  ws.onopen = () => {
    wsConnected = true;
    const chip = document.getElementById('chip-ros');
    chip.classList.remove('disconnected');
    chip.classList.add('connected');
    document.getElementById('ros-status-text').textContent = 'Connected';

    // Subscribe to live ROS 2 topics
    sendROS({ op: 'subscribe', topic: '/map', type: 'nav_msgs/msg/OccupancyGrid', throttle_rate: 1000 });
    sendROS({ op: 'subscribe', topic: '/robot_pose_web', type: 'geometry_msgs/msg/PoseStamped', throttle_rate: 50 });
    sendROS({ op: 'subscribe', topic: '/amcl_pose', type: 'geometry_msgs/msg/PoseWithCovarianceStamped', throttle_rate: 100 });
    sendROS({ op: 'subscribe', topic: '/odom', type: 'nav_msgs/msg/Odometry', throttle_rate: 100 });
    sendROS({ op: 'subscribe', topic: '/scan', type: 'sensor_msgs/msg/LaserScan', throttle_rate: 150 });
    sendROS({ op: 'subscribe', topic: '/plan', type: 'nav_msgs/msg/Path', throttle_rate: 250 });
    sendROS({ op: 'subscribe', topic: '/global_costmap/costmap', type: 'nav_msgs/msg/OccupancyGrid', throttle_rate: 1000 });
    sendROS({ op: 'subscribe', topic: '/local_costmap/costmap', type: 'nav_msgs/msg/OccupancyGrid', throttle_rate: 400 });
    sendROS({ op: 'subscribe', topic: '/navigate_to_pose/_action/status', type: 'action_msgs/msg/GoalStatusArray', throttle_rate: 400 });
    sendROS({ op: 'subscribe', topic: '/follow_waypoints/_action/status', type: 'action_msgs/msg/GoalStatusArray', throttle_rate: 400 });

    // Advertise /initialpose for 2D Pose Estimate & /ros/soft_stop for PLC M10
    sendROS({ op: 'advertise', topic: '/initialpose', type: 'geometry_msgs/msg/PoseWithCovarianceStamped' });
    sendROS({ op: 'advertise', topic: '/ros/soft_stop', type: 'std_msgs/msg/Bool' });
    // Industrial V2 PLC FX5U & Roboteq FBLG2360T telemetry
    sendROS({ op: 'subscribe', topic: '/plc/status', type: 'std_msgs/msg/String', throttle_rate: 250 });
    sendROS({ op: 'subscribe', topic: '/polebot/roboteq_canopen_node/status', type: 'std_msgs/msg/String', throttle_rate: 300 });
    // Battery telemetry (CUBEBATT 48V BMS / PZEM-017)
    sendROS({ op: 'subscribe', topic: '/battery/telemetry', type: 'std_msgs/msg/String', throttle_rate: 500 });
    sendROS({ op: 'subscribe', topic: '/battery_state', type: 'sensor_msgs/msg/BatteryState', throttle_rate: 1000 });
  };

  ws.onclose = () => {
    wsConnected = false;
    const chip = document.getElementById('chip-ros');
    chip.classList.remove('connected');
    chip.classList.add('disconnected');
    document.getElementById('ros-status-text').textContent = 'Disconnected';
    setTimeout(connectROS, 2500);
  };

  ws.onmessage = (event) => {
    try {
      handleROSMessage(JSON.parse(event.data));
    } catch (e) {}
  };
}

function sendROS(obj) {
  if (ws && ws.readyState === WebSocket.OPEN) {
    ws.send(JSON.stringify(obj));
  }
}

function quatToYaw(q) {
  if (!q) return 0;
  return Math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z));
}

let gotRobotPoseWeb = false;

function handleROSMessage(msg) {
  if (msg.op === 'publish') {
    if (msg.topic === '/map') {
      onMapReceived(msg.msg);
    } else if (msg.topic === '/robot_pose_web') {
      gotRobotPoseWeb = true;
      const p = msg.msg.pose;
      updateRobotPose(p.position.x, p.position.y, quatToYaw(p.orientation));
    } else if (msg.topic === '/amcl_pose' && !gotRobotPoseWeb) {
      const p = msg.msg.pose.pose;
      updateRobotPose(p.position.x, p.position.y, quatToYaw(p.orientation));
    } else if (msg.topic === '/odom') {
      const op = msg.msg.pose && msg.msg.pose.pose;
      if (op) {
        odomPose = { x: op.position.x, y: op.position.y, yaw: quatToYaw(op.orientation) };
      }
      const tw = msg.msg.twist && msg.msg.twist.twist;
      if (tw) {
        robotLinearVel = Math.hypot(tw.linear.x || 0, tw.linear.y || 0);
        document.getElementById('robot-speed').textContent = `${robotLinearVel.toFixed(2)} m/s`;
      }
      if (!gotRobotPoseWeb && !robotPose && op) {
        updateRobotPose(op.position.x, op.position.y, quatToYaw(op.orientation));
      }
    } else if (msg.topic === '/scan') {
      laserScan = msg.msg;
    } else if (msg.topic === '/plan') {
      globalPath = (msg.msg.poses || []).map(ps => ({
        x: ps.pose.position.x,
        y: ps.pose.position.y
      }));
    } else if (msg.topic === '/global_costmap/costmap') {
      onCostmapReceived(msg.msg, false);
    } else if (msg.topic === '/local_costmap/costmap') {
      onCostmapReceived(msg.msg, true);
    } else if (msg.topic === '/navigate_to_pose/_action/status' || msg.topic === '/follow_waypoints/_action/status') {
      handleActionStatusArray(msg.msg);
    } else if (msg.topic === '/plc/status') {
      try {
        updateUserPlcStatus(JSON.parse(msg.msg.data));
      } catch (e) {}
    } else if (msg.topic === '/polebot/roboteq_canopen_node/status') {
      try {
        updateUserRoboteqStatus(JSON.parse(msg.msg.data));
      } catch (e) {}
    } else if (msg.topic === '/battery/telemetry') {
      try {
        updateUserBattery(JSON.parse(msg.msg.data));
      } catch (e) {}
    } else if (msg.topic === '/battery_state') {
      if (!window._gotUserBatteryJson) {
        updateUserBattery({
          online: msg.msg.present !== false,
          voltage: msg.msg.voltage || 0,
          current: Math.abs(msg.msg.current || 0),
          soc_pct: Math.round((msg.msg.percentage || 0) * 100),
          status: 'OK'
        });
      }
    }
  } else if (msg.op === 'action_feedback' && (msg.action === '/navigate_to_pose' || msg.action === '/follow_waypoints')) {
    const fb = msg.values || {};
    if (typeof fb.distance_remaining === 'number') {
      document.getElementById('nav-distance').textContent = `${fb.distance_remaining.toFixed(2)} m`;
    }
    if (fb.estimated_time_remaining) {
      const eta = (fb.estimated_time_remaining.sec || 0) + (fb.estimated_time_remaining.nanosec || 0) * 1e-9;
      document.getElementById('nav-eta').textContent = `${eta.toFixed(1)} s`;
    }
    const subTxt = (msg.action === '/follow_waypoints' && Number.isInteger(fb.current_waypoint))
      ? `Menjalankan rute multi-titik (menuju Titik #${fb.current_waypoint + 1} dari ${opWaypoints.length})...`
      : 'Robot sedang bergerak menuju titik goal...';
    setNavState('NAVIGATING', subTxt, 'state-navigating');
  } else if (msg.op === 'action_result' && (msg.action === '/navigate_to_pose' || msg.action === '/follow_waypoints')) {
    const finishedId = activeActionId;
    activeActionId = null;
    const btnC1 = document.getElementById('btn-cancel-goal');
    const btnC2 = document.getElementById('btn-cancel-waypoints');
    if (btnC1) btnC1.disabled = true;
    if (btnC2) btnC2.disabled = true;
    const status = msg.status;
    let finalStatus = 'ABORTED';
    if (status === 4) {
      finalStatus = 'SUCCEEDED';
      const okTxt = msg.action === '/follow_waypoints'
        ? 'Semua titik rute berhasil dicapai!'
        : 'Robot berhasil mencapai titik goal tujuan.';
      setNavState('SUCCEEDED', okTxt, 'state-succeeded');
      showToast(`✅ ${okTxt}`);
    } else if (status === 5) {
      finalStatus = 'CANCELED';
      setNavState('CANCELED', 'Navigasi dibatalkan oleh operator.', 'state-idle');
      showToast('⏹ Navigasi dibatalkan.');
    } else {
      setNavState('ABORTED', 'Navigasi dihentikan — periksa hambatan atau posisi awal.', 'state-failed');
    }
    if (finishedId) {
      recordMissionUpdate({ id: finishedId, status: finalStatus, notes: `Nav2 ${msg.action} status=${status}` });
    }
    updateButtons();
  }
}

function handleActionStatusArray(statusMsg) {
  const list = statusMsg.status_list || [];
  if (!list.length) return;
  const latest = list[list.length - 1];
  if (latest.status === 2) {
    setNavState('NAVIGATING', 'Nav2 aktif mengarahkan robot ke titik goal...', 'state-navigating');
    document.getElementById('btn-cancel-goal').disabled = false;
  } else if (latest.status === 4 && activeGoalPose) {
    setNavState('SUCCEEDED', 'Robot berhasil mencapai titik goal tujuan.', 'state-succeeded');
    document.getElementById('btn-cancel-goal').disabled = true;
    activeActionId = null;
  }
}

function updateRobotPose(x, y, yaw) {
  robotPose = { x, y, yaw };
  document.getElementById('pose-x').textContent = `${x.toFixed(2)} m`;
  document.getElementById('pose-y').textContent = `${y.toFixed(2)} m`;
  document.getElementById('pose-yaw').textContent = `${(yaw * 180 / Math.PI).toFixed(1)}°`;
  if (activeGoalPose) {
    const dist = Math.hypot(activeGoalPose.x - x, activeGoalPose.y - y);
    document.getElementById('nav-distance').textContent = `${dist.toFixed(2)} m`;
  }
}

function setNavState(label, subtitle, badgeClass) {
  const badge = document.getElementById('state-badge');
  badge.textContent = label;
  badge.className = `state-badge ${badgeClass}`;
  document.getElementById('nav-top-state').textContent = label;
  document.getElementById('nav-status-sub').textContent = subtitle;
}

function updateUserBattery(b) {
  const el = document.getElementById('battery-top-text');
  const chip = document.getElementById('chip-battery');
  if (!el || !b) return;
  if (b.pack_nominal_v !== undefined) window._gotUserBatteryJson = true;
  if (!b.online) {
    el.textContent = 'OFFLINE';
    el.style.color = '#94a3b8';
    return;
  }
  const soc = Math.round(Number(b.soc_pct || 0));
  const v = Number(b.voltage || 0);
  const a = Number(b.current || 0);
  el.textContent = `${soc}% · ${v.toFixed(1)}V`;
  if (b.status === 'CRITICAL' || b.low_alarm || soc < 15) {
    el.style.color = '#f87171';
  } else if (b.status === 'LOW' || soc < 30) {
    el.style.color = '#fbbf24';
  } else {
    el.style.color = '#4ade80';
  }
  if (chip) {
    chip.title = `PZEM-017 | ${v.toFixed(2)} V | ${a.toFixed(2)} A | ${Number(b.power_w || 0).toFixed(1)} W`;
  }
}

// ── OccupancyGrid Rendering ───────────────────────────

function onMapReceived(grid) {
  mapInfo = grid.info;
  const { width, height, resolution } = mapInfo;
  const data = grid.data;

  const off = document.createElement('canvas');
  off.width = width;
  off.height = height;
  const octx = off.getContext('2d');
  const img = octx.createImageData(width, height);
  const px = img.data;

  for (let y = 0; y < height; y++) {
    const srcRow = (height - 1 - y) * width;
    const dstRow = y * width;
    for (let x = 0; x < width; x++) {
      const val = data[srcRow + x];
      const i = (dstRow + x) * 4;
      if (val === -1) {
        // Unknown: deep slate
        px[i] = 15; px[i + 1] = 23; px[i + 2] = 42; px[i + 3] = 215;
      } else if (val >= 65) {
        // Occupied wall: bright cool slate/cyan border contrast
        px[i] = 56; px[i + 1] = 189; px[i + 2] = 248; px[i + 3] = 255;
      } else if (val === 0) {
        // Free space: clean light steel-white for clear readability
        px[i] = 226; px[i + 1] = 235; px[i + 2] = 245; px[i + 3] = 255;
      } else {
        const shade = Math.round(226 - (val / 100) * 160);
        px[i] = shade; px[i + 1] = shade + 6; px[i + 2] = shade + 14; px[i + 3] = 255;
      }
    }
  }
  octx.putImageData(img, 0, 0);
  mapImageCanvas = off;

  document.getElementById('stage-overlay').classList.add('hidden');
  document.getElementById('map-status-text').textContent = `${width}×${height} (${(resolution * 100).toFixed(0)} cm)`;

  if (!hasAutoFitted) {
    fitMapToCanvas();
    hasAutoFitted = true;
  }
}

// ── Coordinate Transforms ─────────────────────────────

function worldToScreen(wx, wy) {
  return {
    x: cam.offsetX + wx * cam.scale,
    y: cam.offsetY - wy * cam.scale
  };
}

function screenToWorld(sx, sy) {
  return {
    x: (sx - cam.offsetX) / cam.scale,
    y: (cam.offsetY - sy) / cam.scale
  };
}

function fitMapToCanvas() {
  if (!mapInfo) return;
  const wMeters = mapInfo.width * mapInfo.resolution;
  const hMeters = mapInfo.height * mapInfo.resolution;
  const ox = mapInfo.origin.position.x;
  const oy = mapInfo.origin.position.y;

  const pad = 48;
  const availW = Math.max(100, canvas.clientWidth - pad * 2);
  const availH = Math.max(100, canvas.clientHeight - pad * 2);

  cam.scale = Math.min(availW / wMeters, availH / hMeters);
  const cx = ox + wMeters / 2;
  const cy = oy + hMeters / 2;
  cam.offsetX = canvas.clientWidth / 2 - cx * cam.scale;
  cam.offsetY = canvas.clientHeight / 2 + cy * cam.scale;
}

function zoomCanvas(factor, centerX = canvas.clientWidth / 2, centerY = canvas.clientHeight / 2) {
  const before = screenToWorld(centerX, centerY);
  cam.scale = Math.max(8, Math.min(240, cam.scale * factor));
  cam.offsetX = centerX - before.x * cam.scale;
  cam.offsetY = centerY + before.y * cam.scale;
}

function toggleFollowRobot() {
  followRobot = !followRobot;
  document.getElementById('btn-follow').classList.toggle('active', followRobot);
}

// ── Operator Modes ────────────────────────────────────

function setOperatorMode(mode) {
  operatorMode = mode;
  document.getElementById('btn-mode-view')?.classList.toggle('active', mode === 'view');
  document.getElementById('btn-mode-init')?.classList.toggle('active', mode === 'initial_pose');
  document.getElementById('btn-mode-goal')?.classList.toggle('active', mode === 'goal');
  document.getElementById('btn-mode-waypoints')?.classList.toggle('active', mode === 'waypoints');
  stage.classList.toggle('mode-placement', mode !== 'view');

  if (mode === 'goal') setGoalSubTab('single', false);
  else if (mode === 'waypoints') setGoalSubTab('multi', false);

  const hint = document.getElementById('mode-hint');
  if (mode === 'initial_pose') {
    hint.innerHTML = 'Mode: <strong style="color:#34d399">Set Posisi Awal</strong> — Klik pada posisi robot lalu tarik searah hadap depan robot';
  } else if (mode === 'goal') {
    hint.innerHTML = 'Mode: <strong style="color:#38bdf8">1 Goal</strong> — Klik pada titik tujuan lalu tarik searah orientasi tiba robot';
  } else if (mode === 'waypoints') {
    hint.innerHTML = 'Mode: <strong style="color:#c084fc">Multi-Goal</strong> — Klik &amp; tarik beberapa titik berurutan di peta (1 → 2 → 3...)';
  } else {
    hint.innerHTML = 'Mode: <strong>Pan / Geser</strong> — Seret peta untuk menggeser, scroll untuk zoom';
  }
}

function setGoalSubTab(tab, switchMode = true) {
  goalSubTab = tab;
  document.getElementById('op-gsub-single')?.classList.toggle('active', tab === 'single');
  document.getElementById('op-gsub-multi')?.classList.toggle('active', tab === 'multi');
  const pSingle = document.getElementById('op-goal-single-pane');
  const pMulti = document.getElementById('op-goal-multi-pane');
  if (pSingle) pSingle.style.display = tab === 'single' ? 'block' : 'none';
  if (pMulti) pMulti.style.display = tab === 'multi' ? 'block' : 'none';
  if (switchMode) {
    if (tab === 'multi' && operatorMode === 'goal') setOperatorMode('waypoints');
    else if (tab === 'single' && operatorMode === 'waypoints') setOperatorMode('goal');
  }
  updateButtons();
}

function updateInitHeading(deg) {
  if (!pendingInitPose) return;
  pendingInitPose.yaw = (parseFloat(deg) || 0) * Math.PI / 180;
  refreshPosePreviews();
}

function updateGoalHeading(deg) {
  if (!pendingGoalPose) return;
  pendingGoalPose.yaw = (parseFloat(deg) || 0) * Math.PI / 180;
  refreshPosePreviews();
}

function refreshPosePreviews() {
  const initBox = document.getElementById('init-preview');
  const initText = document.getElementById('init-coord-text');
  if (pendingInitPose) {
    initBox.classList.add('ready-init');
    const deg = (pendingInitPose.yaw * 180 / Math.PI).toFixed(1);
    initText.textContent = `X: ${pendingInitPose.x.toFixed(2)} m  |  Y: ${pendingInitPose.y.toFixed(2)} m  |  Yaw: ${deg}°`;
    document.getElementById('init-yaw-input').value = deg;
  } else {
    initBox.classList.remove('ready-init');
    initText.textContent = 'Belum dipilih — gunakan alat "Set Posisi Awal" di peta';
  }

  const goalBox = document.getElementById('goal-preview');
  const goalText = document.getElementById('goal-coord-text');
  if (pendingGoalPose) {
    goalBox.classList.add('ready-goal');
    const deg = (pendingGoalPose.yaw * 180 / Math.PI).toFixed(1);
    goalText.textContent = `X: ${pendingGoalPose.x.toFixed(2)} m  |  Y: ${pendingGoalPose.y.toFixed(2)} m  |  Yaw: ${deg}°`;
    document.getElementById('goal-yaw-input').value = deg;
  } else {
    goalBox.classList.remove('ready-goal');
    goalText.textContent = 'Belum dipilih — gunakan alat "Tentukan Goal" di peta';
  }
  updateButtons();
}

function updateButtons() {
  const bInit = document.getElementById('btn-publish-init');
  const bGoal = document.getElementById('btn-send-goal');
  const bWp = document.getElementById('btn-send-waypoints');
  if (bInit) bInit.disabled = !(wsConnected && pendingInitPose);
  if (bGoal) bGoal.disabled = !(wsConnected && pendingGoalPose);
  if (bWp) {
    bWp.disabled = !(wsConnected && opWaypoints.length > 0);
    bWp.textContent = `🚀 Jalankan Rute (${opWaypoints.length} Titik)`;
  }
}

// ── ROS Commands: Initial Pose & Nav2 Goal ────────────

function publishInitialPose() {
  if (!wsConnected || !pendingInitPose) return;
  const { x, y, yaw } = pendingInitPose;
  sendROS({
    op: 'publish',
    topic: '/initialpose',
    msg: {
      header: { frame_id: 'map' },
      pose: {
        pose: {
          position: { x, y, z: 0.0 },
          orientation: { x: 0.0, y: 0.0, z: Math.sin(yaw / 2), w: Math.cos(yaw / 2) }
        },
        covariance: [
          0.25, 0, 0, 0, 0, 0,
          0, 0.25, 0, 0, 0, 0,
          0, 0, 0, 0, 0, 0,
          0, 0, 0, 0, 0, 0,
          0, 0, 0, 0, 0, 0,
          0, 0, 0, 0, 0, 0.068
        ]
      }
    }
  });
  showToast(`📍 Posisi awal ditetapkan di (${x.toFixed(2)}, ${y.toFixed(2)})`);
  setNavState('LOCALIZED', 'Posisi awal (2D Pose Estimate) telah dikirim ke AMCL.', 'state-succeeded');
  recordActivityLog('NAVIGATION', 'Set Posisi Awal (/initialpose)', `X=${x.toFixed(2)}m Y=${y.toFixed(2)}m Yaw=${(yaw * 180 / Math.PI).toFixed(1)}°`);
  setOperatorMode('view');
}

function sendNavigationGoal() {
  if (!wsConnected || !pendingGoalPose) return;
  const { x, y, yaw } = pendingGoalPose;
  activeActionId = `op-nav-${Date.now()}-${++requestCounter}`;
  activeActionName = '/navigate_to_pose';
  activeGoalPose = { ...pendingGoalPose };
  const startDist = robotPose ? Math.hypot(x - robotPose.x, y - robotPose.y) : null;

  sendROS({
    op: 'send_action_goal',
    id: activeActionId,
    action: '/navigate_to_pose',
    action_type: 'nav2_msgs/action/NavigateToPose',
    feedback: true,
    args: {
      pose: {
        header: { frame_id: 'map' },
        pose: {
          position: { x, y, z: 0.0 },
          orientation: { x: 0.0, y: 0.0, z: Math.sin(yaw / 2), w: Math.cos(yaw / 2) }
        }
      },
      behavior_tree: ''
    }
  });

  const selMap = document.getElementById('op-map-select')?.value || '';
  recordMissionUpdate({
    id: activeActionId,
    role: 'operator',
    username: _getOperatorUsername(),
    map_name: selMap || window._opActiveMap || '-',
    mission_type: 'single_goal',
    target_x: Number(x.toFixed(3)),
    target_y: Number(y.toFixed(3)),
    target_yaw_deg: Number((yaw * 180 / Math.PI).toFixed(1)),
    distance_m: startDist !== null ? Number(startDist.toFixed(2)) : null,
    status: 'STARTED',
    notes: 'Dikirim dari Operator Mode'
  });

  setNavState('NAVIGATING', `Mengirim robot ke target (${x.toFixed(2)} m, ${y.toFixed(2)} m)...`, 'state-navigating');
  document.getElementById('btn-cancel-goal').disabled = false;
  showToast(`🚀 Goal navigasi dikirim ke (${x.toFixed(2)}, ${y.toFixed(2)})`);
  setOperatorMode('view');
}

function cancelNavigationGoal() {
  if (!wsConnected || !activeActionId) return;
  const cancelId = activeActionId;
  sendROS({
    op: 'cancel_action_goal',
    id: cancelId,
    action: activeActionName || '/navigate_to_pose'
  });
  recordMissionUpdate({ id: cancelId, status: 'CANCELED', notes: 'Dibatalkan oleh Operator' });
  setNavState('CANCELING', 'Membatalkan navigasi robot...', 'state-idle');
}

// ── Mouse / Pointer Interaction ───────────────────────

function getLocalPos(e) {
  const rect = canvas.getBoundingClientRect();
  return { x: e.clientX - rect.left, y: e.clientY - rect.top };
}

canvas.addEventListener('mousedown', (e) => {
  if (e.button !== 0) return;
  const pt = getLocalPos(e);
  isPointerDown = true;
  dragStartScreen = pt;
  dragCurrentScreen = pt;
  dragStartWorld = screenToWorld(pt.x, pt.y);
  dragStartOffset = { x: cam.offsetX, y: cam.offsetY };
  if (operatorMode === 'view') {
    followRobot = false;
    document.getElementById('btn-follow').classList.remove('active');
  }
});

canvas.addEventListener('mousemove', (e) => {
  const pt = getLocalPos(e);
  const w = screenToWorld(pt.x, pt.y);
  document.getElementById('cursor-coords').textContent = `Kursor Peta: X ${w.x.toFixed(2)} m, Y ${w.y.toFixed(2)} m`;

  if (!isPointerDown) return;
  dragCurrentScreen = pt;

  if (operatorMode === 'view') {
    cam.offsetX = dragStartOffset.x + (pt.x - dragStartScreen.x);
    cam.offsetY = dragStartOffset.y + (pt.y - dragStartScreen.y);
  }
});

window.addEventListener('mouseup', () => {
  if (!isPointerDown) return;
  isPointerDown = false;

  if (operatorMode === 'initial_pose' || operatorMode === 'goal' || operatorMode === 'waypoints') {
    const startW = dragStartWorld;
    const endW = screenToWorld(dragCurrentScreen.x, dragCurrentScreen.y);
    const dx = endW.x - startW.x;
    const dy = endW.y - startW.y;
    const yaw = Math.hypot(dx, dy) > 0.08 ? Math.atan2(dy, dx) : 0;

    if (operatorMode === 'initial_pose') {
      pendingInitPose = { x: startW.x, y: startW.y, yaw };
      showToast('Posisi awal dipilih — klik "Tetapkan Posisi Awal" untuk mengirim.');
      refreshPosePreviews();
      setOperatorMode('view');
    } else if (operatorMode === 'goal') {
      pendingGoalPose = { x: startW.x, y: startW.y, yaw };
      showToast('Goal tujuan dipilih — klik "Kirim Goal" untuk memulai navigasi.');
      refreshPosePreviews();
      setOperatorMode('view');
    } else if (operatorMode === 'waypoints') {
      opWaypoints.push({ x: startW.x, y: startW.y, yaw });
      renderOperatorWaypoints();
      updateButtons();
      showToast(`🗺️ Titik #${opWaypoints.length} ditambahkan (${startW.x.toFixed(2)}, ${startW.y.toFixed(2)})`);
    }
  }
});

canvas.addEventListener('wheel', (e) => {
  e.preventDefault();
  const pt = getLocalPos(e);
  const factor = e.deltaY < 0 ? 1.15 : 1 / 1.15;
  zoomCanvas(factor, pt.x, pt.y);
}, { passive: false });

// ── Canvas Render Loop ────────────────────────────────

function resizeCanvas() {
  const dpr = window.devicePixelRatio || 1;
  const w = stage.clientWidth;
  const h = stage.clientHeight;
  if (canvas.width !== Math.round(w * dpr) || canvas.height !== Math.round(h * dpr)) {
    canvas.width = Math.round(w * dpr);
    canvas.height = Math.round(h * dpr);
    ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
  }
}

function drawArrow(wx, wy, yaw, color, label, radiusPx = 11) {
  const p = worldToScreen(wx, wy);
  const len = Math.max(26, Math.min(54, cam.scale * 0.75));
  const ex = p.x + Math.cos(yaw) * len;
  const ey = p.y - Math.sin(yaw) * len;

  ctx.save();
  // Outer glow ring
  ctx.beginPath();
  ctx.arc(p.x, p.y, radiusPx, 0, Math.PI * 2);
  ctx.fillStyle = color + '33';
  ctx.fill();
  ctx.lineWidth = 2.5;
  ctx.strokeStyle = color;
  ctx.stroke();

  // Heading shaft
  ctx.beginPath();
  ctx.moveTo(p.x, p.y);
  ctx.lineTo(ex, ey);
  ctx.lineWidth = 3.5;
  ctx.strokeStyle = color;
  ctx.stroke();

  // Arrow head
  const headLen = 10;
  const a1 = yaw + Math.PI * 0.82;
  const a2 = yaw - Math.PI * 0.82;
  ctx.beginPath();
  ctx.moveTo(ex, ey);
  ctx.lineTo(ex + Math.cos(a1) * headLen, ey - Math.sin(a1) * headLen);
  ctx.lineTo(ex + Math.cos(a2) * headLen, ey - Math.sin(a2) * headLen);
  ctx.closePath();
  ctx.fillStyle = color;
  ctx.fill();

  // Floating tag
  if (label) {
    ctx.font = '700 11px Inter, sans-serif';
    const tw = ctx.measureText(label).width + 14;
    const tx = p.x - tw / 2;
    const ty = p.y - radiusPx - 24;
    ctx.fillStyle = 'rgba(2, 6, 23, 0.88)';
    ctx.strokeStyle = color;
    ctx.lineWidth = 1.2;
    ctx.beginPath();
    ctx.roundRect(tx, ty, tw, 20, 6);
    ctx.fill();
    ctx.stroke();
    ctx.fillStyle = '#f8fafc';
    ctx.textAlign = 'center';
    ctx.textBaseline = 'middle';
    ctx.fillText(label, p.x, ty + 10);
  }
  ctx.restore();
}

function drawRobot() {
  if (!robotPose) return;
  const p = worldToScreen(robotPose.x, robotPose.y);
  const wPx = Math.max(18, 0.56 * cam.scale);
  const hPx = Math.max(14, 0.44 * cam.scale);

  ctx.save();
  ctx.translate(p.x, p.y);
  ctx.rotate(-robotPose.yaw);

  // Soft cyan glow
  ctx.shadowColor = 'rgba(56, 189, 248, 0.7)';
  ctx.shadowBlur = 14;

  // AMR Chassis rectangle
  ctx.fillStyle = '#0ea5e9';
  ctx.strokeStyle = '#e0f2fe';
  ctx.lineWidth = 2;
  ctx.beginPath();
  ctx.roundRect(-wPx / 2, -hPx / 2, wPx, hPx, 5);
  ctx.fill();
  ctx.stroke();

  // Front direction triangle
  ctx.shadowBlur = 0;
  ctx.fillStyle = '#ffffff';
  ctx.beginPath();
  ctx.moveTo(wPx / 2 - 3, 0);
  ctx.lineTo(wPx / 2 - 11, -5);
  ctx.lineTo(wPx / 2 - 11, 5);
  ctx.closePath();
  ctx.fill();

  ctx.restore();

  // Label below robot
  ctx.save();
  ctx.font = '800 10.5px Inter, sans-serif';
  ctx.fillStyle = '#e0f2fe';
  ctx.textAlign = 'center';
  ctx.fillText('POLEBOT AMR', p.x, p.y + hPx / 2 + 14);
  ctx.restore();
}

function drawLaserScan() {
  if (!laserScan || !robotPose) return;
  const ranges = laserScan.ranges || [];
  const angleMin = laserScan.angle_min;
  const angleInc = laserScan.angle_increment;
  // Match POLEBOT URDF laser_joint: origin xyz="0.496 0 0.040" rpy="0 0 -pi/2"
  const lx = robotPose.x + 0.496 * Math.cos(robotPose.yaw);
  const ly = robotPose.y + 0.496 * Math.sin(robotPose.yaw);
  const lyaw = robotPose.yaw - Math.PI / 2;

  ctx.save();
  ctx.fillStyle = '#fb7185';
  for (let i = 0; i < ranges.length; i += 2) {
    const r = ranges[i];
    if (!Number.isFinite(r) || r < laserScan.range_min || r > laserScan.range_max) continue;
    const a = lyaw + angleMin + i * angleInc;
    const wx = lx + r * Math.cos(a);
    const wy = ly + r * Math.sin(a);
    const sp = worldToScreen(wx, wy);
    ctx.fillRect(sp.x - 1.5, sp.y - 1.5, 3, 3);
  }
  ctx.restore();
}

function drawGlobalPath() {
  if (!globalPath.length) return;
  ctx.save();
  ctx.beginPath();
  globalPath.forEach((pt, idx) => {
    const sp = worldToScreen(pt.x, pt.y);
    if (idx === 0) ctx.moveTo(sp.x, sp.y);
    else ctx.lineTo(sp.x, sp.y);
  });
  ctx.strokeStyle = '#22d3ee';
  ctx.lineWidth = 3.5;
  ctx.lineCap = 'round';
  ctx.lineJoin = 'round';
  ctx.shadowColor = 'rgba(34, 211, 238, 0.7)';
  ctx.shadowBlur = 8;
  ctx.stroke();
  ctx.restore();
}

function renderFrame() {
  resizeCanvas();
  const w = stage.clientWidth;
  const h = stage.clientHeight;
  ctx.clearRect(0, 0, w, h);

  if (followRobot && robotPose) {
    cam.offsetX = w / 2 - robotPose.x * cam.scale;
    cam.offsetY = h / 2 + robotPose.y * cam.scale;
  }

  // Draw map
  if (mapInfo && mapImageCanvas) {
    const ox = mapInfo.origin.position.x;
    const oy = mapInfo.origin.position.y;
    const mapW = mapInfo.width * mapInfo.resolution;
    const mapH = mapInfo.height * mapInfo.resolution;
    const topLeft = worldToScreen(ox, oy + mapH);
    const drawW = mapW * cam.scale;
    const drawH = mapH * cam.scale;

    ctx.save();
    ctx.imageSmoothingEnabled = false;
    ctx.drawImage(mapImageCanvas, topLeft.x, topLeft.y, drawW, drawH);
    ctx.restore();

    // Subtle 1m grid overlay over map
    ctx.save();
    ctx.strokeStyle = 'rgba(15, 23, 42, 0.14)';
    ctx.lineWidth = 1;
    const minX = Math.floor(ox);
    const maxX = Math.ceil(ox + mapW);
    const minY = Math.floor(oy);
    const maxY = Math.ceil(oy + mapH);
    for (let gx = minX; gx <= maxX; gx++) {
      const p1 = worldToScreen(gx, minY);
      const p2 = worldToScreen(gx, maxY);
      ctx.beginPath(); ctx.moveTo(p1.x, p1.y); ctx.lineTo(p2.x, p2.y); ctx.stroke();
    }
    for (let gy = minY; gy <= maxY; gy++) {
      const p1 = worldToScreen(minX, gy);
      const p2 = worldToScreen(maxX, gy);
      ctx.beginPath(); ctx.moveTo(p1.x, p1.y); ctx.lineTo(p2.x, p2.y); ctx.stroke();
    }
    ctx.restore();
  }

  // Costmaps (compact inflation overlay)
  if (showCostmap) drawCostmaps();

  // Global path
  drawGlobalPath();

  // Laser scan
  drawLaserScan();

  // Pending initial pose marker
  if (pendingInitPose) {
    drawArrow(pendingInitPose.x, pendingInitPose.y, pendingInitPose.yaw, '#10b981', 'Posisi Awal');
  }

  // Multi-waypoint route markers
  if (opWaypoints.length > 0) {
    drawOperatorWaypoints();
  }

  // Pending or active single goal marker
  const goalMarker = pendingGoalPose || activeGoalPose;
  if (goalMarker && goalSubTab === 'single') {
    drawArrow(goalMarker.x, goalMarker.y, goalMarker.yaw, '#f59e0b', 'Goal Tujuan');
  }

  // Live drag arrow preview
  if (isPointerDown && (operatorMode === 'initial_pose' || operatorMode === 'goal' || operatorMode === 'waypoints')) {
    const endW = screenToWorld(dragCurrentScreen.x, dragCurrentScreen.y);
    const dx = endW.x - dragStartWorld.x;
    const dy = endW.y - dragStartWorld.y;
    const yaw = Math.hypot(dx, dy) > 0.05 ? Math.atan2(dy, dx) : 0;
    const color = operatorMode === 'initial_pose' ? '#34d399' : (operatorMode === 'waypoints' ? '#c084fc' : '#fbbf24');
    const lbl = operatorMode === 'initial_pose' ? 'Set Posisi Awal...' : (operatorMode === 'waypoints' ? `Titik #${opWaypoints.length + 1}...` : 'Set Goal...');
    drawArrow(dragStartWorld.x, dragStartWorld.y, yaw, color, lbl);
  }

  // Robot pose
  drawRobot();

  requestAnimationFrame(renderFrame);
}

// Expose helper for scripted verification/demos if needed
window.__polebotUserUI = {
  setInitPose: (x, y, yawRad) => { pendingInitPose = { x, y, yaw: yawRad }; refreshPosePreviews(); },
  setGoalPose: (x, y, yawRad) => { pendingGoalPose = { x, y, yaw: yawRad }; refreshPosePreviews(); },
  publishInitialPose,
  sendNavigationGoal,
  fitMapToCanvas
};

connectROS();
requestAnimationFrame(renderFrame);


// ═══════════════════════════════════════════════════════
//  POLEBOT V2 — Operator Real Hardware Mode & History/Logs
// ═══════════════════════════════════════════════════════

let opHistoryTab = 'missions';
let opLastBusVolts = null;
let opLastCanState = '--';

function _getOperatorUsername() {
  try {
    const s = JSON.parse(localStorage.getItem('polebot_auth_session') || '{}');
    return s.username || 'operator';
  } catch (e) {
    return 'operator';
  }
}

function updateUserPlcStatus(d) {
  const el = document.getElementById('plc-top-text');
  const pill = document.getElementById('op-st-plc');
  const hint = document.getElementById('op-hw-hint');
  if (!d) return;
  const enabled = Boolean(d.motor_enable);
  const m10 = Boolean(d.m10_ros_stop);
  if (el) {
    el.textContent = enabled ? 'ENABLE (D0=1)' : (m10 ? 'SOFT-STOP M10' : 'E-STOP (D0=0)');
    el.style.color = enabled ? '#34d399' : '#f87171';
  }
  if (pill) {
    pill.textContent = enabled ? 'PLC: ENABLE' : (m10 ? 'PLC: M10 STOP' : 'PLC: E-STOP');
    pill.className = `hw-mini-pill ${enabled ? 'pill-ok' : 'pill-err'}`;
  }
  if (hint) {
    hint.innerHTML = enabled
      ? '✅ <strong>PLC ENABLE (D0=1)</strong> — Motor siap menerima navigasi otonom.'
      : (m10
          ? '🛑 <strong>Soft-Stop (M10=1) aktif</strong> — Klik <strong>Release</strong> lalu tekan tombol fisik <strong>START (X2)</strong>.'
          : '🔒 <strong>PLC E-STOP (D0=0)</strong> — Tekan tombol fisik <strong>START (X2)</strong> di panel robot agar motor aktif.');
  }
}

function updateUserRoboteqStatus(d) {
  if (!d) return;
  const el = document.getElementById('battery-top-text');
  if (d.driver === 'rp2040_rs485_bridge') {
    if (el && !window._gotUserBatteryJson) {
      const v = Number(d.battery_volts || 0);
      const tx = Number(d.rs485_tx || 0);
      el.textContent = v > 5.0
        ? `RS485 ${d.online ? 'OK' : 'OFF'} · ${v.toFixed(1)}V`
        : `RS485 ${d.online ? 'OK' : 'OFF'} · TX:${tx}`;
      el.style.color = (d.online && d.enabled) ? '#34d399' : '#f59e0b';
    }
    return;
  }
  if (typeof d.battery_volts === 'number' && d.battery_volts > 0) {
    opLastBusVolts = d.battery_volts;
    if (el && !window._gotUserBatteryJson) {
      el.textContent = `can0 ${opLastCanState} · ${d.battery_volts.toFixed(1)}V`;
      el.style.color = d.fault_text && d.fault_text !== 'NONE' ? '#f87171' : '#34d399';
    }
  }
}

function sendOperatorSoftStop(engage) {
  if (!wsConnected) {
    showToast('ROSBridge belum terhubung.');
    return;
  }
  sendROS({ op: 'publish', topic: '/ros/soft_stop', msg: { data: Boolean(engage) } });
  const msg = engage ? '🛑 Soft-Stop (M10=1) dikirim ke PLC FX5U' : '🔓 Soft-Stop (M10=0) dilepas — tekan START (X2) jika perlu';
  showToast(msg);
  recordActivityLog('PLC', engage ? 'Operator Soft-Stop (M10=1)' : 'Operator Release M10 (M10=0)', msg, engage ? 'WARN' : 'INFO');
}

function syncOperatorMapSelect(val) {
  const s1 = document.getElementById('op-map-select');
  const s2 = document.getElementById('op-center-map-select');
  if (s1 && val) s1.value = val;
  if (s2 && val) s2.value = val;
}

async function loadOperatorMaps() {
  const selSide = document.getElementById('op-map-select');
  const selCenter = document.getElementById('op-center-map-select');
  if (!selSide && !selCenter) return;
  try {
    const res = await fetch('/api/maps');
    const data = await res.json();
    const maps = (data.maps || []).filter(m => !m.endsWith('_raw.yaml'));
    if (!maps.length) {
      if (selSide) selSide.innerHTML = '<option value="">Belum ada peta</option>';
      if (selCenter) selCenter.innerHTML = '<option value="">Belum ada peta</option>';
      return;
    }
    const prev = selCenter?.value || selSide?.value || '';
    const html = maps.map(m => `<option value="${m}">${m}</option>`).join('');
    if (selSide) selSide.innerHTML = html;
    if (selCenter) selCenter.innerHTML = html;
    let chosen = maps[0];
    if (prev && maps.includes(prev)) chosen = prev;
    else if (maps.includes('RUANG_KELAS_B206.yaml')) chosen = 'RUANG_KELAS_B206.yaml';
    syncOperatorMapSelect(chosen);
  } catch (e) {}
}

let opFetchingMapGrid = false;
async function fetchOperatorMapGrid(mapName = '') {
  if (opFetchingMapGrid) return;
  opFetchingMapGrid = true;
  try {
    const q = mapName ? `?map=${encodeURIComponent(mapName)}` : '';
    const res = await fetch(`/api/map_grid${q}`);
    if (!res.ok) return;
    const grid = await res.json();
    if (grid && grid.info && Array.isArray(grid.data)) {
      hasAutoFitted = false;
      onMapReceived(grid);
      const mText = document.getElementById('map-status-text');
      if (mText && grid.map_name) {
        mText.textContent = grid.map_name;
      }
    }
  } catch (e) {
  } finally {
    opFetchingMapGrid = false;
  }
}

function switchOperatorSideTab(tab) {
  const paneCtrl = document.getElementById('op-pane-control');
  const paneHist = document.getElementById('op-pane-history');
  document.getElementById('op-stab-control')?.classList.toggle('active', tab === 'control');
  document.getElementById('op-stab-missions')?.classList.toggle('active', tab === 'missions');
  document.getElementById('op-stab-logs')?.classList.toggle('active', tab === 'logs');
  if (tab === 'control') {
    if (paneCtrl) paneCtrl.style.display = 'flex';
    if (paneHist) paneHist.style.display = 'none';
  } else {
    if (paneCtrl) paneCtrl.style.display = 'none';
    if (paneHist) paneHist.style.display = 'flex';
    const titleEl = document.getElementById('op-hist-title');
    if (titleEl) titleEl.textContent = tab === 'missions' ? '📜 Historis Misi Robot' : '📝 Log Kegiatan Robot';
    switchOperatorHistoryTab(tab);
  }
}

async function pollOperatorHardwareStatus() {
  try {
    const res = await fetch('/api/status');
    const st = await res.json();
    opLastCanState = st.can0 || '--';
    window._opActiveMap = st.active_map || '';

    const canEl = document.getElementById('op-st-can');
    const plcEl = document.getElementById('op-st-plc');
    const motEl = document.getElementById('op-st-motor');
    const navEl = document.getElementById('op-st-nav');
    const badge = document.getElementById('op-hw-badge');
    const battTop = document.getElementById('battery-top-text');

    if (canEl) {
      canEl.textContent = `can0: ${st.can0}`;
      canEl.className = `hw-mini-pill ${st.can0 === 'UP' ? 'pill-ok' : 'pill-warn'}`;
    }
    if (plcEl && !st.plc) {
      plcEl.textContent = 'PLC: OFF';
      plcEl.className = 'hw-mini-pill';
      const topPlc = document.getElementById('plc-top-text');
      if (topPlc) { topPlc.textContent = 'OFFLINE'; topPlc.style.color = '#94a3b8'; }
    }
    if (motEl) {
      motEl.textContent = st.motor ? 'Motor: RUN' : 'Motor: OFF';
      motEl.className = `hw-mini-pill ${st.motor ? 'pill-ok' : ''}`;
    }
    if (navEl) {
      navEl.textContent = st.nav ? 'Nav2: RUN' : 'Nav2: OFF';
      navEl.className = `hw-mini-pill ${st.nav ? 'pill-ok' : ''}`;
    }
    if (battTop && !window._gotUserBatteryJson && opLastBusVolts === null) {
      battTop.textContent = `can0 ${st.can0}`;
    }
    if (badge) {
      if (st.motor && st.nav) {
        badge.textContent = 'MODE ASLI AKTIF';
        badge.className = 'state-badge state-succeeded';
      } else if (st.motor || st.nav || st.plc) {
        badge.textContent = 'SEBAGIAN AKTIF';
        badge.className = 'state-badge state-navigating';
      } else {
        badge.textContent = 'STANDBY';
        badge.className = 'state-badge state-idle';
      }
    }
    if (st.active_map) {
      const mText = document.getElementById('map-status-text');
      if (mText && !mapInfo) mText.textContent = st.active_map;
    }
    // Bypass rosbridge VOLATILE QoS: automatically fetch active map grid via HTTP as soon as Nav2 is up!
    if (st.nav && !mapInfo) {
      const targetMap = st.active_map || document.getElementById('op-center-map-select')?.value || document.getElementById('op-map-select')?.value || '';
      fetchOperatorMapGrid(targetMap);
    }
  } catch (e) {}
}

async function activateOperatorHardwareMode() {
  const btn = document.getElementById('btn-op-start-hw');
  const btnCenter = document.getElementById('btn-center-start-nav');
  const spinner = document.getElementById('overlay-spinner');
  const icon = document.getElementById('overlay-icon');
  const mapName = document.getElementById('op-center-map-select')?.value || document.getElementById('op-map-select')?.value || '';
  syncOperatorMapSelect(mapName);
  if (btn) { btn.disabled = true; btn.textContent = '⏳ Mengaktifkan Mode Asli...'; }
  if (btnCenter) { btnCenter.disabled = true; btnCenter.textContent = '⏳ Menyalakan Nav2 & Hardware...'; }
  if (spinner) spinner.style.display = 'block';
  if (icon) icon.style.display = 'none';
  try {
    const res = await fetch('/api/launch/operator_hw', {
      method: 'POST',
      headers: { 'Content-Type': 'application/json' },
      body: JSON.stringify({ map: mapName, actor: _getOperatorUsername() })
    });
    const data = await res.json();
    showToast(`⚡ ${data.message || 'Mode Hardware Asli diaktifkan!'}`);
    const ovTitle = document.getElementById('overlay-title');
    const ovSub = document.getElementById('overlay-sub');
    if (ovTitle) ovTitle.textContent = 'Memuat Peta & Nav2 Hardware Asli...';
    if (ovSub) ovSub.textContent = `Map: ${data.map || mapName} — menunggu /map & AMCL aktif (5–8 detik)...`;
    setTimeout(pollOperatorHardwareStatus, 1500);
    setTimeout(refreshOperatorHistory, 1800);
  } catch (e) {
    showToast('❌ Gagal mengaktifkan Mode Asli — cek koneksi backend.');
    if (spinner) spinner.style.display = 'none';
    if (icon) icon.style.display = 'block';
  } finally {
    if (btn) { btn.disabled = false; btn.textContent = '⚡ Aktifkan Mode Asli (PLC + Motor + Nav2)'; }
    if (btnCenter) { btnCenter.disabled = false; btnCenter.textContent = '🚀 Nyalakan Navigasi (Nav2 + Mode Asli)'; }
  }
}

async function stopOperatorHardwareMode() {
  try {
    const res = await fetch('/api/kill/operator_hw', { method: 'POST' });
    const data = await res.json();
    showToast(`⏹ ${data.message || 'Mode Hardware Asli dimatikan.'}`);
    mapInfo = null;
    mapImageCanvas = null;
    const ov = document.getElementById('stage-overlay');
    const spinner = document.getElementById('overlay-spinner');
    const icon = document.getElementById('overlay-icon');
    const ovTitle = document.getElementById('overlay-title');
    const ovSub = document.getElementById('overlay-sub');
    if (ov) ov.classList.remove('hidden');
    if (spinner) spinner.style.display = 'none';
    if (icon) icon.style.display = 'block';
    if (ovTitle) ovTitle.textContent = 'Nyalakan Navigasi POLEBOT AMR V2';
    if (ovSub) ovSub.innerHTML = 'Pilih peta ruangan lalu klik tombol di bawah untuk menjalankan <strong>PLC + Motor + LiDAR + Nav2</strong>.';
    setTimeout(pollOperatorHardwareStatus, 1000);
    setTimeout(refreshOperatorHistory, 1200);
  } catch (e) {
    showToast('❌ Gagal mematikan Mode Asli.');
  }
}

async function recordMissionUpdate(payload) {
  try {
    await fetch('/api/history/missions', {
      method: 'POST',
      headers: { 'Content-Type': 'application/json' },
      body: JSON.stringify(payload)
    });
    refreshOperatorHistory();
  } catch (e) {}
}

async function recordActivityLog(category, event, details = '', level = 'INFO') {
  try {
    await fetch('/api/history/logs', {
      method: 'POST',
      headers: { 'Content-Type': 'application/json' },
      body: JSON.stringify({ category, event, details, level, actor: _getOperatorUsername() })
    });
    if (opHistoryTab === 'logs') refreshOperatorHistory();
  } catch (e) {}
}

function switchOperatorHistoryTab(tab) {
  opHistoryTab = tab;
  const kpi = document.getElementById('op-hist-kpis');
  if (kpi) kpi.style.display = tab === 'missions' ? 'grid' : 'none';
  const csvBtn = document.getElementById('op-btn-export-csv');
  if (csvBtn) {
    csvBtn.href = tab === 'missions' ? '/api/history/missions/export.csv' : '/api/history/logs/export.csv';
    csvBtn.textContent = tab === 'missions' ? '⬇ Export Misi (CSV)' : '⬇ Export Log (CSV)';
  }
  refreshOperatorHistory();
}

function _fmtTimeShort(iso) {
  if (!iso) return '-';
  try {
    const d = new Date(iso);
    return d.toLocaleTimeString('id-ID', { hour12: false }) + ' · ' + d.toLocaleDateString('id-ID', { day: '2-digit', month: 'short' });
  } catch (e) { return iso.slice(11, 19); }
}

function _badgeCls(status) {
  const s = String(status || '').toUpperCase();
  if (s === 'SUCCEEDED' || s === 'INFO') return 'ok';
  if (s === 'STARTED' || s === 'NAVIGATING') return 'run';
  if (s === 'CANCELED' || s === 'WARN') return 'warn';
  return 'err';
}

async function refreshOperatorHistory() {
  const listEl = document.getElementById('op-history-list');
  if (!listEl) return;
  try {
    if (opHistoryTab === 'missions') {
      const res = await fetch('/api/history/missions?limit=30');
      const data = await res.json();
      const s = data.summary || {};
      const setTxt = (id, v) => { const el = document.getElementById(id); if (el) el.textContent = v; };
      setTxt('op-kpi-total', s.total || 0);
      setTxt('op-kpi-ok', s.succeeded || 0);
      setTxt('op-kpi-cancel', s.canceled || 0);
      setTxt('op-kpi-fail', s.failed || 0);
      const items = data.missions || [];
      if (!items.length) {
        listEl.innerHTML = '<div class="hist-empty">Belum ada historis misi tersimpan.</div>';
        return;
      }
      listEl.innerHTML = items.map(m => {
        const coord = (m.target_x != null && m.target_y != null)
          ? `Target (${Number(m.target_x).toFixed(2)}, ${Number(m.target_y).toFixed(2)}) · ${m.target_yaw_deg ?? 0}°`
          : `${m.waypoints_count || 1} Waypoint`;
        const dur = m.duration_s != null ? `${m.duration_s}s` : 'aktif';
        return `<div class="hist-item">
          <div class="hist-item-top">
            <span class="hist-time">${_fmtTimeShort(m.timestamp)}</span>
            <span class="hist-badge ${_badgeCls(m.status)}">${m.status}</span>
          </div>
          <div class="hist-main">${coord}</div>
          <div class="hist-sub">${m.username || m.role} · ${m.map_name || '-'} · ${dur}</div>
        </div>`;
      }).join('');
    } else {
      const res = await fetch('/api/history/logs?limit=50');
      const data = await res.json();
      const items = data.logs || [];
      if (!items.length) {
        listEl.innerHTML = '<div class="hist-empty">Belum ada log kegiatan robot.</div>';
        return;
      }
      listEl.innerHTML = items.map(l => `<div class="hist-item">
        <div class="hist-item-top">
          <span class="hist-time">${_fmtTimeShort(l.timestamp)} · [${l.category}]</span>
          <span class="hist-badge ${_badgeCls(l.level)}">${l.level}</span>
        </div>
        <div class="hist-main">${l.event}</div>
        ${l.details ? `<div class="hist-sub">${l.details}</div>` : ''}
      </div>`).join('');
    }
  } catch (e) {}
}

// Initialize Operator V2 hardware polling & history
loadOperatorMaps();
pollOperatorHardwareStatus();
refreshOperatorHistory();
setInterval(pollOperatorHardwareStatus, 2500);
setInterval(refreshOperatorHistory, 5000);


// ═══════════════════════════════════════════════════════
//  POLEBOT V2 — Operator Live Costmap & Multi-Waypoint Mode
// ═══════════════════════════════════════════════════════

function toggleOperatorCostmap() {
  showCostmap = !showCostmap;
  document.getElementById('btn-costmap')?.classList.toggle('active', showCostmap);
  showToast(showCostmap ? '🧱 Costmap ditampilkan' : '🧱 Costmap disembunyikan');
}

function onCostmapReceived(grid, isLocal) {
  if (!grid || !grid.info || !Array.isArray(grid.data)) return;
  const { width, height } = grid.info;
  if (width <= 0 || height <= 0) return;

  const off = document.createElement('canvas');
  off.width = width;
  off.height = height;
  const octx = off.getContext('2d');
  const img = octx.createImageData(width, height);
  const px = img.data;
  const data = grid.data;

  for (let y = 0; y < height; y++) {
    const srcRow = (height - 1 - y) * width;
    const dstRow = y * width;
    for (let x = 0; x < width; x++) {
      const val = data[srcRow + x];
      const i = (dstRow + x) * 4;
      if (val <= 28) {
        // Keep floor ultra-clean; only render dense near-obstacle inflation band
        px[i + 3] = 0;
      } else if (val >= 100) {
        // Lethal obstacle
        px[i] = 239; px[i + 1] = 68; px[i + 2] = 68; px[i + 3] = isLocal ? 195 : 140;
      } else if (val >= 99) {
        // Inscribed radius
        px[i] = 56; px[i + 1] = 189; px[i + 2] = 248; px[i + 3] = isLocal ? 145 : 105;
      } else {
        // Compact inflation gradient (soft violet -> amber)
        const t = (val - 28) / 70;
        px[i] = Math.round(139 + t * 105);
        px[i + 1] = Math.round(92 - t * 35);
        px[i + 2] = Math.round(246 - t * 140);
        px[i + 3] = Math.round((isLocal ? 35 : 28) + t * (isLocal ? 95 : 65));
      }
    }
  }
  octx.putImageData(img, 0, 0);

  if (isLocal) {
    localCostmapInfo = grid.info;
    localCostmapCanvas = off;
  } else {
    globalCostmapInfo = grid.info;
    globalCostmapCanvas = off;
  }
}

function drawCostmaps() {
  // 1. Global costmap (in map frame)
  if (globalCostmapInfo && globalCostmapCanvas) {
    const ox = globalCostmapInfo.origin.position.x;
    const oy = globalCostmapInfo.origin.position.y;
    const wM = globalCostmapInfo.width * globalCostmapInfo.resolution;
    const hM = globalCostmapInfo.height * globalCostmapInfo.resolution;
    const tl = worldToScreen(ox, oy + hM);
    ctx.save();
    ctx.imageSmoothingEnabled = false;
    ctx.drawImage(globalCostmapCanvas, tl.x, tl.y, wM * cam.scale, hM * cam.scale);
    ctx.restore();
  }
  // 2. Local rolling costmap (in odom frame -> accurately rotated by map->odom yaw!)
  if (localCostmapInfo && localCostmapCanvas && robotPose) {
    const wM = localCostmapInfo.width * localCostmapInfo.resolution;
    const hM = localCostmapInfo.height * localCostmapInfo.resolution;
    const ox = localCostmapInfo.origin.position.x;
    const oy = localCostmapInfo.origin.position.y;
    const mapToOdomYaw = odomPose ? (robotPose.yaw - odomPose.yaw) : 0;
    // Offset of local_costmap center relative to robot in odom frame
    const cxOdom = ox + wM / 2;
    const cyOdom = oy + hM / 2;
    const dxOdom = odomPose ? (cxOdom - odomPose.x) : 0;
    const dyOdom = odomPose ? (cyOdom - odomPose.y) : 0;
    const c = Math.cos(mapToOdomYaw);
    const s = Math.sin(mapToOdomYaw);
    const cxMap = robotPose.x + dxOdom * c - dyOdom * s;
    const cyMap = robotPose.y + dxOdom * s + dyOdom * c;
    const centerScreen = worldToScreen(cxMap, cyMap);
    const drawW = wM * cam.scale;
    const drawH = hM * cam.scale;

    ctx.save();
    ctx.imageSmoothingEnabled = false;
    ctx.translate(centerScreen.x, centerScreen.y);
    ctx.rotate(-mapToOdomYaw);
    ctx.drawImage(localCostmapCanvas, -drawW / 2, -drawH / 2, drawW, drawH);
    ctx.restore();
  }
}

function renderOperatorWaypoints() {
  const listEl = document.getElementById('op-wp-list');
  if (!listEl) return;
  if (!opWaypoints.length) {
    listEl.innerHTML = '<div class="hist-empty">Belum ada titik rute — klik di peta untuk menambahkan titik #1.</div>';
    return;
  }
  listEl.innerHTML = opWaypoints.map((wp, idx) => `
    <div class="wp-row">
      <div style="display:flex; align-items:center; gap:7px;">
        <span class="wp-badge">${idx + 1}</span>
        <span>X:${wp.x.toFixed(2)} Y:${wp.y.toFixed(2)} · ${(wp.yaw * 180 / Math.PI).toFixed(0)}°</span>
      </div>
      <button class="wp-del" onclick="removeOperatorWaypoint(${idx})" title="Hapus titik">✕</button>
    </div>
  `).join('');
}

function removeOperatorWaypoint(idx) {
  opWaypoints.splice(idx, 1);
  renderOperatorWaypoints();
  updateButtons();
}

function clearOperatorWaypoints() {
  opWaypoints = [];
  renderOperatorWaypoints();
  updateButtons();
  showToast('🧹 Semua titik multi-goal dihapus.');
}

function sendOperatorWaypoints() {
  if (!wsConnected || !opWaypoints.length) return;
  activeActionId = `op-route-${Date.now()}-${++requestCounter}`;
  activeActionName = '/follow_waypoints';
  const lastWp = opWaypoints[opWaypoints.length - 1];
  activeGoalPose = { ...lastWp };

  const poses = opWaypoints.map(wp => ({
    header: { frame_id: 'map' },
    pose: {
      position: { x: wp.x, y: wp.y, z: 0.0 },
      orientation: { x: 0.0, y: 0.0, z: Math.sin(wp.yaw / 2), w: Math.cos(wp.yaw / 2) }
    }
  }));

  sendROS({
    op: 'send_action_goal',
    id: activeActionId,
    action: '/follow_waypoints',
    action_type: 'nav2_msgs/action/FollowWaypoints',
    feedback: true,
    args: {
      number_of_loops: 1,
      goal_index: 0,
      poses: poses
    }
  });

  const selMap = document.getElementById('op-map-select')?.value || '';
  recordMissionUpdate({
    id: activeActionId,
    role: 'operator',
    username: _getOperatorUsername(),
    map_name: selMap || window._opActiveMap || '-',
    mission_type: 'waypoint_route',
    target_x: Number(lastWp.x.toFixed(3)),
    target_y: Number(lastWp.y.toFixed(3)),
    target_yaw_deg: Number((lastWp.yaw * 180 / Math.PI).toFixed(1)),
    waypoints_count: opWaypoints.length,
    status: 'STARTED',
    notes: `Multi-Goal (${opWaypoints.length} titik) dari Operator`
  });

  setNavState('NAVIGATING', `Menjalankan rute multi-titik (${opWaypoints.length} posisi)...`, 'state-navigating');
  const btnC2 = document.getElementById('btn-cancel-waypoints');
  const btnC1 = document.getElementById('btn-cancel-goal');
  if (btnC2) btnC2.disabled = false;
  if (btnC1) btnC1.disabled = false;
  showToast(`🚀 Rute ${opWaypoints.length} titik dikirim ke Nav2!`);
  setOperatorMode('view');
}

function drawOperatorWaypoints() {
  if (!opWaypoints.length) return;
  ctx.save();
  // Connecting dashed line from robot -> wp1 -> wp2 -> ...
  ctx.beginPath();
  let started = false;
  if (robotPose) {
    const rp = worldToScreen(robotPose.x, robotPose.y);
    ctx.moveTo(rp.x, rp.y);
    started = true;
  }
  opWaypoints.forEach(wp => {
    const sp = worldToScreen(wp.x, wp.y);
    if (!started) { ctx.moveTo(sp.x, sp.y); started = true; }
    else ctx.lineTo(sp.x, sp.y);
  });
  ctx.setLineDash([6, 5]);
  ctx.strokeStyle = 'rgba(192, 132, 252, 0.85)';
  ctx.lineWidth = 2.5;
  ctx.stroke();
  ctx.setLineDash([]);
  ctx.restore();

  opWaypoints.forEach((wp, idx) => {
    drawArrow(wp.x, wp.y, wp.yaw, '#c084fc', `Titik #${idx + 1}`, 12);
  });
}
