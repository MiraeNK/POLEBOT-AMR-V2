#!/usr/bin/env python3
"""
POLEBOT AMR V2 — Live 3D IMU Visualizer (Bosch GY-BMI160 + RP2040-Zero).

Self-contained zero-dependency Python 3 server on http://127.0.0.1:5055:
- Reads live 100 Hz checksummed stream directly from RP2040-Zero USB-CDC (/dev/ttyACM*)
  with automatic hot-plug reconnect
- Runs 6-DoF complementary + gyro yaw fusion with stationary zero-velocity deadband
- Renders an interactive 60 FPS shaded 3D POLEBOT AMR V2 chassis + mounted purple
  GY-BMI160 board, 360 deg compass dial, live Gyro/Accel oscilloscope, and 1-click
  Zero-Yaw / Gyro-Bias Calibration controls!
"""

import glob
import json
import math
import os
import select
import termios
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from typing import Optional

PORT = 5055

state_lock = threading.Lock()
imu_state = {
    'online': False,
    'port': '',
    'rate_hz': 0.0,
    'roll_deg': 0.0,
    'pitch_deg': 0.0,
    'yaw_deg': 0.0,
    'ax': 0.0,
    'ay': 0.0,
    'az': 9.81,
    'gx_dps': 0.0,
    'gy_dps': 0.0,
    'gz_dps': 0.0,
    'temp_c': 0.0,
    'frames': 0,
    'bad_cs': 0,
    'status_msg': 'Connecting to RP2040-Zero...',
    'history': [],  # latest 120 samples for live waveform
}

serial_fd_lock = threading.Lock()
serial_fd: Optional[int] = None
yaw_reset_flag = threading.Event()


def _verify_checksum(line: str) -> Optional[str]:
    if '*' not in line:
        return None
    payload, cs_hex = line.rsplit('*', 1)
    if len(cs_hex) != 2:
        return None
    cs = 0
    for ch in payload:
        cs ^= ord(ch)
    if f'{cs:02X}' != cs_hex.upper():
        return None
    return payload


def _find_port() -> Optional[str]:
    by_id = sorted(glob.glob('/dev/serial/by-id/*MicroPython*'))
    if by_id:
        return by_id[0]
    acm = sorted(glob.glob('/dev/ttyACM*'))
    return acm[0] if acm else None


def _open_port(path: str) -> Optional[int]:
    try:
        fd = os.open(path, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
        attrs = termios.tcgetattr(fd)
        attrs[0] = attrs[1] = attrs[3] = 0
        attrs[2] = termios.CS8 | termios.CREAD | termios.CLOCAL
        attrs[4] = attrs[5] = termios.B115200
        termios.tcsetattr(fd, termios.TCSANOW, attrs)
        return fd
    except Exception:
        return None


def reader_worker():
    global serial_fd
    roll = 0.0
    pitch = 0.0
    yaw = 0.0
    last_t_ms = None
    rx_count = 0
    bad_cs = 0
    last_rate_t = time.monotonic()
    last_rate_n = 0
    last_rx_t = 0.0
    rate_hz = 0.0
    buf = b''
    hist = []

    while True:
        with serial_fd_lock:
            fd = serial_fd
        if fd is None:
            cand = _find_port()
            if cand:
                new_fd = _open_port(cand)
                if new_fd is not None:
                    with serial_fd_lock:
                        serial_fd = new_fd
                    buf = b''
                    last_t_ms = None
                    with state_lock:
                        imu_state['port'] = cand
                        imu_state['status_msg'] = f'Connected: {os.path.basename(cand)}'
                    continue
            with state_lock:
                imu_state['online'] = False
                imu_state['status_msg'] = 'Menunggu RP2040-Zero USB (/dev/ttyACM*)...'
            time.sleep(0.5)
            continue

        try:
            r, _, _ = select.select([fd], [], [], 0.15)
            if not r:
                if last_rx_t > 0 and (time.monotonic() - last_rx_t) > 2.5:
                    with serial_fd_lock:
                        try:
                            os.close(fd)
                        except Exception:
                            pass
                        serial_fd = None
                continue
            chunk = os.read(fd, 4096)
            if not chunk:
                with serial_fd_lock:
                    try:
                        os.close(fd)
                    except Exception:
                        pass
                    serial_fd = None
                continue

            buf += chunk
            while b'\n' in buf:
                raw_line, buf = buf.split(b'\n', 1)
                line = raw_line.decode('utf-8', errors='ignore').strip()
                if not line:
                    continue
                if line.startswith('INFO,'):
                    with state_lock:
                        imu_state['status_msg'] = line
                    continue
                if line.startswith('ERR,'):
                    with state_lock:
                        imu_state['status_msg'] = line
                    continue
                if not line.startswith('IMU,'):
                    continue
                payload = _verify_checksum(line)
                if payload is None:
                    bad_cs += 1
                    continue
                parts = payload.split(',')
                if len(parts) != 9:
                    continue
                try:
                    t_ms = int(parts[1])
                    ax = float(parts[2])
                    ay = float(parts[3])
                    az = float(parts[4])
                    gx = float(parts[5])
                    gy = float(parts[6])
                    gz = float(parts[7])
                    temp_c = float(parts[8])
                except ValueError:
                    continue

                if yaw_reset_flag.is_set():
                    yaw = 0.0
                    yaw_reset_flag.clear()

                dt_s = 0.01
                if last_t_ms is not None:
                    dt_ms = (t_ms - last_t_ms) & 0x3FFFFFFF
                    if 1 <= dt_ms <= 150:
                        dt_s = dt_ms * 1e-3
                last_t_ms = t_ms

                # 6-DoF complementary filter (gyro integration + accel gravity tilt correction)
                acc_roll = math.atan2(ay, az)
                acc_pitch = math.atan2(-ax, math.sqrt(ay * ay + az * az))
                alpha = 0.96
                roll = alpha * (roll + gx * dt_s) + (1.0 - alpha) * acc_roll
                pitch = alpha * (pitch + gy * dt_s) + (1.0 - alpha) * acc_pitch

                # Stationary zero-velocity deadband on yaw gyro (eliminates parked drift)
                gz_eff = 0.0 if abs(gz) < 0.004 else gz
                yaw = math.atan2(math.sin(yaw + gz_eff * dt_s), math.cos(yaw + gz_eff * dt_s))

                rx_count += 1
                now_m = time.monotonic()
                last_rx_t = now_m
                if now_m - last_rate_t >= 0.5:
                    rate_hz = (rx_count - last_rate_n) / (now_m - last_rate_t)
                    last_rate_t = now_m
                    last_rate_n = rx_count

                gx_dps = math.degrees(gx)
                gy_dps = math.degrees(gy)
                gz_dps = math.degrees(gz)
                if rx_count % 2 == 0:  # 50 Hz history for smooth waveform
                    hist.append([
                        round(gx_dps, 2), round(gy_dps, 2), round(gz_dps, 2),
                        round(ax, 2), round(ay, 2), round(az, 2),
                    ])
                    if len(hist) > 150:
                        hist = hist[-150:]

                with state_lock:
                    imu_state.update({
                        'online': True,
                        'rate_hz': round(rate_hz, 1),
                        'roll_deg': round(math.degrees(roll), 2),
                        'pitch_deg': round(math.degrees(pitch), 2),
                        'yaw_deg': round(math.degrees(yaw), 2),
                        'ax': round(ax, 3),
                        'ay': round(ay, 3),
                        'az': round(az, 3),
                        'gx_dps': round(gx_dps, 2),
                        'gy_dps': round(gy_dps, 2),
                        'gz_dps': round(gz_dps, 2),
                        'temp_c': round(temp_c, 1),
                        'frames': rx_count,
                        'bad_cs': bad_cs,
                        'status_msg': 'Streaming 100 Hz (Bosch BMI160 @ 0x68)',
                        'history': list(hist),
                    })
        except OSError:
            with serial_fd_lock:
                if serial_fd is not None:
                    try:
                        os.close(serial_fd)
                    except Exception:
                        pass
                    serial_fd = None
            time.sleep(0.4)
        except Exception:
            time.sleep(0.05)


HTML_PAGE = r"""<!DOCTYPE html>
<html lang="id">
<head>
<meta charset="UTF-8">
<meta name="viewport" content="width=device-width, initial-scale=1.0">
<title>POLEBOT AMR V2 — Live 3D IMU Visualizer (Bosch BMI160)</title>
<style>
  :root {
    --bg: #070d19; --card: #0f172a; --border: rgba(56,189,248,0.22);
    --cyan: #38bdf8; --green: #34d399; --amber: #fbbf24; --red: #f87171; --purple: #a78bfa;
    --text: #e2e8f0; --muted: #94a3b8;
  }
  * { box-sizing: border-box; margin: 0; padding: 0; }
  body {
    font-family: 'Inter', system-ui, -apple-system, sans-serif;
    background: radial-gradient(circle at 20% 0%, #0f213d 0%, var(--bg) 60%);
    color: var(--text); height: 100vh; display: flex; flex-direction: column; overflow: hidden;
  }
  header {
    display: flex; align-items: center; justify-content: space-between; flex-wrap: wrap; gap: 10px;
    padding: 10px 18px; border-bottom: 1px solid var(--border); background: rgba(7,13,25,0.85);
  }
  .title-wrap { display: flex; align-items: center; gap: 10px; }
  .badge {
    font-size: 11px; font-weight: 800; padding: 3px 8px; border-radius: 999px;
    background: rgba(52,211,153,0.18); color: var(--green); border: 1px solid rgba(52,211,153,0.4);
  }
  .badge.off { background: rgba(248,113,113,0.18); color: var(--red); border-color: rgba(248,113,113,0.4); }
  .controls { display: flex; gap: 8px; align-items: center; flex-wrap: wrap; }
  button {
    cursor: pointer; border-radius: 9px; padding: 7px 12px; font-size: 12px; font-weight: 700;
    border: 1px solid var(--border); background: rgba(30,41,59,0.8); color: var(--text);
    transition: all 0.15s;
  }
  button:hover { background: rgba(56,189,248,0.2); border-color: var(--cyan); }
  button.primary { background: rgba(16,185,129,0.22); border-color: rgba(52,211,153,0.55); color: #a7f3d0; }
  button.active { background: rgba(56,189,248,0.28); border-color: var(--cyan); color: #fff; }
  main {
    flex: 1; min-height: 0; display: grid; grid-template-columns: minmax(0, 1.45fr) 390px;
    gap: 12px; padding: 12px;
  }
  @media (max-width: 960px) { main { grid-template-columns: 1fr; overflow-y: auto; } }
  .stage-card {
    position: relative; background: var(--card); border: 1px solid var(--border);
    border-radius: 14px; overflow: hidden; display: flex; flex-direction: column; min-height: 360px;
  }
  #view3d { flex: 1; width: 100%; height: 100%; display: block; cursor: grab; }
  #view3d:active { cursor: grabbing; }
  .hud-top {
    position: absolute; top: 12px; left: 14px; pointer-events: none;
    display: flex; gap: 8px; flex-wrap: wrap;
  }
  .hud-pill {
    font-family: 'JetBrains Mono', monospace; font-size: 11.5px; padding: 4px 10px;
    border-radius: 8px; background: rgba(7,13,25,0.78); border: 1px solid var(--border);
  }
  .hud-bottom {
    position: absolute; bottom: 10px; left: 14px; right: 14px; pointer-events: none;
    display: flex; justify-content: space-between; font-size: 11.5px; color: var(--muted);
  }
  .side { display: flex; flex-direction: column; gap: 10px; overflow-y: auto; min-height: 0; }
  .card {
    background: var(--card); border: 1px solid var(--border); border-radius: 14px; padding: 12px 14px;
    flex-shrink: 0;
  }
  .card h3 { font-size: 12.5px; color: var(--cyan); text-transform: uppercase; letter-spacing: 0.06em; margin-bottom: 10px; }
  .rpy-grid { display: grid; grid-template-columns: repeat(3, 1fr); gap: 8px; }
  .metric {
    background: rgba(2,6,23,0.55); border: 1px solid rgba(148,163,184,0.16);
    border-radius: 10px; padding: 8px; text-align: center;
  }
  .metric small { display: block; font-size: 10px; color: var(--muted); font-weight: 700; }
  .metric strong { display: block; font-family: 'JetBrains Mono', monospace; font-size: 18px; margin-top: 2px; }
  .compass-row { display: flex; align-items: center; gap: 12px; margin-top: 10px; }
  #compass { width: 112px; height: 112px; flex-shrink: 0; }
  .raw-list { flex: 1; font-family: 'JetBrains Mono', monospace; font-size: 11.5px; line-height: 1.7; }
  .raw-list span { color: var(--muted); }
  canvas.scope { width: 100%; height: 112px; display: block; background: rgba(2,6,23,0.6); border-radius: 8px; }
  .legend { display: flex; gap: 12px; font-size: 11px; margin-top: 5px; font-family: 'JetBrains Mono', monospace; }
</style>
</head>
<body>
<header>
  <div class="title-wrap">
    <div>
      <div style="font-weight:800; font-size:15px;">POLEBOT AMR V2 — Live 3D IMU Visualizer</div>
      <div style="font-size:11.5px; color:var(--muted);" id="sub-status">Bosch GY-BMI160 + Waveshare RP2040-Zero</div>
    </div>
    <span class="badge off" id="conn-badge">CONNECTING</span>
  </div>
  <div class="controls">
    <button id="btn-m-amr" class="active" onclick="setModel('amr')">🤖 Model POLEBOT AMR</button>
    <button id="btn-m-pcb" onclick="setModel('pcb')">🟣 Model Board IMU</button>
    <button onclick="resetCam()">🎥 Reset Kamera</button>
    <button class="primary" onclick="zeroYaw()">🎯 Zero Yaw (0°)</button>
    <button onclick="calibrateGyro()">⚙️ Kalibrasi Gyro (1.5s)</button>
  </div>
</header>

<main>
  <section class="stage-card">
    <canvas id="view3d"></canvas>
    <div class="hud-top">
      <div class="hud-pill" id="hud-rate">Rate: -- Hz</div>
      <div class="hud-pill" id="hud-temp">Temp: -- °C</div>
      <div class="hud-pill" id="hud-frames">Frames: 0</div>
    </div>
    <div class="hud-bottom">
      <span>Sumbu ROS 2: <b style="color:#f87171">X Depan</b> · <b style="color:#34d399">Y Kiri</b> · <b style="color:#38bdf8">Z Atas</b></span>
      <span>Seret mouse untuk putar kamera · Scroll untuk zoom</span>
    </div>
  </section>

  <aside class="side">
    <div class="card">
      <h3>Orientasi 3D Real-Time (Roll · Pitch · Yaw)</h3>
      <div class="rpy-grid">
        <div class="metric"><small>ROLL (X)</small><strong id="v-roll" style="color:#f87171">0.0°</strong></div>
        <div class="metric"><small>PITCH (Y)</small><strong id="v-pitch" style="color:#34d399">0.0°</strong></div>
        <div class="metric"><small>YAW (Z)</small><strong id="v-yaw" style="color:#38bdf8">0.0°</strong></div>
      </div>
      <div class="compass-row">
        <canvas id="compass" width="112" height="112"></canvas>
        <div class="raw-list">
          <div><span>Gyro Z (Yaw):</span> <b id="v-gz" style="color:#38bdf8">0.0 °/s</b></div>
          <div><span>Gyro X / Y:</span> <b id="v-gxy">0.0 / 0.0</b></div>
          <div><span>Accel X / Y:</span> <b id="v-axy">0.00 / 0.00</b></div>
          <div><span>Accel Z (g):</span> <b id="v-az" style="color:#fbbf24">9.81 m/s²</b></div>
        </div>
      </div>
    </div>

    <div class="card">
      <h3>Osiloskop Gyroscope (°/s)</h3>
      <canvas class="scope" id="scope-gyro"></canvas>
      <div class="legend">
        <span style="color:#f87171">■ Gx</span>
        <span style="color:#34d399">■ Gy</span>
        <span style="color:#38bdf8">■ Gz (Yaw)</span>
      </div>
    </div>

    <div class="card">
      <h3>Osiloskop Accelerometer (m/s²)</h3>
      <canvas class="scope" id="scope-acc"></canvas>
      <div class="legend">
        <span style="color:#f87171">■ Ax</span>
        <span style="color:#34d399">■ Ay</span>
        <span style="color:#fbbf24">■ Az</span>
      </div>
    </div>
  </aside>
</main>

<script>
const canvas = document.getElementById('view3d');
const ctx = canvas.getContext('2d');
const cCanvas = document.getElementById('compass');
const cCtx = cCanvas.getContext('2d');

let modelMode = 'amr';
let camYaw = -0.65, camPitch = 0.45, camDist = 3.2;
let dragging = false, lx = 0, ly = 0;

let state = {
  online: false, roll_deg: 0, pitch_deg: 0, yaw_deg: 0,
  ax: 0, ay: 0, az: 9.81, gx_dps: 0, gy_dps: 0, gz_dps: 0,
  rate_hz: 0, temp_c: 0, frames: 0, history: [], status_msg: ''
};

// Smooth visual interpolation
let dispR = 0, dispP = 0, dispY = 0;

function setModel(m) {
  modelMode = m;
  document.getElementById('btn-m-amr').classList.toggle('active', m === 'amr');
  document.getElementById('btn-m-pcb').classList.toggle('active', m === 'pcb');
}
function resetCam() { camYaw = -0.65; camPitch = 0.45; camDist = 3.2; }
async function zeroYaw() { await fetch('/api/zero_yaw', { method: 'POST' }); }
async function calibrateGyro() {
  document.getElementById('sub-status').textContent = 'Kalibrasi bias gyro 1.5 detik — tahan IMU diam...';
  await fetch('/api/calibrate', { method: 'POST' });
}

canvas.addEventListener('mousedown', e => { dragging = true; lx = e.clientX; ly = e.clientY; });
window.addEventListener('mouseup', () => dragging = false);
window.addEventListener('mousemove', e => {
  if (!dragging) return;
  camYaw += (e.clientX - lx) * 0.008;
  camPitch = Math.max(-1.2, Math.min(1.4, camPitch + (e.clientY - ly) * 0.008));
  lx = e.clientX; ly = e.clientY;
});
canvas.addEventListener('wheel', e => {
  e.preventDefault();
  camDist = Math.max(1.5, Math.min(7.0, camDist * (e.deltaY > 0 ? 1.08 : 0.92)));
}, { passive: false });

// 3D Geometry helpers (ROS convention: X forward, Y left, Z up)
function makeBox(cx, cy, cz, sx, sy, sz, colors) {
  const hx = sx/2, hy = sy/2, hz = sz/2;
  const v = [
    [cx-hx, cy-hy, cz-hz], [cx+hx, cy-hy, cz-hz], [cx+hx, cy+hy, cz-hz], [cx-hx, cy+hy, cz-hz],
    [cx-hx, cy-hy, cz+hz], [cx+hx, cy-hy, cz+hz], [cx+hx, cy+hy, cz+hz], [cx-hx, cy+hy, cz+hz],
  ];
  const f = [
    { idx:[4,5,6,7], col: colors.top || colors.base },
    { idx:[0,3,2,1], col: colors.bot || colors.base },
    { idx:[1,2,6,5], col: colors.front || colors.base },
    { idx:[0,4,7,3], col: colors.back || colors.base },
    { idx:[3,7,6,2], col: colors.left || colors.base },
    { idx:[0,1,5,4], col: colors.right || colors.base },
  ];
  return { v, f };
}

function buildAmrModel() {
  return [
    // Main black/slate industrial POLEBOT AMR chassis
    makeBox(0.05, 0, 0.22, 0.92, 0.56, 0.34, {
      top:'#1e293b', bot:'#0f172a', front:'#334155', back:'#111827', left:'#172033', right:'#172033'
    }),
    // Front bumper bar (cyan accent = FRONT +X)
    makeBox(0.52, 0, 0.14, 0.06, 0.52, 0.10, { base:'#0284c7', front:'#38bdf8', top:'#38bdf8' }),
    // Autonics LSC-C25CT3-ET LiDAR turret on nose (+X)
    makeBox(0.47, 0, 0.44, 0.11, 0.11, 0.12, { base:'#0f172a', top:'#0ea5e9', front:'#38bdf8' }),
    // Left & Right Red BLDC Drive Wheels
    makeBox(0.0, 0.31, 0.10, 0.20, 0.06, 0.20, { base:'#dc2626', left:'#ef4444', right:'#991b1b' }),
    makeBox(0.0, -0.31, 0.10, 0.20, 0.06, 0.20, { base:'#dc2626', right:'#ef4444', left:'#991b1b' }),
    // 4 Silver Caster Wheels
    makeBox(0.36, 0.21, 0.05, 0.09, 0.05, 0.09, { base:'#94a3b8' }),
    makeBox(0.36, -0.21, 0.05, 0.09, 0.05, 0.09, { base:'#94a3b8' }),
    makeBox(-0.30, 0.21, 0.05, 0.09, 0.05, 0.09, { base:'#94a3b8' }),
    makeBox(-0.30, -0.21, 0.05, 0.09, 0.05, 0.09, { base:'#94a3b8' }),
    // Mounted Purple GY-BMI160 IMU Module + Blue RP2040-Zero on top deck
    makeBox(0.10, 0.0, 0.41, 0.14, 0.10, 0.03, { base:'#7c3aed', top:'#a78bfa' }),
    makeBox(-0.08, 0.0, 0.41, 0.18, 0.12, 0.035, { base:'#1d4ed8', top:'#3b82f6' }),
    // Glowing green LED on RP2040-Zero
    makeBox(-0.08, 0.0, 0.435, 0.03, 0.03, 0.015, { base:'#10b981', top:'#34d399' }),
  ];
}

function buildPcbModel() {
  return [
    // Perfboard carrier (brown)
    makeBox(0, 0, 0, 1.30, 0.46, 0.04, { base:'#78350f', top:'#92400e', bot:'#451a03' }),
    // Waveshare RP2040-Zero (blue)
    makeBox(-0.30, 0, 0.06, 0.44, 0.34, 0.07, { base:'#1d4ed8', top:'#2563eb' }),
    // USB-C silver port
    makeBox(-0.50, 0, 0.10, 0.14, 0.18, 0.07, { base:'#cbd5e1', top:'#f1f5f9' }),
    // Green WS2812 LED
    makeBox(-0.22, 0, 0.10, 0.05, 0.05, 0.02, { base:'#10b981', top:'#34d399' }),
    // Purple Bosch GY-BMI160 IMU (+X front)
    makeBox(0.32, 0, 0.06, 0.34, 0.26, 0.07, { base:'#6d28d9', top:'#8b5cf6' }),
    // Black BMI160 MEMS IC
    makeBox(0.32, 0, 0.105, 0.10, 0.10, 0.025, { base:'#0f172a', top:'#334155' }),
    // Forward arrow tip (+X)
    makeBox(0.56, 0, 0.04, 0.10, 0.08, 0.03, { base:'#ef4444', top:'#f87171' }),
  ];
}

function rotRPY(pt, r, p, y) {
  let [x, y0, z] = pt;
  // Roll (around X)
  let cr = Math.cos(r), sr = Math.sin(r);
  let y1 = y0*cr - z*sr, z1 = y0*sr + z*cr;
  // Pitch (around Y)
  let cp = Math.cos(p), sp = Math.sin(p);
  let x2 = x*cp + z1*sp, z2 = -x*sp + z1*cp;
  // Yaw (around Z)
  let cy = Math.cos(y), sy = Math.sin(y);
  return [x2*cy - y1*sy, x2*sy + y1*cy, z2];
}

function project(pt, W, H) {
  // Orbit camera around origin (ROS Z-up)
  const cy = Math.cos(camYaw), sy = Math.sin(camYaw);
  let x1 = pt[0]*cy - pt[1]*sy;
  let y1 = pt[0]*sy + pt[1]*cy;
  let z1 = pt[2];

  const cp = Math.cos(camPitch), sp = Math.sin(camPitch);
  let x2 = x1*cp + z1*sp;
  let z2 = -x1*sp + z1*cp;
  let y2 = y1;

  // Camera sits at +camDist along +X looking toward origin
  const depth = camDist - x2;
  const f = Math.min(W, H) * 1.15;
  const sc = f / Math.max(0.3, depth);
  return { sx: W/2 - y2 * sc, sy: H/2 - z2 * sc, depth };
}

function draw3D() {
  const rect = canvas.getBoundingClientRect();
  const dpr = window.devicePixelRatio || 1;
  if (canvas.width !== Math.round(rect.width * dpr) || canvas.height !== Math.round(rect.height * dpr)) {
    canvas.width = Math.round(rect.width * dpr);
    canvas.height = Math.round(rect.height * dpr);
  }
  const W = rect.width, H = rect.height;
  ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
  ctx.clearRect(0, 0, W, H);

  // Smooth shortest-angle interpolation
  const tR = state.roll_deg * Math.PI / 180;
  const tP = state.pitch_deg * Math.PI / 180;
  const tY = state.yaw_deg * Math.PI / 180;
  dispR += (tR - dispR) * 0.35;
  dispP += (tP - dispP) * 0.35;
  let dy = Math.atan2(Math.sin(tY - dispY), Math.cos(tY - dispY));
  dispY += dy * 0.35;

  // 1. Ground Reference Grid (Z = 0)
  ctx.lineWidth = 1;
  for (let i = -2; i <= 2; i += 0.5) {
    ctx.strokeStyle = i === 0 ? 'rgba(56,189,248,0.28)' : 'rgba(148,163,184,0.10)';
    const a1 = project([i, -2, 0], W, H), a2 = project([i, 2, 0], W, H);
    ctx.beginPath(); ctx.moveTo(a1.sx, a1.sy); ctx.lineTo(a2.sx, a2.sy); ctx.stroke();
    const b1 = project([-2, i, 0], W, H), b2 = project([2, i, 0], W, H);
    ctx.beginPath(); ctx.moveTo(b1.sx, b1.sy); ctx.lineTo(b2.sx, b2.sy); ctx.stroke();
  }

  // Compass ring on ground
  ctx.beginPath();
  ctx.strokeStyle = 'rgba(56,189,248,0.22)';
  for (let a = 0; a <= 360; a += 10) {
    const rad = a * Math.PI / 180;
    const p = project([Math.cos(rad)*1.15, Math.sin(rad)*1.15, 0], W, H);
    if (a === 0) ctx.moveTo(p.sx, p.sy); else ctx.lineTo(p.sx, p.sy);
  }
  ctx.stroke();

  // 2. Collect all 3D faces of model (rotated by live BMI160 RPY)
  const boxes = modelMode === 'amr' ? buildAmrModel() : buildPcbModel();
  const polys = [];
  for (const b of boxes) {
    const tv = b.v.map(p => project(rotRPY(p, dispR, dispP, dispY), W, H));
    for (const face of b.f) {
      const pts = face.idx.map(i => tv[i]);
      const avgDepth = pts.reduce((s, p) => s + p.depth, 0) / pts.length;
      polys.push({ pts, col: face.col, depth: avgDepth });
    }
  }
  // Painter's algorithm (back to front)
  polys.sort((a, b) => b.depth - a.depth);
  for (const poly of polys) {
    ctx.beginPath();
    poly.pts.forEach((p, i) => i === 0 ? ctx.moveTo(p.sx, p.sy) : ctx.lineTo(p.sx, p.sy));
    ctx.closePath();
    ctx.fillStyle = poly.col;
    ctx.fill();
    ctx.strokeStyle = 'rgba(255,255,255,0.14)';
    ctx.lineWidth = 1;
    ctx.stroke();
  }

  // 3. Body-attached ROS 2 XYZ axes (X=Red front, Y=Green left, Z=Blue up)
  const orig = project(rotRPY([0, 0, 0.25], dispR, dispP, dispY), W, H);
  const axes = [
    { v:[0.95, 0, 0.25], col:'#f87171', lbl:'+X DEPAN' },
    { v:[0, 0.75, 0.25], col:'#34d399', lbl:'+Y KIRI' },
    { v:[0, 0, 1.00],    col:'#38bdf8', lbl:'+Z ATAS' },
  ];
  for (const ax of axes) {
    const tip = project(rotRPY(ax.v, dispR, dispP, dispY), W, H);
    ctx.beginPath();
    ctx.moveTo(orig.sx, orig.sy);
    ctx.lineTo(tip.sx, tip.sy);
    ctx.strokeStyle = ax.col;
    ctx.lineWidth = 3;
    ctx.stroke();
    ctx.fillStyle = ax.col;
    ctx.font = 'bold 11px JetBrains Mono, monospace';
    ctx.fillText(ax.lbl, tip.sx + 5, tip.sy + 4);
  }
}

function drawCompass() {
  const W = 112, H = 112, cx = 56, cy = 56, r = 46;
  cCtx.clearRect(0, 0, W, H);
  cCtx.beginPath(); cCtx.arc(cx, cy, r, 0, Math.PI*2);
  cCtx.fillStyle = 'rgba(2,6,23,0.75)'; cCtx.fill();
  cCtx.strokeStyle = 'rgba(56,189,248,0.35)'; cCtx.lineWidth = 2; cCtx.stroke();

  cCtx.fillStyle = '#94a3b8'; cCtx.font = 'bold 10px sans-serif'; cCtx.textAlign = 'center';
  cCtx.fillText('0°', cx, 19); cCtx.fillText('180°', cx, 101);
  cCtx.fillText('+90°', 22, 60); cCtx.fillText('-90°', 90, 60);

  // ROS CCW positive yaw arrow (0° pointing up)
  const rad = -dispY - Math.PI/2;
  cCtx.save();
  cCtx.translate(cx, cy);
  cCtx.rotate(-dispY);
  cCtx.beginPath();
  cCtx.moveTo(0, -34); cCtx.lineTo(8, 12); cCtx.lineTo(0, 4); cCtx.lineTo(-8, 12);
  cCtx.closePath();
  cCtx.fillStyle = '#38bdf8'; cCtx.fill();
  cCtx.restore();
}

function drawScope(id, indices, colors, minV, maxV) {
  const sc = document.getElementById(id);
  const rect = sc.getBoundingClientRect();
  const dpr = window.devicePixelRatio || 1;
  if (sc.width !== Math.round(rect.width*dpr) || sc.height !== Math.round(rect.height*dpr)) {
    sc.width = Math.round(rect.width*dpr); sc.height = Math.round(rect.height*dpr);
  }
  const W = rect.width, H = rect.height;
  const g = sc.getContext('2d');
  g.setTransform(dpr, 0, 0, dpr, 0, 0);
  g.clearRect(0, 0, W, H);

  // Zero line
  const zy = H * (maxV / (maxV - minV));
  g.strokeStyle = 'rgba(148,163,184,0.22)'; g.lineWidth = 1;
  g.beginPath(); g.moveTo(0, zy); g.lineTo(W, zy); g.stroke();

  const hist = state.history || [];
  if (hist.length < 2) return;
  for (let k = 0; k < indices.length; k++) {
    const colIdx = indices[k];
    g.strokeStyle = colors[k]; g.lineWidth = 1.8;
    g.beginPath();
    for (let i = 0; i < hist.length; i++) {
      const x = (i / Math.max(1, hist.length - 1)) * W;
      const v = Math.max(minV, Math.min(maxV, hist[i][colIdx]));
      const y = H - ((v - minV) / (maxV - minV)) * H;
      if (i === 0) g.moveTo(x, y); else g.lineTo(x, y);
    }
    g.stroke();
  }
}

async function pollState() {
  try {
    const res = await fetch('/api/state');
    state = await res.json();
    const badge = document.getElementById('conn-badge');
    badge.textContent = state.online ? `LIVE · ${state.rate_hz.toFixed(0)} Hz` : 'OFFLINE';
    badge.classList.toggle('off', !state.online);
    document.getElementById('sub-status').textContent = state.status_msg || 'Bosch GY-BMI160';
    document.getElementById('hud-rate').textContent = `Rate: ${state.rate_hz.toFixed(1)} Hz`;
    document.getElementById('hud-temp').textContent = `Temp: ${state.temp_c.toFixed(1)} °C`;
    document.getElementById('hud-frames').textContent = `Frames: ${state.frames}`;
    document.getElementById('v-roll').textContent = `${state.roll_deg.toFixed(1)}°`;
    document.getElementById('v-pitch').textContent = `${state.pitch_deg.toFixed(1)}°`;
    document.getElementById('v-yaw').textContent = `${state.yaw_deg.toFixed(1)}°`;
    document.getElementById('v-gz').textContent = `${state.gz_dps.toFixed(1)} °/s`;
    document.getElementById('v-gxy').textContent = `${state.gx_dps.toFixed(1)} / ${state.gy_dps.toFixed(1)}`;
    document.getElementById('v-axy').textContent = `${state.ax.toFixed(2)} / ${state.ay.toFixed(2)}`;
    document.getElementById('v-az').textContent = `${state.az.toFixed(2)} m/s²`;
  } catch (e) {}
}

function loop() {
  draw3D();
  drawCompass();
  drawScope('scope-gyro', [0, 1, 2], ['#f87171', '#34d399', '#38bdf8'], -120, 120);
  drawScope('scope-acc', [3, 4, 5], ['#f87171', '#34d399', '#fbbf24'], -15, 15);
  requestAnimationFrame(loop);
}

setInterval(pollState, 33); // ~30 Hz state pull
requestAnimationFrame(loop);
</script>
</body>
</html>
"""


class Handler(BaseHTTPRequestHandler):
    def log_message(self, format, *args):
        return

    def do_GET(self):
        if self.path in ('/', '/index.html'):
            body = HTML_PAGE.encode('utf-8')
            self.send_response(200)
            self.send_header('Content-Type', 'text/html; charset=utf-8')
            self.send_header('Content-Length', str(len(body)))
            self.end_headers()
            self.wfile.write(body)
        elif self.path == '/api/state':
            with state_lock:
                body = json.dumps(imu_state).encode('utf-8')
            self.send_response(200)
            self.send_header('Content-Type', 'application/json')
            self.send_header('Cache-Control', 'no-store')
            self.end_headers()
            self.wfile.write(body)
        else:
            self.send_response(404)
            self.end_headers()

    def do_POST(self):
        if self.path == '/api/zero_yaw':
            yaw_reset_flag.set()
            body = b'{"ok":true}'
        elif self.path == '/api/calibrate':
            yaw_reset_flag.set()
            with serial_fd_lock:
                if serial_fd is not None:
                    try:
                        os.write(serial_fd, b'CAL\n')
                    except Exception:
                        pass
            body = b'{"ok":true}'
        else:
            self.send_response(404)
            self.end_headers()
            return
        self.send_response(200)
        self.send_header('Content-Type', 'application/json')
        self.end_headers()
        self.wfile.write(body)


def main():
    t = threading.Thread(target=reader_worker, daemon=True)
    t.start()
    srv = ThreadingHTTPServer(('0.0.0.0', PORT), Handler)
    print(f'[POLEBOT 3D IMU Visualizer] Running at http://127.0.0.1:{PORT}', flush=True)
    try:
        srv.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        srv.shutdown()


if __name__ == '__main__':
    main()
