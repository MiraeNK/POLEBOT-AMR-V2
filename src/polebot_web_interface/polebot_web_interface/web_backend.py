import csv
import datetime
import glob
import importlib.util
import io
import os
import signal
import socket
import subprocess
import json
import time
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, HistoryPolicy
from std_msgs.msg import String
from nav_msgs.msg import OccupancyGrid
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import threading
from urllib.parse import urlparse, parse_qs
import mimetypes

SIM_MODE = os.environ.get('POLEBOT_SIM_MODE', '0').lower() in ('1', 'true', 'yes')

# Latest cached hardware discovery report received on /hardware/status
latest_hardware_report = None
hardware_report_lock = threading.Lock()
history_lock = threading.Lock()
map_cache_lock = threading.Lock()
latest_map_grid = None
active_nav_map = ''
active_motor_protocol = None  # 'canopen' or 'rp2040_rs485' (lazy-initialized from hardware)


def _load_map_grid_from_disk(maps_dir: str, map_yaml_name: str):
    """Parse a ROS map .yaml + binary/ASCII .pgm into standard OccupancyGrid JSON."""
    yaml_path = os.path.join(maps_dir, map_yaml_name)
    if not os.path.isfile(yaml_path):
        return None
    meta = {}
    with open(yaml_path, 'r', encoding='utf-8') as f:
        for line in f:
            line = line.split('#', 1)[0].strip()
            if ':' not in line:
                continue
            k, v = line.split(':', 1)
            meta[k.strip()] = v.strip()
    img_rel = meta.get('image', '').strip('"\'')
    if not img_rel:
        return None
    img_path = img_rel if os.path.isabs(img_rel) else os.path.join(os.path.dirname(yaml_path), img_rel)
    if not os.path.isfile(img_path):
        return None

    resolution = float(meta.get('resolution', '0.05'))
    origin_str = meta.get('origin', '[0, 0, 0]').strip('[] ')
    origin_parts = [float(x.strip()) for x in origin_str.split(',') if x.strip()]
    ox = origin_parts[0] if len(origin_parts) > 0 else 0.0
    oy = origin_parts[1] if len(origin_parts) > 1 else 0.0
    negate = int(float(meta.get('negate', '0')))
    occ_th = float(meta.get('occupied_thresh', '0.65'))
    free_th = float(meta.get('free_thresh', '0.196'))

    # Read PGM using Pillow (installed in container) or fallback binary P5 parser
    width = height = 0
    pixels = []
    try:
        from PIL import Image
        im = Image.open(img_path).convert('L')
        width, height = im.size
        raw_bytes = im.tobytes()
        pixels = list(raw_bytes)
    except Exception:
        with open(img_path, 'rb') as f:
            magic = f.readline().strip()
            if magic != b'P5':
                return None
            tokens = []
            while len(tokens) < 3:
                ln = f.readline()
                if not ln:
                    break
                ln = ln.split(b'#', 1)[0].strip()
                if ln:
                    tokens.extend(ln.split())
            width, height, _maxv = int(tokens[0]), int(tokens[1]), int(tokens[2])
            pixels = list(f.read(width * height))

    if width <= 0 or height <= 0 or len(pixels) < width * height:
        return None

    # ROS map_server stores row 0 at BOTTOM of image (flip vertically from top-down PGM)
    grid_data = [0] * (width * height)
    for row in range(height):
        src_row = (height - 1 - row) * width
        dst_row = row * width
        for col in range(width):
            p = pixels[src_row + col]
            occ_prob = (p / 255.0) if negate else ((255.0 - p) / 255.0)
            if occ_prob > occ_th:
                grid_data[dst_row + col] = 100
            elif occ_prob < free_th:
                grid_data[dst_row + col] = 0
            else:
                grid_data[dst_row + col] = -1

    return {
        'info': {
            'width': width,
            'height': height,
            'resolution': resolution,
            'origin': {
                'position': {'x': ox, 'y': oy, 'z': 0.0},
                'orientation': {'x': 0.0, 'y': 0.0, 'z': 0.0, 'w': 1.0},
            },
        },
        'data': grid_data,
        'map_name': map_yaml_name,
    }


def _now_iso() -> str:
    return datetime.datetime.now().astimezone().isoformat(timespec='seconds')


def _get_logs_dir() -> str:
    maps_env = os.environ.get('POLEBOT_MAPS_DIR', '')
    if maps_env:
        ws_root = os.path.dirname(os.path.abspath(maps_env))
        logs_dir = os.path.join(ws_root, 'logs')
        os.makedirs(logs_dir, exist_ok=True)
        return logs_dir
    d = os.path.dirname(os.path.realpath(__file__))
    for _ in range(10):
        if os.path.isdir(os.path.join(d, 'src')) and os.path.isdir(os.path.join(d, 'maps')):
            logs_dir = os.path.join(d, 'logs')
            os.makedirs(logs_dir, exist_ok=True)
            return logs_dir
        parent = os.path.dirname(d)
        if parent == d:
            break
        d = parent
    fallback = os.path.join(os.path.expanduser('~'), 'Desktop', 'AMR-AGV-FMR TA POLMAN 2026', 'POLEBOT-AMR-V2', 'logs')
    os.makedirs(fallback, exist_ok=True)
    return fallback


def _missions_file() -> str:
    return os.path.join(_get_logs_dir(), 'mission_history.jsonl')


def _activity_file() -> str:
    return os.path.join(_get_logs_dir(), 'activity_log.jsonl')


def _append_activity_log(category: str, event: str, details: str = '', level: str = 'INFO', actor: str = 'system'):
    rec = {
        'id': f'log-{int(time.time() * 1000)}',
        'timestamp': _now_iso(),
        'category': str(category or 'SYSTEM').upper(),
        'level': str(level or 'INFO').upper(),
        'actor': str(actor or 'system'),
        'event': str(event or ''),
        'details': str(details or ''),
    }
    with history_lock:
        try:
            with open(_activity_file(), 'a', encoding='utf-8') as f:
                f.write(json.dumps(rec, ensure_ascii=False) + '\n')
        except Exception:
            pass
    return rec


def _read_jsonl(path: str, limit: int = 200):
    items = []
    with history_lock:
        if not os.path.isfile(path):
            return []
        try:
            with open(path, 'r', encoding='utf-8') as f:
                for line in f:
                    line = line.strip()
                    if not line:
                        continue
                    try:
                        items.append(json.loads(line))
                    except Exception:
                        pass
        except Exception:
            return []
    items.reverse()
    return items[:max(1, limit)]


def _upsert_mission(payload: dict):
    mid = str(payload.get('id') or f'mission-{int(time.time() * 1000)}')
    now = _now_iso()
    with history_lock:
        path = _missions_file()
        records = []
        if os.path.isfile(path):
            try:
                with open(path, 'r', encoding='utf-8') as f:
                    for line in f:
                        line = line.strip()
                        if line:
                            try:
                                records.append(json.loads(line))
                            except Exception:
                                pass
            except Exception:
                records = []

        found = None
        for r in records:
            if r.get('id') == mid:
                found = r
                break

        if found is None:
            rec = {
                'id': mid,
                'timestamp': payload.get('timestamp') or now,
                'completed_at': payload.get('completed_at') or '',
                'duration_s': payload.get('duration_s'),
                'role': str(payload.get('role') or 'operator'),
                'username': str(payload.get('username') or payload.get('role') or 'operator'),
                'map_name': str(payload.get('map_name') or active_nav_map or '-'),
                'mission_type': str(payload.get('mission_type') or 'single_goal'),
                'target_x': payload.get('target_x'),
                'target_y': payload.get('target_y'),
                'target_yaw_deg': payload.get('target_yaw_deg'),
                'waypoints_count': int(payload.get('waypoints_count') or 1),
                'distance_m': payload.get('distance_m'),
                'status': str(payload.get('status') or 'STARTED').upper(),
                'notes': str(payload.get('notes') or ''),
            }
            records.append(rec)
            saved = rec
        else:
            for k in ('completed_at', 'duration_s', 'status', 'notes', 'distance_m', 'map_name',
                      'target_x', 'target_y', 'target_yaw_deg', 'waypoints_count', 'mission_type'):
                if k in payload and payload[k] is not None and payload[k] != '':
                    found[k] = payload[k]
            found['status'] = str(found.get('status') or 'STARTED').upper()
            if found['status'] in ('SUCCEEDED', 'CANCELED', 'ABORTED', 'FAILED') and not found.get('completed_at'):
                found['completed_at'] = now
            if found.get('completed_at') and found.get('timestamp') and found.get('duration_s') is None:
                try:
                    t0 = datetime.datetime.fromisoformat(found['timestamp'])
                    t1 = datetime.datetime.fromisoformat(found['completed_at'])
                    found['duration_s'] = round(max(0.0, (t1 - t0).total_seconds()), 1)
                except Exception:
                    pass
            saved = found

        # Keep latest 1000 missions on disk
        records = records[-1000:]
        try:
            with open(path, 'w', encoding='utf-8') as f:
                for r in records:
                    f.write(json.dumps(r, ensure_ascii=False) + '\n')
        except Exception:
            pass
    return saved


def _records_to_csv(records, columns) -> bytes:
    buf = io.StringIO()
    writer = csv.DictWriter(buf, fieldnames=columns, extrasaction='ignore')
    writer.writeheader()
    for r in records:
        writer.writerow(r)
    return buf.getvalue().encode('utf-8')


def _find_bringup_script(filename: str):
    """Locate a Python script inside `polebot_bringup` (source tree or installed lib)."""
    d = os.path.dirname(os.path.realpath(__file__))
    for _ in range(10):
        cand = os.path.join(d, 'src', 'polebot_bringup', 'scripts', filename)
        if os.path.isfile(cand):
            return cand
        parent = os.path.dirname(d)
        if parent == d:
            break
        d = parent
    try:
        from ament_index_python.packages import get_package_prefix
        cand = os.path.join(get_package_prefix('polebot_bringup'), 'lib', 'polebot_bringup', filename)
        if os.path.isfile(cand):
            return cand
    except Exception:
        pass
    return None


def _load_plugin_manager():
    script_path = _find_bringup_script('plugin_manager.py')
    if not script_path:
        return None
    try:
        spec = importlib.util.spec_from_file_location('polebot_plugin_manager', script_path)
        mod = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(mod)
        return mod.PolebotPluginManager(sim_mode=SIM_MODE)
    except Exception:
        return None


plugin_manager = _load_plugin_manager()


def _run_on_demand_hardware_scan():
    script_path = _find_bringup_script('hardware_discovery_node.py')
    if not script_path:
        return {'status': 'error', 'message': 'hardware_discovery_node.py not found'}
    try:
        res = subprocess.run(
            ['python3', script_path, '--once', '--json', '--no-modbus'],
            capture_output=True, text=True, timeout=8.0
        )
        if res.returncode == 0 and res.stdout.strip():
            return json.loads(res.stdout)
        return {'status': 'error', 'message': res.stderr.strip() or 'hardware scan failed'}
    except Exception as exc:
        return {'status': 'error', 'message': str(exc)}


_IGNORED_PROC_NAMES = frozenset({
    'bash', 'sh', 'zsh', 'dash', 'grep', 'rg', 'pgrep', 'pkill',
    'cat', 'less', 'tail', 'head', 'vim', 'nano', 'code', 'cursor', 'antigravity',
})


def _is_process_pattern_running(pattern: str) -> bool:
    my_pid = os.getpid()
    pat_base = os.path.basename(pattern)
    try:
        entries = os.listdir('/proc')
    except OSError:
        return False
    for entry in entries:
        if not entry.isdigit():
            continue
        pid = int(entry)
        if pid == my_pid:
            continue
        try:
            with open(f'/proc/{pid}/stat', 'r', encoding='utf-8', errors='ignore') as sf:
                stat_txt = sf.read()
            rparen = stat_txt.rfind(')')
            if rparen != -1:
                state_fields = stat_txt[rparen + 2:].split()
                if state_fields and state_fields[0] == 'Z':
                    continue
            with open(f'/proc/{pid}/cmdline', 'rb') as cf:
                raw = cf.read()
        except OSError:
            continue
        if not raw:
            continue
        argv = [part.decode('utf-8', errors='ignore') for part in raw.split(b'\x00') if part]
        if not argv:
            continue
        cmd0_base = os.path.basename(argv[0])
        if cmd0_base in _IGNORED_PROC_NAMES:
            continue
        # Ignore ROS 2 CLI inspection commands (e.g. `ros2 topic echo /polebot/roboteq_canopen_node/status`)
        if cmd0_base.startswith('python') and len(argv) >= 3 and os.path.basename(argv[1]) == 'ros2':
            if argv[2] in ('topic', 'node', 'param', 'service', 'action', 'interface', 'pkg', 'bag'):
                continue
        if cmd0_base == 'ros2' and len(argv) >= 2 and argv[1] in (
            'topic', 'node', 'param', 'service', 'action', 'interface', 'pkg', 'bag'
        ):
            continue
        # Match actual executable basename (C++ node) or script basename (python3 <node.py>)
        if cmd0_base == pat_base or cmd0_base == f'{pat_base}.py':
            return True
        if cmd0_base.startswith('python') and len(argv) >= 2:
            arg1_base = os.path.basename(argv[1])
            if arg1_base == pat_base or arg1_base == f'{pat_base}.py':
                return True
        # Match explicit ROS 2 node rename flag (__node:=<pattern>)
        for arg in argv:
            if arg == f'__node:={pat_base}' or arg.endswith(f'/{pat_base}') or arg.endswith(f'/{pat_base}.py'):
                if arg.startswith('__node:=') or (arg == argv[0]) or (cmd0_base.startswith('python') and arg == argv[1]):
                    return True
    return False


def _stop_external_pattern(pattern: str):
    try:
        subprocess.run(['pkill', '-INT', '-f', pattern], capture_output=True)
    except Exception:
        pass


def _get_can_state(iface: str = 'can0') -> str:
    try:
        res = subprocess.run(['ip', '-br', 'link', 'show', iface], capture_output=True, text=True)
        if res.returncode != 0:
            return 'MISSING'
        line = res.stdout.strip()
        if ' UP ' in f' {line} ':
            return 'UP'
        return 'DOWN'
    except Exception:
        return 'UNKNOWN'


def _is_rp2040_tty(dev_path: str) -> bool:
    """Return True only if dev_path belongs to a Raspberry Pi / Waveshare RP2040 USB serial device."""
    tty_name = os.path.basename(os.path.realpath(dev_path))
    sys_dev = os.path.realpath(f'/sys/class/tty/{tty_name}/device')
    cur = sys_dev
    for _ in range(5):
        vid_f = os.path.join(cur, 'idVendor')
        prod_f = os.path.join(cur, 'product')
        if os.path.isfile(vid_f):
            try:
                vid = open(vid_f, encoding='utf-8').read().strip().lower()
                prod = open(prod_f, encoding='utf-8').read().strip().lower() if os.path.isfile(prod_f) else ''
                return vid == '2e8a' or any(k in prod for k in ('micropython', 'rp2040', 'pico'))
            except OSError:
                return False
        parent = os.path.dirname(cur)
        if parent == cur:
            break
        cur = parent
    return False


def _detect_rp2040_port() -> str:
    by_id = sorted(glob.glob('/dev/serial/by-id/*MicroPython*'))
    if by_id:
        return os.path.realpath(by_id[0])
    for dev in sorted(glob.glob('/dev/ttyACM*')):
        if _is_rp2040_tty(dev):
            return dev
    return ''


def _is_plc_tcp_reachable(host: str = '192.168.3.250', port: int = 5007, timeout: float = 0.25) -> bool:
    try:
        with socket.create_connection((host, port), timeout=timeout):
            return True
    except OSError:
        return False


def _get_motor_protocol() -> str:
    global active_motor_protocol
    if active_motor_protocol is None:
        # Auto-select RP2040 RS485 when CANable is absent and RP2040-Zero is plugged in
        if _get_can_state('can0') != 'UP' and _detect_rp2040_port():
            active_motor_protocol = 'rp2040_rs485'
        else:
            active_motor_protocol = 'canopen'
    return active_motor_protocol


def _is_any_motor_driver_running() -> bool:
    return (
        _is_process_pattern_running('roboteq_canopen_node')
        or _is_process_pattern_running('rp2040_rs485_motor_node')
    )


def _ensure_plc_bridge_started():
    if _is_process_pattern_running('fx5u_plc_bridge_node'):
        return True
    if processes['plc'] is not None and processes['plc'].poll() is None:
        return True
    try:
        from ament_index_python.packages import get_package_share_directory
        plc_yaml = os.path.join(
            get_package_share_directory('polebot_bringup'),
            'config', 'fx5u_plc_params.yaml'
        )
        processes['plc'] = subprocess.Popen(
            ['ros2', 'run', 'polebot_bringup', 'fx5u_plc_bridge_node.py',
             '--ros-args', '--params-file', plc_yaml],
            preexec_fn=os.setsid
        )
        return True
    except Exception:
        return False


def _build_motor_launch_cmd():
    proto = _get_motor_protocol()
    if proto == 'rp2040_rs485':
        plc_live = _is_process_pattern_running('fx5u_plc_bridge_node') or _is_plc_tcp_reachable()
        if plc_live:
            _ensure_plc_bridge_started()
            return (
                ['ros2', 'launch', 'polebot_bringup', 'polebot_motor_rs485.launch.py',
                 'require_plc_enable:=true', 'auto_enable:=false'],
                'Started RP2040-Zero RS485 Motor Bridge (115200 bps) + FX5U PLC Interlock',
            )
        return (
            ['ros2', 'launch', 'polebot_bringup', 'polebot_motor_rs485.launch.py',
             'require_plc_enable:=false', 'auto_enable:=true'],
            'Started RP2040-Zero RS485 Motor Bridge (115200 bps · Bench Mode, No PLC)',
        )
    if _is_process_pattern_running('fx5u_plc_bridge_node'):
        return (
            ['ros2', 'launch', 'polebot_bringup', 'polebot_motor.launch.py',
             'require_plc_enable:=true'],
            'Started Roboteq FBLG2360T CANopen + FX5U PLC Interlock',
        )
    return (
        ['ros2', 'launch', 'polebot_bringup', 'polebot_teleop_plc.launch.py'],
        'Started Roboteq FBLG2360T CANopen + FX5U PLC Interlock',
    )


def _safe_kill_proc(proc, escalate_sigkill: bool = False, timeout: float = 2.0):
    if proc is not None and proc.poll() is None:
        try:
            pgid = os.getpgid(proc.pid)
            os.killpg(pgid, signal.SIGINT)
            if escalate_sigkill:
                try:
                    proc.wait(timeout=timeout)
                except Exception:
                    try:
                        os.killpg(pgid, signal.SIGKILL)
                    except (ProcessLookupError, PermissionError, OSError):
                        pass
        except (ProcessLookupError, PermissionError, OSError):
            pass


def _parse_limit(qs: dict, default: int = 100, max_val: int = 2000) -> int:
    try:
        val = int(qs.get('limit', [str(default)])[0])
        return max(1, min(max_val, val))
    except (ValueError, TypeError, IndexError):
        return default


def _sanitize_map_basename(name: str, default: str = 'polebot_map') -> str:
    raw = os.path.basename(str(name or '').strip())
    cleaned = ''.join(ch for ch in raw if ch.isalnum() or ch in ('_', '-', '.')).strip('.')
    return cleaned or default


def _safe_join_under(base_dir: str, rel_path: str):
    base_real = os.path.realpath(base_dir)
    cand = os.path.realpath(os.path.join(base_real, str(rel_path or '').lstrip('/')))
    if cand == base_real or cand.startswith(base_real + os.sep):
        return cand
    return None


def _select_default_map(maps_dir: str) -> str:
    if os.path.isdir(maps_dir):
        avail = sorted(
            f for f in os.listdir(maps_dir)
            if f.endswith('.yaml') and not f.endswith('_mask.yaml') and not f.endswith('_raw.yaml')
        )
        if 'RUANG_KELAS_B206.yaml' in avail:
            return 'RUANG_KELAS_B206.yaml'
        if avail:
            return avail[0]
    return 'RUANG_KELAS_B206.yaml'


# Global state to keep track of processes
processes = {
    'plc': None,
    'motor': None,
    'slam': None,
    'nav': None,
    'research': None
}

active_motion_mode = {
    'controller': 'native',
    'planner': 'native'
}

class RequestHandler(BaseHTTPRequestHandler):
    def handle(self):
        try:
            super().handle()
        except (BrokenPipeError, ConnectionResetError, ConnectionAbortedError):
            pass

    def log_message(self, format, *args):
        msg = format % args if args else format
        if ('GET /api/status' in msg or 'GET /api/zones' in msg or
                'GET /api/history/' in msg or 'GET /favicon.ico' in msg):
            return
        super().log_message(format, *args)

    def _safe_write(self, data: bytes):
        try:
            self.wfile.write(data)
        except (BrokenPipeError, ConnectionResetError, ConnectionAbortedError):
            pass

    def get_src_dir(self):
        # Try source directory first for live editing (no rebuild needed)
        # Walk upward from installed __file__ to find the workspace root
        d = os.path.dirname(os.path.abspath(__file__))
        for _ in range(10):
            candidate = os.path.join(d, 'src', 'polebot_web_interface', 'www', 'NavDashboard')
            if os.path.exists(candidate):
                return candidate
            parent = os.path.dirname(d)
            if parent == d:
                break
            d = parent
        # Otherwise fallback to install share directory
        from ament_index_python.packages import get_package_share_directory
        return os.path.join(get_package_share_directory('polebot_web_interface'), 'www', 'NavDashboard')

    def get_maps_dir(self):
        if os.environ.get('POLEBOT_MAPS_DIR'):
            return os.environ['POLEBOT_MAPS_DIR']
        if os.environ.get('POLEBOT_WS_DIR'):
            return os.path.join(os.environ['POLEBOT_WS_DIR'], 'maps')
        starts = [os.path.realpath(__file__)]
        try:
            from ament_index_python.packages import get_package_share_directory
            starts.append(get_package_share_directory('polebot_web_interface'))
        except Exception:
            pass
        for start in starts:
            d = os.path.dirname(start)
            for _ in range(10):
                if os.path.isdir(os.path.join(d, 'maps')) and os.path.isdir(os.path.join(d, 'src')):
                    return os.path.join(d, 'maps')
                parent = os.path.dirname(d)
                if parent == d:
                    break
                d = parent
        return os.path.join(
            os.path.expanduser('~'), 'Desktop', 'AMR-AGV-FMR TA POLMAN 2026', 'POLEBOT-AMR-V2', 'maps'
        )

    def _set_headers(self, status=200, content_type='application/json'):
        self.send_response(status)
        self.send_header('Content-type', content_type)
        self.send_header('Access-Control-Allow-Origin', '*')
        # Prevent browser caching so edits take effect immediately
        self.send_header('Cache-Control', 'no-store, no-cache, must-revalidate, max-age=0')
        self.send_header('Pragma', 'no-cache')
        self.send_header('Expires', '0')
        self.end_headers()

    def do_GET(self):
        parsed_path = urlparse(self.path).path
        
        if parsed_path == '/api/status':
            self._set_headers()
            plc_running = (
                (processes['plc'] is not None and processes['plc'].poll() is None)
                or _is_process_pattern_running('fx5u_plc_bridge_node')
            )
            motor_running = (
                True if SIM_MODE else (
                    (processes['motor'] is not None and processes['motor'].poll() is None)
                    or _is_any_motor_driver_running()
                )
            )
            motor_driver = (
                'rp2040_rs485' if _is_process_pattern_running('rp2040_rs485_motor_node')
                else ('canopen' if _is_process_pattern_running('roboteq_canopen_node') else '')
            )
            lidar_running = _is_process_pattern_running('autonics_lsc_lidar')
            slam_running = (
                (processes['slam'] is not None and processes['slam'].poll() is None)
                or _is_process_pattern_running('async_slam_toolbox_node')
            )
            nav_running = (
                (processes['nav'] is not None and processes['nav'].poll() is None)
                or _is_process_pattern_running('bt_navigator')
            )
            status = {
                'plc': plc_running,
                'can0': _get_can_state('can0'),
                'motor': motor_running,
                'motor_protocol': _get_motor_protocol(),
                'motor_driver': motor_driver,
                'rp2040_port': _detect_rp2040_port(),
                'lidar': lidar_running,
                'slam': slam_running,
                'nav': nav_running,
                'sim_mode': SIM_MODE,
                'active_map': active_nav_map,
            }
            self._safe_write(json.dumps(status).encode('utf-8'))
            return

        if parsed_path == '/api/history/missions':
            self._set_headers()
            qs = parse_qs(urlparse(self.path).query)
            limit = _parse_limit(qs, default=100, max_val=1000)
            items = _read_jsonl(_missions_file(), limit=limit)
            summary = {
                'total': len(items),
                'succeeded': sum(1 for m in items if m.get('status') == 'SUCCEEDED'),
                'canceled': sum(1 for m in items if m.get('status') == 'CANCELED'),
                'failed': sum(1 for m in items if m.get('status') in ('FAILED', 'ABORTED')),
                'active': sum(1 for m in items if m.get('status') in ('STARTED', 'NAVIGATING')),
            }
            self._safe_write(json.dumps({'missions': items, 'summary': summary, 'logs_dir': _get_logs_dir()}).encode('utf-8'))
            return

        if parsed_path == '/api/history/missions/export.csv':
            items = _read_jsonl(_missions_file(), limit=1000)
            cols = ['id', 'timestamp', 'completed_at', 'duration_s', 'role', 'username',
                    'map_name', 'mission_type', 'target_x', 'target_y', 'target_yaw_deg',
                    'waypoints_count', 'distance_m', 'status', 'notes']
            csv_bytes = _records_to_csv(items, cols)
            self.send_response(200)
            self.send_header('Content-type', 'text/csv; charset=utf-8')
            self.send_header('Content-Disposition', 'attachment; filename="polebot_mission_history.csv"')
            self.send_header('Access-Control-Allow-Origin', '*')
            self.end_headers()
            self._safe_write(csv_bytes)
            return

        if parsed_path == '/api/history/logs':
            self._set_headers()
            qs = parse_qs(urlparse(self.path).query)
            limit = _parse_limit(qs, default=200, max_val=2000)
            cat = qs.get('category', [''])[0].strip().upper()
            items = _read_jsonl(_activity_file(), limit=max(limit, 500))
            if cat and cat != 'ALL':
                items = [x for x in items if x.get('category') == cat]
            self._safe_write(json.dumps({'logs': items[:limit], 'logs_dir': _get_logs_dir()}).encode('utf-8'))
            return

        if parsed_path == '/api/history/logs/export.csv':
            items = _read_jsonl(_activity_file(), limit=2000)
            cols = ['id', 'timestamp', 'category', 'level', 'actor', 'event', 'details']
            csv_bytes = _records_to_csv(items, cols)
            self.send_response(200)
            self.send_header('Content-type', 'text/csv; charset=utf-8')
            self.send_header('Content-Disposition', 'attachment; filename="polebot_activity_log.csv"')
            self.send_header('Access-Control-Allow-Origin', '*')
            self.end_headers()
            self._safe_write(csv_bytes)
            return
            
        if parsed_path == '/api/maps':
            self._set_headers()
            maps_dir = self.get_maps_dir()
            map_files = []
            if os.path.exists(maps_dir):
                for f in os.listdir(maps_dir):
                    if f.endswith('.yaml') and not f.endswith('_mask.yaml'):
                        map_files.append(f)
            self._safe_write(json.dumps({'maps': sorted(map_files), 'maps_dir': maps_dir}).encode('utf-8'))
            return

        if parsed_path == '/api/map_grid':
            qs = parse_qs(urlparse(self.path).query)
            req_map = _sanitize_map_basename(qs.get('map', [''])[0], default='') if qs.get('map', [''])[0].strip() else ''
            grid = None
            if req_map:
                grid = _load_map_grid_from_disk(self.get_maps_dir(), req_map)
            if grid is None:
                with map_cache_lock:
                    grid = latest_map_grid
            if grid is None and active_nav_map:
                grid = _load_map_grid_from_disk(self.get_maps_dir(), active_nav_map)
            if grid is not None:
                self._set_headers(200, 'application/json')
                self._safe_write(json.dumps(grid).encode('utf-8'))
            else:
                self._set_headers(404, 'application/json')
                self._safe_write(json.dumps({'status': 'error', 'message': 'No map available yet'}).encode('utf-8'))
            return

        if parsed_path == '/api/zones':
            self._set_headers()
            maps_dir = self.get_maps_dir()
            zones_file = os.path.join(maps_dir, 'zones.json')
            zones = []
            if os.path.exists(zones_file):
                try:
                    with open(zones_file, 'r') as f:
                        zones = json.load(f)
                except Exception:
                    zones = []
            self._safe_write(json.dumps({'zones': zones}).encode('utf-8'))
            return

        if parsed_path == '/api/motion_modes':
            self._set_headers()
            data = {
                'active': active_motion_mode,
                'status': {
                    'research_running': processes['research'] is not None and processes['research'].poll() is None
                },
                'options': {
                    'controllers': [
                        {
                            'id': 'native',
                            'name': 'Native RPP (Regulated Pure Pursuit)',
                            'badge': 'Standard V2',
                            'description': 'Nav2 Regulated Pure Pursuit with velocity smoother, FootprintApproach collision monitor & backup-reroute BT',
                            'params': {'controller': 'RegulatedPurePursuit', 'max_vel_x': '0.15 m/s', 'max_vel_theta': '0.20 rad/s', 'recovery': 'BackUp + Reroute'}
                        },
                        {
                            'id': 'pid',
                            'name': 'PID Profiled (S-Curve)',
                            'badge': 'S-Curve Gain Scheduling',
                            'description': 'PI(t)D(t)-Pure Pursuit with S-curve jerk-limited motion profiling',
                            'params': {'profile': 's_curve', 'v_max': '0.18 m/s', 'max_jerk': '0.16 m/s³', 'kp_cruise': '3.2', 'kp_lin': '0.35'}
                        },
                        {
                            'id': 'smc',
                            'name': 'SMC (Sliding Mode)',
                            'badge': 'Alipour Dynamic Inversion',
                            'description': 'Sliding Mode Controller on polar errors (rho, phi) with obstacle guard',
                            'params': {'formulation': 'Alipour et al. 2019', 'lambda1': '0.5', 'lambda2': '1.5', 'K1': '2.0', 'K2': '10.0'}
                        }
                    ],
                    'planners': [
                        {
                            'id': 'native',
                            'name': 'Native Nav2 (Costmap A*)',
                            'badge': 'Standard OK',
                            'description': 'Global costmap-based Navfn planner with keepout & speed filters',
                            'params': {'type': 'nav2_navfn_planner', 'use_astar': 'true', 'costmap': 'global_costmap'}
                        },
                        {
                            'id': 'bfs',
                            'name': 'BFS (Breadth-First Search)',
                            'badge': 'Uniform Wavefront',
                            'description': '8-connected BFS grid planner with string pulling & non-holonomic fillet curves',
                            'params': {'type': 'BFS 8-connected', 'step': '0.08 m', 'fillet_r_min': '0.25 m'}
                        },
                        {
                            'id': 'astar',
                            'name': 'A* Euclidean Optimal',
                            'badge': 'Optimal Clearance',
                            'description': 'A* shortest path search with distance-transform obstacle clearance penalty',
                            'params': {'type': 'A* Heuristic', 'clearance_weight': '0.08', 'step': '0.08 m'}
                        }
                    ]
                }
            }
            self._safe_write(json.dumps(data).encode('utf-8'))
            return

        if parsed_path == '/api/hardware/devices':
            global latest_hardware_report
            self._set_headers()
            qs = parse_qs(urlparse(self.path).query)
            force_rescan = qs.get('rescan', ['0'])[0].lower() in ('1', 'true', 'yes')
            report = None
            if not force_rescan:
                with hardware_report_lock:
                    report = latest_hardware_report
            if report is None:
                report = _run_on_demand_hardware_scan()
                if isinstance(report, dict) and 'devices' in report:
                    with hardware_report_lock:
                        latest_hardware_report = report
            self._safe_write(json.dumps(report).encode('utf-8'))
            return

        if parsed_path == '/api/plugins':
            self._set_headers()
            global plugin_manager
            if plugin_manager is None:
                plugin_manager = _load_plugin_manager()
            if plugin_manager is None:
                self._safe_write(json.dumps({'status': 'error', 'message': 'Plugin manager unavailable'}).encode('utf-8'))
            else:
                self._safe_write(json.dumps(plugin_manager.get_catalog(reload_disk=True)).encode('utf-8'))
            return

        # Serve static files
        if parsed_path == '/api/robot_description':
            from ament_index_python.packages import get_package_share_directory
            desc_dir = get_package_share_directory('polebot_description')
            xacro_path = os.path.join(desc_dir, 'urdf', 'polebot.urdf.xacro')
            if os.path.exists(xacro_path):
                try:
                    result = subprocess.run(['xacro', xacro_path], capture_output=True, text=True, check=True)
                    self._set_headers(200, 'application/xml')
                    self._safe_write(result.stdout.encode('utf-8'))
                except Exception as e:
                    self._set_headers(500, 'text/plain')
                    self._safe_write(f"Error running xacro: {e}".encode('utf-8'))
            else:
                self._set_headers(404, 'text/plain')
                self._safe_write(b"XACRO not found")
            return
            
        elif parsed_path.startswith('/models/polebot_description/'):
            from ament_index_python.packages import get_package_share_directory
            desc_dir = get_package_share_directory('polebot_description')
            rel_path = parsed_path[len('/models/polebot_description/'):]
            file_path = _safe_join_under(desc_dir, rel_path)
        else:
            base_dir = self.get_src_dir()
            if parsed_path == '/' or parsed_path == '/NavDashboard' or parsed_path == '/NavDashboard/':
                parsed_path = '/index.html'
            elif parsed_path == '/favicon.ico':
                parsed_path = '/assets/logo-polman.png'
            file_path = _safe_join_under(base_dir, parsed_path)
        
        if file_path and os.path.exists(file_path) and not os.path.isdir(file_path):
            mime_type, _ = mimetypes.guess_type(file_path)
            self._set_headers(200, mime_type or 'application/octet-stream')
            with open(file_path, 'rb') as f:
                self._safe_write(f.read())
        else:
            self._set_headers(404, 'text/html')
            self._safe_write(b"404 Not Found")

    def do_POST(self):
        global active_nav_map, active_motor_protocol
        parsed_path = urlparse(self.path).path
        response = {'status': 'success'}

        if parsed_path == '/api/motor/protocol':
            content_length = int(self.headers.get('Content-Length', 0))
            proto = ''
            if content_length > 0:
                try:
                    data = json.loads(self.rfile.read(content_length).decode('utf-8'))
                    proto = str(data.get('protocol') or '').strip().lower()
                except Exception:
                    pass
            if proto not in ('canopen', 'rp2040_rs485'):
                response = {'status': 'error', 'message': 'Protocol must be canopen or rp2040_rs485'}
            else:
                if not SIM_MODE:
                    _safe_kill_proc(processes['motor'])
                    processes['motor'] = None
                    _stop_external_pattern('roboteq_canopen_node')
                    _stop_external_pattern('rp2040_rs485_motor_node')
                    _stop_external_pattern('cmd_vel_safety_gate')
                active_motor_protocol = proto
                port_now = _detect_rp2040_port()
                label = f'RP2040 RS485 ({port_now or "no USB"})' if proto == 'rp2040_rs485' else 'CANopen (can0 @ 250 kbps)'
                response['protocol'] = active_motor_protocol
                response['rp2040_port'] = port_now
                response['message'] = f'Protokol motor diganti ke {label}'
                _append_activity_log('MOTOR', f'Switch Motor Protocol -> {proto}', response['message'], 'INFO', 'engineer')

        elif parsed_path == '/api/launch/plc':
            if _is_process_pattern_running('fx5u_plc_bridge_node'):
                response['message'] = 'FX5U PLC SLMP bridge already running'
            elif processes['plc'] is None or processes['plc'].poll() is not None:
                from ament_index_python.packages import get_package_share_directory
                plc_yaml = os.path.join(
                    get_package_share_directory('polebot_bringup'),
                    'config', 'fx5u_plc_params.yaml'
                )
                processes['plc'] = subprocess.Popen(
                    ['ros2', 'run', 'polebot_bringup', 'fx5u_plc_bridge_node.py',
                     '--ros-args', '--params-file', plc_yaml],
                    preexec_fn=os.setsid
                )
                response['message'] = 'Started FX5U SLMP 3E Binary bridge (192.168.3.250:5007)'
                _append_activity_log('PLC', 'Start FX5U PLC Bridge', response['message'], 'INFO', 'engineer')

        elif parsed_path == '/api/kill/plc':
            _safe_kill_proc(processes['plc'])
            processes['plc'] = None
            _stop_external_pattern('fx5u_plc_bridge_node')
            response['message'] = 'Stopped FX5U PLC SLMP bridge'
            _append_activity_log('PLC', 'Stop FX5U PLC Bridge', response['message'], 'WARN', 'engineer')

        elif parsed_path == '/api/launch/motor':
            if SIM_MODE:
                response['message'] = 'Simulation DiffDrive motor already active in Gazebo'
            elif _is_any_motor_driver_running():
                response['message'] = f'Motor driver already running ({_get_motor_protocol()})'
            elif processes['motor'] is None or processes['motor'].poll() is not None:
                cmd, msg_txt = _build_motor_launch_cmd()
                processes['motor'] = subprocess.Popen(cmd, preexec_fn=os.setsid)
                response['message'] = msg_txt
                response['protocol'] = _get_motor_protocol()
                _append_activity_log('MOTOR', f'Start Motor ({_get_motor_protocol()})', msg_txt, 'INFO', 'engineer')

        elif parsed_path == '/api/kill/motor':
            if not SIM_MODE:
                _safe_kill_proc(processes['motor'])
                processes['motor'] = None
                _stop_external_pattern('roboteq_canopen_node')
                _stop_external_pattern('rp2040_rs485_motor_node')
                _stop_external_pattern('cmd_vel_safety_gate')
            response['message'] = 'Stopped motor driver'
            _append_activity_log('MOTOR', 'Stop Motor Driver', response['message'], 'WARN', 'engineer')
                
        elif parsed_path == '/api/launch/slam':
            # Always stop Nav2 first so AMCL and SLAM Toolbox never fight over map->odom
            _safe_kill_proc(processes['nav'])
            processes['nav'] = None
            _stop_external_pattern('bt_navigator')
            _stop_external_pattern('amcl')
            if _is_process_pattern_running('async_slam_toolbox_node'):
                response['message'] = 'SLAM Toolbox already running'
            elif SIM_MODE:
                processes['slam'] = subprocess.Popen(
                    [
                        'ros2', 'launch', 'polebot_slam', 'slam.launch.py',
                        'use_sim_time:=true', 'launch_lidar:=false', 'use_rviz:=false'
                    ],
                    preexec_fn=os.setsid
                )
            elif processes['slam'] is None or processes['slam'].poll() is not None:
                processes['slam'] = subprocess.Popen(
                    ['ros2', 'launch', 'polebot_bringup', 'polebot_slam_bringup.launch.py',
                     'use_sim_time:=false', 'launch_lidar:=true'],
                    preexec_fn=os.setsid
                )
                response['message'] = 'Started Autonics LiDAR + SLAM Toolbox + URDF'
                _append_activity_log('SLAM', 'Start SLAM Toolbox + LiDAR', response['message'], 'INFO', 'engineer')

        elif parsed_path == '/api/kill/slam':
            _safe_kill_proc(processes['slam'])
            processes['slam'] = None
            _stop_external_pattern('async_slam_toolbox_node')
            if not SIM_MODE:
                _stop_external_pattern('autonics_lsc_lidar')
                _stop_external_pattern('lidar_scan_filter_node')
                _stop_external_pattern('robot_state_publisher')
            response['message'] = 'Stopped SLAM Toolbox' + ('' if SIM_MODE else ' & LiDAR')
            _append_activity_log('SLAM', 'Stop SLAM Toolbox', response['message'], 'WARN', 'engineer')
                
        elif parsed_path == '/api/launch/nav':
            content_length = int(self.headers.get('Content-Length', 0))
            maps_dir = self.get_maps_dir()
            map_name = _select_default_map(maps_dir)
            if content_length > 0:
                try:
                    body = self.rfile.read(content_length).decode('utf-8')
                    data = json.loads(body)
                    if 'map' in data and data['map']:
                        map_name = _sanitize_map_basename(data['map'], default=map_name)
                except Exception:
                    pass
            
            map_path = os.path.join(maps_dir, map_name)

            # Always stop SLAM Toolbox & any stale LiDAR/URDF first so AMCL + Nav2 own TF/LiDAR cleanly
            _safe_kill_proc(processes['slam'])
            processes['slam'] = None
            _stop_external_pattern('async_slam_toolbox_node')
            if not SIM_MODE:
                _stop_external_pattern('autonics_lsc_lidar')
                _stop_external_pattern('lidar_scan_filter_node')
                _stop_external_pattern('robot_state_publisher')
                # Auto-start active motor driver (CANopen or RP2040 RS485) so odom->base_link TF exists before Nav2 activates!
                if not _is_any_motor_driver_running():
                    mcmd, _ = _build_motor_launch_cmd()
                    processes['motor'] = subprocess.Popen(mcmd, preexec_fn=os.setsid)
                    time.sleep(1.5)
            
            if not _is_process_pattern_running('bt_navigator') and (
                processes['nav'] is None or processes['nav'].poll() is not None
            ):
                if SIM_MODE:
                    nav_cmd = [
                        'ros2', 'launch', 'polebot_navigation', 'navigation.launch.py',
                        f'map:={map_path}',
                        'use_sim_time:=true',
                        'launch_lidar:=false',
                        'launch_description:=false',
                    ]
                else:
                    hil_active = os.environ.get('POLEBOT_HIL_MODE', '0').lower() in ('1', 'true', 'yes')
                    nav_cmd = [
                        'ros2', 'launch', 'polebot_navigation', 'navigation.launch.py',
                        f'map:={map_path}',
                        'use_sim_time:=false',
                        'lidar_ip:=192.168.3.30',
                    ]
                    if hil_active:
                        nav_cmd.extend(['hil_mode:=true', 'movement_time_allowance:=180.0'])
                processes['nav'] = subprocess.Popen(nav_cmd, preexec_fn=os.setsid)
                active_nav_map = map_name
                response['message'] = f'Started Nav2 with map {map_name}'
                _append_activity_log('SYSTEM', 'Start Nav2', response['message'], 'INFO', 'engineer')

        elif parsed_path == '/api/kill/nav':
            _safe_kill_proc(processes['nav'])
            processes['nav'] = None
            nav_pats = ['bt_navigator', 'amcl', 'map_server', 'controller_server', 'planner_server',
                        'smoother_server', 'behavior_server', 'waypoint_follower', 'velocity_smoother',
                        'collision_monitor', 'route_server', 'opennav_docking', 'lifecycle_manager']
            if not SIM_MODE:
                nav_pats.extend(['autonics_lsc_lidar', 'lidar_scan_filter_node', 'robot_state_publisher'])
            for pat in nav_pats:
                _stop_external_pattern(pat)
            response['message'] = 'Stopped Navigation 2 stack'
            _append_activity_log('SYSTEM', 'Stop Nav2', response['message'], 'WARN', 'engineer')

        elif parsed_path == '/api/launch/operator_hw':
            content_length = int(self.headers.get('Content-Length', 0))
            maps_dir = self.get_maps_dir()
            map_name = _select_default_map(maps_dir)
            actor = 'operator'
            if content_length > 0:
                try:
                    body = self.rfile.read(content_length).decode('utf-8')
                    data = json.loads(body)
                    if data.get('map'):
                        map_name = _sanitize_map_basename(data.get('map'), default=map_name)
                    actor = str(data.get('actor') or 'operator')
                except Exception:
                    pass
            map_path = os.path.join(maps_dir, map_name)

            # 1. Stop SLAM & stale LiDAR/URDF if running so AMCL + Nav2 own TF/LiDAR cleanly
            _safe_kill_proc(processes['slam'])
            processes['slam'] = None
            _stop_external_pattern('async_slam_toolbox_node')
            if not SIM_MODE and not _is_process_pattern_running('bt_navigator'):
                _stop_external_pattern('autonics_lsc_lidar')
                _stop_external_pattern('lidar_scan_filter_node')
                _stop_external_pattern('robot_state_publisher')

            started = []
            # 2. Ensure active motor driver (CANopen or RP2040 RS485) is running so odom->base_link TF is ready
            if not SIM_MODE and not _is_any_motor_driver_running():
                mcmd, _ = _build_motor_launch_cmd()
                processes['motor'] = subprocess.Popen(mcmd, preexec_fn=os.setsid)
                started.append('RP2040-RS485' if _get_motor_protocol() == 'rp2040_rs485' else 'PLC+Motor')
                time.sleep(1.5)

            # 3. Start Nav2 hardware stack (includes Autonics LiDAR 192.168.3.30 + filter + URDF + AMCL + Nav2)
            if not _is_process_pattern_running('bt_navigator') and (
                processes['nav'] is None or processes['nav'].poll() is not None
            ):
                nav_cmd = [
                    'ros2', 'launch', 'polebot_navigation', 'navigation.launch.py',
                    f'map:={map_path}',
                    'use_sim_time:=false',
                    'lidar_ip:=192.168.3.30',
                ]
                processes['nav'] = subprocess.Popen(nav_cmd, preexec_fn=os.setsid)
                started.append(f'Nav2({map_name})')

            active_nav_map = map_name
            msg_txt = f'Mode Hardware Asli aktif: {", ".join(started) if started else "sudah berjalan"} (Map: {map_name})'
            response['message'] = msg_txt
            response['map'] = map_name
            _append_activity_log('SYSTEM', 'Aktifkan Mode Hardware Asli (Operator)', msg_txt, 'INFO', actor)

        elif parsed_path == '/api/kill/operator_hw':
            for k in ('nav', 'slam', 'motor', 'plc'):
                _safe_kill_proc(processes[k])
                processes[k] = None
            for pat in ('bt_navigator', 'amcl', 'map_server', 'controller_server', 'planner_server',
                        'async_slam_toolbox_node', 'autonics_lsc_lidar',
                        'lidar_scan_filter_node', 'roboteq_canopen_node', 'rp2040_rs485_motor_node',
                        'cmd_vel_safety_gate', 'fx5u_plc_bridge_node',
                        'ekf_filter_node', 'bmi160_imu_node'):
                _stop_external_pattern(pat)
            response['message'] = 'Mode Hardware Asli dimatikan (Nav2 + Motor + PLC)'
            _append_activity_log('SYSTEM', 'Matikan Mode Hardware Asli (Operator)', response['message'], 'WARN', 'operator')

        elif parsed_path == '/api/history/missions':
            content_length = int(self.headers.get('Content-Length', 0))
            if content_length > 0:
                try:
                    data = json.loads(self.rfile.read(content_length).decode('utf-8'))
                    saved = _upsert_mission(data)
                    response['mission'] = saved
                    st = saved.get('status', '')
                    tx = saved.get('target_x')
                    ty = saved.get('target_y')
                    coord_str = f'({float(tx):.2f}, {float(ty):.2f})' if (tx is not None and ty is not None) else ''
                    _append_activity_log(
                        'MISSION',
                        f'Misi {st} {coord_str}'.strip(),
                        f"ID={saved.get('id')} Map={saved.get('map_name')} Dur={saved.get('duration_s')}s {saved.get('notes', '')}".strip(),
                        'WARN' if st in ('CANCELED', 'FAILED', 'ABORTED') else 'INFO',
                        saved.get('username') or saved.get('role') or 'operator',
                    )
                except Exception as exc:
                    response = {'status': 'error', 'message': str(exc)}
            else:
                response = {'status': 'error', 'message': 'Empty body'}

        elif parsed_path == '/api/history/logs':
            content_length = int(self.headers.get('Content-Length', 0))
            if content_length > 0:
                try:
                    data = json.loads(self.rfile.read(content_length).decode('utf-8'))
                    rec = _append_activity_log(
                        data.get('category', 'SYSTEM'),
                        data.get('event', 'Activity'),
                        data.get('details', ''),
                        data.get('level', 'INFO'),
                        data.get('actor', 'user'),
                    )
                    response['log'] = rec
                except Exception as exc:
                    response = {'status': 'error', 'message': str(exc)}
            else:
                response = {'status': 'error', 'message': 'Empty body'}

        elif parsed_path == '/api/kill/all':
            for k in ('nav', 'slam', 'motor', 'plc'):
                _safe_kill_proc(processes[k])
                processes[k] = None
            for pat in ('bt_navigator', 'amcl', 'async_slam_toolbox_node',
                        'autonics_lsc_lidar', 'lidar_scan_filter_node', 'roboteq_canopen_node',
                        'rp2040_rs485_motor_node', 'cmd_vel_safety_gate', 'fx5u_plc_bridge_node',
                        'ekf_filter_node', 'bmi160_imu_node'):
                _stop_external_pattern(pat)
            response['message'] = 'Stopped all V2 hardware & navigation stacks'
            _append_activity_log('SYSTEM', 'Stop All Stacks', response['message'], 'WARN', 'engineer')
                
        elif parsed_path == '/api/save_map':
            content_length = int(self.headers.get('Content-Length', 0))
            if content_length > 0:
                body = self.rfile.read(content_length).decode('utf-8')
                try:
                    data = json.loads(body)
                    map_name = _sanitize_map_basename(data.get('name', 'polebot_map'), default='polebot_map')
                    save_path = os.path.join(self.get_maps_dir(), map_name)
                    # Run nav2_map_server map_saver_cli
                    subprocess.Popen(['ros2', 'run', 'nav2_map_server', 'map_saver_cli', '-f', save_path])
                    response['message'] = f'Map saving initiated to {save_path}'
                    _append_activity_log('SLAM', f'Save Map ({map_name})', save_path, 'INFO', 'engineer')
                except json.JSONDecodeError:
                    response = {'status': 'error', 'message': 'Invalid JSON'}
            else:
                response = {'status': 'error', 'message': 'Empty body'}
        
        elif parsed_path == '/api/save_zones':
            content_length = int(self.headers.get('Content-Length', 0))
            if content_length > 0:
                body = self.rfile.read(content_length).decode('utf-8')
                try:
                    data = json.loads(body)
                    width = int(data.get('width', 0))
                    height = int(data.get('height', 0))
                    resolution = float(data.get('resolution', 0.05))
                    origin = data.get('origin_x', 0.0), data.get('origin_y', 0.0), 0.0
                    raw = data.get('data', [])

                    if width <= 0 or height <= 0 or len(raw) != width * height:
                        response = {'status': 'error', 'message': 'Invalid map dimensions or data size'}
                    else:
                        maps_dir = self.get_maps_dir()
                        os.makedirs(maps_dir, exist_ok=True)
                        zones_list = data.get('zones', None)
                        if zones_list is not None:
                            try:
                                with open(os.path.join(maps_dir, 'zones.json'), 'w') as f:
                                    json.dump(zones_list, f, indent=2)
                            except Exception:
                                pass
                        keepout_pgm = os.path.join(maps_dir, "keepout_mask.pgm")
                        keepout_yaml = os.path.join(maps_dir, "keepout_mask.yaml")
                        speed_pgm = os.path.join(maps_dir, "speed_mask.pgm")
                        speed_yaml = os.path.join(maps_dir, "speed_mask.yaml")

                        # Write P5 PGM binary image
                        pgm_header = f"P5\n{width} {height}\n255\n".encode('ascii')
                        keepout_bytes = bytearray(width * height)
                        speed_bytes = bytearray(width * height)
                        
                        for py in range(height):
                            gy = height - 1 - py
                            for gx in range(width):
                                ros_idx = gy * width + gx
                                pgm_idx = py * width + gx
                                v = raw[ros_idx]
                                
                                # Keepout (1 -> Black/0, 0/2 -> White/255)
                                if v == 1:
                                    keepout_bytes[pgm_idx] = 0
                                else:
                                    keepout_bytes[pgm_idx] = 255
                                    
                                # Speed limit (2 -> 50% speed (127 in pixel), 0/1 -> 100% speed (White/255))
                                if v == 2:
                                    # With base=100, multiplier=-1.0, we want mask_value = 50.
                                    # If negate: 0 and mode: scale, mask_value = (255 - p)/255 * 100
                                    # If we want mask_value=50 -> 50 = (255-p)/255*100 -> 0.5 = (255-p)/255 -> 127.5 = 255-p -> p = 127
                                    speed_bytes[pgm_idx] = 127
                                else:
                                    # 100% speed -> mask_value = 0 -> p = 255 (White)
                                    speed_bytes[pgm_idx] = 255
                        
                        with open(keepout_pgm, 'wb') as f:
                            f.write(pgm_header + keepout_bytes)
                        with open(speed_pgm, 'wb') as f:
                            f.write(pgm_header + speed_bytes)

                        ox, oy, oyaw = origin
                        
                        keepout_yaml_content = (
                            f"image: keepout_mask.pgm\n"
                            f"resolution: {resolution}\n"
                            f"origin: [{ox}, {oy}, {oyaw}]\n"
                            f"negate: 0\n"
                            f"occupied_thresh: 0.1\n"
                            f"free_thresh: 0.05\n"
                        )
                        with open(keepout_yaml, 'w') as f:
                            f.write(keepout_yaml_content)

                        speed_yaml_content = (
                            f"image: speed_mask.pgm\n"
                            f"resolution: {resolution}\n"
                            f"origin: [{ox}, {oy}, {oyaw}]\n"
                            f"negate: 0\n"
                            f"occupied_thresh: 1.0\n"
                            f"free_thresh: 0.0\n"
                            f"mode: scale\n"
                        )
                        with open(speed_yaml, 'w') as f:
                            f.write(speed_yaml_content)
                            
                        # Reload Keepout
                        subprocess.Popen(['ros2', 'service', 'call', '/keepout_mask_server/load_map', 'nav2_msgs/srv/LoadMap', f'{{map_url: "{keepout_yaml}"}}'])
                        # Reload Speed Limit
                        subprocess.Popen(['ros2', 'service', 'call', '/speed_mask_server/load_map', 'nav2_msgs/srv/LoadMap', f'{{map_url: "{speed_yaml}"}}'])

                        response['message'] = 'Zones saved and map servers reloaded'
                except Exception as e:
                    response = {'status': 'error', 'message': str(e)}
            else:
                response = {'status': 'error', 'message': 'Empty body'}

        elif parsed_path == '/api/save_edited_map':
            content_length = int(self.headers.get('Content-Length', 0))
            if content_length > 0:
                body = self.rfile.read(content_length).decode('utf-8')
                try:
                    data = json.loads(body)
                    map_name = _sanitize_map_basename(data.get('name', 'polebot_edited_map'), default='polebot_edited_map')
                    width = int(data.get('width', 0))
                    height = int(data.get('height', 0))
                    resolution = float(data.get('resolution', 0.05))
                    origin = data.get('origin', [0.0, 0.0, 0.0])
                    raw = data.get('data', [])

                    if width <= 0 or height <= 0 or len(raw) != width * height:
                        response = {'status': 'error', 'message': 'Invalid map dimensions or data size'}
                    else:
                        maps_dir = self.get_maps_dir()
                        os.makedirs(maps_dir, exist_ok=True)
                        pgm_path = os.path.join(maps_dir, f"{map_name}.pgm")
                        yaml_path = os.path.join(maps_dir, f"{map_name}.yaml")

                        # Write P5 PGM binary image (ROS format)
                        # ROS values: 0 -> 254 (free), 100 / >50 -> 0 (occupied), -1 / else -> 205 (unknown)
                        pgm_header = f"P5\n{width} {height}\n255\n".encode('ascii')
                        pgm_bytes = bytearray()
                        for py in range(height):
                            gy = height - 1 - py
                            for gx in range(width):
                                ros_idx = gy * width + gx
                                v = raw[ros_idx]
                                if v == 0:
                                    pgm_bytes.append(254)
                                elif v == 100 or v > 50:
                                    pgm_bytes.append(0)
                                else:
                                    pgm_bytes.append(205)
                        
                        with open(pgm_path, 'wb') as f:
                            f.write(pgm_header + pgm_bytes)

                        ox = origin[0] if len(origin) > 0 else 0.0
                        oy = origin[1] if len(origin) > 1 else 0.0
                        oyaw = origin[2] if len(origin) > 2 else 0.0
                        yaml_content = (
                            f"image: {map_name}.pgm\n"
                            f"resolution: {resolution}\n"
                            f"origin: [{ox}, {oy}, {oyaw}]\n"
                            f"negate: 0\n"
                            f"occupied_thresh: 0.65\n"
                            f"free_thresh: 0.25\n"
                        )
                        with open(yaml_path, 'w') as f:
                            f.write(yaml_content)

                        response['message'] = f'Edited map saved successfully as {map_name}.yaml'
                except Exception as e:
                    response = {'status': 'error', 'message': str(e)}
            else:
                response = {'status': 'error', 'message': 'Empty body'}

        elif parsed_path == '/api/set_motion_mode':
            content_length = int(self.headers.get('Content-Length', 0))
            if content_length > 0:
                body = self.rfile.read(content_length).decode('utf-8')
                try:
                    data = json.loads(body)
                    controller = data.get('controller', active_motion_mode['controller']).lower()
                    planner = data.get('planner', active_motion_mode['planner']).lower()

                    # Stop existing research process if running
                    _safe_kill_proc(processes.get('research'), escalate_sigkill=True, timeout=2.0)
                    processes['research'] = None

                    active_motion_mode['controller'] = controller
                    active_motion_mode['planner'] = planner

                    # If not native, launch research_control.launch.py with chosen args
                    if controller != 'native' or planner != 'native':
                        c_arg = controller if controller in ('pid', 'smc') else 'none'
                        p_arg = planner if planner in ('bfs', 'astar') else 'none'
                        cmd = [
                            'ros2', 'launch', 'polebot_research_control', 'research_control.launch.py',
                            f'controller:={c_arg}', f'planner:={p_arg}',
                            f'use_sim_time:={"true" if SIM_MODE else "false"}'
                        ]
                        processes['research'] = subprocess.Popen(cmd, preexec_fn=os.setsid)

                    response = {
                        'status': 'success',
                        'active': active_motion_mode,
                        'message': f"Switched to Controller: {controller.upper()}, Planner: {planner.upper()}"
                    }
                except Exception as e:
                    response = {'status': 'error', 'message': str(e)}
            else:
                response = {'status': 'error', 'message': 'Empty body'}
        elif parsed_path == '/api/plugins/activate':
            content_length = int(self.headers.get('Content-Length', 0))
            if content_length > 0:
                body = self.rfile.read(content_length).decode('utf-8')
                try:
                    data = json.loads(body)
                    category = str(data.get('category', '')).strip()
                    plugin_id = str(data.get('id', '')).strip()
                    global plugin_manager
                    if plugin_manager is None:
                        plugin_manager = _load_plugin_manager()
                    if plugin_manager is None:
                        response = {'status': 'error', 'message': 'Plugin manager unavailable'}
                    else:
                        response = plugin_manager.activate(category, plugin_id)
                except Exception as e:
                    response = {'status': 'error', 'message': str(e)}
            else:
                response = {'status': 'error', 'message': 'Empty body'}

        elif parsed_path == '/api/plugins/reset':
            if plugin_manager is None:
                plugin_manager = _load_plugin_manager()
            if plugin_manager is None:
                response = {'status': 'error', 'message': 'Plugin manager unavailable'}
            else:
                response = plugin_manager.reset_all()

        else:
            self._set_headers(404)
            self._safe_write(json.dumps({'status': 'error', 'message': 'Unknown endpoint'}).encode('utf-8'))
            return

        self._set_headers()
        self._safe_write(json.dumps(response).encode('utf-8'))

from tf2_ros import TransformException
from tf2_ros.buffer import Buffer
from tf2_ros.transform_listener import TransformListener
from geometry_msgs.msg import PoseStamped

class WebBackendNode(Node):
    def __init__(self):
        super().__init__('web_backend')
        self.server = ThreadingHTTPServer(('0.0.0.0', 5050), RequestHandler)
        self.get_logger().info('Backend server running on port 5050')
        # Log the actual directory being served
        handler = RequestHandler
        test_handler = handler.__new__(handler)
        served_dir = test_handler.get_src_dir()
        self.get_logger().info(f'Serving static files from: {served_dir}')
        _append_activity_log('SYSTEM', 'Web Command Center V2 Started', f'Port 5050 · Logs: {_get_logs_dir()}', 'INFO', 'system')
        
        self.server_thread = threading.Thread(target=self.server.serve_forever)
        self.server_thread.daemon = True
        self.server_thread.start()

        # Subscribe to automatic hardware discovery status
        self.hw_status_sub = self.create_subscription(
            String, '/hardware/status', self._hw_status_cb, 10
        )

        # Subscribe to PLC FX5U & Roboteq FBLG2360T status for automatic activity logging
        self._last_plc_state = None
        self._last_roboteq_fault = None
        self.plc_status_sub = self.create_subscription(
            String, '/plc/status', self._plc_status_cb, 10
        )
        self.roboteq_status_sub = self.create_subscription(
            String, '/polebot/roboteq_canopen_node/status', self._roboteq_status_cb, 10
        )

        # Subscribe to /map with TRANSIENT_LOCAL QoS so latched map_server /map is NEVER missed
        map_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.map_sub = self.create_subscription(
            OccupancyGrid, '/map', self._map_cb, map_qos
        )

        # TF2 Listener for stable robot pose to web UI
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.pose_pub = self.create_publisher(PoseStamped, '/robot_pose_web', 10)
        self.timer = self.create_timer(0.05, self.publish_pose) # 20Hz

    def _map_cb(self, msg: OccupancyGrid):
        global latest_map_grid
        grid = {
            'info': {
                'width': int(msg.info.width),
                'height': int(msg.info.height),
                'resolution': float(msg.info.resolution),
                'origin': {
                    'position': {
                        'x': float(msg.info.origin.position.x),
                        'y': float(msg.info.origin.position.y),
                        'z': float(msg.info.origin.position.z),
                    },
                    'orientation': {
                        'x': float(msg.info.origin.orientation.x),
                        'y': float(msg.info.origin.orientation.y),
                        'z': float(msg.info.origin.orientation.z),
                        'w': float(msg.info.origin.orientation.w),
                    },
                },
            },
            'data': list(msg.data),
            'map_name': active_nav_map or 'live /map',
        }
        with map_cache_lock:
            latest_map_grid = grid

    def _plc_status_cb(self, msg: String):
        try:
            d = json.loads(msg.data)
            d0_val = d.get('d0', d.get('d0_mode'))
            m100_val = d.get('m100', d.get('m100_run'))
            m10_val = d.get('m10', d.get('m10_ros_stop', 0))
            state_key = (bool(d.get('motor_enable')), bool(m10_val), bool(d.get('x1_stop')))
            if state_key != self._last_plc_state:
                self._last_plc_state = state_key
                en, m10, x1 = state_key
                lbl = 'PLC ENABLE (D0=1)' if en else ('PLC SOFT-STOP (M10=1)' if m10 else 'PLC E-STOP (D0=0)')
                details = f"D0={d0_val} M100={m100_val} M10={int(m10)} X1={int(x1)} X2={int(bool(d.get('x2_start')))}"
                _append_activity_log('PLC', lbl, details, 'INFO' if en else 'WARN', 'plc_fx5u')
        except Exception:
            pass

    def _roboteq_status_cb(self, msg: String):
        try:
            d = json.loads(msg.data)
            fault = str(d.get('fault_text') or 'NONE')
            if fault != self._last_roboteq_fault:
                prev = self._last_roboteq_fault
                self._last_roboteq_fault = fault
                if prev is not None or fault != 'NONE':
                    _append_activity_log(
                        'MOTOR',
                        f'Roboteq Fault: {fault}',
                        f"Bus={d.get('battery_volts')}V Enabled={d.get('enabled')}",
                        'INFO' if fault == 'NONE' else 'ERROR',
                        'roboteq_fblg2360t',
                    )
        except Exception:
            pass

    def _hw_status_cb(self, msg: String):
        global latest_hardware_report
        try:
            parsed = json.loads(msg.data)
            with hardware_report_lock:
                latest_hardware_report = parsed
        except Exception:
            pass

    def publish_pose(self):
        try:
            t = self.tf_buffer.lookup_transform('map', 'base_link', rclpy.time.Time())
            frame = 'map'
        except TransformException as e:
            # If the exception is about extrapolation, it means map exists but timestamps are temporarily out of sync.
            # We MUST NOT fallback to odom here, otherwise the robot teleports back and forth!
            if 'extrapolat' in str(e).lower():
                return
                
            try:
                t = self.tf_buffer.lookup_transform('odom', 'base_link', rclpy.time.Time())
                frame = 'odom'
            except TransformException:
                return
                
        msg = PoseStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = frame
        msg.pose.position.x = t.transform.translation.x
        msg.pose.position.y = t.transform.translation.y
        msg.pose.position.z = t.transform.translation.z
        msg.pose.orientation = t.transform.rotation
        self.pose_pub.publish(msg)

def main(args=None):
    rclpy.init(args=args)
    node = WebBackendNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.server.shutdown()
        if plugin_manager is not None:
            try:
                plugin_manager.shutdown()
            except Exception:
                pass
        # Kill any child processes gracefully
        for key in processes:
            _safe_kill_proc(processes[key])
        try:
            node.destroy_node()
        except Exception:
            pass
            
        try:
            if rclpy.ok():
                rclpy.shutdown()
        except Exception:
            pass

if __name__ == '__main__':
    main()
