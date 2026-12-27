# POLEBOT-AMR-V2

Upgrade generasi V2 dari prototipe `AMR-POLEBOT-` menuju arsitektur AMR industri (**Split Architecture**) pada **ROS 2 Jazzy** (Distrobox `amr-polebot-gpu`, Fedora Linux + NVIDIA RTX 3050).

## Arsitektur & Perbandingan Upgrade V1 → V2

| Subsistem | V1 Prototype (`AMR-POLEBOT-`) | V2 Industrial (`POLEBOT-AMR-V2`) |
| :--- | :--- | :--- |
| **Motor Driver** | 2× TongYi IxLII (`node 10 & 11` @ 500 kbps) | **1× Roboteq FBLG2360T** Dual-Channel BLDC (CANopen `node 1` @ 250 kbps, 32-bit encoder `?C`) |
| **Protokol Motor (Dual-Switch)** | CANopen saja | **Live Switch Dashboard**: `CANopen (can0)` ↔ **`RP2040-Zero RS485`** (115200 bps via XY-017) |
| **IMU & Sensor Fusion** | Belum ada | **Bosch GY-BMI160** (`I2C0` GP0/GP1, 100 Hz) + toggle opsional `use_imu_ekf:=true` (`robot_localization` EKF) |
| **2D LiDAR** | Autonics LSC (`192.168.0.1:8000`) | **Autonics LSC-C25CT3-ET** (`192.168.3.30:8000`, 270°, 15 Hz, scan filter terkalibrasi) |
| **Baterai & BMS** | 4×12V VRLA + PZEM-017 RS485 | **CUBEBATT LiFePO4 48V 100Ah** (`C48100GTS-303`, JHB/Daly Smart BMS BLE & RS-485) |
| **Safety & 24V I/O** | Software E-Stop saja | **Mitsubishi FX5U-32MR/DS PLC** (SLMP 3E Binary `192.168.3.250:5007`, CLI `:5008`, `D0`/`M100`/`M10`/`X1`/`X2`/`Y0`/`Y1`) |
| **Web Dashboard & Logging** | Teleop dasar | **Unified NavDashboard (:5050)** — Mode **Operator** (Multi-Goal, Mission History, Activity Logs) & **Engineer**, plus **Black-Box Flight Recorder** |

## Struktur Repositori

- `src/roboteq_canopen_driver` — Driver CANopen C++17 untuk Roboteq FBLG2360T (`can0`, Node ID `1`)
- `src/lsc_ros2_driver` — Driver LiDAR Autonics LSC-C25CT3-ET (`192.168.3.30:8000`)
- `src/polebot_sensors` — `bmi160_imu_node.py`, `ekf_odom_imu.yaml`, `cubebatt_bms_node.py`, launch LiDAR/IMU
- `src/polebot_bringup` — `polebot_brain.launch.py`, `polebot_motor.launch.py` (CANopen), `polebot_motor_rs485.launch.py` (RP2040 RS485), `fx5u_plc_bridge_node.py`, `cmd_vel_safety_gate.py`, plugin manager
- `src/polebot_navigation` — Konfigurasi Nav2 (RPP + AMCL + Behavior Trees + dynamic obstacle avoidance)
- `src/polebot_slam` — SLAM Toolbox (`online_async` mapping & localization)
- `src/polebot_web_interface` — `web_backend.py` (REST API `:5050`, `/proc`-safe process detector, protocol switcher) & `www/NavDashboard/` (`index.html`, `user.html`)
- `src/polebot_description` — URDF/Xacro & Gazebo SDF (`description/meshes -> ../meshes` symlink agar tidak duplikat)
- `src/polebot_control`, `src/polebot_research_control`, `src/polebot_simulation` — Kontrol profil, eksperimen riset, dan world simulasi Gazebo
- `firmware/rp2040_imu/` — Firmware MicroPython terpadu RP2040-Zero (PIO UART RS485 half-duplex + BMI160 IMU non-blocking). Gunakan `PIN_PROFILE = "PCB_V2_1"` (`TX=GP4`, `RX=GP5`) untuk PCB v2.1, atau `"LEGACY_PERFBOARD"` (`TX=GP5`, `RX=GP4`) untuk perfboard lama
- `hardware/pcb_rp2040_imu_rs485/` — Desain PCB single-layer v2.1 (`56×42 mm`, 100% 45°, Gerber ZIP, PDF 1:1 A4, KiCad, BOM)
- `hardware/cad_stack_mount/` — 3D-printable M3 stacking mounts (`.stl`/`.step` final di root, preview di `previews/`)
- `maps/` — Peta ruangan terkalibrasi (mis. `RUANG_KELAS_B206.pgm/.yaml`)
- `scripts/` — Launcher, diagnostic tools, Black-Box Flight Recorder, dan field session capture
- `tools/imu_3d_visualizer.py` — Visualisasi 3D live orientasi GY-BMI160

## Quick Start (One-Click Desktop Launcher)

Jalankan seluruh Command Center (cek LAN PLC & LiDAR, aktifkan `can0`, mulai **Flight Recorder** otomatis, dan buka **NavDashboard** + `rosbridge` `:9090`):

```bash
./scripts/START_POLEBOT_V2.sh
# atau langsung tanpa cek desktop wrapper:
./scripts/start_web_center.sh
```

- **Laptop URL:** `http://127.0.0.1:5050/index.html`
- **Operator URL:** `http://127.0.0.1:5050/user.html`
- **Login default:** `engineer / engineer123`

## Dual-Protocol Motor Control & IMU EKF

Switch protokol motor (`CANopen` ↔ `RP2040 RS485`) tersedia langsung di **NavDashboard** (`POST /api/motor/protocol`, auto-detect saat `can0` belum UP dan `/dev/ttyACM0` terhubung, serta otomatis mengaktifkan interlock PLC FX5U jika `192.168.3.250:5007` terjangkau).

Di dalam `./scripts/shell.sh` (container `amr-polebot-gpu`):

```bash
# Build workspace (symlink-install)
colcon build --symlink-install
source install/setup.bash

# Motor CANopen (default aman: require_plc_enable:=true)
ros2 launch polebot_bringup polebot_motor.launch.py

# Motor CANopen + fusi IMU BMI160 via robot_localization EKF (anti-bentrok TF otomatis)
ros2 launch polebot_bringup polebot_motor.launch.py use_imu_ekf:=true

# Motor RP2040-Zero RS485 (bench mode atau dengan PLC FX5U)
ros2 launch polebot_bringup polebot_motor_rs485.launch.py require_plc_enable:=true auto_enable:=false

# Motor RP2040-Zero RS485 + fusi IMU BMI160 via EKF (berbagi /dev/ttyACM0, tanpa node IMU ganda)
ros2 launch polebot_bringup polebot_motor_rs485.launch.py use_imu_ekf:=true
```

## Black-Box Flight Recorder & Field Capture (Siap Replay Gazebo / MuJoCo)

`scripts/start_web_center.sh` otomatis menjalankan `scripts/record_flight_telemetry.py` (`sim_ready_schema: 2`):
- **10 Hz saat bergerak / ada command / ada perubahan state** dan **1 Hz heartbeat saat diam** (hemat SSD tanpa kehilangan detail manuver).
- Merekam `/cmd_vel`, `/cmd_vel_nav`, **`/polebot/cmd_vel_gated`**, `/roboteq`, `/plc`, `/odom`, **`/odom_wheel`** (saat EKF aktif), `/amcl_pose` + covariance, `/robot_pose_web`, **6-DoF `/imu/data`**, `plan_len`, TF `map->odom` & `odom->base_link`, serta scan LiDAR (`/scan` 5 Hz & `/scan_raw` 2 Hz).
- **Chunking aman across restart**: file `lidar_scans.npz` sebelumnya otomatis dipreservasi ke `lidar_scans_partNNN.npz` dan rotasi otomatis berjalan bila jumlah beam LiDAR berubah atau `flight_timeseries.jsonl` melebihi `100 MB`.
- Untuk arsip lengkap pengujian lapangan (data flight recorder + snapshot live 4s + statistik `can0` + peta + config Nav2/EKF + URDF/SDF + log ROS 2):

```bash
./scripts/capture_field_session.sh NAMA_SESI_PENGUJIAN
```

Hasil arsip tersimpan aman di `test_captures/<TIMESTAMP>_NAMA_SESI_PENGUJIAN/`.

## Utilitas Diagnostik (`scripts/`)

```bash
./scripts/can0_up.sh                    # Aktifkan SocketCAN can0 @ 250 kbps
./scripts/install_can0_autoup_udev.sh   # Auto-up can0 via udev saat CANable dicolok
./scripts/lidar_net_up.sh               # Cek/konfigurasi LAN 192.168.3.0/24 untuk PLC & LiDAR
python3 ./scripts/plc_slmp_monitor.py --watch
python3 ./scripts/roboteq_teleop_test.py --cmd 20
./scripts/shell.sh                      # Masuk ke shell ROS 2 Jazzy terisolasi V2
```
