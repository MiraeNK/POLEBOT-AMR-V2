# roboteq_canopen_driver

Driver ROS 2 Jazzy (C++17, Linux SocketCAN) untuk **Roboteq FBLG2360T** Dual-Channel BLDC Motor Controller (1 Node CANopen, terverifikasi pada Node ID `1` @ `250 kbps`).

## Fitur Utama
- **Single-Node Dual-Channel:** Mengendalikan Ch1 & Ch2 melalui 1 Node CANopen (`node_id: 1`).
- **Odometry 32-bit Absolute Encoder:** Membaca `?C 1` & `?C 2` (`0x2104:01/02`) pada 50 Hz dengan fallback otomatis ke SDO jika TPDO tidak aktif.
- **Mode Perintah Fleksibel:** Mendukung `!G` (`0x2000`, `-1000..+1000` dengan batas aman `max_go_command`) maupun `!S` (`0x2002`, motor RPM).
- **Safety Built-in:** `auto_enable: false`, watchdog timeout `0.5 s`, slew-rate limiter, serta layanan `~/enable`, `~/disable` (`!EX`), `~/zero`, dan `~/reset_fault` (`!MG`).
- **Kompatibel 100% dengan Stack V1/V2:** `/cmd_vel` → `/odom` + TF `odom → base_link` + `~/status` (JSON dengan decoding Fault Flags termasuk STO).
