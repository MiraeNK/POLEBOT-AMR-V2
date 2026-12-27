# Handoff Context: Integrasi AMR Motor Driver Roboteq FBLG2360T via CAN Bus (SocketCAN / CANopen + ROS 2)

> **Instruksi untuk Agent Antigravity (Fedora Linux):**
> Ini adalah ringkasan konteks lengkap dari sesi analisis hardware & wiring sebelumnya di Windows. Lanjutkan langsung ke tahap verifikasi CAN Bus di Fedora Linux (`SocketCAN`), pengecekan konfigurasi Roboteq, dan pengembangan driver ROS 2 (`roboteq_canopen_driver`).

---

## 1. Spesifikasi Hardware Aktual (Terverifikasi Fisik & Datasheet)

| Komponen | Model / Detail | Keterangan Kunci |
| :--- | :--- | :--- |
| **Motor Driver** | **Roboteq `FBLG2360T`** (Gen 4 / RoboG4, Dual Channel BLDC) | Label: `X178395390000 Rev C`, `V30-012224`. Input max 60V DC (80A cont), Output 2×40A cont / 2×60A peak (30s), PWM 16 kHz, FOC Sinusoidal/Trapezoidal, STO SIL3/PLe, CANopen DS301/DS402 up to 1 Mbps. |
| **Motor** | 2× BLDC Motor (`MOTOR 1` & `MOTOR 2`) | Masing-masing memiliki **3 kabel fasa** + **5 kabel Hall Sensor** + **2 kabel Quadrature Encoder (A/B)** yang berbagi `+5V` & `GND` dengan Hall. |
| **USB-to-CAN Adapter** | **`LC_CANABLE_V1.1` (`303CANABLE2`)** | CANable 2.0 berbasis STM32, native Linux **SocketCAN (`gs_usb` → `can0`)**, **non-isolated**, jumper terminasi `120 Ω` (`R5`) di sisi modul sudah **ON (terpasang)**. |
| **PLC & Power Panel** | **Mitsubishi MELSEC iQ-F `FX5U-32M`** + **Mean Well `DDR-240B-24`** (24V DC 10A) | PLC memiliki port built-in **Ethernet LAN** (Modbus TCP / SLMP) & **RS-485**, 16 IN / 16 OUT 24V DC. |

---

## 2. Arsitektur Sistem yang Dipilih (Standar Industri AMR — Split Architecture)

```text
[Lapisan 1: Motion & Odometry — 50 Hz Real-Time]
  Onboard PC / Laptop (Fedora / ROS 2)
        │  USB -> LC_CANABLE_V1.1 (SocketCAN can0 @ 500 kbps, CANopen)
        ▼
  Roboteq FBLG2360T (DB25 Port P1: Pin 20 CANH, Pin 8 CANL, Pin 5 GND)
        ├── Port Sense (10-pin Molex) -> Hall Sensors M1 & M2
        └── Port P1 (DB25)            -> Quadrature Encoder M1 & M2

[Lapisan 2: Safety & Periferal 24V — Terpisah]
  Onboard PC <-- Ethernet LAN (Modbus TCP / SLMP) --> Mitsubishi FX5U-32M
        └── Hardwired 24V: E-Stop, STO1/STO2 (DB25 Pin 15 & 16), PwrCtrl, Kontaktor, Lampu/Aktuator
```

*Catatan:* Port **Mini-USB** Roboteq **HANYA** dipakai untuk konfigurasi/monitoring/troubleshooting (Datasheet hal. 11 melarang USB untuk kontrol operasional karena rentan hang oleh EMI motor).

---

## 3. Peta Wiring Fisik Lengkap (100% Terverifikasi dari Foto)

### A. Sisi Belakang — Terminal Power Faston 0.25" (Tampak Atas, Kiri → Kanan)
1. **Tab 1 (paling kiri):** `PwrCtrl` — **WAJIB diberi tegangan positif baterai (12–60V / 24V) via sakelar `SW1` + fuse `1A`** agar sirkuit logika controller menyala (pada foto awal tab ini masih kosong!).
2. **Tab 2 & 3:** `VMOT (+)` — kabel merah tebal terpasang.
3. **Tab 4, 5, 6:** `U1`, `V1`, `W1` — 3 fasa Motor 1.
4. **Tab 7, 8, 9:** `U2`, `V2`, `W2` — 3 fasa Motor 2.
5. **Tab 10 & 11:** `GND (-)` — kabel hijau-kuning tebal terpasang.

### B. Sisi Depan — Konektor `Sense` (10-Pin Molex Micro-Fit 3.0 `43025-1000`)
Dilihat dari sisi kabel (pengait/latch di atas), **Row Ch1 (atas)** = Motor 1, **Row Ch2 (bawah)** = Motor 2, **Kiri → Kanan**:
- **Pin 1:** Merah = `+5V`
- **Pin 2:** Putih = `Hall 1C` / `Hall 2C`
- **Pin 3:** Coklat = `Hall 1B` / `Hall 2B`
- **Pin 4:** Hijau = `Hall 1A` / `Hall 2A`
- **Pin 5:** Hitam = `Ground`

### C. Sisi Depan — Port `P1` (DB25 Screw Terminal Breakout Board dalam Casing "HD-LINK") — **SUDAH DIWIRING & TERVERIFIKASI**
- **Encoder Motor 1 & 2 (sudah terpasang, JANGAN diubah):**
  - Motor 1: Kuning → **Pin `24` (`ENC1A`)**, Biru → **Pin `12` (`ENC1B`)**
  - Motor 2: Kuning → **Pin `21` (`ENC2A`)**, Biru → **Pin `22` (`ENC2B`)**
- **CAN Bus ke Modul `LC_CANABLE_V1.1` (sudah terpasang):**

| Warna Kabel | Pin DB25 (`P1`) | Fungsi Roboteq | Posisi Baut Hijau CANable *(tampak baut, USB di atas, jumper hitam di kiri)* | Label Belakang PCB CANable |
| :---: | :---: | :--- | :--- | :---: |
| **Hijau** | **Pin `20`** | `CANH` | **2. TENGAH** | `CAN_H` |
| **Oranye** | **Pin `8`** | `CANL` | **1. KIRI** *(sebelah jumper hitam)* | `CAN_L` |
| **Kuning** | **Pin `5`** | `CAN GND` | **3. KANAN** *(ujung paling kanan)* | `GND` |

### D. Peringatan Safety & Electrical Wajib Diingat
1. **STO Jumper (pojok kiri depan, sebelah `Sense`):**
   - Jika jumper terpasang = STO nonaktif (default pabrik).
   - Jika jumper **dilepas** = STO **AKTIF** → DB25 **Pin `15` (`STO1`) & Pin `16` (`STO2`) wajib sama-sama diberi `6V – 30V`** (24V), kalau tidak controller tetap nyala & komunikasi jalan tetapi **motor terkunci mati (No Torque)**.
2. **Ground Loop (`Note 5` Datasheet & modul non-isolated):**
   - **JANGAN** pakai terminal `GND` shield (paling bawah blok kiri DB25 dekat Pin 17).
   - **JANGAN** sambungkan `Pin 5` (`CAN GND`) ke terminal negatif baterai daya utama.
   - Saat mencolokkan Mini-USB atau `LC_CANABLE_V1.1` ke laptop, **cabut charger laptop (pakai baterai)** atau gunakan USB isolator.
3. **Terminasi `120 Ω` & Kerapian:**
   - Di CANable jumper `120 Ω` sudah ON; untuk operasional di robot (kabel > 30 cm / beban motor penuh), tambahkan 1 resistor `120 Ω` di ujung Roboteq (`CANH ↔ CANL`) sehingga terukur **`~60 Ω`** saat power mati, dan pilin (*twist*) kabel `CANH` + `CANL`.
   - Cek ujung kabel Kuning Pin `21` (`ENC2A`) agar serabut tembaganya tidak menyentuh kabel Hijau Pin `20` (`CANH`).

---

## 4. Referensi Repo Sebelumnya (Style & Konvensi User — GitHub `MiraeNK`)

- **`https://github.com/MiraeNK/tongyi_canopen_driver`** (ROS 2 Jazzy, C++, Linux SocketCAN `can0` @ `500000` bps):
  - Subscribe `/cmd_vel` (`geometry_msgs/Twist`), publish `/odom` (`nav_msgs/Odometry`) + TF `odom → base_link` pada **50 Hz**.
  - Services: `~/enable`, `~/disable`, `~/zero`, `~/reset_fault` (`std_srvs/srv/Trigger`).
  - Sebelumnya untuk 2 unit TongYi IxLII (`node_id: 10` & `11`). **Untuk Roboteq FBLG2360T hanya 1 Node ID (Dual-Channel)** dan bisa membaca **32-bit Absolute Encoder Counter** langsung (lebih akurat dari integrasi velocity).
- **`https://github.com/MiraeNK/FMR-VANTAGE-ADAPTER`** & **`https://github.com/MiraeNK/AMR-Core`**:
  - Stack integrasi Nav2 / Fleet Management (VDA 5050 / MQTT) yang mengonsumsi `/odom` & mengirim `/cmd_vel`.

---

## 5. Referensi Perintah & Object Dictionary Roboteq FBLG2360T

### A. Serial Console (via Mini-USB `/dev/ttyACM0`, `115200 8N1`, akhiran `\r`)
Cocok untuk pengecekan & setting awal langsung dari terminal Linux Fedora tanpa Windows RoboRun+:
- **Cek sensor & status:**
  - `?HS 1` / `?HS 2` → status Hall (nilai valid `1..6`; `0` atau `7` = kabel putus/short)
  - `?C 1` / `?C 2` → Absolute Encoder Counter 32-bit (`4 × PPR` per putaran motor)
  - `?CR 1` / `?CR 2` → Relative Encoder Counter
  - `?S 1` / `?S 2` → Kecepatan Encoder (RPM)
  - `?CB 1` / `?CB 2` → Absolute Hall Counter (`6 × pole_pairs` per putaran)
  - `?FF` → Fault Flags (cek apakah STO fault / undervoltage / overheat aktif)
  - `?FS` → Status Flags
- **Cek konfigurasi motor/encoder:**
  - `~BFBK 1`, `~BFBK 2` → Sensor sudut sinusoidal (`0`=Enc, `1`=Hall, **`2`=Hall+Encoder**)
  - `~EPPR 1`, `~EPPR 2` → Encoder PPR
  - `~BPOL 1`, `~BPOL 2` → Jumlah Pole Pairs motor BLDC
  - `~EMOD 1`, `~EMOD 2` → Encoder usage (`18`=Feedback Ch1, `34`=Feedback Ch2)
  - `~BLFB 1`, `~BLFB 2` → Feedback closed-loop (Encoder vs Hall)
- **Konfigurasi CAN (tulis dengan `^`, baca dengan `~`, simpan dengan `%EESAV`):**
  - `~CEN` / `^CEN 1` → Enable CANopen (cek nilai mode CAN di firmware Gen4 v3.x: `0`=Off, `1`=RawCAN, `2`=RoboCAN, `3`=MiniCAN, `4`=CANopen — verifikasi dulu dengan `~CEN` / manual v3.x!)
  - `~CBR` / `^CBR` → CAN Bitrate (`500 kbit/s`)
  - `~CNOD` / `^CNOD 1` → CAN Node ID = `1`
  - `~CAS` / `^CAS 1` → CANopen Autostart = Enabled
  - `~CTPS` / `^CTPS 20` → TPDO Send Rate = `20 ms` (50 Hz)
  - `%EESAV` → Simpan konfigurasi ke EEPROM

### B. CANopen Object Dictionary Kunci Roboteq
- **Roboteq Native Objects (praktis untuk TPDO/RPDO 1 Node Dual-Channel):**
  - `0x2000` (sub 1, 2): Go Command (`!G`, `-1000..+1000`)
  - `0x2002` (sub 1, 2): Set Motor Speed (`!S`, RPM)
  - `0x2103` (sub 1, 2): Encoder Motor Speed (`?S`, RPM)
  - `0x2104` (sub 1, 2): Absolute Encoder Counter (`?C`, int32)
  - `0x2108` (sub 1, 2): Relative Encoder Counter (`?CR`, int32)
  - `0x2105` (sub 1, 2): Absolute Brushless/Hall Counter (`?CB`, int32)
- **CiA-402 (DS402) Objects:** `0x6040` (Controlword), `0x6041` (Statusword), `0x6060`/`0x6061` (Modes of Operation), `0x60FF` (Target Velocity), `0x606C` (Actual Velocity), `0x6064` (Actual Position) — untuk Ch2 biasanya offset `+0x0800` (`0x68xx`); verifikasi langsung via SDO query di `can0`.

### C. Rumus Odometry Roda Diferensial
$$\Delta s = \frac{\Delta C}{4 \times \text{PPR} \times G} \times \pi D$$
dengan $\Delta C$ = selisih `?C` (`0x2104`), $\text{PPR}$ = Pulses Per Revolution encoder, $G$ = rasio gearbox, $D$ = diameter roda (m).

---

## 6. Rencana Langkah Selanjutnya di Fedora Linux

1. **Verifikasi adapter `LC_CANABLE_V1.1` di Fedora:**
   ```bash
   sudo dnf install -y can-utils
   lsusb | grep -i -E "can|stm|gs_usb|openmoko|1d50"
   dmesg | tail -n 30
   sudo ip link set can0 down 2>/dev/null || true
   sudo ip link set can0 type can bitrate 500000
   sudo ip link set can0 up
   ip -details link show can0
   ```
2. **Inspeksi & setting Roboteq FBLG2360T via Mini-USB (`/dev/ttyACM0`, laptop mode baterai):**
   - Baca firmware version (`?FID`), fault flags (`?FF`), cek Hall (`?HS`) & Encoder (`?C`) saat kedua roda diputar tangan.
   - Cek & aktifkan konfigurasi CAN (`CANopen`, `500 kbps`, `Node ID 1`, `TPDO 20 ms`, `Autostart ON`), lalu `%EESAV`.
3. **Tes komunikasi CAN live:**
   ```bash
   candump -ta can0
   ```
   - Pastikan frame heartbeat (`701`) dan TPDO (`181`, `281`, dst.) masuk pada 50 Hz tanpa error frame (`ip -s link show can0`).
   - Tes kirim SDO read (`0x601` → balasan `0x581`) untuk memastikan mapping PDO & mode DS402 vs Native Roboteq.
4. **Bangun & uji driver ROS 2 (`roboteq_canopen_driver`):**
   - Adaptasi struktur dari `MiraeNK/tongyi_canopen_driver` (topik `/cmd_vel`, `/odom`, TF `odom → base_link`, services `enable/disable/zero/reset_fault`, YAML config).
   - **WAJIB tes pertama dengan kedua roda terangkat (*off the ground*) pada kecepatan rendah (10–20 RPM)!**
   - Kalibrasi `command_sign`, `feedback_sign`, `eppr`, `gear_ratio`, `wheel_radius`, dan `wheel_base`.
5. *(Opsional lanjutan)* Hubungkan `FX5U-32M` ke PC via Ethernet LAN (Modbus TCP / SLMP) untuk monitoring E-Stop, STO, dan kontrol periferal 24V.
