# AMR-POLEBOT Hardware & PLC SLMP Handoff — Ready for Fedora Linux / ROS 2

> [!IMPORTANT]
> **Hand this document directly to Antigravity on Fedora Linux.** All hardware wiring, CAN bus bitrate, Mitsubishi FX5U Ethernet/SLMP configuration, 35-step ladder logic, and live register readback have been **physically verified on live hardware** as of **2026-12-16**.

---

## 1. System Architecture & Verified Hardware Stack

```mermaid
flowchart LR
    PC["Onboard PC (Fedora Linux / ROS 2)"]
    SW["5V Ethernet Switch Hub"]
    PLC["Mitsubishi FX5U-32MR/DS\n192.168.3.250\nSLMP TCP :5007 & :5008"]
    LIDAR["LiDAR\n192.168.3.30"]
    CAN["LC_CANABLE_V1.1\nSocketCAN can0 @ 250 kbps"]
    DRV["Roboteq FBLG2360T\nDual BLDC + Hall + Encoders"]
    PB["2x Push Buttons (24V Sink)\nX1 = STOP | X2 = START"]

    PC <-->|"Ethernet 192.168.3.0/24"| SW
    SW <-->|"SLMP 3E Binary TCP :5007"| PLC
    SW <-->|"Ethernet"| LIDAR
    PB -->|"24V Sink (S/S = +24V)"| PLC
    PC <-->|"USB (gs_usb)"| CAN
    CAN <-->|"CANH/CANL/GND (250k)"| DRV
```

### Key Components & Repositories
- **Owner / Project:** Hafizh Husaini (`MiraeNK`), Politeknik Manufaktur Bandung D4 — AMR Prototype (`AMR-POLEBOT`).
- **PLC:** Mitsubishi MELSEC iQ-F **`FX5U-32MR/DS`** (24V DC power, Relay Output, F/W `1.320`, H/W `B`, Project file `AMR-POLEBOT-PLC.gx3`).
- **Motor Driver:** **Roboteq `FBLG2360T`** (Gen 4 RoboG4, Dual-Channel BLDC, 60V DC max, 2×40A cont / 2×60A peak).
- **USB-to-CAN Adapter:** **`LC_CANABLE_V1.1`** (`303CANABLE2`, STM32 `gs_usb` native SocketCAN `can0`, non-isolated, 120 Ω termination jumper **ON**).
- **Power Panel:** CUBEBATT LiFePO4 battery → 2-Pole DC MCB → 5-rail DIN distribution (`48VDC`, `24VDC`, `12VDC`, `5VDC`, `0VDC`), Mean Well `DDR-240B-24`, 3× buck converters (`48→24`, `24→12`, `12→5`), 5V 0.6A switch hub.
- **Related User Repositories (`github.com/MiraeNK`):**
  - `MiraeNK/can-autofind` (`v0.1.0`) — automated Linux SocketCAN bitrate finder & industrial motor driver fingerprinting (Roboteq & Tongyi).
  - `MiraeNK/AMR-Core` — existing `pymcprotocol` SLMP Binary TCP PLC bridge reference (`192.168.3.250:5007`).
  - `MiraeNK/tongyi_canopen_driver` — existing ROS 2 Jazzy C++ SocketCAN driver structure (`/cmd_vel`, `/odom`, TF, services).

---

## 2. Verified Ethernet LAN Map (`192.168.3.0/24`)

| Device | IP Address | Subnet Mask | MAC Address | Open Ports / Protocol |
|---|---|---|---|---|
| **Fedora Onboard PC** | `192.168.3.10` *(recommended static)* | `255.255.255.0` | — | Ethernet client |
| **Mitsubishi `FX5U-32MR/DS`** | **`192.168.3.250`** | **`255.255.255.0`** | `94:A4:B5:1D:35:0C` | **`5007`** (SLMP 3E Binary TCP, Primary), **`5008`** (SLMP 3E Binary TCP, Secondary), **`5562`** (MELSOFT / GX Works3) |
| **LiDAR** | **`192.168.3.30`** | `255.255.255.0` | `58:E8:08:01:17:6D` | LiDAR vendor TCP/UDP |

> [!NOTE]
> `FX5U-32MR/DS` built-in Ethernet is configured with **Communication Data Code = `Binary`**, **`MODBUS/TCP = Not Used`**, and two `SLMP Connection Module` (TCP) slots on ports **`5007`** and **`5008`**. Keep port `5007` for the main ROS 2 PLC bridge node and use `5008` for separate CLI diagnostics so connections never collide.

---

## 3. Verified Mitsubishi `FX5U-32MR/DS` Wiring & Ladder Logic (`MAIN`, 35 Steps)

### Physical Input Wiring (Sink / NPN Mode)
- **`S/S`** jumpered to **`+24VDC`** (Sink/NPN mode).
- Both push buttons' blue wires connected to **`0VDC` (`GND`)**, red wires to PLC inputs **`X1`** and **`X2`**.
- **Current button contact state:** Both buttons are `1NO + 1NC` (`11-12` = NC, `23-24` = NO) and are **currently wired on `23-24` (`NO`)**.
  - `X1` = **STOP / E-Stop** (momentary NO: `0` at rest, `1` when pressed).
  - `X2` = **START / Reset** (momentary NO: `0` at rest, `1` when pressed).
  - *(Future hardware safety upgrade: move `X1` wire to `11-12` NC and change `--|/X1|--` to `--| X1 |--` in Rung 0.)*

### Deployed Ladder Program (`MAIN` / `ProgPou`, 35 Steps — Live Verified)
```text
Step  0:  ( X2  OR  M100 )  AND  NOT X1  AND  NOT M10  --->  ( M100 )     // Anti-Auto-Restart Latch
Step 10:  M100                                         --->  [ MOV K1 D0 ] // Status word = 1 (ENABLE)
Step 16:  M100                                         --->  ( Y0 )        // LED OUT0 + future STO1
Step 20:  M100                                         --->  ( Y1 )        // LED OUT1 + future STO2
Step 24:  NOT M100                                     --->  [ MOV K0 D0 ] // Status word = 0 (E-STOP)
Step 30:  NOT M100                                     --->  ( M101 )      // ESTOP_ACTIVE flag
Step 34:  [ END ]
```

### SLMP 3E Binary Register Contract (`192.168.3.250:5007`)

| Device | SLMP Type | Direction (ROS 2) | Meaning |
|---|---|---|---|
| **`D0`** | Word (`0xA8`) | **READ** | **`1`** = Motor ENABLED (`CAN ALLOW`), **`0`** = E-STOP ACTIVE (`CAN SHUTDOWN`) |
| **`M100`** | Bit (`0x90`) | **READ** | `1` = `MOTOR_EN` latched ON, `0` = stopped |
| **`M101`** | Bit (`0x90`) | **READ** | `1` = `ESTOP_ACTIVE`, `0` = normal |
| **`M10`** | Bit (`0x90`) | **WRITE** | Write **`1`** to trigger software/LiDAR stop from ROS 2 (drops `M100` & `D0=0`); write **`0`** to allow re-enabling via physical `START (X2)` |
| **`X1`**, **`X2`** | Bit (`0x9C`) | **READ** | Raw physical buttons (`X1` = STOP, `X2` = START) |
| **`Y0`**, **`Y1`** | Bit (`0x9D`) | **READ** | Output mirror (`1` when enabled; lights PLC `OUT 0` & `OUT 1` LEDs; ready for future 24V `STO1`/`STO2`) |

### Verified Live Test Log (2026-12-16, Windows PowerShell → `192.168.3.250:5007`)
```text
192.168.3.250:5562 -> OPEN
192.168.3.250:5007 -> OPEN
192.168.3.250:5008 -> OPEN
[15:39:48] X1(STOP)=0  X2(START)=0 | M100=0  M101=1  D0=0 | Y0=0  Y1=0  ==>  E-STOP (CAN SHUTDOWN)
[15:39:54] X1(STOP)=0  X2(START)=0 | M100=1  M101=0  D0=1 | Y0=1  Y1=1  ==>  ENABLE (CAN ALLOW)
[15:39:56] X1(STOP)=1  X2(START)=0 | M100=0  M101=1  D0=0 | Y0=0  Y1=0  ==>  E-STOP (CAN SHUTDOWN)
[15:39:56] X1(STOP)=0  X2(START)=0 | M100=0  M101=1  D0=0 | Y0=0  Y1=0  ==>  E-STOP (CAN SHUTDOWN)
```

---

## 4. Verified Roboteq `FBLG2360T` & CAN Bus (`can0`) Specs

- **CAN Interface:** `can0` (`LC_CANABLE_V1.1`, STM32 `gs_usb`) — **Confirmed working at `250000` bps (250 kbps)**.
- **DB25 `P1` ("HD-LINK" screw breakout) Pinout:**
  - **CAN Bus:** Pin `20` (`CANH`, green) → CANable middle | Pin `8` (`CANL`, orange) → CANable left (near 120 Ω jumper) | Pin `5` (`GND`, yellow) → CANable right.
  - **Quadrature Encoders:** Ch1 Pin `24` (`ENC1A`, yellow), Pin `12` (`ENC1B`, blue) | Ch2 Pin `21` (`ENC2A`, yellow), Pin `22` (`ENC2B`, blue).
  - **Hall Sensors (`Sense` 10-pin Molex):** Ch1 & Ch2 rows = `+5V` (red), `Hall C` (white), `Hall B` (brown), `Hall A` (green), `GND` (black).
  - **Hardware STO (not wired yet; front `STO Jumper` still installed):** DB25 Pin `15` (`STO1`, 6–30V) & Pin `16` (`STO2`, 6–30V) + Pin `13` (`GND`).
- **Roboteq CANopen Emergency Stop / Release Object Dictionary (Official Spec):**
  - **Emergency Shutdown (`!EX`):** Index **`0x200C`**, Sub-index **`0x00`**, `Unsigned8` (WO) — immediately locks controller into Emergency Shutdown.
  - **Release Shutdown (`!MG`):** Index **`0x200D`**, Sub-index **`0x00`**, `Unsigned8` (WO) — releases Emergency Shutdown (call ONLY on clean rising edge `D0: 0 -> 1`).

> [!CAUTION]
> **Mandatory Safety Rules for Testing on Fedora:**
> 1. **Wheels OFF the ground first!** Rear phase cables `W1/V1/U1` were rewired to match wire collars (`V1`/`W1` swapped relative to pre-disassembly photo). Test first on jack/stand at **very low speed (< 10% / low RPM)** to verify motor rotation direction, commutation smoothness, and encoder polarity.
> 2. **Current E-Stop is Software-Only (`PLC SLMP → ROS 2 → CANopen 0x200C`).** Keep the **2-Pole Battery MCB** within arm's reach during all motor tests. Hardware `STO1`/`STO2` wiring from `Y0`/`Y1` can be added later without changing the PLC ladder.
> 3. **Fail-Safe Bridge Rule:** If SLMP read fails, times out (`> 200 ms`), or returns `D0 == 0` / `M100 == 0`, the ROS 2 node MUST immediately command zero velocity **and** write CANopen SDO **`0x200C:00`** (`!EX`).

---

## 5. Next-Step Execution Checklist for Antigravity on Fedora

### Step 1 — Network & PLC SLMP Verification on Fedora
```bash
# 1. Verify Ethernet interface & assign static IP 192.168.3.10/24 if not already set
ip -br addr
ping -c 3 192.168.3.250   # Mitsubishi FX5U PLC
ping -c 3 192.168.3.30    # LiDAR

# 2. Quick SLMP 3E Binary test (install pymcprotocol or run stdlib script)
pip install pymcprotocol
python3 -c '
import pymcprotocol
plc = pymcprotocol.Type3E()
plc.connect("192.168.3.250", 5007)
print("D0 =", plc.batchread_wordunits("D0", 1))
print("M100..101 =", plc.batchread_bitunits("M100", 2))
print("X1..2 =", plc.batchread_bitunits("X1", 2))
plc.close()
'
```

### Step 2 — SocketCAN Bring-Up & Roboteq Discovery (`250 kbps`)
```bash
# Bring up LC_CANABLE_V1.1 at verified 250 kbps
sudo ip link set can0 down 2>/dev/null || true
sudo ip link set can0 up type can bitrate 250000
ip -details -statistics link show can0

# Inspect live CANopen heartbeat / PDO traffic (confirm Roboteq Node ID)
candump -tz can0
# Or run MiraeNK/can-autofind for automatic fingerprinting
```

### Step 3 — Build & Integrate ROS 2 `plc_estop_bridge` Node
Implement a lightweight ROS 2 Python node (using `pymcprotocol.Type3E()`, polling **`192.168.3.250:5007`** at **20–50 Hz**, socket timeout `0.2s`, auto-reconnect):
- **Publishes:**
  - `/plc/motor_enable` (`std_msgs/Bool`) — `True` iff connected AND `D0 == 1` (`M100 == 1`).
  - `/plc/estop_active` (`std_msgs/Bool`) — `True` whenever `D0 == 0` OR SLMP connection lost/timed out.
- **Subscribes:**
  - `/ros/soft_stop` (`std_msgs/Bool`) — writes `M10` (`1` to trigger PLC stop, `0` to release latch permission).
- **Roboteq CANopen State Machine:**
  - On `motor_enable: True -> False` (or on startup / SLMP timeout): publish zero `/cmd_vel` AND write CANopen SDO **`0x200C:00 = 1`** (`!EX` Emergency Shutdown).
  - On `motor_enable: False -> True` (operator pressed physical `START (X2)`): write CANopen SDO **`0x200D:00 = 1`** (`!MG` Release Shutdown) and allow motion commands.

### Step 4 — Roboteq CANopen Motor + Odometry Bring-Up (Wheels Elevated!)
1. Verify Roboteq CANopen Node ID, RPDO/TPDO mappings (or SDO queries for motor command `!G`, encoder counts `?C`, encoder RPM `?S`, fault flags `?FF`, battery voltage `?V`).
2. Spin Ch1 and Ch2 slowly off the ground, confirm forward/reverse direction matches differential drive kinematics + encoder count sign, and verify pressing physical **`STOP (X1)`** immediately locks Roboteq via **`0x200C` (`!EX`)** and pressing **`START (X2)`** cleanly releases via **`0x200D` (`!MG`)**.
