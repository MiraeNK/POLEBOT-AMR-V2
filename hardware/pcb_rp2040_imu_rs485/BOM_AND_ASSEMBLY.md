# POLEBOT AMR V2 — Custom Single-Layer Carrier PCB v2.0 (`RP2040-Zero` + `GY-BMI160` + `XY-017 RS485`)

Desain PCB **Single-Layer (`B.Cu` saja, 0 top traces, 0 via)** versi **v2.0** yang jauh lebih rapi, lebih kecil, dan **lebih murah dicetak** dibandingkan v1.0:
- **Ukuran:** **`56.0 mm × 42.0 mm` (`23.52 cm²`)** *(hemat luas `26.5%` dari v1.0 `64 × 50 mm = 32.0 cm²`)*
- **Routing:** **100% Octilinear 45°** (*0 sudut 90°*, *strict DRC = 0 error*, *clearance ≥ 0.30 mm*)
- **Layer:** **1 Layer (`B.Cu`)** + **1 buah jumper resistor `R1 (0 Ω)`** di sisi atas untuk menyatukan `U2.SAO → U2.GND` (tanpa butuh tembaga layer atas maupun *plated via*!).
- **Power & Anti-Noise:** Star Power **`0.85 mm` (`3V3`)** + **`1.00 mm` (`GND`)** + *Bottom GND Copper Pour* (di KiCad) + decoupling **`C1..C3`**.
- **Terminal Screw:** **`J3` (`KF301-4P`, pitch `5.08 mm`)** di tepi bawah — urutan *straight-through* **`3V3 · TXD (GP4) · RXD (GP5) · GND`**.

---

## Daftar File Output v2.0
- **Preview Visual Top & Bottom:** [pcb_preview.png](file:///home/miraenk/Desktop/AMR-AGV-FMR%20TA%20POLMAN%202026/POLEBOT-AMR-V2/hardware/pcb_rp2040_imu_rs485/pcb_preview.png)
- **Gerber + Drill ZIP (Single-Layer, siap kirim ke toko cetak PCB):** [polebot_rp2040_carrier_gerbers.zip](file:///home/miraenk/Desktop/AMR-AGV-FMR%20TA%20POLMAN%202026/POLEBOT-AMR-V2/hardware/pcb_rp2040_imu_rs485/polebot_rp2040_carrier_gerbers.zip)
- **Project KiCad 8 (`B.Cu` Single-Layer):** [polebot_rp2040_carrier.kicad_pcb](file:///home/miraenk/Desktop/AMR-AGV-FMR%20TA%20POLMAN%202026/POLEBOT-AMR-V2/hardware/pcb_rp2040_imu_rs485/polebot_rp2040_carrier.kicad_pcb)
- **PDF Skala 1:1 A4 (siap *etching* lokal + garis kalibrasi `100 mm`):** [polebot_rp2040_carrier_1to1_A4.pdf](file:///home/miraenk/Desktop/AMR-AGV-FMR%20TA%20POLMAN%202026/POLEBOT-AMR-V2/hardware/pcb_rp2040_imu_rs485/polebot_rp2040_carrier_1to1_A4.pdf)
- **Generator Script (Parametric + Strict DRC):** [generate_pcb.py](file:///home/miraenk/Desktop/AMR-AGV-FMR%20TA%20POLMAN%202026/POLEBOT-AMR-V2/hardware/pcb_rp2040_imu_rs485/generate_pcb.py)

---

## Bill of Materials (BOM) v2.0 — Semua Komponen *Through-Hole*

| Ref | Komponen | Spesifikasi / Footprint | Qty | Catatan Pemasangan |
| :--- | :--- | :--- | :---: | :--- |
| **`U1`** | Waveshare RP2040-Zero | 2 × Soket Female Header `1×9` (jarak `15.24 mm`) | 1 | Port **USB-C menghadap ATAS** |
| **`U2`** | Bosch GY-BMI160 (Ungu) | Soket Female Header `1×7` + `1×5` (jarak `10.16 mm`) | 1 | Chip menghadap **ATAS**, sisi **7-pin di ATAS** (`SAO` kiri → `VIN` kanan) |
| **`R1`** | **Jumper `0 Ω`** | Resistor `0 Ω` 1/4W THT *(atau potongan kawat jumper)*, pitch `10.16 mm` | 1 | Menghubungkan **`U2.SAO (GND)` ↔ `U2.GND`** di sisi atas (pengganti layer ke-2!) |
| **`J3`** | **Screw Terminal Block** | **`KF301-4P` (`5.08 mm` pitch)** *(atau 2× `KF301-2P` digabung)* | 1 | Lubang baut menghadap **BAWAH**: **`3V3 · TXD · RXD · GND`** |
| **`C1, C3`** | Kapasitor Keramik Decoupling | **`100 nF` (kode `104`)**, pitch `5.08 mm` | 2 | `C1` di dekat `J3` (vertikal), `C3` di dekat `U2` (horizontal) |
| **`C2`** | Kapasitor Elko Bulk | **`10 µF` / 16V–25V**, pitch `2.54 mm` | 1 | Di dekat `U2` (`+` pad kotak = `3V3`, `-` = `GND`) |

*(Ditambah **4 × baut `M3`** pada lubang sudut pola **`48.4 × 34.4 mm`**, drill `3.2 mm`.)*

---

## Cara Sambung Kabel XY-017 ke Terminal Screw `J3` (*Straight-Through*)
1. **`3V3`** (`J3` Pin 1) ← **`VCC`** XY-017
2. **`TXD`** (`J3` Pin 2, terhubung ke `GP4`) ← **`TXD`** XY-017
3. **`RXD`** (`J3` Pin 3, terhubung ke `GP5`) ← **`RXD`** XY-017
4. **`GND`** (`J3` Pin 4) ← **`GND`** XY-017

*(Di sisi terminal biru RS485 XY-017 → DB25 Roboteq `FBLG2360T`: `A+ → Pin 23`, `B- → Pin 11`, `GND → Pin 5`.)*

---

## Panduan Cetak / Pemesanan
- **Cetak Lokal (Shopee / Lab) — Single-Layer `56 × 42 mm = 23.52 cm²` (dibulatkan `24 cm²`):**
  - Kirim file **`polebot_rp2040_carrier_gerbers.zip`** (atau PDF **`polebot_rp2040_carrier_1to1_A4.pdf`** jika toko menerima PDF).
  - Pilih varian **Single Layer FR4** (lebih awet dari Pertinax), tebal `1.6 mm`.
- **Etching Sendiri:**
  - Cetak **`polebot_rp2040_carrier_1to1_A4.pdf`** pada setting printer **`Actual Size / 100%`** dan cek penggaris di batang kalibrasi **`100.0 mm`** sebelum transfer.

---

## Update v2.1 — Sistem Stacking M3 & Anti-Short Isolator (`cad_stack_mount/`)

PCB telah diperbarui ke **v2.1** (ukuran tetap **`56.0 × 42.0 mm = 23.52 cm²`**, jadi **quantity keranjang Shopee `64` / `Rp 55.883` tidak berubah**!) dengan:
- **4 lubang baut M3 non-plated keepout `Ø 7.2 mm`** (bebas short dari spacer hex kuningan M3 & ring nilon).
- **Clearance ≥ `0.35 mm` terverifikasi DRC = 0 error** (`3V3` sudut kanan atas digeser rapi `0.6 mm`).

### Urutan Tumpukan (Stackup Bawah → Atas, Total Tinggi `38.6 mm`)
1. **`Z = 0.0 – 6.0 mm`:** **Bottom Anti-Short Insulator Base** (`60 × 46 mm` + kuping baut sasis, rongga pin solder `3.8 mm`, counterbore M3 tenggelam `45°` sehingga kepala baut **tidak menyentuh besi sasis AMR**).
2. **`Z = 6.0 – 7.6 mm`:** **PCB Carrier v2.1** (`56 × 42 × 1.6 mm`, duduk rata di atas 4 boss sudut).
3. **`Z = 7.6 – 25.6 mm`:** **4 × Spacer Hex M3 × `18.0 mm`** di pola `48.4 × 34.4 mm` *(ruang udara bersih **`6.0 mm`** di atas USB-C RP2040-Zero & **`7.5 mm`** di atas GY-BMI160)*.
4. **`Z = 25.6 – 34.0 mm`:** **Top XY-017 Stacking Deck** (`58 × 44 mm`, U-cutout depan untuk obeng & kabel turun ke `J3 KF301-4P`, lubang ventilasi tengah, cutout kiri/kanan untuk terminal RS485 & JST-XH, serta slot *cable tie*).
5. **`Z = 29.0 – 38.6 mm`:** **Modul XY-017 RS485** duduk di dalam cradle atas (terkunci rapi dengan 1 buah *cable tie* kecil).

### File 3D-Print & Assembly (`POLEBOT-AMR-V2/hardware/cad_stack_mount/`)
- **STL Siap Print — Plat Isolator Bawah:** [polebot_stack_bottom_insulator.stl](file:///home/miraenk/Desktop/AMR-AGV-FMR%20TA%20POLMAN%202026/POLEBOT-AMR-V2/hardware/cad_stack_mount/polebot_stack_bottom_insulator.stl) ([.step](file:///home/miraenk/Desktop/AMR-AGV-FMR%20TA%20POLMAN%202026/POLEBOT-AMR-V2/hardware/cad_stack_mount/polebot_stack_bottom_insulator.step))
- **STL Siap Print — Dek Atas XY-017:** [polebot_stack_top_xy017_deck.stl](file:///home/miraenk/Desktop/AMR-AGV-FMR%20TA%20POLMAN%202026/POLEBOT-AMR-V2/hardware/cad_stack_mount/polebot_stack_top_xy017_deck.stl) ([.step](file:///home/miraenk/Desktop/AMR-AGV-FMR%20TA%20POLMAN%202026/POLEBOT-AMR-V2/hardware/cad_stack_mount/polebot_stack_top_xy017_deck.step))
- **STEP Full Assembly 8 Solid (buka di CAD Viewport):** [polebot_stack_assembly.step](file:///home/miraenk/Desktop/AMR-AGV-FMR%20TA%20POLMAN%202026/POLEBOT-AMR-V2/hardware/cad_stack_mount/polebot_stack_assembly.step)

### BOM Hardware Stacking & Setting 3D Print
- **Hardware:** `4×` spacer hex **M3 × `18 mm`** (Female-Female atau Male-Female), `4×` baut **M3 × `6 mm`** (atau `8 mm`) dari bawah isolator ke spacer, `4×` baut **M3 × `8 mm`** dari dek atas ke spacer, `2×` baut **M3** untuk kuping sasis AMR, `1×` *cable tie* kecil (`≤ 4 mm`).
- **Setting Slicer FDM (Lolos DFM — 0 Support!):** Material **`PETG` / `PLA`**, layer height **`0.20 mm`**, wall **`3` perimeters**, infill **`25%`**, **Supports: `OFF`**.
