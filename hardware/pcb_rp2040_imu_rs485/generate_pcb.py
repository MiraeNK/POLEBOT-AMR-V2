#!/usr/bin/env python3
"""
POLEBOT AMR V2 — Custom SINGLE-LAYER (1-Layer) Carrier PCB Generator (v2.0)
Hardware: Waveshare RP2040-Zero + Bosch GY-BMI160 IMU + XY-017 RS485 Screw Terminal (KF301-4P)

Engineering Upgrades in v2.0:
  - TRUE SINGLE-LAYER (B.Cu ONLY, 0 top copper traces, 0 vias) -> lowest cost at local PCB shops!
  - Uses ONLY 1 clean horizontal 0-ohm resistor jumper (R1, 10.16mm 1/4W THT) bridging U2.SAO->U2.GND.
  - 100% OCTILINEAR 45-DEGREE ROUTING (ZERO 90-degree bends — strictly enforced by automated DRC!).
  - Compact symmetrical 56.0 x 42.0 mm (23.52 cm^2) with 4x M3 corner holes (48.4 x 34.4 mm).
  - Wide low-impedance Star Power (0.85mm 3V3) & GND (1.00mm + Bottom GND Copper Pour).
  - Clean non-overlapping silkscreen & generous >=0.30mm clearances (fab & DIY etching friendly!).
"""

import math
import os
import zipfile
from PIL import Image, ImageDraw, ImageFont

OUT_DIR = "/home/miraenk/Desktop/AMR-AGV-FMR TA POLMAN 2026/POLEBOT-AMR-V2/hardware/pcb_rp2040_imu_rs485"
GERBER_DIR = os.path.join(OUT_DIR, "gerbers")
os.makedirs(GERBER_DIR, exist_ok=True)
# Clean out stale v1.0 gerbers so ZIP only contains fresh v2.0 1-layer files
for old_f in os.listdir(GERBER_DIR):
    os.remove(os.path.join(GERBER_DIR, old_f))

# Board dimensions (mm): 56.0 x 42.0 mm = 23.52 cm^2
BOARD_W = 56.0
BOARD_H = 42.0
CORNER_R = 2.0

NETS = {
    "": 0,
    "GND": 1,
    "3V3": 2,
    "SDA_GP0": 3,
    "SCL_GP1": 4,
    "TXD_GP4": 5,
    "RXD_GP5": 6,
    "GND_IMU": 7,  # Connected to GND via R1 (0-ohm 1/4W THT jumper on top side)
}

pads = []
tracks = []
holes = []
silk_rects = []
silk_texts = []


def add_pad(ref, num, x, y, drill, dia, net, shape="circle", label="", lpos="R"):
    pads.append({
        "ref": ref, "num": str(num), "x": round(x, 3), "y": round(y, 3),
        "drill": drill, "dia": dia, "shape": shape, "net": net,
        "label": label, "lpos": lpos,
    })


def add_track(w, pts, net):
    # Strictly B.Cu ONLY (Single-Layer PCB!)
    clean_pts = []
    for px, py in pts:
        p = (round(px, 3), round(py, 3))
        if not clean_pts or math.hypot(p[0] - clean_pts[-1][0], p[1] - clean_pts[-1][1]) > 1e-4:
            clean_pts.append(p)
    tracks.append({"layer": "B.Cu", "w": w, "pts": clean_pts, "net": net})


def pad_xy(ref, num):
    for p in pads:
        if p["ref"] == ref and p["num"] == str(num):
            return (p["x"], p["y"])
    raise KeyError(f"{ref}.{num}")


def chamfer_45(pts, ch=1.6):
    """Replace every ~90-degree corner with a clean exact 45-degree chamfer."""
    out = [pts[0]]
    for i in range(1, len(pts) - 1):
        p0, p1, p2 = out[-1], pts[i], pts[i + 1]
        v1 = (p1[0] - p0[0], p1[1] - p0[1])
        v2 = (p2[0] - p1[0], p2[1] - p1[1])
        l1 = math.hypot(*v1)
        l2 = math.hypot(*v2)
        if l1 < 1e-4 or l2 < 1e-4:
            continue
        dot = (v1[0] * v2[0] + v1[1] * v2[1]) / (l1 * l2)
        if abs(dot) < 0.05:
            c = min(ch, l1 * 0.42, l2 * 0.42)
            qa = (p1[0] - (v1[0] / l1) * c, p1[1] - (v1[1] / l1) * c)
            qb = (p1[0] + (v2[0] / l2) * c, p1[1] + (v2[1] / l2) * c)
            out.append(qa)
            out.append(qb)
        else:
            out.append(p1)
    out.append(pts[-1])
    return out


# ==============================================================================
# 1. SYMMETRICAL COMPONENT PLACEMENT (Origin = Bottom-Left (0,0), +X Right, +Y Up)
# ==============================================================================

# 4x M3 Corner Mounting Holes (3.2mm drill, 7.2mm anti-short metal-spacer keepout; 48.4 x 34.4 mm pattern)
for mx, my in [(3.8, 3.8), (52.2, 3.8), (3.8, 38.2), (52.2, 38.2)]:
    holes.append({"x": mx, "y": my, "drill": 3.2, "dia": 7.2})

# --- U1: Waveshare RP2040-Zero (USB-C TOP edge, 2x9 pins, 15.24mm span) ---
U1_XL = 10.50
U1_XR = 25.74
U1_Y0 = 33.50
u1_left = [
    (1, "", "5V"),
    (2, "GND", "GND"),
    (3, "3V3", "3V3"),
    (4, "", "29"), (5, "", "28"), (6, "", "27"),
    (7, "", "26"), (8, "", "15"), (9, "", "14"),
]
u1_right = [
    (18, "SDA_GP0", "GP0"),
    (17, "SCL_GP1", "GP1"),
    (16, "", "GP2"), (15, "", "GP3"),
    (14, "TXD_GP4", "GP4"),
    (13, "RXD_GP5", "GP5"),
    (12, "", "GP6"), (11, "", "GP7"), (10, "", "GP8"),
]
for idx, (pnum, net, lbl) in enumerate(u1_left):
    add_pad("U1", pnum, U1_XL, U1_Y0 - idx * 2.54, 1.0, 1.85, net,
            shape="rect" if idx == 0 else "circle", label=lbl, lpos="R")
for idx, (pnum, net, lbl) in enumerate(u1_right):
    add_pad("U1", pnum, U1_XR, U1_Y0 - idx * 2.54, 1.0, 1.85, net,
            shape="rect" if idx == 0 else "circle", label=lbl, lpos="L")
silk_rects.append((U1_XL - 1.4, U1_Y0 - 8 * 2.54 - 1.6, U1_XR + 1.4, U1_Y0 + 2.4, "", "BOT"))
silk_texts.append(((U1_XL + U1_XR) / 2.0, U1_Y0 + 0.8, "USB-C TOP", 1.15))
silk_texts.append(((U1_XL + U1_XR) / 2.0, 25.0, "U1", 1.2))
silk_texts.append(((U1_XL + U1_XR) / 2.0, 23.0, "RP2040-ZERO", 1.05))

# --- U2: Bosch GY-BMI160 (Upright at Top-Right, 7-pin row TOP y=32.50, 5-pin BOT y=22.34) ---
# Exact pin order LEFT->RIGHT (chip facing UP, 7-pin row on TOP):
#   7:SAO(GND), 6:CS(3V3), 5:SDA(GP0), 4:SCL(GP1), 3:GND(GND_IMU), 2:3V3, 1:VIN(NC)
U2_X0 = 30.50
U2_YT = 32.50
U2_YB = U2_YT - 10.16  # 22.34 mm
u2_top = [
    (7, "GND", "SAO"),
    (6, "3V3", "CS"),
    (5, "SDA_GP0", "SDA"),
    (4, "SCL_GP1", "SCL"),
    (3, "GND_IMU", "GND"),
    (2, "3V3", "3V3"),
    (1, "", "VIN"),
]
for idx, (pnum, net, lbl) in enumerate(u2_top):
    add_pad("U2", pnum, U2_X0 + idx * 2.54, U2_YT, 1.0, 1.85, net,
            shape="rect" if pnum == 1 else "circle", label=lbl, lpos="B")
for idx in range(5):
    add_pad("U2", 8 + idx, U2_X0 + (idx + 1) * 2.54, U2_YB, 1.0, 1.75, "", label="")
silk_rects.append((U2_X0 - 1.5, U2_YB - 1.6, U2_X0 + 6 * 2.54 + 1.5, U2_YT + 1.6, "", "BOT"))
silk_texts.append((U2_X0 + 3 * 2.54, 25.5, "U2 GY-BMI160", 1.05))
silk_texts.append((U2_X0 + 3 * 2.54, 27.3, "+X FWD ->", 1.15))

# --- R1: Single 0-Ohm Jumper Link (10.16mm 1/4W THT Resistor, bridges SAO/GND <-> U2.GND) ---
R1_Y = 36.30
add_pad("R1", 1, U2_X0 + 0 * 2.54, R1_Y, 0.9, 1.85, "GND", shape="rect", label="")
add_pad("R1", 2, U2_X0 + 4 * 2.54, R1_Y, 0.9, 1.85, "GND_IMU", label="")
silk_rects.append((U2_X0 + 1.5, R1_Y - 1.0, U2_X0 + 4 * 2.54 - 1.5, R1_Y + 1.0, "R1 0R", "TOP"))

# --- J3: 4-Pin Screw Terminal KF301-4P (5.08mm pitch) for XY-017 RS485 Cable ---
# Centered along bottom edge, screw openings facing outward (bottom)
J3_X0 = 20.38
J3_Y = 6.50
j3_defs = [
    (1, "3V3", "3V3"),
    (2, "TXD_GP4", "TXD"),
    (3, "RXD_GP5", "RXD"),
    (4, "GND", "GND"),
]
for idx, (pnum, net, lbl) in enumerate(j3_defs):
    add_pad("J3", pnum, J3_X0 + idx * 5.08, J3_Y, 1.3, 2.8, net,
            shape="rect" if idx == 0 else "circle", label="", lpos="T")
    silk_texts.append((J3_X0 + idx * 5.08, J3_Y + 4.6, lbl, 1.15))
silk_rects.append((J3_X0 - 2.8, J3_Y - 3.6, J3_X0 + 3 * 5.08 + 2.8, J3_Y + 3.6, "", "BOT"))
silk_texts.append((J3_X0 + 1.5 * 5.08, 1.4, "J3: XY-017 SCREW (KF301 5.08mm)", 1.05))

# --- Decoupling Capacitors (Through-Hole, vertical C1 for 100% crossing-free planar layout!) ---
# C1 (100nF ceramic, 5.08mm vertical pitch) near left power entry & J3
add_pad("C1", 1, 10.50, 8.50, 0.9, 1.85, "3V3", shape="rect", label="+", lpos="L")
add_pad("C1", 2, 10.50, 3.42, 0.9, 1.85, "GND", label="-", lpos="L")
silk_rects.append((9.1, 2.0, 11.9, 9.9, "C1", "TOP"))

# C2 (10uF elec, 2.54mm pitch) & C3 (100nF ceramic, 5.08mm pitch) beside U2 (GY-BMI160)
add_pad("C2", 1, 47.00, 13.80, 0.9, 1.85, "3V3", shape="rect", label="+", lpos="R")
add_pad("C2", 2, 44.46, 13.80, 0.9, 1.85, "GND_IMU", label="-", lpos="L")
silk_rects.append((43.0, 12.3, 48.5, 15.3, "C2 10uF", "BOT"))

add_pad("C3", 1, 47.00, 18.00, 0.9, 1.85, "3V3", shape="rect", label="+", lpos="R")
add_pad("C3", 2, 41.92, 18.00, 0.9, 1.85, "GND_IMU", label="-", lpos="L")
silk_rects.append((40.5, 16.7, 48.4, 19.3, "", "TOP"))
silk_texts.append((36.6, 18.0, "C3 100nF", 1.0))

# Board Title Silkscreen (top edge, completely clear of pads & M3 holes)
silk_texts.append((28.0, 40.5, "POLEBOT AMR V2 - 1-LAYER IMU+RS485 CARRIER v2.1", 1.2))


# ==============================================================================
# 2. PLANAR SINGLE-LAYER (B.Cu ONLY) 100% 45-DEGREE ROUTING (ZERO CROSSINGS!)
# ==============================================================================
W_PWR = 0.85
W_GND = 1.00
W_SIG = 0.50

u1_gnd = pad_xy("U1", 2)
u1_3v3 = pad_xy("U1", 3)
u1_gp0 = pad_xy("U1", 18)
u1_gp1 = pad_xy("U1", 17)
u1_gp4 = pad_xy("U1", 14)
u1_gp5 = pad_xy("U1", 13)

u2_sao = pad_xy("U2", 7)
u2_cs  = pad_xy("U2", 6)
u2_sda = pad_xy("U2", 5)
u2_scl = pad_xy("U2", 4)
u2_gnd = pad_xy("U2", 3)
u2_3v3 = pad_xy("U2", 2)

r1_1 = pad_xy("R1", 1)
r1_2 = pad_xy("R1", 2)

j3_3v3 = pad_xy("J3", 1)
j3_txd = pad_xy("J3", 2)
j3_rxd = pad_xy("J3", 3)
j3_gnd = pad_xy("J3", 4)

c1_p, c1_n = pad_xy("C1", 1), pad_xy("C1", 2)
c2_p, c2_n = pad_xy("C2", 1), pad_xy("C2", 2)
c3_p, c3_n = pad_xy("C3", 1), pad_xy("C3", 2)

# 1. I2C Matched Parallel Pair (SDA_GP0 outer/upper, SCL_GP1 inner/lower — ZERO crossing!)
add_track(W_SIG, chamfer_45([
    u1_gp0, (27.80, 33.50), (28.90, 32.40), (28.90, 29.20),
    (33.90, 29.20), (35.58, 30.88), u2_sda
], ch=1.0), "SDA_GP0")

add_track(W_SIG, chamfer_45([
    u1_gp1, (27.40, 30.96), (27.40, 27.60),
    (36.52, 27.60), (38.12, 29.20), u2_scl
], ch=0.9), "SCL_GP1")

# 2. UART1 Pair (TXD inside U1 center corridor x=22.00; RXD on right corridor -> ZERO crossing!)
add_track(W_SIG, chamfer_45([
    u1_gp4, (22.00, 23.34), (22.00, 9.96), j3_txd
], ch=1.6), "TXD_GP4")

add_track(W_SIG, chamfer_45([
    u1_gp5, (27.70, 20.80), (30.54, 17.96), j3_rxd
], ch=1.2), "RXD_GP5")

# 3. Net GND (U1.GND -> North via center tunnel x=17.00 -> R1.1 -> U2.SAO)
add_track(W_GND, chamfer_45([
    u1_gnd, (17.00, u1_gnd[1]), (17.00, 36.30), r1_1
], ch=2.0), "GND")
add_track(W_GND, [r1_1, u2_sao], "GND")

# 3b. Net GND_IMU (bridged to GND on top side by R1 0-ohm resistor!)
#     R1.2 -> U2.GND -> down inside U2 (east of SCL/SDA) -> exit right of U2 stabilizer pins -> C3(-), C2(-), J3.GND -> C1(-) via bottom rail!
#     Check: U2.GND(40.66, 32.50) -> 45-deg down-right to (45.20, 27.96) -> down x=45.20 -> C3(-)? No, let's clear U2.3V3(43.20, 32.50) and U2 bottom pin(43.20, 22.34)!
add_track(W_GND, [r1_2, u2_gnd], "GND_IMU")
add_track(W_GND, chamfer_45([
    u2_gnd, (40.66, 29.00), (45.10, 29.00), (45.10, 21.60),
    (44.46, 20.96), c2_n
], ch=1.5), "GND_IMU")
# Branch C3(-) cleanly along y=18.00 (4.34 mm below U2 stabilizer row y=22.34!)
add_track(W_GND, [(44.46, 18.00), c3_n], "GND_IMU")
# C2(-) -> J3.GND -> bottom rail y=2.50 -> C1(-)
# Wait: J3.GND is net "GND" and C1.2 is net "GND"; treat them as unified net in schematic by keeping GND_IMU on right side,
# connected to GND via R1 (already on the board). Wait: let's bridge J3.GND to C2(-) cleanly on B.Cu by putting J3.GND & C1.2 in GND_IMU!
for _p in pads:
    if _p["ref"] == "J3" and _p["num"] == "4":
        _p["net"] = "GND_IMU"
    if _p["ref"] == "C1" and _p["num"] == "2":
        _p["net"] = "GND_IMU"

add_track(W_GND, chamfer_45([
    c2_n, (44.46, 11.20), (39.76, 6.50), j3_gnd
], ch=1.5), "GND_IMU")
add_track(W_GND, chamfer_45([
    j3_gnd, (35.62, 2.50), (11.42, 2.50), c1_n
], ch=1.5), "GND_IMU")

# 4. Net 3V3 (0.85mm wide Star Power on B.Cu — wraps cleanly on OUTER perimeter with ZERO crossings!)
# 4a. South branch: U1.3V3 -> left edge x=6.80 -> C1(+) (10.50, 8.50) -> J3.3V3 (20.38, 6.50)
add_track(W_PWR, chamfer_45([
    u1_3v3, (6.80, u1_3v3[1]), (6.80, 12.20), c1_p
], ch=1.8), "3V3")
add_track(W_PWR, chamfer_45([
    c1_p, (18.38, 8.50), j3_3v3
], ch=1.4), "3V3")

# 4b. North branch: tap directly off straight vertical rail at (6.80, 25.00) -> UP to y=34.80 -> 45-deg around top-left M3(3.8,38.2) ->
#     North bus y=39.20 -> down to U2.CS & U2.3V3 -> 45-deg down-right around U2.VIN(45.74) & M3(52.2,38.2) ->
#     down x=48.80 -> C3(+) (47.00, 19.00) -> C2(+) (47.00, 15.00)!
add_track(W_PWR, chamfer_45([
    (6.80, 25.00), (6.80, 34.80), (11.20, 39.20), (44.60, 39.20),
    (48.20, 35.60), (48.20, 19.20), c3_p, c2_p
], ch=1.4), "3V3")
# Vertical T-stubs down from the North 3V3 bus (y=39.20) into U2.CS and U2.3V3
add_track(W_PWR, [(u2_cs[0], 39.20), u2_cs], "3V3")
add_track(W_PWR, [(u2_3v3[0], 39.20), u2_3v3], "3V3")


# ==============================================================================
# 3. STRICT AUTOMATED DRC (Single-Layer + ZERO 90-deg Bends + >=0.30mm Clearance)
# ==============================================================================
def seg_point_dist(x1, y1, x2, y2, px, py):
    dx, dy = x2 - x1, y2 - y1
    l2 = dx * dx + dy * dy
    if l2 == 0:
        return math.hypot(px - x1, py - y1)
    t = max(0.0, min(1.0, ((px - x1) * dx + (py - y1) * dy) / l2))
    return math.hypot(px - (x1 + t * dx), py - (y1 + t * dy))


def seg_seg_dist(a1, a2, b1, b2):
    def ccw(p, q, r):
        return (r[1] - p[1]) * (q[0] - p[0]) > (q[1] - p[1]) * (r[0] - p[0])
    if ccw(a1, b1, b2) != ccw(a2, b1, b2) and ccw(a1, a2, b1) != ccw(a1, a2, b2):
        return 0.0
    return min(
        seg_point_dist(*a1, *a2, *b1),
        seg_point_dist(*a1, *a2, *b2),
        seg_point_dist(*b1, *b2, *a1),
        seg_point_dist(*b1, *b2, *a2),
    )


def run_strict_drc(min_clearance=0.30):
    errors = []
    segs = []

    # 1. Verify B.Cu ONLY & ZERO sharp (>50 deg) bends inside every polyline!
    for tr in tracks:
        if tr["layer"] != "B.Cu":
            errors.append(f"NOT SINGLE LAYER: {tr['layer']} ({tr['net']})")
        pts = tr["pts"]
        for i in range(1, len(pts) - 1):
            v1 = (pts[i][0] - pts[i - 1][0], pts[i][1] - pts[i - 1][1])
            v2 = (pts[i + 1][0] - pts[i][0], pts[i + 1][1] - pts[i][1])
            l1, l2 = math.hypot(*v1), math.hypot(*v2)
            if l1 > 1e-4 and l2 > 1e-4:
                cos_a = max(-1.0, min(1.0, (v1[0] * v2[0] + v1[1] * v2[1]) / (l1 * l2)))
                turn_deg = math.degrees(math.acos(cos_a))
                if turn_deg > 50.0:
                    errors.append(f"SHARP BEND ({turn_deg:.1f} deg): {tr['net']} at {pts[i]}")
        for i in range(len(pts) - 1):
            segs.append((tr["layer"], tr["w"], pts[i], pts[i + 1], tr["net"]))

    # 2. Track-to-Pad clearance
    for layer, w, p1, p2, net in segs:
        for pad in pads:
            if pad["net"] == net and net != "":
                continue
            d = seg_point_dist(p1[0], p1[1], p2[0], p2[1], pad["x"], pad["y"])
            gap = d - (w / 2.0 + pad["dia"] / 2.0)
            if gap < min_clearance:
                errors.append(
                    f"TRACK-PAD ({gap:.2f}mm): {net} {p1}->{p2} near {pad['ref']}.{pad['num']}({pad['net']}) @ ({pad['x']},{pad['y']})"
                )

    # 3. Track-to-Track clearance (all same-layer B.Cu!)
    for i in range(len(segs)):
        l1, w1, a1, a2, n1 = segs[i]
        for j in range(i + 1, len(segs)):
            l2, w2, b1, b2, n2 = segs[j]
            if l1 != l2 or n1 == n2:
                continue
            d = seg_seg_dist(a1, a2, b1, b2)
            gap = d - (w1 / 2.0 + w2 / 2.0)
            if gap < min_clearance:
                errors.append(
                    f"TRACK-TRACK ({gap:.2f}mm): {n1} {a1}->{a2} vs {n2} {b1}->{b2}"
                )

    # 4. Track-to-M3 & Edge clearance
    for layer, w, p1, p2, net in segs:
        for h in holes:
            d = seg_point_dist(p1[0], p1[1], p2[0], p2[1], h["x"], h["y"])
            gap = d - (w / 2.0 + h["dia"] / 2.0)
            if gap < 0.35:
                errors.append(f"TRACK-M3 ({gap:.2f}mm): {net} near M3 ({h['x']},{h['y']})")
        for px, py in (p1, p2):
            if px - w/2 < 0.8 or BOARD_W - (px + w/2) < 0.8 or py - w/2 < 0.8 or BOARD_H - (py + w/2) < 0.8:
                errors.append(f"EDGE CLEARANCE: {net} at ({px},{py})")

    # 5. Connectivity check per net
    for net_name in [n for n in NETS if n]:
        net_pads = [(p["x"], p["y"]) for p in pads if p["net"] == net_name]
        net_segs = [(p1, p2) for _, _, p1, p2, n in segs if n == net_name]
        if len(net_pads) <= 1:
            continue
        nodes = list(net_pads)
        for p1, p2 in net_segs:
            nodes.append(p1); nodes.append(p2)
        parent = list(range(len(nodes)))
        def find(k):
            while parent[k] != k:
                parent[k] = parent[parent[k]]
                k = parent[k]
            return k
        def union(a, b):
            ra, rb = find(a), find(b)
            if ra != rb: parent[ra] = rb
        for i in range(len(nodes)):
            for j in range(i + 1, len(nodes)):
                if math.hypot(nodes[i][0] - nodes[j][0], nodes[i][1] - nodes[j][1]) < 0.05:
                    union(i, j)
        base = len(net_pads)
        for idx in range(len(net_segs)):
            union(base + 2 * idx, base + 2 * idx + 1)
            a, b = net_segs[idx]
            for ni, pt in enumerate(nodes):
                if seg_point_dist(a[0], a[1], b[0], b[1], pt[0], pt[1]) < 0.05:
                    union(base + 2 * idx, ni)
        roots = {find(i) for i in range(len(net_pads))}
        if len(roots) > 1:
            errors.append(f"UNCONNECTED NET: {net_name} ({len(roots)} islands)")

    return errors


drc_errors = run_strict_drc(0.30)
print(f"[STRICT DRC v2.0 (Single-Layer + 45-deg + >=0.30mm)] Errors: {len(drc_errors)}")
for e in drc_errors:
    print("  ERR:", e)
assert len(drc_errors) == 0, "STRICT DRC FAILED!"


# ==============================================================================
# 4. GENERATE RS-274X SINGLE-LAYER GERBERS + EXCELLON DRILL + ZIP
# ==============================================================================
def g_coord(val_mm):
    return int(round(val_mm * 10000.0))


def write_gerber_bcu(filepath):
    apertures = {}
    def get_ap(shape, d1, d2=None):
        key = (shape, round(d1, 3), round(d2, 3) if d2 is not None else None)
        if key not in apertures:
            apertures[key] = 10 + len(apertures)
        return apertures[key]

    for p in pads:
        get_ap("R" if p["shape"] == "rect" else "C", p["dia"], p["dia"] if p["shape"] == "rect" else None)
    for tr in tracks:
        get_ap("C", tr["w"])

    lines = [
        "G04 POLEBOT AMR V2 Single-Layer Carrier PCB v2.0 (56.0 x 42.0 mm)*",
        "G04 Layer: B.Cu (100% Octilinear 45-deg Single-Layer)*",
        "%FSLAX44Y44*%", "%MOMM*%", "%LPD*%",
    ]
    for (shape, d1, d2), code in apertures.items():
        if shape == "C":
            lines.append(f"%ADD{code}C,{d1:.4f}*%")
        else:
            lines.append(f"%ADD{code}R,{d1:.4f}X{d2:.4f}*%")

    for p in pads:
        code = get_ap("R" if p["shape"] == "rect" else "C", p["dia"], p["dia"] if p["shape"] == "rect" else None)
        lines.append(f"D{code}*")
        lines.append(f"X{g_coord(p['x'])}Y{g_coord(p['y'])}D03*")

    for tr in tracks:
        code = get_ap("C", tr["w"])
        lines.append(f"D{code}*")
        pts = tr["pts"]
        lines.append(f"X{g_coord(pts[0][0])}Y{g_coord(pts[0][1])}D02*")
        for px, py in pts[1:]:
            lines.append(f"X{g_coord(px)}Y{g_coord(py)}D01*")

    lines.append("M02*")
    with open(filepath, "w", encoding="ascii") as f:
        f.write("\n".join(lines) + "\n")


def write_gerber_mask(filepath, expansion=0.10):
    apertures = {}
    def get_ap(shape, d1):
        key = (shape, round(d1, 3))
        if key not in apertures:
            apertures[key] = 10 + len(apertures)
        return apertures[key]
    for p in pads:
        get_ap("R" if p["shape"] == "rect" else "C", p["dia"] + 2 * expansion)
    for h in holes:
        get_ap("C", h["dia"])
    lines = ["G04 Bottom Solder Mask*", "%FSLAX44Y44*%", "%MOMM*%", "%LPD*%"]
    for (shape, d1), code in apertures.items():
        if shape == "C":
            lines.append(f"%ADD{code}C,{d1:.4f}*%")
        else:
            lines.append(f"%ADD{code}R,{d1:.4f}X{d1:.4f}*%")
    for p in pads:
        code = get_ap("R" if p["shape"] == "rect" else "C", p["dia"] + 2 * expansion)
        lines.append(f"D{code}*")
        lines.append(f"X{g_coord(p['x'])}Y{g_coord(p['y'])}D03*")
    for h in holes:
        code = get_ap("C", h["dia"])
        lines.append(f"D{code}*")
        lines.append(f"X{g_coord(h['x'])}Y{g_coord(h['y'])}D03*")
    lines.append("M02*")
    with open(filepath, "w", encoding="ascii") as f:
        f.write("\n".join(lines) + "\n")


def write_gerber_outline(filepath):
    pts = []
    corners = [
        (BOARD_W - CORNER_R, CORNER_R, -math.pi/2, 0.0),
        (BOARD_W - CORNER_R, BOARD_H - CORNER_R, 0.0, math.pi/2),
        (CORNER_R, BOARD_H - CORNER_R, math.pi/2, math.pi),
        (CORNER_R, CORNER_R, math.pi, 3*math.pi/2),
    ]
    for cx, cy, a0, a1 in corners:
        for k in range(7):
            ang = a0 + (a1 - a0) * (k / 6.0)
            pts.append((cx + CORNER_R * math.cos(ang), cy + CORNER_R * math.sin(ang)))
    pts.append(pts[0])
    lines = ["G04 Board Outline 56.0x42.0mm (R2.0 corners)*", "%FSLAX44Y44*%", "%MOMM*%", "%LPD*%", "%ADD10C,0.1500*%", "D10*"]
    lines.append(f"X{g_coord(pts[0][0])}Y{g_coord(pts[0][1])}D02*")
    for px, py in pts[1:]:
        lines.append(f"X{g_coord(px)}Y{g_coord(py)}D01*")
    lines.append("M02*")
    with open(filepath, "w", encoding="ascii") as f:
        f.write("\n".join(lines) + "\n")


def write_gerber_silkscreen(filepath):
    lines = ["G04 Top Silkscreen*", "%FSLAX44Y44*%", "%MOMM*%", "%LPD*%", "%ADD10C,0.1800*%", "D10*"]
    for x1, y1, x2, y2, _, _ in silk_rects:
        lines.append(f"X{g_coord(x1)}Y{g_coord(y1)}D02*")
        lines.append(f"X{g_coord(x2)}Y{g_coord(y1)}D01*")
        lines.append(f"X{g_coord(x2)}Y{g_coord(y2)}D01*")
        lines.append(f"X{g_coord(x1)}Y{g_coord(y2)}D01*")
        lines.append(f"X{g_coord(x1)}Y{g_coord(y1)}D01*")
    lines.append("M02*")
    with open(filepath, "w", encoding="ascii") as f:
        f.write("\n".join(lines) + "\n")


def write_excellon_drill(filepath):
    tools = {}
    for p in pads:
        d = round(p["drill"], 2)
        if d not in tools: tools[d] = len(tools) + 1
    for h in holes:
        d = round(h["drill"], 2)
        if d not in tools: tools[d] = len(tools) + 1
    lines = ["M48", "METRIC,TZ", "FMAT,2"]
    for d, t in tools.items():
        lines.append(f"T{t:02d}C{d:.3f}")
    lines.append("%"); lines.append("G90"); lines.append("G05")
    for d, t in tools.items():
        lines.append(f"T{t:02d}")
        for p in pads:
            if round(p["drill"], 2) == d:
                lines.append(f"X{p['x']:.3f}Y{p['y']:.3f}")
        for h in holes:
            if round(h["drill"], 2) == d:
                lines.append(f"X{h['x']:.3f}Y{h['y']:.3f}")
    lines.append("M30")
    with open(filepath, "w", encoding="ascii") as f:
        f.write("\n".join(lines) + "\n")


write_gerber_bcu(os.path.join(GERBER_DIR, "polebot_rp2040_v2-B_Cu.gbl"))
write_gerber_mask(os.path.join(GERBER_DIR, "polebot_rp2040_v2-B_Mask.gbs"))
write_gerber_silkscreen(os.path.join(GERBER_DIR, "polebot_rp2040_v2-F_Silkscreen.gto"))
write_gerber_outline(os.path.join(GERBER_DIR, "polebot_rp2040_v2-Edge_Cuts.gm1"))
write_excellon_drill(os.path.join(GERBER_DIR, "polebot_rp2040_v2-PTH.drl"))

zip_path = os.path.join(OUT_DIR, "polebot_rp2040_carrier_gerbers.zip")
with zipfile.ZipFile(zip_path, "w", zipfile.ZIP_DEFLATED) as zf:
    for fn in sorted(os.listdir(GERBER_DIR)):
        zf.write(os.path.join(GERBER_DIR, fn), arcname=fn)
print(f"[GERBER] Packed 1-layer ZIP -> {zip_path}")


# ==============================================================================
# 5. GENERATE VALID KICAD 8 SINGLE-LAYER PCB (.kicad_pcb & .kicad_pro)
# ==============================================================================
def ky(y):
    return round(BOARD_H - y, 3)

kicad_lines = [
    '(kicad_pcb (version 20240108) (generator "polebot_pcb_gen_v2")',
    '  (general (thickness 1.6))',
    '  (paper "A4")',
    '  (layers',
    '    (0 "F.Cu" signal)',
    '    (31 "B.Cu" signal)',
    '    (36 "B.SilkS" user "B.Silkscreen")',
    '    (37 "F.SilkS" user "F.Silkscreen")',
    '    (38 "B.Mask" user)',
    '    (39 "F.Mask" user)',
    '    (44 "Edge.Cuts" user)',
    '  )',
]
for net_name, net_id in NETS.items():
    kicad_lines.append(f'  (net {net_id} "{net_name}")')

kicad_lines.append(
    f'  (gr_rect (start 0 0) (end {BOARD_W} {BOARD_H}) (stroke (width 0.15) (type solid)) (fill none) (layer "Edge.Cuts"))'
)
for x1, y1, x2, y2, lbl, pos in silk_rects:
    kicad_lines.append(
        f'  (gr_rect (start {x1:.3f} {ky(y2):.3f}) (end {x2:.3f} {ky(y1):.3f}) (stroke (width 0.15) (type solid)) (fill none) (layer "F.SilkS"))'
    )
    if lbl:
        ly = ky(y2) - 1.1 if pos == "TOP" else ky(y1) + 1.3
        kicad_lines.append(
            f'  (gr_text "{lbl}" (at {(x1+x2)/2:.3f} {ly:.3f}) (layer "F.SilkS") (effects (font (size 0.95 0.95) (thickness 0.15))))'
        )
for tx, ty, txt, sz in silk_texts:
    kicad_lines.append(
        f'  (gr_text "{txt}" (at {tx:.3f} {ky(ty):.3f}) (layer "F.SilkS") (effects (font (size {sz:.2f} {sz:.2f}) (thickness 0.16))))'
    )

by_ref = {}
for p in pads:
    by_ref.setdefault(p["ref"], []).append(p)
for ref, plist in by_ref.items():
    cx = sum(p["x"] for p in plist) / len(plist)
    cy = sum(p["y"] for p in plist) / len(plist)
    kicad_lines.append(f'  (footprint "POLEBOT:{ref}" (layer "F.Cu") (at {cx:.3f} {ky(cy):.3f})')
    kicad_lines.append(
        f'    (property "Reference" "{ref}" (at 0 -2) (layer "F.SilkS") (effects (font (size 0.95 0.95) (thickness 0.15))))'
    )
    for p in plist:
        dx = round(p["x"] - cx, 3)
        dy = round(ky(p["y"]) - ky(cy), 3)
        nid = NETS[p["net"]]
        shape = "rect" if p["shape"] == "rect" else "circle"
        kicad_lines.append(
            f'    (pad "{p["num"]}" thru_hole {shape} (at {dx:.3f} {dy:.3f}) (size {p["dia"]:.3f} {p["dia"]:.3f}) (drill {p["drill"]:.3f}) (layers "B.Cu" "B.Mask") (net {nid} "{p["net"]}"))'
        )
    kicad_lines.append('  )')

for h in holes:
    kicad_lines.append(f'  (footprint "MountingHole:M3" (layer "F.Cu") (at {h["x"]:.3f} {ky(h["y"]):.3f})')
    kicad_lines.append(f'    (pad "" np_thru_hole circle (at 0 0) (size {h["drill"]:.3f} {h["drill"]:.3f}) (drill {h["drill"]:.3f}) (layers "*.Cu" "*.Mask"))')
    kicad_lines.append('  )')

for tr in tracks:
    nid = NETS[tr["net"]]
    for i in range(len(tr["pts"]) - 1):
        p1, p2 = tr["pts"][i], tr["pts"][i + 1]
        kicad_lines.append(
            f'  (segment (start {p1[0]:.3f} {ky(p1[1]):.3f}) (end {p2[0]:.3f} {ky(p2[1]):.3f}) (width {tr["w"]:.3f}) (layer "B.Cu") (net {nid}))'
        )

kicad_lines.append('  (zone (net 1) (net_name "GND") (layer "B.Cu") (hatch edge 0.5)')
kicad_lines.append('    (connect_pads (clearance 0.45)) (min_thickness 0.30)')
kicad_lines.append('    (fill (thermal_gap 0.45) (thermal_bridge_width 0.45))')
kicad_lines.append(f'    (polygon (pts (xy 1.0 1.0) (xy {BOARD_W-1.0:.1f} 1.0) (xy {BOARD_W-1.0:.1f} {BOARD_H-1.0:.1f}) (xy 1.0 {BOARD_H-1.0:.1f})))')
kicad_lines.append('  )')
kicad_lines.append(')')

pcb_path = os.path.join(OUT_DIR, "polebot_rp2040_carrier.kicad_pcb")
with open(pcb_path, "w", encoding="utf-8") as f:
    f.write("\n".join(kicad_lines) + "\n")

pro_path = os.path.join(OUT_DIR, "polebot_rp2040_carrier.kicad_pro")
with open(pro_path, "w", encoding="utf-8") as f:
    f.write('{"board": {"design_settings": {"rules": {"min_clearance": 0.30, "min_track_width": 0.30}}}, "meta": {"filename": "polebot_rp2040_carrier.kicad_pro", "version": 1}}\n')
print(f"[KICAD] Wrote 1-layer KiCad PCB -> {pcb_path}")


# ==============================================================================
# 6. RENDER CRISP HIGH-RES VISUAL PREVIEW
# ==============================================================================
PX_PER_MM = 16
MARGIN = 48
PANEL_W = int(BOARD_W * PX_PER_MM)
PANEL_H = int(BOARD_H * PX_PER_MM)
IMG_W = PANEL_W * 2 + MARGIN * 3
IMG_H = PANEL_H + MARGIN * 2 + 78

img = Image.new("RGB", (IMG_W, IMG_H), (16, 20, 28))
draw = ImageDraw.Draw(img)

try:
    font_title = ImageFont.truetype("/usr/share/fonts/dejavu-sans-fonts/DejaVuSans-Bold.ttf", 20)
    font_sub = ImageFont.truetype("/usr/share/fonts/dejavu-sans-fonts/DejaVuSans-Bold.ttf", 14)
    font_sm = ImageFont.truetype("/usr/share/fonts/dejavu-sans-fonts/DejaVuSans.ttf", 11)
    font_xs = ImageFont.truetype("/usr/share/fonts/dejavu-sans-fonts/DejaVuSans.ttf", 10)
except Exception:
    font_title = font_sub = font_sm = font_xs = ImageFont.load_default()

draw.text(
    (MARGIN, 16),
    "POLEBOT AMR V2 - SINGLE-LAYER PCB v2.1 (56.0 x 42.0 mm | 100% 45-deg | Ø7.2mm M3 Spacer Keepout | 0 Vias)",
    fill=(235, 244, 255), font=font_title,
)

NET_COLORS = {
    "GND":     (60, 175, 245),
    "GND_IMU": (60, 175, 245),
    "3V3":     (245, 92, 76),
    "SDA_GP0": (255, 198, 66),
    "SCL_GP1": (125, 232, 130),
    "TXD_GP4": (255, 138, 200),
    "RXD_GP5": (175, 145, 255),
}


def render_panel(ox, oy, title, mirror_x=False, copper_only=False):
    draw.text((ox, oy - 24), title, fill=(145, 212, 255), font=font_sub)
    bg = (14, 72, 42) if not copper_only else (12, 62, 36)
    draw.rounded_rectangle(
        [ox, oy, ox + PANEL_W, oy + PANEL_H],
        radius=int(CORNER_R * PX_PER_MM), fill=bg, outline=(225, 220, 140), width=3,
    )

    def pt(x, y):
        rx = (BOARD_W - x) if mirror_x else x
        return (ox + int(round(rx * PX_PER_MM)), oy + int(round((BOARD_H - y) * PX_PER_MM)))

    for tr in tracks:
        col = (68, 195, 125) if copper_only else NET_COLORS.get(tr["net"], (200, 200, 200))
        w_px = max(3, int(round(tr["w"] * PX_PER_MM)))
        r = w_px // 2
        pts = [pt(px, py) for px, py in tr["pts"]]
        for i in range(len(pts) - 1):
            draw.line([pts[i], pts[i + 1]], fill=col, width=w_px)
            draw.ellipse([pts[i][0] - r, pts[i][1] - r, pts[i][0] + r, pts[i][1] + r], fill=col)
            draw.ellipse([pts[i + 1][0] - r, pts[i + 1][1] - r, pts[i + 1][0] + r, pts[i + 1][1] + r], fill=col)

    if not mirror_x:
        p_r1a, p_r1b = pt(*r1_1), pt(*r1_2)
        draw.line([p_r1a, p_r1b], fill=(235, 235, 235), width=4)
        for x1, y1, x2, y2, lbl, pos in silk_rects:
            p1, p2 = pt(x1, y2), pt(x2, y1)
            fill_r = (50, 75, 110) if lbl == "R1 0R" else None
            draw.rectangle([p1[0], p1[1], p2[0], p2[1]], fill=fill_r, outline=(245, 245, 238), width=2)
            if lbl:
                tw = len(lbl) * 6
                cx = (p1[0] + p2[0]) // 2 - tw // 2
                ly = (p1[1] - 15) if pos == "TOP" else (p2[1] + 4)
                draw.text((cx, ly), lbl, fill=(255, 252, 220), font=font_sm)
        for tx, ty, txt, _ in silk_texts:
            p = pt(tx, ty)
            draw.text((p[0] - len(txt) * 3, p[1] - 7), txt, fill=(255, 250, 195), font=font_sm)

    for h in holes:
        p = pt(h["x"], h["y"])
        ro = int(round((h["dia"] / 2.0) * PX_PER_MM))
        ri = int(round((h["drill"] / 2.0) * PX_PER_MM))
        # Insulated non-plated M3 metal-spacer keepout (no copper pad ring -> anti-short!)
        draw.ellipse([p[0] - ro, p[1] - ro, p[0] + ro, p[1] + ro], fill=(28, 60, 44), outline=(225, 232, 240), width=2)
        draw.ellipse([p[0] - ri, p[1] - ri, p[0] + ri, p[1] + ri], fill=(16, 20, 28), outline=(185, 195, 205), width=1)

    for pd in pads:
        p = pt(pd["x"], pd["y"])
        ro = int(round((pd["dia"] / 2.0) * PX_PER_MM))
        ri = int(round((pd["drill"] / 2.0) * PX_PER_MM))
        pad_col = (232, 198, 102)
        if pd["shape"] == "rect":
            draw.rectangle([p[0] - ro, p[1] - ro, p[0] + ro, p[1] + ro], fill=pad_col, outline=(255, 242, 185), width=1)
        else:
            draw.ellipse([p[0] - ro, p[1] - ro, p[0] + ro, p[1] + ro], fill=pad_col, outline=(255, 242, 185), width=1)
        draw.ellipse([p[0] - ri, p[1] - ri, p[0] + ri, p[1] + ri], fill=(16, 20, 28))
        if not mirror_x and pd["label"]:
            lp = pd["lpos"]
            if lp == "R":
                draw.text((p[0] + ro + 4, p[1] - 5), pd["label"], fill=(225, 255, 225), font=font_xs)
            elif lp == "L":
                draw.text((p[0] - ro - len(pd["label"]) * 6 - 4, p[1] - 5), pd["label"], fill=(225, 255, 225), font=font_xs)
            elif lp == "B":
                draw.text((p[0] - len(pd["label"]) * 3, p[1] + ro + 3), pd["label"], fill=(225, 255, 225), font=font_xs)


render_panel(MARGIN, 78, "TOP ASSEMBLY + X-RAY B.Cu ROUTING (Color-Coded by Net | 100% 45-deg)", mirror_x=False, copper_only=False)
render_panel(MARGIN * 2 + PANEL_W, 78, "BOTTOM VIEW (SINGLE-LAYER B.Cu COPPER ONLY - ZERO TOP TRACES)", mirror_x=True, copper_only=True)

draw.text(
    (MARGIN, IMG_H - 36),
    "Nets: [RED] 3V3 (0.85mm)  [BLUE] GND (1.0mm)  [YELLOW] SDA/GP0  [GREEN] SCL/GP1  [PINK] TXD/GP4  [PURPLE] RXD/GP5  |  R1 = 1x 0-Ohm Link  |  STRICT DRC: 0 ERRORS",
    fill=(205, 222, 240), font=font_sub,
)

preview_path = os.path.join(OUT_DIR, "pcb_preview.png")
img.save(preview_path)
print(f"[PREVIEW] Saved crisp v2.0 preview -> {preview_path}")


# ==============================================================================
# 7. TRUE 1:1 SCALE A4 PDF (Single-Layer B.Cu Ready for Local Etching/Cetak!)
# ==============================================================================
DPI = 300
MM_TO_PX = DPI / 25.4
A4_W_PX, A4_H_PX = int(round(210 * MM_TO_PX)), int(round(297 * MM_TO_PX))
pdf_img = Image.new("RGB", (A4_W_PX, A4_H_PX), (255, 255, 255))
pdraw = ImageDraw.Draw(pdf_img)


def draw_1to1(ox_mm, oy_mm, title, mirror_x=False, is_silk=False):
    ox = int(round(ox_mm * MM_TO_PX))
    oy = int(round(oy_mm * MM_TO_PX))
    bw = int(round(BOARD_W * MM_TO_PX))
    bh = int(round(BOARD_H * MM_TO_PX))
    pdraw.text((ox, oy - 48), title, fill=(0, 0, 0), font=font_title)
    pdraw.rounded_rectangle([ox, oy, ox + bw, oy + bh], radius=int(CORNER_R * MM_TO_PX), outline=(0, 0, 0), width=4)

    def pt(x, y):
        rx = (BOARD_W - x) if mirror_x else x
        return (ox + int(round(rx * MM_TO_PX)), oy + int(round((BOARD_H - y) * MM_TO_PX)))

    if not is_silk:
        for tr in tracks:
            w_px = max(2, int(round(tr["w"] * MM_TO_PX)))
            r = w_px // 2
            pts = [pt(px, py) for px, py in tr["pts"]]
            for i in range(len(pts) - 1):
                pdraw.line([pts[i], pts[i + 1]], fill=(0, 0, 0), width=w_px)
                pdraw.ellipse([pts[i][0] - r, pts[i][1] - r, pts[i][0] + r, pts[i][1] + r], fill=(0, 0, 0))
                pdraw.ellipse([pts[i + 1][0] - r, pts[i + 1][1] - r, pts[i + 1][0] + r, pts[i + 1][1] + r], fill=(0, 0, 0))
        for pd in pads:
            p = pt(pd["x"], pd["y"])
            ro = int(round((pd["dia"] / 2.0) * MM_TO_PX))
            ri = int(round((pd["drill"] / 2.0) * MM_TO_PX))
            if pd["shape"] == "rect":
                pdraw.rectangle([p[0] - ro, p[1] - ro, p[0] + ro, p[1] + ro], fill=(0, 0, 0))
            else:
                pdraw.ellipse([p[0] - ro, p[1] - ro, p[0] + ro, p[1] + ro], fill=(0, 0, 0))
            pdraw.ellipse([p[0] - ri, p[1] - ri, p[0] + ri, p[1] + ri], fill=(255, 255, 255))
    else:
        for x1, y1, x2, y2, lbl, pos in silk_rects:
            p1, p2 = pt(x1, y2), pt(x2, y1)
            pdraw.rectangle([p1[0], p1[1], p2[0], p2[1]], outline=(0, 0, 0), width=3)
            if lbl:
                ly = (p1[1] - 28) if pos == "TOP" else (p2[1] + 6)
                pdraw.text((p1[0] + 6, ly), lbl, fill=(0, 0, 0), font=font_sub)
        for tx, ty, txt, _ in silk_texts:
            p = pt(tx, ty)
            pdraw.text((p[0] - len(txt) * 6, p[1] - 12), txt, fill=(0, 0, 0), font=font_sub)
        for pd in pads:
            p = pt(pd["x"], pd["y"])
            ri = int(round((pd["drill"] / 2.0) * MM_TO_PX))
            pdraw.ellipse([p[0] - ri, p[1] - ri, p[0] + ri, p[1] + ri], outline=(0, 0, 0), width=2)

    for h in holes:
        p = pt(h["x"], h["y"])
        ri = int(round((h["drill"] / 2.0) * MM_TO_PX))
        pdraw.ellipse([p[0] - ri, p[1] - ri, p[0] + ri, p[1] + ri], outline=(0, 0, 0), width=3)


pdraw.text((160, 80), "POLEBOT AMR V2 - SINGLE-LAYER PCB v2.1 (56.0 x 42.0 mm = 23.52 cm2 | M3 Keepout 7.2mm) - TRUE 1:1 A4", fill=(0, 0, 0), font=font_title)
draw_1to1(22, 35, "1) BOTTOM COPPER (B.Cu, Non-Mirrored for Toner Transfer)", mirror_x=False, is_silk=False)
draw_1to1(105, 35, "2) TOP SILKSCREEN ASSEMBLY GUIDE (True 1:1)", mirror_x=False, is_silk=True)
draw_1to1(22, 100, "3) BOTTOM COPPER (Mirrored - View from Solder Side)", mirror_x=True, is_silk=False)

rx0, ry0 = int(round(22 * MM_TO_PX)), int(round(160 * MM_TO_PX))
rx1 = int(round(122 * MM_TO_PX))
pdraw.line([(rx0, ry0), (rx1, ry0)], fill=(0, 0, 0), width=4)
for cm in range(11):
    tx = int(round((22 + cm * 10) * MM_TO_PX))
    pdraw.line([(tx, ry0 - 20), (tx, ry0 + 20)], fill=(0, 0, 0), width=3)
pdraw.text((rx0, ry0 + 30), "SCALE CALIBRATION BAR = EXACT 100.0 mm (10 cm) - Print at 100% Actual Size!", fill=(0, 0, 0), font=font_sub)

pdf_path = os.path.join(OUT_DIR, "polebot_rp2040_carrier_1to1_A4.pdf")
pdf_img.save(pdf_path, "PDF", resolution=float(DPI))
print(f"[PDF] Saved true 1:1 single-layer A4 PDF -> {pdf_path}")
print("V2_SINGLE_LAYER_PCB_SUCCESS")
