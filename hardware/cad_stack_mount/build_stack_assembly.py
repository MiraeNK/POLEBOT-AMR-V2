"""
POLEBOT AMR V2 — Full Mated 3D Stacking Assembly (Zero Overlap, Zero Floating Solids)
Stackup (Bottom -> Top):
  Z =  0.0 ..  6.0 mm : Bottom Anti-Short Insulator Base (60 x 46 mm + M3 chassis ears)
  Z =  6.0 ..  7.6 mm : PCB Carrier v2.1 (56 x 42 x 1.6 mm) + RP2040-Zero, GY-BMI160 & J3 KF301-4P
  Z =  7.6 .. 25.6 mm : 4x M3 x 18.0 mm Brass Hex Standoff Spacers (5.5 mm AF) at (+/-24.2, +/-17.2)
  Z = 25.6 .. 34.0 mm : Top XY-017 Stacking Deck (58 x 44 mm, J3 U-cutout, XY-017 cradle)
  Z = 29.0 .. 38.6 mm : XY-017 RS485 Reference Module seated on cradle ledge (Z = 25.6 + 3.4 = 29.0)
"""
from build123d import (
    Align,
    Box,
    BuildPart,
    BuildSketch,
    Compound,
    Cone,
    Cylinder,
    Locations,
    Mode,
    Plane,
    Rectangle,
    RectangleRounded,
    RegularPolygon,
    extrude,
)

# Shared Datum Constants (mm)
PCB_W, PCB_H, PCB_T = 56.0, 42.0, 1.6
HOLE_DX, HOLE_DY = 24.2, 17.2
HOLE_PTS = [(-HOLE_DX, -HOLE_DY), (HOLE_DX, -HOLE_DY), (-HOLE_DX, HOLE_DY), (HOLE_DX, HOLE_DY)]
M3_CLEAR_R = 1.7

Z_BASE_BOT = 0.0
BOSS_TOP_Z = 6.0
Z_PCB_BOT = BOSS_TOP_Z          # 6.0
Z_PCB_TOP = Z_PCB_BOT + PCB_T   # 7.6
SPACER_H = 18.0
Z_DECK_BOT = Z_PCB_TOP + SPACER_H  # 25.6
DECK_THK = 2.4
LEDGE_H = 1.0
Z_XY_BOT = Z_DECK_BOT + DECK_THK + LEDGE_H  # 29.0

# 1. Bottom Insulator Base (identical to build_bottom_insulator.py)
with BuildPart() as bp_base:
    BASE_W, BASE_H, BASE_R = 60.0, 46.0, 4.0
    WALL_T, FLOOR_THK, SKIRT_TOP_Z, BOSS_R = 2.2, 2.2, 5.2, 3.8
    EAR_CX, EAR_W, EAR_H, EAR_R, EAR_THK = 35.0, 14.0, 14.0, 3.5, 3.2
    with BuildSketch(Plane.XY):
        RectangleRounded(BASE_W, BASE_H, BASE_R)
    extrude(amount=FLOOR_THK)
    with BuildSketch(Plane.XY):
        with Locations((-EAR_CX, 0.0), (EAR_CX, 0.0)):
            RectangleRounded(EAR_W, EAR_H, EAR_R)
    extrude(amount=EAR_THK)
    with BuildSketch(Plane.XY.offset(FLOOR_THK)):
        RectangleRounded(BASE_W, BASE_H, BASE_R)
        RectangleRounded(BASE_W - 2.0 * WALL_T, BASE_H - 2.0 * WALL_T, 2.2, mode=Mode.SUBTRACT)
    extrude(amount=SKIRT_TOP_Z - FLOOR_THK)
    for hx, hy in HOLE_PTS:
        with Locations((hx, hy, FLOOR_THK)):
            Cylinder(radius=BOSS_R, height=BOSS_TOP_Z - FLOOR_THK, align=(Align.CENTER, Align.CENTER, Align.MIN))
    for hx, hy in HOLE_PTS:
        with Locations((hx, hy, 0.0)):
            Cylinder(radius=M3_CLEAR_R, height=BOSS_TOP_Z + 0.5, align=(Align.CENTER, Align.CENTER, Align.MIN), mode=Mode.SUBTRACT)
            Cylinder(radius=3.2, height=1.6, align=(Align.CENTER, Align.CENTER, Align.MIN), mode=Mode.SUBTRACT)
        with Locations((hx, hy, 1.6)):
            Cone(bottom_radius=3.2, top_radius=M3_CLEAR_R, height=1.5, align=(Align.CENTER, Align.CENTER, Align.MIN), mode=Mode.SUBTRACT)
    for ex in (-EAR_CX - 1.0, EAR_CX + 1.0):
        with Locations((ex, 0.0, 0.0)):
            Cylinder(radius=M3_CLEAR_R, height=EAR_THK + 0.5, align=(Align.CENTER, Align.CENTER, Align.MIN), mode=Mode.SUBTRACT)
base_solid = bp_base.part
base_solid.label = "Bottom_Insulator_Base"
base_solid.color = (0.18, 0.21, 0.26, 1.0)

# 2. PCB Carrier v2.1 + Seated Component Reference Blocks (fused so 1 clean PCB solid)
with BuildPart() as bp_pcb:
    with BuildSketch(Plane.XY.offset(Z_PCB_BOT)):
        RectangleRounded(PCB_W, PCB_H, 2.0)
    extrude(amount=PCB_T)
    for hx, hy in HOLE_PTS:
        with Locations((hx, hy, Z_PCB_BOT - 0.1)):
            Cylinder(radius=1.6, height=PCB_T + 0.2, align=(Align.CENTER, Align.CENTER, Align.MIN), mode=Mode.SUBTRACT)
    # RP2040-Zero on female headers (clear of Z=25.6 deck by 6.0 mm!)
    with Locations((-9.88, 2.34, Z_PCB_TOP)):
        Box(18.0, 23.5, 12.0, align=(Align.CENTER, Align.CENTER, Align.MIN))
    # GY-BMI160 IMU on female headers (clear of Z=25.6 deck by 7.5 mm!)
    with Locations((10.12, 6.42, Z_PCB_TOP)):
        Box(16.5, 12.0, 10.5, align=(Align.CENTER, Align.CENTER, Align.MIN))
    # J3 KF301-4P Screw Terminal Block (right beneath Top Deck U-cutout!)
    with Locations((0.0, -14.50, Z_PCB_TOP)):
        Box(20.8, 7.2, 10.0, align=(Align.CENTER, Align.CENTER, Align.MIN))
pcb_solid = bp_pcb.part
pcb_solid.label = "PCB_Carrier_v2_1_Ref"
pcb_solid.color = (0.12, 0.44, 0.26, 1.0)

# 3. 4x M3 x 18.0 mm Brass Hex Standoff Spacers (5.5 mm AF -> circumradius 3.175 mm)
spacer_solids = []
for idx, (hx, hy) in enumerate(HOLE_PTS, 1):
    with BuildPart() as bp_sp:
        with BuildSketch(Plane.XY.offset(Z_PCB_TOP)):
            with Locations((hx, hy)):
                RegularPolygon(radius=5.5 / (3.0 ** 0.5), side_count=6)
        extrude(amount=SPACER_H)
        with Locations((hx, hy, Z_PCB_TOP - 0.1)):
            Cylinder(radius=1.5, height=SPACER_H + 0.2, align=(Align.CENTER, Align.CENTER, Align.MIN), mode=Mode.SUBTRACT)
    sp = bp_sp.part
    sp.label = f"M3x18_Spacer_{idx}"
    sp.color = (0.83, 0.66, 0.26, 1.0)
    spacer_solids.append(sp)

# 4. Top XY-017 Stacking Deck (identical to build_top_xy017_deck.py, offset to Z_DECK_BOT)
with BuildPart() as bp_deck:
    DECK_W, DECK_H, DECK_R = 58.0, 44.0, 3.5
    CRADLE_CY, XY_L, XY_W, WALL_T, WALL_H = 3.0, 43.8, 16.4, 2.2, 6.0
    VENT_W, VENT_H = 32.0, 10.0
    JCUT_W, JCUT_Y_BACK = 23.0, -9.5
    JCUT_DEPTH = DECK_H * 0.5 + JCUT_Y_BACK + 2.0
    JCUT_CY = JCUT_Y_BACK - JCUT_DEPTH * 0.5

    with BuildSketch(Plane.XY.offset(Z_DECK_BOT)):
        RectangleRounded(DECK_W, DECK_H, DECK_R)
    extrude(amount=DECK_THK)
    with BuildSketch(Plane.XY.offset(Z_DECK_BOT + DECK_THK)):
        with Locations((0.0, CRADLE_CY)):
            RectangleRounded(XY_L + 2.0 * WALL_T, XY_W + 2.0 * WALL_T, 1.8)
            Rectangle(XY_L, XY_W, mode=Mode.SUBTRACT)
    extrude(amount=WALL_H)
    with BuildSketch(Plane.XY.offset(Z_DECK_BOT + DECK_THK)):
        with Locations((0.0, CRADLE_CY)):
            Rectangle(XY_L, XY_W)
            RectangleRounded(VENT_W, VENT_H, 2.0, mode=Mode.SUBTRACT)
    extrude(amount=LEDGE_H)
    with BuildSketch(Plane.XY.offset(Z_DECK_BOT)):
        with Locations((0.0, CRADLE_CY)):
            RectangleRounded(VENT_W, VENT_H, 2.0)
    extrude(amount=DECK_THK + 0.5, mode=Mode.SUBTRACT)
    with BuildSketch(Plane.XY.offset(Z_DECK_BOT)):
        with Locations((0.0, JCUT_CY)):
            Rectangle(JCUT_W, JCUT_DEPTH)
    extrude(amount=DECK_THK + WALL_H + 1.0, mode=Mode.SUBTRACT)
    for side in (-1.0, 1.0):
        with Locations((side * (XY_L * 0.5 + WALL_T * 0.5), CRADLE_CY, Z_DECK_BOT + DECK_THK + LEDGE_H)):
            Box(8.0, 11.0, WALL_H + 1.0, align=(Align.CENTER, Align.CENTER, Align.MIN), mode=Mode.SUBTRACT)
    for y_wall in (CRADLE_CY - XY_W * 0.5 - WALL_T * 0.5, CRADLE_CY + XY_W * 0.5 + WALL_T * 0.5):
        with Locations((0.0, y_wall, Z_DECK_BOT + 4.4)):
            Box(4.2, WALL_T + 2.0, 2.0, align=(Align.CENTER, Align.CENTER, Align.MIN), mode=Mode.SUBTRACT)
    for hx, hy in HOLE_PTS:
        with Locations((hx, hy, Z_DECK_BOT)):
            Cylinder(radius=M3_CLEAR_R, height=DECK_THK + WALL_H + 1.0, align=(Align.CENTER, Align.CENTER, Align.MIN), mode=Mode.SUBTRACT)
        with Locations((hx, hy, Z_DECK_BOT + DECK_THK - 0.6)):
            Cylinder(radius=3.0, height=1.6, align=(Align.CENTER, Align.CENTER, Align.MIN), mode=Mode.SUBTRACT)
deck_solid = bp_deck.part
deck_solid.label = "Top_XY017_Stack_Deck"
deck_solid.color = (0.29, 0.42, 0.58, 1.0)

# 5. XY-017 RS485 Reference Module seated on cradle ledge (Z = Z_XY_BOT = 29.0 mm)
with BuildPart() as bp_xy:
    with Locations((0.0, 3.0, Z_XY_BOT)):
        Box(43.0, 15.6, 1.6, align=(Align.CENTER, Align.CENTER, Align.MIN))
    # Blue 3-pin RS485 screw terminal on left edge
    with Locations((-17.5, 3.0, Z_XY_BOT + 1.6)):
        Box(8.0, 9.5, 8.0, align=(Align.CENTER, Align.CENTER, Align.MIN))
    # White 4-pin JST-XH connector on right edge
    with Locations((18.0, 3.0, Z_XY_BOT + 1.6)):
        Box(6.8, 9.5, 5.5, align=(Align.CENTER, Align.CENTER, Align.MIN))
xy_solid = bp_xy.part
xy_solid.label = "XY017_RS485_Module_Ref"
xy_solid.color = (0.15, 0.39, 0.92, 1.0)

part = Compound(label="POLEBOT_Stack_Assembly", children=[base_solid, pcb_solid, *spacer_solids, deck_solid, xy_solid])
