"""
POLEBOT AMR V2 — Bottom Anti-Short Insulator Base (3D-Printable FDM, ZERO Supports)
Matches PCB v2.1 (56.0 x 42.0 mm, M3 pattern 48.4 x 34.4 mm -> (+/-24.2, +/-17.2)).
Creates a 3.8 mm insulated cavity under solder pins (floor 2.2 mm, skirt Z=2.2..5.2,
corner M3 bosses Z=2.2..6.0) + recessed bottom M3 counterbores (45-deg overhang,
zero support!) so bolt heads never touch steel AMR chassis + 2 side chassis mounting ears.
"""
from build123d import (
    Align,
    Axis,
    Box,
    BuildPart,
    BuildSketch,
    Cone,
    Cylinder,
    Locations,
    Mode,
    Plane,
    RectangleRounded,
    extrude,
)

# Parametric Named Dimensions (mm)
PCB_W = 56.0
PCB_H = 42.0
HOLE_DX = 24.2          # Exact half-pitch X (48.4 mm total)
HOLE_DY = 17.2          # Exact half-pitch Y (34.4 mm total)
HOLE_PTS = [(-HOLE_DX, -HOLE_DY), (HOLE_DX, -HOLE_DY), (-HOLE_DX, HOLE_DY), (HOLE_DX, HOLE_DY)]

BASE_W = 60.0           # +2.0 mm protective anti-short lip around PCB
BASE_H = 46.0
BASE_R = 4.0
WALL_T = 2.2            # Solid FDM perimeter wall >= 2.2 mm
FLOOR_THK = 2.2         # Solid insulating floor (Z=0..2.2)
SKIRT_TOP_Z = 5.2       # Protective skirt wall (Z=2.2..5.2)
BOSS_TOP_Z = 6.0        # PCB seating face (0.8 mm proud above skirt so PCB rests flat on bosses)
BOSS_R = 3.8            # OD 7.6 mm (matches spacer seat & nylon washer)

M3_CLEAR_R = 1.7        # Ø 3.4 mm thru-hole
M3_CBORE_R = 3.2        # Ø 6.4 mm bottom recess (fits M3 cap head / hex nut clear of chassis)
M3_CBORE_STRAIGHT_H = 1.6
M3_CBORE_CONE_H = 1.5   # 45-deg conical transition (R=3.2 -> R=1.7) => 100% support-free FDM!

EAR_CX = 35.0           # Center X of side chassis mounting ears (outside 30.0 base edge)
EAR_W = 14.0
EAR_H = 14.0
EAR_R = 3.5
EAR_THK = 3.2

with BuildPart() as bp:
    # 1. Main insulating floor (Z=0..FLOOR_THK)
    with BuildSketch(Plane.XY):
        RectangleRounded(BASE_W, BASE_H, BASE_R)
    extrude(amount=FLOOR_THK)

    # 2. Side chassis mounting ears (overlapping main body from X=+/-28 to +/-42 -> 100% solid union)
    with BuildSketch(Plane.XY):
        with Locations((-EAR_CX, 0.0), (EAR_CX, 0.0)):
            RectangleRounded(EAR_W, EAR_H, EAR_R)
    extrude(amount=EAR_THK)

    # 3. Perimeter anti-short skirt wall (Z=FLOOR_THK..SKIRT_TOP_Z)
    with BuildSketch(Plane.XY.offset(FLOOR_THK)):
        RectangleRounded(BASE_W, BASE_H, BASE_R)
        RectangleRounded(BASE_W - 2.0 * WALL_T, BASE_H - 2.0 * WALL_T, 2.2, mode=Mode.SUBTRACT)
    extrude(amount=SKIRT_TOP_Z - FLOOR_THK)

    # 4. Corner M3 mounting bosses rising to BOSS_TOP_Z (Z=FLOOR_THK..BOSS_TOP_Z)
    for hx, hy in HOLE_PTS:
        with Locations((hx, hy, FLOOR_THK)):
            Cylinder(radius=BOSS_R, height=BOSS_TOP_Z - FLOOR_THK, align=(Align.CENTER, Align.CENTER, Align.MIN))

    # 5. Trim bosses cleanly if any outer tangent edge exceeds BASE_W x BASE_H rounded profile
    #    (Use Mode.PRIVATE cutter / mask to stay strictly inside contour)
    # Note: at (+/-24.2, +/-17.2) with BOSS_R=3.8 inside 60x46 R=4.0, bosses are already 100% inside!

    # 6. 4x Corner M3 thru-holes + support-free 45-deg bottom counterbores
    for hx, hy in HOLE_PTS:
        with Locations((hx, hy, 0.0)):
            Cylinder(radius=M3_CLEAR_R, height=BOSS_TOP_Z + 0.5, align=(Align.CENTER, Align.CENTER, Align.MIN), mode=Mode.SUBTRACT)
            Cylinder(radius=M3_CBORE_R, height=M3_CBORE_STRAIGHT_H, align=(Align.CENTER, Align.CENTER, Align.MIN), mode=Mode.SUBTRACT)
        with Locations((hx, hy, M3_CBORE_STRAIGHT_H)):
            Cone(
                bottom_radius=M3_CBORE_R,
                top_radius=M3_CLEAR_R,
                height=M3_CBORE_CONE_H,
                align=(Align.CENTER, Align.CENTER, Align.MIN),
                mode=Mode.SUBTRACT,
            )

    # 7. 2x Side chassis mounting ear M3 holes
    for ex in (-EAR_CX - 1.0, EAR_CX + 1.0):
        with Locations((ex, 0.0, 0.0)):
            Cylinder(radius=M3_CLEAR_R, height=EAR_THK + 0.5, align=(Align.CENTER, Align.CENTER, Align.MIN), mode=Mode.SUBTRACT)

part = bp.part
part.label = "Bottom_Insulator_Base"
part.color = (0.18, 0.21, 0.26, 1.0)
