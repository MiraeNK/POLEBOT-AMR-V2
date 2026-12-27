"""
POLEBOT AMR V2 — Top XY-017 RS485 Stacking Deck (3D-Printable FDM, ZERO Supports)
Sits atop 4x M3 x 18.0 mm hex standoff spacers (exact 48.4 x 34.4 mm pattern).
Features:
  - Front open U-cutout directly above PCB J3 (KF301-4P) for wire drop & screwdriver access.
  - Raised XY-017 cradle (43.8 x 16.4 mm pocket, 1.0 mm underside clearance ledge + center vent).
  - Left cutout for blue 3-pin RS485 screw terminal (A+/B-/GND).
  - Right cutout for white 4-pin JST-XH connector.
  - Zip-tie strap slots on front & back walls for vibration-proof XY-017 retention.
"""
from build123d import (
    Align,
    Box,
    BuildPart,
    BuildSketch,
    Cylinder,
    Locations,
    Mode,
    Plane,
    Rectangle,
    RectangleRounded,
    extrude,
)

# Parametric Named Dimensions (mm)
DECK_W = 58.0
DECK_H = 44.0
DECK_R = 3.5
DECK_THK = 2.4

HOLE_DX = 24.2          # Exact half-pitch X (48.4 mm total)
HOLE_DY = 17.2          # Exact half-pitch Y (34.4 mm total)
HOLE_PTS = [(-HOLE_DX, -HOLE_DY), (HOLE_DX, -HOLE_DY), (-HOLE_DX, HOLE_DY), (HOLE_DX, HOLE_DY)]
M3_CLEAR_R = 1.7        # Ø 3.4 mm
M3_SEAT_R = 3.0         # Ø 6.0 mm shallow screw-head seat (0.6 mm deep)
M3_SEAT_DEPTH = 0.6

# Front J3 (KF301-4P) screwdriver & cable-drop U-cutout
JCUT_W = 23.0
JCUT_Y_BACK = -9.5
JCUT_DEPTH = DECK_H * 0.5 + JCUT_Y_BACK + 2.0  # Cuts cleanly through front edge Y=-22.0
JCUT_CY = JCUT_Y_BACK - JCUT_DEPTH * 0.5

# XY-017 Cradle (centered at X=0, Y=+3.0 so clear of both rear M3 screws & front J3 cutout)
CRADLE_CY = 3.0
XY_L = 43.8             # 43.0 + 0.8 mm FDM clearance
XY_W = 16.4             # 15.6 + 0.8 mm FDM clearance
WALL_T = 2.2
WALL_H = 6.0            # Wall rises Z=2.4..8.4
LEDGE_H = 1.0           # Raised internal seating rail (Z=2.4..3.4) for underside solder joints

VENT_W = 32.0
VENT_H = 10.0

TERM_CUT_W = 8.0        # Left/Right edge cutouts for 3-pin RS485 terminal & 4-pin JST-XH
TERM_CUT_H = 11.0

ZIP_W = 4.2             # Zip-tie strap tunnel width
ZIP_H = 2.0             # Zip-tie strap tunnel height
ZIP_Z_BASE = 4.4        # Solid floor underneath & 2.0 mm top bridge (4.2 mm span, 0 support!)

with BuildPart() as bp:
    # 1. Main structural deck plate (Z=0..DECK_THK)
    with BuildSketch(Plane.XY):
        RectangleRounded(DECK_W, DECK_H, DECK_R)
    extrude(amount=DECK_THK)

    # 2. Outer XY-017 cradle perimeter walls (Z=DECK_THK..DECK_THK+WALL_H)
    with BuildSketch(Plane.XY.offset(DECK_THK)):
        with Locations((0.0, CRADLE_CY)):
            RectangleRounded(XY_L + 2.0 * WALL_T, XY_W + 2.0 * WALL_T, 1.8)
            Rectangle(XY_L, XY_W, mode=Mode.SUBTRACT)
    extrude(amount=WALL_H)

    # 3. Internal raised seating ledge (Z=DECK_THK..DECK_THK+LEDGE_H) around vent slot
    with BuildSketch(Plane.XY.offset(DECK_THK)):
        with Locations((0.0, CRADLE_CY)):
            Rectangle(XY_L, XY_W)
            RectangleRounded(VENT_W, VENT_H, 2.0, mode=Mode.SUBTRACT)
    extrude(amount=LEDGE_H)

    # 4. Through-deck airflow & underside solder-pin vent cutout (Z=0..DECK_THK)
    with BuildSketch(Plane.XY):
        with Locations((0.0, CRADLE_CY)):
            RectangleRounded(VENT_W, VENT_H, 2.0)
    extrude(amount=DECK_THK + 0.5, mode=Mode.SUBTRACT)

    # 5. Front J3 KF301-4P wire drop & screwdriver U-cutout
    with BuildSketch(Plane.XY):
        with Locations((0.0, JCUT_CY)):
            Rectangle(JCUT_W, JCUT_DEPTH)
    extrude(amount=DECK_THK + WALL_H + 1.0, mode=Mode.SUBTRACT)

    # 6. Left cutout (blue RS485 A+/B-/GND screw terminal) & Right cutout (white 4-pin JST-XH)
    for side in (-1.0, 1.0):
        with Locations((side * (XY_L * 0.5 + WALL_T * 0.5), CRADLE_CY, DECK_THK + LEDGE_H)):
            Box(
                TERM_CUT_W,
                TERM_CUT_H,
                WALL_H + 1.0,
                align=(Align.CENTER, Align.CENTER, Align.MIN),
                mode=Mode.SUBTRACT,
            )

    # 7. Front & Back cradle wall zip-tie strap slots (for locking XY-017 securely)
    for y_wall in (CRADLE_CY - XY_W * 0.5 - WALL_T * 0.5, CRADLE_CY + XY_W * 0.5 + WALL_T * 0.5):
        with Locations((0.0, y_wall, ZIP_Z_BASE)):
            Box(
                ZIP_W,
                WALL_T + 2.0,
                ZIP_H,
                align=(Align.CENTER, Align.CENTER, Align.MIN),
                mode=Mode.SUBTRACT,
            )

    # 8. 4x Corner M3 thru-holes + shallow top screw-head seats
    for hx, hy in HOLE_PTS:
        with Locations((hx, hy, 0.0)):
            Cylinder(
                radius=M3_CLEAR_R,
                height=DECK_THK + WALL_H + 1.0,
                align=(Align.CENTER, Align.CENTER, Align.MIN),
                mode=Mode.SUBTRACT,
            )
        with Locations((hx, hy, DECK_THK - M3_SEAT_DEPTH)):
            Cylinder(
                radius=M3_SEAT_R,
                height=M3_SEAT_DEPTH + 1.0,
                align=(Align.CENTER, Align.CENTER, Align.MIN),
                mode=Mode.SUBTRACT,
            )

part = bp.part
part.label = "Top_XY017_Stack_Deck"
part.color = (0.29, 0.42, 0.58, 1.0)
