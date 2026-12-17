"""Block-model layout of the two-part product (decision D9, 17 Dec 2026).

Units: mm. Boxes are (x, y, z, dx, dy, dz) from the minimum corner. Every size is either
'src' (read from a source) or 'ASSUMED' (placeholder to be replaced by a datasheet value, [VERIFY]).
Nothing here is a validated mechanical design; it is a fit check with stated assumptions.
"""

# ---- source of each size ----------------------------------------------------------------
# ESP32-S3-DevKitC-1: 25.40 x 62.74 mm from Espressif's v1.1 dimension drawing (hardware/cad_sources).
#   Height 13 mm is ASSUMED (the drawing gives none).
# Quectel AG15: 28.0 x 32.0 x 2.85 mm from a distributor release drawing (xonelec.com), not from Quectel.
# ESP32-S3-WROOM-1 module: 18.0 x 25.5 x 3.1 mm measured from Espressif's STEP (hardware/cad_sources).
# Everything else is ASSUMED. Board-level parts are bounding blocks, not footprints.
# Revised 17 Dec: parts now sit on the two boards (see hardware/kicad/outlines.py), boards sit on the case standoffs.

# ---------------- control unit: fresh case (D14) ---------------------------------------------------
# Interior 118 x 88 x 30 mm (walls and floor 3 mm, flat lid 3 mm). Outer 124 x 94 x 36 mm.
# Origin = interior floor corner. Four 8 x 8 mm corner posts take the M3 lid screws (ASSUMED size).
CONTROL_INTERIOR = (0, 0, 0, 118, 88, 30)
# Board: 116 x 86 x 1.6 mm, 1 mm from the walls, on 6 mm standoffs, 8 mm corner notches around the posts.
CONTROL_BOARD = dict(x=1.0, y=1.0, z=6.0, w=116.0, h=86.0, t=1.6, notch=8.0, standoff_h=6.0, standoff_d=7.0,
                     holes=[(14, 6), (104, 6), (14, 82), (104, 82)])      # interior x, y of the four M3 holes
ZB = CONTROL_BOARD["z"] + CONTROL_BOARD["t"]          # top face of the board: 7.6
_b = CONTROL_BOARD; _n = _b["notch"]
CONTROL_PARTS = {
    # Case features and fixings only. The electronics now come from the real routed board (hardware/kicad/control_unit_board.step),
    # see fit_boards_fc.py. Sizes here are ASSUMED.
    "Standoff 1": ((10.5, 2.5, 0, 7, 7, 6), "case feature, ASSUMED"),
    "Standoff 2": ((100.5, 2.5, 0, 7, 7, 6), "case feature, ASSUMED"),
    "Standoff 3": ((10.5, 78.5, 0, 7, 7, 6), "case feature, ASSUMED"),
    "Standoff 4": ((100.5, 78.5, 0, 7, 7, 6), "case feature, ASSUMED"),
    "M3 screw head 1": ((11.25, 3.25, ZB, 5.5, 5.5, 2.4), "ASSUMED"),
    "M3 screw head 2": ((101.25, 3.25, ZB, 5.5, 5.5, 2.4), "ASSUMED"),
    "M3 screw head 3": ((11.25, 79.25, ZB, 5.5, 5.5, 2.4), "ASSUMED"),
    "M3 screw head 4": ((101.25, 79.25, ZB, 5.5, 5.5, 2.4), "ASSUMED"),
    "Status LED light pipe":        ((57.5, 41.5, ZB + 0.8, 5, 5, 30 - ZB - 0.8), "ASSUMED: light pipe from the LED on the board to the lid hole; touches the lid underside"),
    "Corner post 1": ((0, 0, 0, 8, 8, 30), "case feature"),
    "Corner post 2": ((110, 0, 0, 8, 8, 30), "case feature"),
    "Corner post 3": ((0, 80, 0, 8, 8, 30), "case feature"),
    "Corner post 4": ((110, 80, 0, 8, 8, 30), "case feature"),
}
# Cable holes for glands (diameter ASSUMED 12 mm). wall, centre along the wall (mm from interior corner), height above floor top.
CONTROL_PORTS = [      # positions follow the routed board (terminals J3, J1, J4 and the pod header J5)
    ("Vehicle CAN",                "-Y", 30, 13, 12),
    ("Power in (12 V, fused)",     "-Y", 50, 13, 12),
    ("Headlight circuit in/out",   "-Y", 70, 13, 12),
    ("Pod cable (power + data)",   "-X", 50, 13, 12),
]
CONTROL_LED = (60, 44, 5)   # status LED hole in the lid: x, y, diameter. NOTE the light pipe is at x 57.5-62.5, y 41.5-46.5
# How each thing is held (printed by check_layout.py and used in the README):
CONTROL_FIXING = {
    "Board": "4 x M3 screws into the 6 mm standoffs (self-tapping pilot holes, plastic)",
    "Lid": "4 x M3 screws into the corner posts",
    "Terminals, headers, relay, capacitor": "soldered to the board",
    "Light pipe": "pressed into the lid hole, touches the LED below; no part chosen",
    "Cables": "glands in the wall holes (gland part not chosen)",
}

# ---------------- roof pod: a fin, 90 long (x) x 34 wide (y) x 70 high (z) ASSUMED ---------------
# Feed pins of the two DCP.5900 patches in BOARD coordinates (x right, y down, mm). Spacing = half a wavelength at 5.9 GHz (25.4 mm),
# centred top-bottom on the 48 mm board; x = 48 of 80 so that the AG15 on the back face does not sit over the feed pins. Index 0 = lower (RF_LOW), 1 = upper (RF_HIGH).
DCP_PIN_BOARD = [(48.0, 36.7), (48.0, 11.3)]
DCP_BODY = (12.0, 12.0, 4.0)                  # datasheet: 12 x 12 x 4 mm; the feed pin is 0.7 mm off the body centre (drawing) [VERIFY]
DCP_PIN_OFFSET = 0.7
def _dcp_box(pin, pcb=(2, 12, 4, 80, 1.6, 48)):
    """Interior-frame box (x, y, z, dx, dy, dz) of a patch on the board front face. Board x -> interior x; board y (down) -> interior z."""
    bx, by = pin[0], pin[1] - DCP_PIN_OFFSET       # body centre in board coordinates
    return (pcb[0] + bx - DCP_BODY[0] / 2, pcb[1] + pcb[4], pcb[2] + pcb[5] - by - DCP_BODY[1] / 2, DCP_BODY[0], DCP_BODY[2], DCP_BODY[1])
POD_INTERIOR = (0, 0, 0, 86, 30, 66)
POD_BOARD_HOLES = [(6, 8), (78, 8), (6, 48), (78, 48)]        # interior x, z of the four M2.5 holes
POD_PARTS = {
    "Vertical PCB (carrier)":      ((2, 12, 4, 80, 1.6, 48), "ASSUMED; widened from 64 to 80 mm so the AG15 (28.6 x 32.6 mm), two patches and the headers fit"),
    "PCB post 1": ((3, 0, 5, 6, 12, 6), "case feature, ASSUMED"),
    "PCB post 2": ((75, 0, 5, 6, 12, 6), "case feature, ASSUMED"),
    "PCB post 3": ((3, 0, 45, 6, 12, 6), "case feature, ASSUMED"),
    "PCB post 4": ((75, 0, 45, 6, 12, 6), "case feature, ASSUMED"),
    "M2.5 screw head 1": ((3.75, 13.6, 5.75, 4.5, 2, 4.5), "ASSUMED"),
    "M2.5 screw head 2": ((75.75, 13.6, 5.75, 4.5, 2, 4.5), "ASSUMED"),
    "M2.5 screw head 3": ((3.75, 13.6, 45.75, 4.5, 2, 4.5), "ASSUMED"),
    "M2.5 screw head 4": ((75.75, 13.6, 45.75, 4.5, 2, 4.5), "ASSUMED"),
    "5.9 GHz patch 1 (RF_HIGH, upper)": (_dcp_box(DCP_PIN_BOARD[1]), "Taoglas DCP.5900.12.4.A.02: 12 x 12 x 4 mm (datasheet); sits on the board front face, feed pin through the board"),
    "5.9 GHz patch 2 (RF_LOW, lower)":  (_dcp_box(DCP_PIN_BOARD[0]), "Taoglas DCP.5900.12.4.A.02: 12 x 12 x 4 mm (datasheet); sits on the board front face, feed pin through the board"),
    "GNSS patch (AGGBP.SLS.25A)":   ((10, 3, 57.4, 25.1, 25.1, 8.6), "Taoglas AGGBP.SLS.25A.07.0060A: 25.1 x 25.1 x 8.6 mm incl. shield case (datasheet); glued under the shell roof, facing up, 60 mm cable to the U.FL socket on the board"),
    "Light sensor board (VEML7700)": ((70, 8, 63, 12, 14, 3), "ASSUMED; glued under the shell roof, over the window"),
}
POD_FIXING = {
    "PCB": "4 x M2.5 screws into the 12 mm posts on the shell wall (self-tapping pilot holes)",
    "AG15, GNSS socket, barometer": "soldered to the PCB (AG15 pad type unknown [VERIFY])",
    "5.9 GHz patches": "double-sided adhesive (supplied on the part) on the ground plane, feed pin soldered through a 1 mm hole",
    "GNSS patch, light sensor": "adhesive under the shell roof; plastic over the GNSS patch and the roof as ground plane are [VERIFY]",
    "Base": "magnets and adhesive to the car roof (D13); base to shell: screws not designed yet",
}
# Vertical pair target: centre-to-centre about half a wavelength at 5.9 GHz (c / 5.9 GHz / 2 = 25.4 mm). Band for India [VERIFY].
HALF_WAVELENGTH_MM = 299792458 / 5.9e9 / 2 * 1000
