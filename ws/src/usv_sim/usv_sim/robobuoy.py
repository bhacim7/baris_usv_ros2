"""
RoboBuoy (RoboBoat 2027 Task 1 and Task 2): its size.

Its light is a usv_sim.lights.Light. ROS-free, unit tested (test/test_robobuoy.py).

Sizes from the RobotX 2026 task build guides (RoboBuoy build guide, Light Beacon
specifications; RoboBoat 2027 uses the same elements); what they leave open is ASSUMED:
  * four white coroplast side panels, 17 in wide at the bottom, 7.25 in at the top, 12 in
    tall, leaning in to a flat top (a frustum)
  * a black diamond (a square on its corner) on each face, about 8 in tall, starting 2.5 in
    up the panel. The guide's diamond is plain; at RobotX 2026 (November) each buoy also had
    a white number in it, the same on its four faces (photos, Baris 2026-12-21): drawn here,
    as RoboBoat may use the same buoys. The number means nothing we know of
  * under the panels a square PVC frame wrapped in 3 in pool noodles (two 38 in noodles
    mitred round it: about 19 in a side), half in the water (ASSUMED). The buoys built for
    RobotX 2026 sit on a flat turquoise slab instead, wider than the panels: drawn that way
    (SLAB_*, from the photos). The guide names no colour for the base (its drawing: purple
    noodles); buoy_base:= draws others
  * on top the Light Beacon: RGB LED strip wound five times round the upper half of a white
    3.5 in OD PVC pipe, 5.25 in long, under a 10 in black sun hat

Light (RobotX 2026 Task 1): red and green FLASH, 1 s on and 1 s off; flashing blue marks
the ENTRY, solid blue the EXIT; off (black) is an obstacle passed on either side. The
camera reports the body and the light as one class (`beacon_red`, ..., `beacon_off`), as
Baris labels the dataset, so a flashing beacon is `beacon_off` half of the time. The box
ends where the white panels end: the base, whose colour and shape may differ in 2027, is not
part of it (Baris, 2026-12-21).

Task 2 RoboBuoys carry a Color Indicator (red or green, the 2026 one) instead, and a number
1-3 on their faces (Primer drawing); the course markers carry a letter and nothing on top.
"""

import math

INCH = 0.0254
PANEL_BASE = 17.0 * INCH          # 0.432 m
PANEL_TOP = 7.25 * INCH           # 0.184 m
PANEL_SLANT = 12.0 * INCH         # 0.305 m along the face
PANEL_HEIGHT = math.sqrt(PANEL_SLANT ** 2 - ((PANEL_BASE - PANEL_TOP) / 2.0) ** 2)
NOODLE_D = 3.0 * INCH
FLOAT_SIDE = 19.0 * INCH          # outer side of the noodle square
PANEL_BOTTOM = NOODLE_D / 2.0     # panels stand on the noodles, half of which are under water
DIAMOND_START = 2.5 * INCH        # up the face, from its bottom edge
DIAMOND_LENGTH = 8.0 * INCH       # along the face
DIAMOND_WIDTH = DIAMOND_LENGTH
NUMBER_HEIGHT = 0.5 * DIAMOND_LENGTH      # in the diamond, from the photos
BEACON_RADIUS = 3.5 * INCH / 2.0
BEACON_LENGTH = 5.25 * INCH
LED_TURNS = 5                     # strip windings on the outside, from the photos
LED_WIDTH = 0.010                 # one winding, lit
LED_PITCH = 0.0125
SLAB_SIDE = 22.0 * INCH           # looks only, from the photos
SLAB_THICKNESS = 0.09             # half in the water
FLANGE = 0.01                     # ASSUMED: printed flange under the pipe
HAT_RADIUS = 10.0 * INCH / 2.0
HAT_THICKNESS = 0.005
BEACON_BOTTOM = PANEL_BOTTOM + PANEL_HEIGHT + FLANGE
TOP = BEACON_BOTTOM + BEACON_LENGTH + HAT_THICKNESS      # ~0.46 m above the water
CAMERA_RADIUS = PANEL_BASE / 2.0  # what a box spans: the white panels, hat to bottom
# Task 2: a face's slope (from vertical) and where its middle is, for the number marks
FACE_TILT = math.atan2((PANEL_BASE - PANEL_TOP) / 2.0, PANEL_HEIGHT)
FACE_MID = ((PANEL_BASE + PANEL_TOP) / 4.0, PANEL_BOTTOM + PANEL_HEIGHT / 2.0)  # (out, z)
