"""CAD for the error-budget fixes: press-down tool, stack squeezer, locating pins, CMC holes. (1 Jan 2027)

    ~/motobat/venv/bin/python tools/line_cad.py            writes the STEP and STL files below (~10 s)
    ~/motobat/venv/bin/python tools/line_cad.py --check     only re-measures the files on disk

Built with gmsh's OpenCASCADE kernel (as cad/module/busbar_carrier_f2.step was): every file is a plain
STEP solid that opens in Fusion 360, without a feature history. Sizes are the constants below, all A
unless docs/error_budget.md gives a source; change them here and re-run.

    cad/line/<name>.step  ->  src/motobat_description/meshes/line/<name>.stl     (mm)

    pallet_pin         locating pin, two per pallet at PINS: 12 mm, bullet nose. Origin: pallet top.
    float_gripper_s4a  GP4 vacuum gripper on a floating mount, with a bar whose two bushes drop over the
    float_gripper_s5   pallet pins (one round, one slotted along the bar). Origin: tool0, +z out. The two
                       differ only in how far the cups reach (CUP_FACE). Six 12 mm cups, placed on flat
                       spots between the carrier's pegs and the CMC's holes, clear of the busbars.
    cell_ring_base     S1's cell buffer: stand, loading lane and thickness gauge. Origin: ring axis, pallet-top height.
    cell_ring          its turning plate with twelve pockets (the cells are drawn as markers). Same origin.
    s1b_press_base     S1b stack press: fixed stand on the +y side. Origin: pallet-top datum at the stop.
    s1b_press_arm      one press arm with its shoe facing +x (the other end: turn it 180 deg about y).
                       Origin: centre of the shoe's face.
    s1b_side_stand     S1b, +y side (the -y side: turn it 180 deg about z): the slide of the side-plate head and
                       the column of the weld heads. Origin: pallet-top datum at the stop.
    s1b_side_head      the side-plate head: two vacuum pads on a plate that stays clear of the two seams.
                       Origin: centre of the face that holds the plate; it faces -y.
    s1b_weld_pair      the two fixed laser heads of one side on their vertical slide, tilted 20 deg so that their
                       beams pass outside the head and inside the press arms. Origin: outer face of the side
                       plate at the module's middle, at the height of the beams; it faces -y.
    s1b_plate_channel_hi, _lo   S1b's stack of side plates, +y and -y side (mirror images): a closed steel channel
                       through the laser cell's side wall, with a loading shelf outside it. Inside the cell a plate
                       leaves it through a slot for one plate, on its way to the head. The channel is part of the
                       laser guard, and nothing in it moves (analysis/s1b_check.py). Origin: pallet-top datum at the stop.
    s1b_plate_feeder   the toothed belt above the plates whose finger pushes one out through the slot. Origin:
                       pallet-top height, in the plane of the belt, x = the stop.
    s4b_press_frame    S4b hold-down: four posts and their lift cylinders. Origin: pallet-top datum.
    s4b_press_plate    the moving plate: 24 sprung sleeves, one round each weld, and two bushes for the
                       pallet pins. Drawn pressed down. Origin: pallet-top datum.
    s4b_scanner        the GP25's laser head (MOTOPAC-RL2D) on its bracket, shaped after the drawings in Yaskawa's manual
                       (analysis/scanner_head.py, +-5 mm): housing, lower plate, air knife, plugs, fibre. Origin: tool0.
    cell_gripper       the GP7's gripper: two fingers that hold a cell or an end plate by its ends, 30 mm down from its
                       top, and two stops on its top. Origin: tool0, +z out; the top of the part is at 150.

    Frames and furniture, looks only: each stays inside the collision boxes of line_fixtures.xacro (layout_check.py
    --verify tests that), so the robots' planning does not change. Sizes come from line_layout.xacro and the numbers
    below, which are line_fixtures.xacro's. Aluminium profile unless it is a pedestal or a magazine.
    Origin: on the floor, on the line's centreline, at the x of the stop, the gate or the camera.
    gate_frame, portal_frame, camera_frame       line-scan gate; the frame an HC10DT hangs from; S1's camera frames
    s1b_enclosure_frame, s4b_enclosure_frame     the laser cells' frames with their doors (the panels are boxes in the URDF)
    pedestal_s1, pedestal_gp4, pedestal_gp25     robot pedestals. Origin: under the robot's base, on the floor.
    mag_end_plate, mag_carrier, mag_cmc, mag_cover   magazines with their stack of parts. Origin: under the stack, on the floor.
    cmc                the CMC's twelve 6.0 mm peg holes opened to CMC_HOLE, inside the files Fusion exported
                       (cad/module/cmc.step, and the CMC in module_assembled.step); then meshes/module/cmc.stl.
"""
import argparse
import math
import re
import sys
from pathlib import Path

import gmsh
import numpy as np
import trimesh

ROOT = Path(__file__).resolve().parents[1]
CAD, MESH = ROOT / 'cad/line', ROOT / 'src/motobat_description/meshes/line'
MOD_CAD, MOD_MESH = ROOT / 'cad/module', ROOT / 'src/motobat_description/meshes/module'
occ = gmsh.model.occ

# --- shared geometry (mm, from the pallet-top datum at the module's centre) ---------------------------
PINS = ((-195.0, -88.0), (195.0, -88.0))   # clear of the module (177.5 / 75.5), the GP7 gripper (184.4) and the press arms
PIN_D, PIN_TOP, PIN_TIP = 12.0, 127.0, 135.0
BUSH_D = 12.018                            # H7 upper limit at 12 mm (+18 um); the pin is g6
CELL_X = [(k - 5.5) * 28.0 for k in range(12)]
ROW_Y = 57.5
BUSBARS = {+1: [(0, 2), (3, 8), (9, 11)], -1: [(0, 5), (6, 11)]}   # terminals under each busbar, by row
BUSBAR_TOP = 102.5
STITCH_L, STITCH_Y = 12.0, 2.5 + 1.25 / 2  # seam length; outermost seam edge from the busbar's centreline
CMC_HOLE = 6.6                             # M6 normal clearance hole; 0.30 mm per side on the 6.0 mm pegs


def stitch_x(row, k):
    """Centre of terminal k's seams along x: at a busbar's end terminal the overlap is 13.5 of the pad's
    18.5 mm, so the seams sit 2.5 mm inboard (defectgen module.seam_overlap_x)."""
    for a, b in BUSBARS[row]:
        if k == a:
            return CELL_X[k] + 2.5
        if k == b:
            return CELL_X[k] - 2.5
    return CELL_X[k]


def box(x0, x1, y0, y1, z0, z1):
    return (3, occ.addBox(x0, y0, z0, x1 - x0, y1 - y0, z1 - z0))


def cyl(x, y, z0, z1, d, d1=None):
    if d1 is None:
        return (3, occ.addCylinder(x, y, z0, 0, 0, z1 - z0, d / 2))
    return (3, occ.addCone(x, y, z0, 0, 0, z1 - z0, d / 2, d1 / 2))


def fuse(a, *b):
    return occ.fuse([a], list(b))[0]


def cut(a, tools):
    return occ.cut(a if isinstance(a, list) else [a], tools)[0]


def slot(x, y, z0, z1, d, extra):
    """A round hole stretched by `extra` along x."""
    return occ.fuse([cyl(x - extra / 2, y, z0, z1, d)], [cyl(x + extra / 2, y, z0, z1, d),
                    box(x - extra / 2, x + extra / 2, y - d / 2, y + d / 2, z0, z1)])[0]


def frustum(cx, cy, z0, z1, lx0, ly0, lx1, ly1):
    """A rectangular hole that opens from (lx0, ly0) at z0 to (lx1, ly1) at z1."""
    w = []
    for z, lx, ly in ((z0, lx0, ly0), (z1, lx1, ly1)):
        p = [occ.addPoint(cx + sx * lx / 2, cy + sy * ly / 2, z) for sx, sy in ((-1, -1), (1, -1), (1, 1), (-1, 1))]
        w.append(occ.addCurveLoop([occ.addLine(p[i], p[(i + 1) % 4]) for i in range(4)]))
    return [e for e in occ.addThruSections(w, makeSolid=True, makeRuled=True) if e[0] == 3]


# --- the parts ------------------------------------------------------------------------------------------
def pallet_pin():
    fuse(cyl(0, 0, 0, PIN_TOP, PIN_D), cyl(0, 0, PIN_TOP, PIN_TIP, PIN_D, 4.0))


G_BAR_Z = (78.0, 90.0)                     # the bar, from tool0; the cups' faces are at 100
CUP_FACE = dict(s4a=104.0, s5=100.0)        # from tool0; the TCP is at 100. S4a's TCP is the carrier's top edge (102 mm),
#                                             but its cups hold the deck, 4 mm lower (98 mm)
CUPS = ((22, 0), (-22, 0), (8, 17), (8, -17), (-8, 17), (-8, -17))


def float_gripper(station):
    body = fuse(cyl(0, 0, 0, 12, 60), cyl(0, 0, 12, 46, 52), box(-30, 30, -60, 60, 46, 58),
                box(-30, -18, -60, 60, 58, 90), box(18, 30, -60, 60, 58, 90), box(-18, 18, -60, -48, 58, 90),
                box(-18, 18, 48, 60, 58, 90), box(-29, 29, -24, 24, 58, 84))          # the last one is the cup plate
    z0, z1 = G_BAR_Z
    (x0, yb), (x1, _) = PINS
    bar = [box(x0, x1, yb - 8, yb + 8, z0, z1), cyl(x0, yb, z0, z1, 24), cyl(x1, yb, z0, z1, 24),
           box(-30, -18, yb, -58, z0, z1), box(18, 30, yb, -58, z0, z1)]
    s = occ.fuse(body, bar)[0]
    s = cut(s, [cyl(x0, yb, z0 - 1, z1 + 1, BUSH_D)] + slot(x1, yb, z0 - 1, z1 + 1, BUSH_D, 4.0))
    occ.fuse(s, [cyl(x, y, 83, CUP_FACE[station], 8, 12) for x, y in CUPS])


SQ_Z = (15.0, 95.0)                        # press arms, height above the pallet top: centred on the end plate
SQ_ARM_X, SQ_TIP_Y, SQ_BACK_Y = 50.0, -55.0, 275.0
SQ_BASE_Y = (200.0, 320.0)
FLOOR = -900.0                             # the pallet top is 0.900 m up (line_layout.xacro)


CELL = (26.5, 148.0, 91.0)
RING_R = 174.0                             # ring axis to a cell's centre: the cells' inner ends are 100 mm out
RING_Z = 4.0                               # plate top = the cells' undersides at the pick height (pallet top + 95 - 91)
GAUGE_X = -470.0                           # the thickness gauge on the loading lane


def turned(ents, deg):
    occ.rotate(ents, 0, 0, 0, 0, 0, 1, math.radians(deg))
    return ents


def cell_ring():
    plate = cyl(0, 0, RING_Z - 12, RING_Z, 524)
    lips = []
    for n in range(12):
        one = [box(s * 17.25 - 3, s * 17.25 + 3, y0, y0 + 30, RING_Z - 1, RING_Z + 15) for s in (-1, 1) for y0 in (112, 206)]
        lips += turned(one, 30 * n)
    fuse(plate, *lips)


def cell_ring_base():
    fuse(cyl(0, 0, FLOOR, -60, 180), cyl(0, 0, FLOOR, FLOOR + 20, 420), cyl(0, 0, -60, RING_Z - 12, 260))      # stand, foot, turntable
    z = RING_Z
    fuse(box(-900, -275, -85, 85, z - 30, z),                                                             # lane: cells lie along it
         box(-900, -275, -85, -79, z - 5, z + 8), box(-900, -275, 79, 85, z - 5, z + 8),                 # side guides
         box(-860, -820, -40, 40, FLOOR, z - 25), box(-340, -300, -40, 40, FLOOR, z - 25),               # legs
         box(GAUGE_X - 25, GAUGE_X + 25, -110, -95, z - 30, z + 130), box(GAUGE_X - 25, GAUGE_X + 25, 95, 110, z - 30, z + 130),
         box(GAUGE_X - 25, GAUGE_X + 25, -110, -80, z - 30, z - 10), box(GAUGE_X - 25, GAUGE_X + 25, 80, 110, z - 30, z - 10),
         box(GAUGE_X - 25, GAUGE_X + 25, -110, 110, z + 115, z + 130),                                   # gauge portal
         box(GAUGE_X - 15, GAUGE_X + 15, -96, -35, z + 35, z + 60), box(GAUGE_X - 15, GAUGE_X + 15, 35, 96, z + 35, z + 60))   # its two sensors


SEAM_X, PLATE_Y = 172.4, 75.5              # the four upright seams: middle of an end plate's edge, side plate's outer face
SEAM_Z = (14.0, 94.0)                      # bottom and top of a seam
TILT, WINDOW = math.radians(20.0), 200.0   # weld heads: tilt from square, distance from the seam to the window (A)
HEAD_BACK = 80.0                           # the side-plate head draws back this far to let a pallet past
MID_Z = 54.5                               # middle of a side plate, above the pallet top


def s1b_side_head():
    fuse(box(-150, 150, 0, 15, -45, 45),                                  # the plate that pushes
         box(-40, 40, 15, 75, -45, 25),                                  # bracket, down to its carriage
         box(-40, 40, 30, 75, -MID_Z - 55, -45), box(-60, 60, 30, 150, -MID_Z - 60, -MID_Z - 40))


def s1b_side_stand():
    ledges = []                                                          # the plate slides in on these, and stands there until the head takes it
    for s in (-1, 1):
        at = lambda a, b: sorted((s * a, s * b))  # noqa: E731
        ledges += [box(*at(65, 180), 150, 160, -1, CH_FLOOR), box(*at(65, 180), PLATE_Q + 2.2, 160, CH_FLOOR, 6), box(*at(65, 75), 150, 165, -60, -1),
                   box(*at(65, 75), 150, 165, -80, -60)]
    fuse(box(-75, 75, 148, 400, -80, -60), box(-60, 60, 310, 390, FLOOR, -80),         # the head's slide, outside the belt
         box(-50, 50, PLATE_Y + 400, PLATE_Y + 480, FLOOR, 190),                       # weld column
         box(-60, 60, 380, PLATE_Y + 480, -300, -260), *ledges)                        # ties the two together


def s1b_weld_pair():
    parts = [box(-60, 60, 370, 400, -35, 35)]                             # cross plate on the vertical slide
    for s in (-1, 1):
        body = [box(-30, 30, WINDOW, WINDOW + 200, -35, 35), cyl_y(0, WINDOW - 25, WINDOW, 32)]
        occ.rotate(body, 0, 0, 0, 0, 0, 1, s * TILT)                      # the beam's axis runs through the seam
        occ.translate(body, s * SEAM_X, 0, 0)
        parts += body
    fuse(*parts)


def cyl_y(x, y0, y1, d):
    return (3, occ.addCylinder(x, y0, 0, 0, y1 - y0, 0, d / 2))


PLATE_Q = PLATE_Y + HEAD_BACK - 1.5         # inner face of the plate next in line = of the plate in a head drawn back
CH_X, CH_HALF, CH_T = -460.0, 182.0, 5.0   # channel: middle of the plates, half the inside length, steel thickness
CH_FLOOR, CH_ROOF = 4.0, 126.0             # inside: the plates stand on the floor, 101 mm high; above them runs the feeder
CH_IN, WALL_OUT, SHELF = 147.0, 665.0, 200.0    # where it starts (beside the belt), the side wall's outer face, the shelf beyond it
SLOT, THROAT = 2.2, 30.0                   # one 1.5 mm plate fits through, two do not; the slot is this deep along x
FEED_Y, FEED_Z = 10.0, (108.0, 124.0)      # the hole above the slot that the feeder's belt runs through


def s1b_plate_channel(side):
    x0, x1, t = CH_X - CH_HALF, CH_X + CH_HALF, CH_T
    q = PLATE_Q - 0.2                                                     # the end wall the stack leans on
    out, end, lip = WALL_OUT + 6, WALL_OUT + SHELF, CH_FLOOR + 36         # out: flush with the collar
    parts = [box(x0 - t, x1 + t, CH_IN, out, CH_ROOF, CH_ROOF + t), box(x0 - t, x1 + t, CH_IN, q, CH_FLOOR, CH_ROOF),
             box(x0 - t, x0, CH_IN, out, CH_FLOOR, CH_ROOF), box(x1, x1 + t, CH_IN, out, CH_FLOOR, CH_ROOF),
             box(x0 - t, x0, out, end, CH_FLOOR, lip), box(x1, x1 + t, out, end, CH_FLOOR, lip),     # the shelf's edges
             box(x1, x1 + THROAT, CH_IN, CH_IN + 20, CH_FLOOR - t, CH_ROOF + t),                               # the slot's block
             box(x1 + THROAT - 1, -182, 150, 160, CH_FLOOR - t, CH_FLOOR),                                     # the plate runs on along here
             box(x1 + THROAT - 1, -182, 150, q, CH_FLOOR, 12), box(x1 + THROAT - 1, -182, q + SLOT, 160, CH_FLOOR, 12),
             *(box(CH_X - 30, CH_X + 30, y, y + 40, FLOOR, CH_FLOOR - t) for y in (300, end - 60))]            # legs, in the cell and outside
    collar = cut(box(x0 - 25, x1 + 25, WALL_OUT, out, CH_FLOOR - 25, CH_ROOF + 25),                   # closes the gap round it in the wall
                 [box(x0 - t, x1 + t, WALL_OUT - 1, out + 1, CH_FLOOR - t, CH_ROOF + t)])
    s = fuse(box(x0 - t, x1 + t, CH_IN, end, CH_FLOOR - t, CH_FLOOR), *parts, *collar)
    s = cut(s, [box(x1 - 1, x1 + THROAT + 1, q, q + SLOT, CH_FLOOR, FEED_Z[0] + 1), box(x1 - 1, x1 + THROAT + 1, q, q + FEED_Y, *FEED_Z)])
    if side < 0:
        occ.mirror(s, 0, 1, 0, 0)


def s1b_plate_feeder():
    z = sum(FEED_Z) / 2
    wheels = [(3, occ.addCylinder(x, -3, z, 0, 6, 0, 6)) for x in (CH_X - 176, -178)]
    fuse(box(CH_X - 176, -178, -3, 3, z - 6, z - 4), box(CH_X - 176, -178, -3, 3, z + 4, z + 6), *wheels)


def s1b_press_arm():
    h0, h1 = (v - 55.0 for v in SQ_Z)
    fuse(box(-62, -12, SQ_TIP_Y, SQ_BACK_Y, h0, h1), box(-12, 0, -50, 50, h0, h1),        # arm, shoe
         box(-72, -2, 170, SQ_BACK_Y, h0 - 15, h1 + 15))                                  # its slide (same above and below)


def s1b_press_base():
    y0, y1 = SQ_BASE_Y
    parts = [box(-270, -165, y0, y1, -20, 0), box(165, 270, y0, y1, -20, 0),              # slide tables, clear of the plate channel
             box(-260, -180, y0 + 20, y1 - 20, FLOOR, -20), box(180, 260, y0 + 20, y1 - 20, FLOOR, -20),
             box(-180, 180, y0 + 20, y1 - 20, -620, -540)]                                # tie beam: carries the press force
    fuse(*parts)


POST_X, POST_Y, POST = 235.0, 180.0, 40.0
PLATE_Z = (115.0, 130.0)                   # the plate while pressed; it lifts PRESS_LIFT to let the pallet pass
PRESS_LIFT = 40.0


def s4b_press_frame():
    posts = [box(sx * POST_X - POST / 2, sx * POST_X + POST / 2, sy * POST_Y - POST / 2, sy * POST_Y + POST / 2, FLOOR, 60)
             for sx in (-1, 1) for sy in (-1, 1)]
    rods = [cyl(sx * POST_X, sy * POST_Y, 60, PLATE_Z[1] + PRESS_LIFT + 20, 20) for sx in (-1, 1) for sy in (-1, 1)]
    ties = [box(-POST_X, POST_X, sy * POST_Y - 15, sy * POST_Y + 15, -400, -340) for sy in (-1, 1)]
    # no tie across the line: the pallet and conveyor pass there
    occ.fuse([posts[0]], posts[1:] + rods + ties)


def s4b_press_plate():
    z0, z1 = PLATE_Z
    plate = box(-POST_X - 25, POST_X + 25, -POST_Y - 25, POST_Y + 25, z0, z1)
    sleeves, holes = [], []
    for row in (1, -1):
        for k in range(12):
            x, y = stitch_x(row, k), row * ROW_Y
            sleeves.append(box(x - 9, x + 9, y - 6, y + 6, BUSBAR_TOP, z0 + 1))
            holes += frustum(x, y, BUSBAR_TOP - 0.01, z1 + 0.01, 14.0, 8.0, 18.0 + 4, 12.0 + 4)
    # the hole widens upward; below the plate the sleeve wall must survive, so the sleeve flares with it
    flares = [frustum(stitch_x(r, k), r * ROW_Y, BUSBAR_TOP + 3, z0 + 1, 18.0, 12.0, 24.0, 18.0) for r in (1, -1) for k in range(12)]
    bush = [cyl(x, y, z0 - 6, z1, 26) for x, y in PINS]
    s = occ.fuse([plate], sleeves + [e for f in flares for e in f] + bush)[0]
    (x0, yb), (x1, _) = PINS
    rods = [cyl(sx * POST_X, sy * POST_Y, z0 - 1, z1 + 1, 22) for sx in (-1, 1) for sy in (-1, 1)]
    cut(s, holes + rods + [cyl(x0, yb, z0 - 7, z1 + 1, BUSH_D)] + slot(x1, yb, z0 - 7, z1 + 1, BUSH_D, 4.0))


def s4b_scanner():
    """Drawn in the beam's frame (z down the beam, x away from the robot, 0 = protective glass), then turned onto the flange."""
    def post(x, y, z0, z1, d):
        return cyl(x, y, z0, z1, d)
    x0, x1, y0, y1 = -50.0, 106.0, -164.0, 51.0                            # housing, measured
    body = [box(x0 + 3, x1 - 3, y0 + 3, y1 - 3, -270, -60), box(x0, x1, y0, y1, -282, -270), box(x0, x1, y0, y1, -60, -48)]
    body += [post(x, y, -288, -46, 12) for x in (x0 + 8, x1 - 8) for y in (y0 + 8, y1 - 8)]
    ring = post(0, 0, -50, 0, 76)
    plate = [box(-59, 116, -168, 53, -15, -12.5)] + [post(x, y, -50, -14, 10) for x, y in ((-44, -140), (92, -140), (92, 38), (-44, 44))]
    knife = [box(-40, -37, -65, 33, -14, 172), box(37, 40, -65, 33, -14, 172), box(-40, 40, 30, 33, -14, 172), box(-40, 40, -65, 33, 169, 172),
             box(-45, 78, -90, 52, 133, 135), box(-38, 38, -64, -44, 118, 150), box(-12, 18, -98, -63, 128, 165), cyl(3, -78, 160, 212, 30)]
    plugs = [cyl(x, y, -355, -281, 28) for x, y in ((-27, -57), (-27, -90), (-27, -123), (40, -137))]
    fibre = [cyl(52, -62, -345, -281, 70, 50), cyl(52, -62, -372, -344, 46), cyl(52, -62, -468, -371, 36), cyl(52, -62, -600, -467, 12)]
    water = [box(-45, 5, 47, 78, -262, -205), box(18, 55, 47, 78, -262, -205), cyl(-20, 64, -275, -261, 10), cyl(36, 64, -275, -261, 10)]
    harness = [cyl(-76, 62, -268, -62, 36), box(-72, -46, 30, 60, -250, -240), box(-72, -46, 30, 60, -90, -80)]
    ribs = [box(-76, -72, -131, 18, -248, -62)] + [box(-74, -49, y, y + 6, -248, -62) for y in (-131, -95, -59, -23, 11)]
    head = body + [ring] + plate + knife + plugs + fibre + water + harness + ribs
    occ.rotate(head, 0, 0, 0, 0, 1, 0, -math.pi / 4)
    k = 329.5 * math.sqrt(0.5)
    occ.translate(head, -275 + k, 53, 493 - k)                            # the glass, from tool0 (line_tools.xacro)
    # the bracket: a plate on the flange and two cheeks, cut slanted where they meet the ribs
    b = [cut(box(-46, 35, -76, 76, 0, 9), [cyl(0, 0, -1, 10, 50)])[0]]
    for y in (-76, 70):
        pts = [occ.addPoint(x, y, z) for x, z in ((35, 1), (-46, 1), (-46, 96), (-14, 128), (35, 79))]
        face = occ.addPlaneSurface([occ.addCurveLoop([occ.addLine(p, q) for p, q in zip(pts, pts[1:] + pts[:1])])])
        b += [e for e in occ.extrude([(2, face)], 0, 6, 0) if e[0] == 3]
    s = occ.fuse([b[0]], b[1:] + head)[0]
    beam = (3, occ.addCone(0, 0, -20, 0, 0, 200, 20, 15))                 # the beam's way out: clear through glass holder and air knife
    occ.rotate([beam], 0, 0, 0, 0, 1, 0, -math.pi / 4)
    occ.translate([beam], -275 + k, 53, 493 - k)
    cut(s, [beam])


# --- the cell gripper ---
FINGER_Y, FINGER_Z = (75.0, 90.0), (150.0, 180.0)    # collision boxes of the finger tips, line_tools.xacro


def cell_gripper():
    """24 mm wide in x, like its box: it goes between neighbouring cells."""
    parts = [box(-11, 11, -32, 32, 0, 14), box(-11, 11, -92, 92, 14, 58), box(-7, 7, -94, 94, 58, 66)]     # adapter, body, rail
    for s in (-1, 1):
        def ybox(x, a, b, z0, z1):
            return box(-x, x, min(s * a, s * b), max(s * a, s * b), z0, z1)
        parts += [ybox(12, 92, 99, 12, 60), ybox(12, 66, 92, 62, 84), ybox(12, 79, 89, 84, FINGER_Z[1]),                 # end cap, carriage, finger
                  ybox(10, FINGER_Y[0], 79, FINGER_Z[0] + 3, FINGER_Z[1] - 2), cyl(0, s * 35, 58, 140, 10),
                  cyl(0, s * 35, 140, 149, 16)]                                                                         # rubber pad, stop
    occ.fuse([parts[0]], parts[1:])


# --- frames and furniture ---
def layout(name):
    """A number, or a list of numbers, from line_layout.xacro, in mm."""
    text = (ROOT / 'src/motobat_description/urdf/line_layout.xacro').read_text()
    v = re.search(rf'name="{name}"\s+value="(?:\$\{{)?\[?([-\d., ]+)\]?', text).group(1)
    n = [1e3 * float(t) for t in v.split(',')]
    return n if len(n) > 1 else n[0]


def profile(x0, x1, y0, y1, z0, z1):
    """An aluminium profile along its longest side: 8 mm grooves, one per 50 mm of width (profiles up to 60: one)."""
    lim = [(x0, x1), (y0, y1), (z0, z1)]
    along = max(range(3), key=lambda i: lim[i][1] - lim[i][0])
    grooves = []
    for a in range(3):                                      # the face pair normal to a, grooves spaced along b
        if a == along:
            continue
        b = 3 - along - a
        mid, width = sum(lim[b]) / 2, lim[b][1] - lim[b][0]
        at = (mid - 25, mid + 25) if width > 80 else (mid,)
        for c in at:
            for f, into in ((lim[a][0], 1), (lim[a][1], -1)):
                g = [None] * 3
                g[along], g[b] = (lim[along][0] - 1, lim[along][1] + 1), (c - 4, c + 4)
                g[a] = tuple(sorted((f - into, f + 7 * into)))
                grooves.append(box(*g[0], *g[1], *g[2]))
    return cut(box(x0, x1, y0, y1, z0, z1), grooves)


def post(x, y, z1, w):
    """A standing profile on a levelling foot."""
    return profile(x - w / 2, x + w / 2, y - w / 2, y + w / 2, 40, z1) + [cyl(x, y, 0, 14, 0.9 * w), cyl(x, y, 14, 41, 0.3 * w)]


def portal(y_lo, y_hi, z, w, more=()):
    """Two posts and a beam across the line, its underside at z."""
    parts = post(0, y_lo, z, w) + post(0, y_hi, z, w) + profile(-w / 2, w / 2, y_lo - w / 2, y_hi + w / 2, z, z + w) + list(more)
    occ.fuse([parts[0]], parts[1:])


def portal_frame():
    """With the column an HC10DT hangs from: a tube between two flanges, four ribs under the beam."""
    y, z0, z1 = -layout('s3_base_d'), layout('pallet_top_z') + layout('s3_base_bz'), 2450.0
    drop = [box(-98, 98, y - 98, y + 98, z0, z0 + 22), cyl(0, y, z0 + 22, z1 - 22, 130), box(-98, 98, y - 98, y + 98, z1 - 22, z1)]
    drop += [cyl(sx * 78, y + sy * 78, z0 + 22, z0 + 34, 20) for sx in (-1, 1) for sy in (-1, 1)]                       # bolt heads
    for z, h in ((z0 + 22, 90), (z1 - 22, -90)):
        drop += [box(-90, 90, y - 5, y + 5, min(z, z + h), max(z, z + h)), box(-5, 5, y - 90, y + 90, min(z, z + h), max(z, z + h))]
    portal(-1800, 1320, z1, 100, drop)


def pedestal(w, h):
    r = w / 2
    parts = [box(-r, r, -r, r, 0, 20), box(-0.31 * w, 0.31 * w, -0.31 * w, 0.31 * w, 20, h - 20), box(-r, r, -r, r, h - 20, h)]
    parts += [box(a - 5, a + 5, -r + 6, r - 6, z, z + 70) for a in (-0.2 * w, 0.2 * w) for z in (20, h - 90)]            # ribs
    parts += [cyl(sx * 0.42 * w, sy * 0.42 * w, 20, 32, 18) for sx in (-1, 1) for sy in (-1, 1)]                          # floor bolts
    occ.fuse([parts[0]], parts[1:])


def pedestal_gp25():
    h = layout('s4b_base_h')
    cut(box(-250, 250, -250, 250, 0, h), [cyl(sx * 220, sy * 220, h - 20, h + 1, 36) for sx in (-1, 1) for sy in (-1, 1)])


def magazine(part, lx, ly, lz):
    """A closed stand with a lift in it, four corner guides, and the stack of parts (lx, ly) whose top is the pick
    height. The collision box is 20 mm larger than the part all round and ends under the part to be picked."""
    h = layout('pallet_top_z') + layout(part)[2] - lz
    x, y, guide = lx / 2 + 20, ly / 2 + 20, 24.0
    parts = [box(-x + 8, x - 8, -y + 8, y - 8, 0, 60), box(-x, x, -y, y, 60, h - 260), box(-lx / 2, lx / 2, -ly / 2, ly / 2, h - 261, h)]
    for sx in (-1, 1):
        for sy in (-1, 1):
            gx, gy = min(guide, 0.4 * lx), min(guide, 0.4 * ly)                          # thin parts: short guides
            a, b = sorted((sx * x, sx * (x - 18))), sorted((sy * y, sy * (y - 18 - gy)))
            c, d = sorted((sx * x, sx * (x - 18 - gx))), sorted((sy * y, sy * (y - 18)))
            parts += [box(*a, *b, h - 261, h), box(*c, *d, h - 261, h)]
    occ.fuse([parts[0]], parts[1:])


def enclosure_frame(st, doors):
    """A laser cell's frame, in the 50 mm of its walls: corners, top and bottom rails, the pallet openings'
    surrounds and the doors [(side, x0, x1, top)], each with a small window frame and a handle."""
    x = [layout(f'{st}_wall_{w}_x') - layout(f'{st}_datum_x') for w in ('up', 'down')]
    y = [-layout('s1b_wall_y'), layout('s1b_wall_y')] if st == 's1b' else [layout('s4b_wall_y_lo'), layout('s4b_wall_y_hi')]
    z, t = layout(f'{st}_roof_z'), 25.0
    parts = []
    for a in x:
        for b in y:
            parts += profile(a - t, a + t, b - t, b + t, 0, z)
        for b in (-195.0, 195.0):
            parts += profile(a - t, a + t, b - t, b + t, 0, z)                            # beside the pallet opening
        for c in (0.0, 650.0, 1100.0):
            parts += profile(a - t, a + t, -170, 170, c, c + 50)
        for b0, b1 in ((y[0] + t - 10, -220), (220, y[1] - t + 10)):
            parts += [box(a - t, a + t, b0, b1, c, c + 50) for c in (0.0, z - 50)]
    for b in y:
        for c in (0.0, z - 50):
            parts += profile(x[0] + t, x[1] - t, b - t, b + t, c, c + 50)
        parts += profile(x[0] - t, x[1] + t, b - t, b + t, z, z + 50)
    for a in (x[0], sum(x) / 2, x[1]):
        parts += profile(a - t, a + t, y[0] + t - 10, y[1] - t + 10, z, z + 50)                     # the roof's rails
    for side, d0, d1, top in doors:
        b = y[0] if side < 0 else y[1]
        for a in (d0, d1):
            parts += profile(a - t, a + t, b - t, b + t, 50, top)
        parts += profile(d0 + t, d1 - t, b - t, b + t, top - 50, top)
        m, w = (d0 + d1) / 2, 0.72 * top
        ring = cut(box(m - 130, m + 130, b - 14, b + 14, w - 110, w + 110), [box(m - 105, m + 105, b - 15, b + 15, w - 85, w + 85)])
        parts += ring + [box(d1 - 70, d1 - 50, b - 22, b + 22, 0.45 * top, 0.45 * top + 160)]
    occ.fuse([parts[0]], parts[1:])


def open_cmc_holes(path):
    """Open the CMC's twelve 6.0 mm peg holes to CMC_HOLE in a STEP file that Fusion exported, in place.

    The file is edited as text and not rebuilt, so its bodies, names, colours and every other dimension stay
    as exported. A hole is two circles, a cylinder and a seam line: the radius is written in the first three,
    and the seam's points lie one radius from the hole's axis. Only solids named in the CMC's own product
    ('PCB') are touched: the carrier's pegs in module_assembled.step have the same 3.0 mm radius.
    Returns the number of holes changed (0: already open)."""
    text = path.read_text()
    ent = {int(m.group(1)): m for m in re.finditer(r'^#(\d+)=(.*?);[ \t]*$', text, re.S | re.M)}
    body = {k: m.group(2) for k, m in ent.items()}
    refs = {k: [int(r) for r in re.findall(r'#(\d+)', v)] for k, v in body.items()}
    used = {}
    for k, rs in refs.items():
        for r in rs:
            used.setdefault(r, []).append(k)

    def below(k, seen):
        todo = [k]
        while todo:
            n = todo.pop()
            if n not in seen:
                seen.add(n)
                todo += refs.get(n, [])
        return seen

    def find(kind):
        return [k for k, v in body.items() if v.startswith(kind)]
    # product 'PCB...' -> its definition -> its shape -> the solids in that shape
    shapes = set()
    for d in find('PRODUCT_DEFINITION('):
        if "'PCB" in body[d]:
            for pds in used[d]:
                if body[pds].startswith('PRODUCT_DEFINITION_SHAPE'):
                    for sdr in used[pds]:
                        if body[sdr].startswith('SHAPE_DEFINITION_REPRESENTATION'):
                            shapes.add(refs[sdr][1])
    solids = set()
    for s in shapes:
        for srr in used[s]:
            if body[srr].startswith('SHAPE_REPRESENTATION_RELATIONSHIP'):
                for r in refs[srr]:
                    if body[r].startswith('ADVANCED_BREP_SHAPE_REPRESENTATION'):
                        solids |= {q for q in refs[r] if body[q].startswith('MANIFOLD_SOLID_BREP')}
    assert solids, f'{path.name}: no CMC solid found'
    mine = set()
    for s in solids:
        below(s, mine)
    num = r'[-+.\dEe]+'

    def xyz(k):
        return [float(v) for v in re.search(rf'\(({num}),\s*({num}),\s*({num})\)', body[k]).groups()]
    new, r1, axes = {}, CMC_HOLE / 2, set()
    for k in mine:
        m = re.match(rf"(CYLINDRICAL_SURFACE|CIRCLE)\('',#(\d+),({num})\)", body[k])
        if m and abs(float(m.group(3)) - 3.0) < 1e-3:
            new[k] = f"{m.group(1)}('',#{m.group(2)},{r1:.10g})"
            if m.group(1) == 'CYLINDRICAL_SURFACE':
                x, y, _ = xyz(refs[int(m.group(2))][0])
                axes.add((round(x, 4), round(y, 4)))
    if not axes:
        return 0
    assert len(axes) == 12, axes
    for k in mine:
        if body[k].startswith("CARTESIAN_POINT"):
            x, y, z = xyz(k)
            for ax, ay in axes:
                if abs(math.hypot(x - ax, y - ay) - 3.0) < 1e-3:
                    q = r1 / 3.0
                    new[k] = re.sub(r'\(' + num + r',\s*' + num + r',\s*' + num + r'\)',
                                    f'({ax + (x - ax) * q:.10g},{ay + (y - ay) * q:.10g},{z:.10g})', body[k])
    for k in sorted(new, key=lambda k: -ent[k].start(2)):
        text = text[:ent[k].start(2)] + new[k] + text[ent[k].end(2):]
    path.write_text(text)
    return len(axes)


def cmc():
    for f in ('cmc.step', 'module_assembled.step'):
        print(f'cad/module/{f}: {open_cmc_holes(MOD_CAD / f)} holes opened to {CMC_HOLE} mm')
    occ.importShapes(str(MOD_CAD / 'cmc.step'))


PARTS = dict(pallet_pin=pallet_pin, float_gripper_s4a=lambda: float_gripper('s4a'), float_gripper_s5=lambda: float_gripper('s5'), s1b_press_arm=s1b_press_arm,
             s1b_press_base=s1b_press_base, s1b_side_stand=s1b_side_stand, s1b_side_head=s1b_side_head, s1b_weld_pair=s1b_weld_pair,
             s1b_plate_channel_hi=lambda: s1b_plate_channel(1), s1b_plate_channel_lo=lambda: s1b_plate_channel(-1), s1b_plate_feeder=s1b_plate_feeder,
             cell_ring=cell_ring, cell_ring_base=cell_ring_base, s4b_press_frame=s4b_press_frame, s4b_press_plate=s4b_press_plate, s4b_scanner=s4b_scanner,
             cell_gripper=cell_gripper, gate_frame=lambda: portal(-300, 300, 1600, 60), camera_frame=lambda: portal(-1350, 350, 1688, 40),
             portal_frame=portal_frame, pedestal_s1=lambda: pedestal(260, layout('s1_base_h')), pedestal_gp4=lambda: pedestal(220, layout('s4a_base_h')),
             pedestal_gp25=pedestal_gp25, mag_end_plate=lambda: magazine('mag_end_plate', 10.25, 148, 101),
             mag_carrier=lambda: magazine('mag_carrier', 333, 146, 7), mag_cmc=lambda: magazine('mag_cmc', 250, 50, 3.2),
             mag_cover=lambda: magazine('mag_cover', 355, 151, 2),
             s1b_enclosure_frame=lambda: enclosure_frame('s1b', [(-1, -215, 355, 1300), (1, -215, 355, 1300)]),
             s4b_enclosure_frame=lambda: enclosure_frame('s4b', [(-1, -345, 300, 2050)]),
             cmc=cmc)
DENSITY = dict(float_gripper_s4a=2.70e-6, float_gripper_s5=2.70e-6, s1b_press_arm=7.85e-6, s4b_press_plate=2.70e-6, pallet_pin=7.85e-6)   # kg/mm^3


def paths(name):
    return (MOD_CAD / 'cmc.step', MOD_MESH / 'cmc.stl') if name == 'cmc' else \
        (CAD / f'{name}.step', MESH / f'{name}.stl')


def build(name):
    gmsh.clear()
    gmsh.model.add(name)
    PARTS[name]()
    occ.synchronize()
    step, stl = paths(name)
    for p in (step, stl):
        p.parent.mkdir(parents=True, exist_ok=True)
    if name != 'cmc':                          # cmc.step is Fusion's own file: edited above, never rewritten by gmsh
        gmsh.write(str(step))
    for k, v in (('Mesh.MeshSizeFromCurvature', 12 if name in ('s4b_scanner', 'cell_gripper') else 36), ('Mesh.MeshSizeMax', 200), ('Mesh.MeshSizeExtendFromBoundary', 0),
                 ('Mesh.Binary', 1)):
        gmsh.option.setNumber(k, v)
    gmsh.model.mesh.generate(2)
    gmsh.write(str(stl))


def check(name):
    """Measure the STL on disk: size, closed, volume, mass."""
    step, stl = paths(name)
    m = trimesh.load_mesh(stl)
    _, used = np.unique(m.edges_sorted, axis=0, return_counts=True)
    bad_edges = int(((used != 2) if name != 'cmc' else (used == 1)).sum())      # 1: open; 4: two bodies that only touch along a line
    lo, hi = m.bounds
    mass = f', {m.volume * DENSITY[name]:.2f} kg' if name in DENSITY else ''
    print(f'{name:17s} x {lo[0]:7.1f} {hi[0]:7.1f}  y {lo[1]:7.1f} {hi[1]:7.1f}  z {lo[2]:7.1f} {hi[2]:7.1f}  '
          f'{len(m.faces):6d} triangles, {bad_edges} bad edges{mass}  ({step.stat().st_size / 1024:.0f} kB STEP)')
    return bad_edges == 0


def main():
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    ap.add_argument('--check', action='store_true')
    ap.add_argument('parts', nargs='*', default=list(PARTS))
    a = ap.parse_args()
    if not a.check:
        gmsh.initialize()
        gmsh.option.setNumber('General.Terminal', 0)
        for n in a.parts:
            build(n)
        gmsh.finalize()
    sys.exit(0 if all([check(n) for n in a.parts]) else 1)


if __name__ == '__main__':
    main()
