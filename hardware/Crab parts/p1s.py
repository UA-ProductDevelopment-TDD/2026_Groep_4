"""Petoi P1S servo and its cross servo arm, measured from Petoi's official Bittle head model
(github.com/PetoiCamp/NonCodeFiles, stl/Bittle & BittleX/Bittle_HeadGroup.step: part 'KP v5' = servo, '809-25' = arm).

Servo frame (mm): origin on the output shaft axis at the body's top face, z along the shaft (out = +z),
y along the long side (the far end is +y, the shaft sits 6.1 mm from the near end), x across the thin side.

    body        x -6.2..6.2, y -6.1..18.1, z -19.7..0 (corners chamfered: top of the far end, bottom of the shaft end)
    output      round boss r 6.1 (z 0..3.5), spline r 2.5 (z 3.5..7.5)
    ears        z -5.0..-3.5, y -10.3..22.3, open slots r 1.0 at y -8.25 and 20.25
    cable       flat, 4.6 x 1.5 mm, leaves the SHAFT end (y = -6.1) at z -13.9..-12.4, just above the bottom chamfer

Pockets are made for sliding the servo in along x (across its thin side): ears, boss and cable stub all slide in
through the open side, which a printed strap closes (2 x M2 screws).
"""
import json
from pathlib import Path

import cadquery as cq

HERE = Path(__file__).resolve().parent
X = (-6.2, 6.2)
Y = (-6.13, 18.14)
Z = (-19.7, 0.0)
BOSS_R, BOSS_H = 6.1, 3.5
SPLINE_R, SPLINE_TOP = 2.5, 7.5
BUMP = (0.0, 7.54, 2.5)                 # second round bump beside the boss (x, y, r), z 0..3.5
EAR_Z = (-5.0, -3.5)
EAR_Y = (-10.28, 22.29)
EAR_SLOTS = (-8.25, 20.25)
CABLE_X = (-2.3, 2.3)
CABLE_Z = (-13.93, -12.4)
# cross servo arm (Petoi '809-25'), in the servo frame when it is pressed on the spline
ARM_HUB_R, ARM_HUB_Z = 3.5, (4.5, 7.3)
ARM_PLATE_Z = (7.3, 9.3)
ARM_TOP_R, ARM_TOP_Z = 3.9, (9.3, 10.3)
ARM_OUTLINE = json.loads((HERE / 'p1s_arm_outline.json').read_text())
FIT = 0.2


def servo():
    """The real servo (for the simulator and collision checks)."""
    return cq.importers.importStep(str(HERE / 'p1s_servo.step'))


def arm():
    return cq.importers.importStep(str(HERE / 'p1s_arm.step'))


def box(x0, x1, y0, y1, z0, z1):
    return cq.Workplane('XY').box(x1 - x0, y1 - y0, z1 - z0, centered=False).translate((x0, y0, z0))


def pocket(open_to=40.0, cable_out=12.0, fit=FIT, boss=True, side=1):
    """Space the servo needs, as a solid to cut, in the servo frame. The servo slides in along x from the side
    `side` (+1: from +x, the open side reaches x = open_to; -1: from -x). Ears, boss and cable stub get slots open
    to that side; the cable goes on out of the shaft end (-y) for cable_out mm."""
    f = fit

    def xs(a, b):                       # x range from the servo's far side to the open side
        return (a, open_to) if side > 0 else (-open_to, b)
    p = box(*xs(X[0] - f, X[1] + f), Y[0] - f, Y[1] + f, Z[0] - f, Z[1] + f)
    p = p.union(box(*xs(X[0] - f, X[1] + f), EAR_Y[0] - f, EAR_Y[1] + f, EAR_Z[0] - f, EAR_Z[1] + f))
    p = p.union(box(*xs(CABLE_X[0] - f - 0.3, CABLE_X[1] + f + 0.3), Y[0] - cable_out, Y[0] + 1,
                    CABLE_Z[0] - f - 0.2, CABLE_Z[1] + f + 0.2))
    if boss:
        p = p.union(box(*xs(X[0] - f, X[1] + f), -BOSS_R - f, BUMP[1] + BUMP[2] + f, -0.1, BOSS_H + 0.4))
    return p


def ear_screw_holes(depth=6.0, pilot=1.7):
    """M2 self-tapping screws through the ear slots, into the part under the ears (from +z, before the arm goes on)."""
    h = None
    for y in EAR_SLOTS:
        c = cq.Workplane('XY', origin=(0, y, EAR_Z[0] - depth)).circle(pilot / 2).extrude(depth + 0.2)
        h = c if h is None else h.union(c)
    return h


def arm_pocket(z_face, fit=0.15, screw=True):
    """Pocket for the cross servo arm in a part whose inner face (toward the servo) is at z = z_face (servo frame).
    Hub, cross plate and the top ring, plus the hole for the centre screw from the outside."""
    from shapely.geometry import Polygon
    outline = Polygon(ARM_OUTLINE).buffer(fit, join_style=2)
    pts = [(float(x), float(y)) for x, y in list(outline.exterior.coords)[:-1]]
    plate = cq.Workplane('XY', origin=(0, 0, ARM_PLATE_Z[0] - 0.1)).polyline(pts).close().extrude(ARM_PLATE_Z[1] - ARM_PLATE_Z[0] + 0.25)
    p = plate.union(cq.Workplane('XY', origin=(0, 0, z_face - 1)).circle(ARM_HUB_R + fit + 0.1).extrude(ARM_PLATE_Z[0] - z_face + 1.1))
    p = p.union(cq.Workplane('XY', origin=(0, 0, ARM_PLATE_Z[1] - 0.1)).circle(ARM_TOP_R + fit + 0.1).extrude(ARM_TOP_Z[1] - ARM_PLATE_Z[1] + 0.3))
    if screw:
        p = p.union(cq.Workplane('XY', origin=(0, 0, ARM_TOP_Z[1])).circle(1.2).extrude(4))          # M2 screw
        p = p.union(cq.Workplane('XY', origin=(0, 0, ARM_TOP_Z[1] + 1.2)).circle(2.3).extrude(30))  # head + driver
    return p


ARM_SCREWS = ((7.6, 0.46), (-7.6, 0.46))     # as in Bittle's neck: 2 x M2 x 8 beside the arm, heads over its ends


def arm_screw_holes(z_face, depth=6.0):
    """The two M2 x 8 self-tapping screws beside the servo arm: put in from the servo side, their heads hold the arm
    in its pocket. Counterbore from the inner face down to the arm plate, pilot hole beyond."""
    h = None
    for x, y in ARM_SCREWS:
        c = cq.Workplane('XY', origin=(x, y, z_face - 1)).circle(2.3).extrude(ARM_PLATE_Z[0] - z_face + 1)
        c = c.union(cq.Workplane('XY', origin=(x, y, ARM_PLATE_Z[0] - 0.1)).circle(0.85).extrude(depth))
        h = c if h is None else h.union(c)
    return h


SPLINE_OUTLINE = json.loads((HERE / 'p1s_spline_outline.json').read_text())


def spline_socket(z_face, fit=0.05, floor=0.8, head_d=4.4, out=30.0):
    """Socket that grips the output spline's teeth directly (no white servo arm), for a part whose inner face is at
    z = z_face. 0.8 mm floor over the spline top, then the stock M2 x 4 centre screw from the outside: its head sits
    0.8 mm above the spline top, as on the stock arm, so it bites the full ~3.2 mm."""
    from shapely.geometry import Polygon
    o = Polygon(SPLINE_OUTLINE).buffer(fit, join_style=1)
    pts = [(float(x), float(y)) for x, y in list(o.exterior.coords)[:-1]]
    top = SPLINE_TOP + 0.2
    p = cq.Workplane('XY', origin=(0, 0, z_face - 1)).polyline(pts).close().extrude(top - z_face + 1)
    p = p.union(cq.Workplane('XY', origin=(0, 0, top - 0.1)).circle(1.2).extrude(floor + 0.2))
    p = p.union(cq.Workplane('XY', origin=(0, 0, top + floor)).circle(head_d / 2).extrude(out))
    return p
