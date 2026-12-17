"""Crab arm shoulder mount v3 (as v2, reworked after Milan's review):
- no hook round the rod: a leg rests on top of the round rod and takes the arm's load
- the servo's ears sit in slots in the print (front lip + cradle behind): no strap, no bolts; it drops in from the top
- fixed on the yellow plate by the keyed plug in the tab hole (+ 1 x M2.5 x 7 from below into the plug, optional)

v2: the dog-head servo (Petoi P1S) in front of the black frame's front arch, shaft level
and pointing forward (dog's nose), so the upper arm swings up/down toward the crab's front (dog's left).

Body frame (mm, as the simulator): x = dog's right, y = dog's head (forward), z = up, origin = body centre.
Measured from the simulator's Bittle model (base_frame.obj) + Petoi's belly plate (Bittle_BatteryTrack.stl):
  yellow plate tab: z 0.29..2.19, keyed round hole (r 5, 4 notches) centred at (0, 40.85)
  black front arch over the hole: lowest z ~10 at y 37..40 (Milan measured ~6 / 11 mm above the plate)
  black frame lip under the tab: y <= 52.8, z -2.1..-0.6 ; battery: z -13.5..0, y <= 47.4
  round black rod across the front: centre (y 57.4, z -9.7), r ~1.9, x -45..45

Parts:
  mount  : keyed plug in the tab hole + floor on the tab + servo cradle + a hook down onto the round rod
  rodcap : closes the hook under the rod; 1 x M2.5 x 7 from below (a tongue behind the rod is the hinge)
  strap  : across the servo's top, 2 x M2.5 x 7 into towers on the cradle sides
"""
import cadquery as cq
import numpy as np
from shapely import affinity
from shapely.geometry import Polygon

import p1s as S
import shoulder_v1 as V1

# --- body frame data ---------------------------------------------------------------------------------------------
PLATE_BOT, PLATE_TOP = 0.29, 2.19
HOLE = affinity.translate(V1.HOLE, 0, 0.2)                 # (x, y)
HOLE_Y = 40.85
ARCH_Y = 41.6                                             # in front of the black arch (it reaches y 40.5 at |x| 8)
LIP_Y = 52.8                                              # black lip under the tab ends here
ROD = (57.4, -9.7)                                        # (y, z)
ROD_R = 1.95
FIT = 0.15
M25_CLEAR, M25_PILOT = 2.8, 2.1
WALL = 2.2
FLOOR_T = 2.4


def box(x0, x1, y0, y1, z0, z1):
    return cq.Workplane('XY').box(x1 - x0, y1 - y0, z1 - z0, centered=False).translate((x0, y0, z0))


def zcyl(x, y, r, z0, z1):
    return cq.Workplane('XY', origin=(x, y, z0)).circle(r).extrude(z1 - z0)


def xcyl(y, z, r, x0, x1):
    return cq.Workplane('YZ', origin=(x0, y, z)).circle(r).extrude(x1 - x0)


def prism_xy(poly, z0, z1):
    pts = [(float(a), float(b)) for a, b in list(poly.exterior.coords)[:-1]]
    return cq.Workplane('XY', origin=(0, 0, z0)).polyline(pts).close().extrude(z1 - z0)


# --- servo: shaft along +y, servo y (long side) -> down (shaft near the top end), servo x -> +x ------------------
FACE_Y = ARCH_Y + WALL + FIT - S.Z[0]                     # servo output face
EAR_BOTTOM = PLATE_TOP + FLOOR_T + 0.2 - (S.EAR_Y[1] - S.Y[1])   # ears hang 4.2 below the body; body sits on the floor
SHAFT_Z = PLATE_TOP + FLOOR_T + 0.2 + S.Y[1]
SHAFT = np.array([0.0, FACE_Y, SHAFT_Z])


def servo_loc():
    return cq.Location(cq.Plane(origin=tuple(SHAFT), xDir=(1, 0, 0), normal=(0, 1, 0)))


def servo():
    return cq.Workplane().add(S.servo().val().moved(servo_loc()))


def horn():
    return cq.Workplane().add(S.arm().val().moved(servo_loc()))


SX = (S.X[0] - FIT, S.X[1] + FIT)
SY = (FACE_Y + S.Z[0] - FIT, FACE_Y + FIT)
SZ = (SHAFT_Z - S.Y[1] - FIT, SHAFT_Z - S.Y[0] + FIT)
EAR_Y = (FACE_Y + S.EAR_Z[0] - FIT, FACE_Y + S.EAR_Z[1] + FIT)
EAR_Z = (SHAFT_Z - S.EAR_Y[1] - FIT, SHAFT_Z - S.EAR_Y[0] + FIT)
CABLE_Y = (FACE_Y + S.CABLE_Z[0] - 0.4, FACE_Y + S.CABLE_Z[1] + 0.4)
TOP = SZ[1] - 0.4                                          # cradle walls stop just under the servo's top end
STRAP_Y = (CABLE_Y[1] + 0.6, EAR_Y[0] - 0.6)               # strap between the cable stub and the ears
STRAP_X = SX[1] + WALL + 2.6                               # screw towers on both sides
HOOK_Y = (ROD[0] - 4.0, EAR_Y[1] + 1.5)                    # hook block in front of the black lip


LIP = 1.6                                                 # front lip in front of the ears
REST_Y = (ROD[0] - 3.0, ROD[0] + 3.0)                      # leg on the rod


def mount():
    x0, x1 = SX[0] - WALL, SX[1] + WALL
    ex0, ex1 = -(S.X[1] + FIT + WALL), S.X[1] + FIT + WALL
    # floor on the tab (and in the air in front of it), keyed plug down through the tab hole
    body = box(x0, x1, ARCH_Y, EAR_Y[1] + LIP, PLATE_TOP, PLATE_TOP + FLOOR_T)
    # the floor also covers the whole plug (under the arch: arch bottom is ~6 mm above the plate, floor is 2.4)
    body = body.union(box(x0, x1, HOLE_Y - 5.8, ARCH_Y + 0.1, PLATE_TOP, PLATE_TOP + FLOOR_T))
    body = body.union(prism_xy(HOLE.buffer(-FIT, join_style=2), PLATE_BOT + 0.05, PLATE_TOP + 0.01))
    # cradle round the servo body (back + sides), up to just under its top end
    body = body.union(box(x0, x1, ARCH_Y, EAR_Y[1] + LIP, PLATE_TOP, TOP))
    # ear holder: the ears reach 4.2 mm past both ends of the servo body -> the holder covers their full height
    body = body.union(box(ex0, ex1, EAR_Y[0] - WALL, EAR_Y[1] + LIP, EAR_Z[0] - FLOOR_T, EAR_Z[1] - 0.5))
    # leg down to the round rod: rests on its top (half-round seat), no wrap
    leg = box(x0, x1, REST_Y[0], REST_Y[1], ROD[1], PLATE_TOP + 0.1)              # full width (prints better)
    leg = leg.cut(xcyl(ROD[0], ROD[1], ROD_R + 0.1, -60, 60))
    body = body.union(leg)
    # servo room: drops in from the top; ear slots (open at the top); boss/face through the front lip; cable
    body = body.cut(box(*SX, *SY, SZ[0], 80))
    body = body.cut(box(SX[0], SX[1], EAR_Y[0], EAR_Y[1], EAR_Z[0], 80))
    body = body.cut(box(SX[0], SX[1], EAR_Y[1] - 0.1, 90, SZ[0], 80))
    # optional M2.5 x 7 from below, up through the tab into the plug
    body = body.cut(zcyl(0, HOLE_Y, M25_PILOT / 2, PLATE_BOT - 1, PLATE_TOP + FLOOR_T - 0.8))
    return body


# --- clamp plate under the tab: the screw pulls it up against the tab's underside -------------------------------
CLAMP_T = 1.6
CLAMP = (-11.0, 11.0, HOLE_Y - 4.8, HOLE_Y + 5.9)          # x0, x1, y0, y1 (stays clear of the black lip at y 47)


def clamp():
    x0, x1, y0, y1 = CLAMP
    body = box(x0, x1, y0, y1, PLATE_BOT - CLAMP_T, PLATE_BOT - 0.05)
    body = body.edges('|Z').fillet(2.0)
    return body.cut(zcyl(0, HOLE_Y, M25_CLEAR / 2, PLATE_BOT - 5, PLATE_BOT + 1))
