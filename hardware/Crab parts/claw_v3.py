"""Crab claw v3: the same soft TPU Fin Ray fingers as v2, but a slim open frame with the pincer servo beside the
moving finger, driving it through two spur gears. No cover: the servo is visible.

Why gears: in v2 the servo sat right on the finger pivot, so its 24 mm height stacked on top of the fingers (and the
cover around it). Here the servo stands next to the finger hub and the gears sit in a thin layer on the claw's inner
side (toward the robot, outside the elbow servo's reach): the servo only sticks out 15 mm beyond the finger layer.

    finger angle = -(16 / 20) x servo angle      (servo gear 16 teeth, finger gear 20 teeth, module 1)
    finger 0 closed ... -50 open  =  servo 2: 0 ... +62.5

Crab Studio converts: the simulator's pincer joint is the finger, link.js sends servo 2 = -1.25 x finger.

Coordinates (mm) as crab_parts.py / claw_v2.py: u along the arm, v up in the claw's plane, w outward.
"""
import math

import cadquery as cq
import numpy as np
from shapely.geometry import LineString, Point, Polygon
from shapely.ops import unary_union

import crab_parts as P
import claw_v2 as V2
from claw_v2 import PX, PY, W0, W1, finger_shapes, finger_tpu, _solid, _screw_across, _pt, CONTACT_ROOT, ROOT_WIDTH, TONGUE

OPEN_DEG = V2.OPEN_DEG          # finger: 0 closed, -50 open
MODULE = 1.0
Z_FINGER, Z_SERVO = 20, 16      # gear teeth
GEAR_RATIO = Z_SERVO / Z_FINGER  # finger turns 0.8 x the servo, the other way
GEAR_W = (0.8, 3.4)             # gear layer (inner side): clear of the elbow servo's cradle (top at w = -0.5)
GEAR_GAP = 0.35                 # backlash in the centre distance
CENTRE = MODULE * (Z_FINGER + Z_SERVO) / 2 + GEAR_GAP
SERVO_DIR = math.radians(-130)  # direction from the finger pivot to the servo shaft: back and down, beside the hub
SHAFT = (PX + CENTRE * math.cos(SERVO_DIR), -PY + CENTRE * math.sin(SERVO_DIR))
SERVO_TOP = GEAR_W[1] + P.BOSS_H            # servo top face (output side faces the gears)
SERVO_BOTTOM = SERVO_TOP + P.SERVO_H
FRAME_TOP = SERVO_TOP + 11.0                # the cradle holds the lower part of the servo; the rest stands free
OUTER = (W1 + 0.6, W1 + 3.6)                # outer bridge over the finger hub: carries the pivot screw
AXLE_D = 3.0                                # M3 pivot screw
WALL = 2.2

# the servo body lies along the arm, shaft at its front end (u), body toward the elbow
SERVO_U = (SHAFT[0] - (P.SERVO_L - P.SHAFT_FROM_END), SHAFT[0] + P.SHAFT_FROM_END)
SERVO_V = (SHAFT[1] - P.SERVO_W / 2, SHAFT[1] + P.SERVO_W / 2)


# ------------------------------------------------------------------------------------------------ gears
def involute_gear(teeth, module=MODULE, centre=(0., 0.), clearance=.1, n=12):
    """2-D involute spur gear (shapely), pressure angle 20 degrees."""
    pa = math.radians(20)
    rp = module * teeth / 2
    rb = rp * math.cos(pa)
    ra = rp + module - clearance / 2
    rf = rp - 1.25 * module
    def inv(a):
        return math.tan(a) - a
    # half tooth thickness angle at the pitch circle (minus a little play)
    half = math.pi / (2 * teeth) - clearance / (2 * rp)
    t_max = math.sqrt(max(ra * ra - rb * rb, 0)) / rb
    flank = []
    for t in np.linspace(0, t_max, n):
        r = rb * math.sqrt(1 + t * t)
        a = math.atan(t)                        # pressure angle at r
        theta = half + inv(pa) - inv(a)          # angle from the tooth centre line
        flank.append((r, theta))
    pts = []
    for k in range(teeth):
        c = 2 * math.pi * k / teeth
        right = [(r * math.cos(c - th), r * math.sin(c - th)) for r, th in flank]
        left = [(r * math.cos(c + th), r * math.sin(c + th)) for r, th in flank[::-1]]
        pts += right + left
    tooth_ring = Polygon(pts).buffer(0)
    gear = unary_union([tooth_ring, Point(0, 0).buffer(max(rf, rb - .2), quad_segs=64)])
    gear = gear.intersection(Point(0, 0).buffer(ra, quad_segs=64))
    from shapely import affinity
    return affinity.translate(gear, *centre), rp, ra


def finger_gear_angle():
    """Turn the finger gear half a tooth so it meshes with the servo gear (teeth facing each other)."""
    return 0.0


# ------------------------------------------------------------------------------------------------ parts
def moving_hub():
    """PLA: finger hub with its gear underneath (inner side) and the tongue for the TPU finger. Turns on an M3 screw."""
    _, tongue = finger_shapes(-1)
    pivot = (PX, -PY)
    disc = Point(pivot).buffer(6.6, quad_segs=32)
    neck = LineString([pivot, _pt(-1, TONGUE[0] + 1, CONTACT_ROOT - ROOT_WIDTH / 2)]).buffer(3.4)
    body = _solid(P.rounded(unary_union([disc, neck]), 1.0), W0, W1)
    body = body.union(_solid(tongue, W0 + 0.3, W1 - 0.3))
    # gear (inner side), joined to the hub by a collar
    from shapely import affinity
    gear, rp, ra = involute_gear(Z_FINGER, centre=(0, 0))
    # a tooth gap faces the servo gear at the closed position (servo gear has a tooth there)
    toward = math.degrees(SERVO_DIR)
    gear = affinity.rotate(gear, toward + 180 / Z_FINGER, origin=(0, 0))
    gear = affinity.translate(gear, *pivot)
    body = body.union(_solid(gear, GEAR_W[0], GEAR_W[1])).union(P.cyl(PX, -PY, 6.0, GEAR_W[1] - 0.1, W0 + 0.1))
    # axle: M3 screw, head sunk into the gear (inner side)
    body = body.cut(P.cyl(PX, -PY, AXLE_D / 2 + 0.2, -5, 30)).cut(P.cyl(PX, -PY, 2.9, -5, GEAR_W[0] + 1.6))
    body = body.cut(_screw_across(-1, P.SCREW_PILOT))
    return body


def servo_gear():
    """PLA: 16-tooth gear on the pincer servo's arm (arm pressed into the pocket, screw through the middle)."""
    from shapely import affinity
    gear, rp, ra = involute_gear(Z_SERVO, centre=(0, 0))
    gear = affinity.rotate(gear, math.degrees(SERVO_DIR) + 180, origin=(0, 0))   # a tooth points at the finger gear
    gear = affinity.translate(gear, *SHAFT)
    body = _solid(gear, GEAR_W[0], GEAR_W[1])
    # one-sided servo arm pocket on the servo side (top), screw from the inner side
    arm = (cq.Workplane('XY', origin=(SHAFT[0], SHAFT[1], GEAR_W[1] - P.HORN_T)).circle(P.HORN_HUB_R + 0.15).extrude(P.HORN_T + 1)
           .union(cq.Workplane('XY').box(P.HORN_ARM_L * .62, P.HORN_ARM_W + 0.3, P.HORN_T + 1, centered=(False, True, False))
                  .rotate((0, 0, 0), (0, 0, 1), math.degrees(SERVO_DIR) + 180).translate((SHAFT[0], SHAFT[1], GEAR_W[1] - P.HORN_T))))
    body = body.cut(arm).cut(P.cyl(SHAFT[0], SHAFT[1], P.SCREW_CLEAR / 2, -5, 10))
    return body


def _frame2d():
    """Outline of the frame (u, v): elbow hub, arm, servo cradle, fixed finger block, bridge to the pivot."""
    hub = Point(0, 0).buffer(9.5, quad_segs=32)
    cradle = Polygon([(SERVO_U[0] - P.EAR_EACH - WALL, SERVO_V[0] - WALL), (SERVO_U[1] + P.EAR_EACH + WALL, SERVO_V[0] - WALL),
                      (SERVO_U[1] + P.EAR_EACH + WALL, SERVO_V[1] + WALL), (SERVO_U[0] - P.EAR_EACH - WALL, SERVO_V[1] + WALL)])
    arm = Polygon([(0, -8.5), (SERVO_U[0] - 2, SERVO_V[0] + 2), (SERVO_U[0] - 2, 7.5), (0, 8.5)])
    block = Polygon([(SERVO_U[0] - 2, 3.4), (PX + 1.5, 3.4), _pt(+1, V2.ROOT[0] - 0.4, CONTACT_ROOT - 0.2),
                     _pt(+1, V2.ROOT[0] - 0.4, CONTACT_ROOT - ROOT_WIDTH + 0.2), (PX - 3, 17.5), (SERVO_U[0] - 2, 13)])
    return P.rounded(unary_union([hub, cradle, arm, block]), 2.0)


def frame():
    """PLA: the claw's frame. Prints on its inner face; no supports needed except the small bridge over the hub."""
    z_in = P.FOREARM_IN
    f2 = _frame2d()
    body = _solid(f2, z_in, z_in + 6.0).union(P.cyl(0, 0, 8.6, z_in + 5.7, z_in + 7.5))
    # servo cradle walls up to FRAME_TOP (the servo's upper half stands free, visible)
    cradle = Polygon([(SERVO_U[0] - P.EAR_EACH - WALL, SERVO_V[0] - WALL), (SERVO_U[1] + P.EAR_EACH + WALL, SERVO_V[0] - WALL),
                      (SERVO_U[1] + P.EAR_EACH + WALL, SERVO_V[1] + WALL), (SERVO_U[0] - P.EAR_EACH - WALL, SERVO_V[1] + WALL)])
    body = body.union(_solid(P.rounded(cradle, 2.0), z_in, FRAME_TOP))
    # fixed finger block: full finger layer height, up to the outer bridge
    block = Polygon([(SERVO_U[1] - 2, 3.4), (PX + 1.5, 3.4), _pt(+1, V2.ROOT[0] - 0.4, CONTACT_ROOT - 0.2),
                     _pt(+1, V2.ROOT[0] - 0.4, CONTACT_ROOT - ROOT_WIDTH + 0.2), (PX - 3, 17.5), (SERVO_U[1] - 6, 15)])
    body = body.union(_solid(P.rounded(block, 1.5), z_in, OUTER[1]))
    # outer bridge: from the fixed finger block over the hub to the cradle, carries the pivot screw
    bridge = unary_union([LineString([(PX - 1, 8), (PX, -PY), SHAFT]).buffer(5.0), Point(PX, -PY).buffer(5.5)])
    body = body.union(_solid(P.rounded(bridge, 1.0), OUTER[0], OUTER[1]))
    # room for the moving finger hub and its swing (finger layer), and for the gears (gear layer)
    hub_room = unary_union([Point(PX, -PY).buffer(7.4, quad_segs=32),
                            Polygon([(PX - 3, 2.6), (PX + 60, 2.6), (PX + 60, -80), (PX - 3, -80)])])
    body = body.cut(_solid(hub_room, W0 - 0.4, W1 + 0.6))
    gear_room = unary_union([Point(PX, -PY).buffer(MODULE * Z_FINGER / 2 + 1.6), Point(*SHAFT).buffer(MODULE * Z_SERVO / 2 + 1.6)])
    body = body.cut(_solid(gear_room, -5, GEAR_W[1] + 0.5))
    # fixed finger seat and tongue
    fixed_tpu, tongue = finger_shapes(+1)
    body = body.cut(_solid(Polygon(fixed_tpu.exterior).buffer(0.3), W0 - 1, W1 + 0.3))
    body = body.union(_solid(tongue, W0 + 0.3, W1 - 0.3)).cut(_screw_across(+1, P.SCREW_PILOT))
    # pincer servo: pocket (ears too), boss hole down to the gear, two pinch screws through the lower wall
    f = P.FIT
    pocket = P.box(SERVO_U[0] - f, SERVO_U[1] + f, SERVO_V[0] - f, SERVO_V[1] + f, SERVO_TOP, 60)
    ears = P.box(SERVO_U[0] - f - P.EAR_EACH, SERVO_U[1] + f + P.EAR_EACH, SERVO_V[0] - f, SERVO_V[1] + f, SERVO_TOP, 60)
    body = body.cut(pocket).cut(ears).cut(P.cyl(SHAFT[0], SHAFT[1], 3.8, -5, SERVO_TOP + 0.1))
    for u in (SERVO_U[0] + 5, SERVO_U[1] - 6):
        body = body.cut(cq.Workplane('XZ', origin=(u, SERVO_V[0] + 1, SERVO_TOP + 6)).circle(P.SCREW_PILOT / 2).extrude(15))
    # pivot screw: M3 thread cut by the screw itself in the bridge
    body = body.cut(P.cyl(PX, -PY, 2.5 / 2 + .05, OUTER[0] - 1, OUTER[1] + 1))
    # elbow: servo arm pocket and screw (inner face), as crab_parts.forearm_claw_local
    horn = (cq.Workplane('XY', origin=(0, 0, z_in - 1)).circle(P.HORN_HUB_R + 0.15).extrude(P.HORN_T + 1)
            .union(P.box(0, P.HORN_ARM_L + 0.2, -P.HORN_ARM_W / 2 - 0.15, P.HORN_ARM_W / 2 + 0.15, z_in - 1, z_in + P.HORN_T)))
    body = body.cut(horn).cut(P.cyl(0, 0, P.SCREW_CLEAR / 2, z_in - 1, z_in + 20))
    body = body.cut(P.cyl(0, 0, P.SCREW_HEAD / 2 + 0.2, z_in + P.HORN_T + 1.2, z_in + 20))
    return body


def servo_body():
    s = P.box(SERVO_U[0], SERVO_U[1], SERVO_V[0], SERVO_V[1], SERVO_TOP, SERVO_BOTTOM)
    s = s.union(P.box(SERVO_U[0] - P.EAR_EACH, SERVO_U[1] + P.EAR_EACH, SERVO_V[0], SERVO_V[1], SERVO_TOP + 2.5, SERVO_TOP + 4.5))
    return s.union(P.cyl(SHAFT[0], SHAFT[1], 3.0, GEAR_W[1], SERVO_TOP + 0.01))


def rotate_finger(shape, deg):
    return shape.rotate((PX, -PY, 0), (PX, -PY, 1), deg)


def rotate_servo(shape, deg):
    return shape.rotate((SHAFT[0], SHAFT[1], 0), (SHAFT[0], SHAFT[1], 1), deg)
