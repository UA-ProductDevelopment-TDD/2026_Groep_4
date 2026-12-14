"""Crab claw v4: compact. The pincer servo lies flat inside the forearm (its 12 mm side across the claw, as thick as the
fingers), its shaft pointing at the finger pivot, and turns the moving finger through a pair of bevel gears.

The whole claw is as thick as the fingers (about 16 mm, servo included) instead of 31 mm (v3) or 48 mm (v2).

    bevel gears, module 1: servo pinion 12 teeth, finger gear 15 teeth  ->  finger = PINCER_SIGN x 0.8 x servo
    finger 0 closed ... -50 open  =  servo 2: 0 ... 62 (sign: see README, check once with the claw in your hand)

Same soft TPU Fin Ray fingers as v2/v3. Coordinates (mm) as crab_parts.py: u along the arm, v up in the claw's plane,
w outward from the elbow servo's top face.
"""
import math

import cadquery as cq
import cq_gears
import numpy as np
from shapely.geometry import LineString, Point, Polygon
from shapely.ops import unary_union

import crab_parts as P
import claw_v2 as V2

V2.PX = 50.0                    # finger pivot further out: the servo lies in the forearm behind it
PX, PY = V2.PX, V2.PY
W0, W1 = V2.W0, V2.W1           # finger layer 3.6 .. 15.6
from claw_v2 import finger_shapes, finger_tpu, _solid, _screw_across, _pt, CONTACT_ROOT, ROOT_WIDTH, TONGUE  # noqa: E402

OPEN_DEG = V2.OPEN_DEG
W_AXIS = (W0 + W1) / 2          # servo shaft height = middle of the finger layer (bevel apex)
PAIR = cq_gears.BevelGearPair(module=1.0, gear_teeth=15, pinion_teeth=12, face_width=3.0, backlash=0.15, clearance=0.15)
GEAR_RATIO = 12 / 15            # finger turns 0.8 x the servo
FLOOR = (0.6, 2.4)              # thin plate under the gears and the servo (clear of the elbow servo's cradle at w -0.5)
SERVO_FRONT = None              # filled below: u of the servo's top face (output side, toward the pivot)
WALL = 2.2
# hinge: countersunk M3 from the underside (head flush), a PLA sleeve of the frame through the finger hub, washer + nut on top.
# The nut clamps the sleeve, not the hub: the finger turns freely however tight the nut is.
BOLT_R = 3.4 / 2                # M3 clearance
SLEEVE_R = 2.75                 # sleeve (part of the frame) the finger hub turns on
HUB_BORE_R = SLEEVE_R + 0.25
SLEEVE_TOP = None               # filled below (0.2 mm above the hub's top face)
CSK_R, CSK_H = 3.25, 1.9        # countersink for an M3 countersunk head (6 mm, 90 degrees)
AXLE_BOTTOM = -1.8              # underside of the axle boss (head flush here)
# servo strap: a printed bar over the pincer servo, 2 x M2 x 8 self-tapping screws into bosses beside the servo
STRAP_T = 1.6
STRAP_W = 7.0


def _gears():
    """Finger gear (axis w, at the pivot) and servo pinion (axis u, behind the pivot), meshing, in claw coordinates."""
    asm = PAIR.assemble()
    out = {}
    for ch in asm.children:
        sh = (ch.obj.val() if hasattr(ch.obj, 'val') else ch.obj).moved(ch.loc)
        # gear frame: z = gear axis (apex at cone_h). Claw: gear axis = w, apex at (PX, -PY, W_AXIS)
        sh = sh.moved(cq.Location(cq.Vector(PX, -PY, W_AXIS - PAIR.gear.cone_h)))
        out[ch.name] = sh
    return out['gear'], out['pinion']


_G, _PIN = _gears()
_pb = _PIN.BoundingBox()
PINION_BACK = _pb.xmin                      # back face of the pinion (servo side)
PINION_FRONT = _pb.xmax
HORN_DISC = (PINION_BACK - 3.4, PINION_BACK + 0.3)     # disc behind the pinion with the servo arm pocket
SERVO_FRONT = HORN_DISC[0] - P.BOSS_H                  # servo top face (its output end)
SERVO_U = (SERVO_FRONT - P.SERVO_H, SERVO_FRONT)
SERVO_V = (-PY - P.SHAFT_FROM_END, -PY - P.SHAFT_FROM_END + P.SERVO_L)   # long side across, toward the fixed finger
SERVO_W = (W_AXIS - P.SERVO_W / 2, W_AXIS + P.SERVO_W / 2)
EAR_U = (SERVO_FRONT - P.EAR_DEPTH, SERVO_FRONT)
SLEEVE_TOP = W1 + 0.2
STRAP_U = (SERVO_U[0] + SERVO_U[1]) / 2 - 3.0            # middle of the strap along the arm (behind the ears)
STRAP_SCREWS = [(STRAP_U, SERVO_V[0] - 3.2), (STRAP_U, SERVO_V[1] + 3.2)]
CABLE_TAB = (SERVO_U[0] + 3.5, SERVO_V[1] + WALL + 3.0)  # zip-tie tab where the servo cable leaves the claw


def finger_gear_hub():
    """PLA: the finger gear with the hub and the tongue for the moving TPU finger on top. Turns on the frame's sleeve."""
    _, tongue = finger_shapes(-1)
    pivot = (PX, -PY)
    neck = LineString([pivot, _pt(-1, TONGUE[0] + 1, CONTACT_ROOT - ROOT_WIDTH / 2)]).buffer(3.3)
    hub2d = P.rounded(unary_union([Point(pivot).buffer(4.0, quad_segs=32), neck]), 0.8)
    gb = _G.BoundingBox()
    body = cq.Workplane().add(_G).union(_solid(hub2d, gb.zmax - 0.3, W1))
    body = body.union(_solid(tongue, W0 + 0.3, W1 - 0.3))
    # keep the hub clear of the pinion (behind the pivot)
    body = body.cut(P.box(PINION_BACK - 5, PINION_FRONT + 0.5, -PY - 8, -PY + 8, gb.zmax - 0.31, W1 + 1)
                    .cut(P.cyl(PX, -PY, 30, -5, 40).cut(P.cyl(PX, -PY, 4.0, -5, 40))))
    body = body.cut(P.cyl(PX, -PY, HUB_BORE_R, -5, 30))                # turns on the frame's sleeve
    return body.cut(_screw_across(-1, P.SCREW_PILOT))


def servo_pinion():
    """PLA: 12-tooth bevel pinion on the pincer servo's arm (arm pressed into the back, screw through the middle)."""
    body = cq.Workplane().add(_PIN)
    disc = cq.Workplane('YZ', origin=(HORN_DISC[0], -PY, W_AXIS)).circle(5.8).extrude(HORN_DISC[1] - HORN_DISC[0])
    body = body.union(disc)
    hub = cq.Workplane('YZ', origin=(HORN_DISC[0] - 0.01, -PY, W_AXIS)).circle(P.HORN_HUB_R + 0.15).extrude(P.HORN_T + 0.01)
    arm = (cq.Workplane('YZ', origin=(HORN_DISC[0] - 0.01, -PY, W_AXIS)).rect(P.HORN_ARM_W + 0.3, 2 * 5.6).extrude(P.HORN_T + 0.01))
    body = body.cut(hub).cut(arm.intersect(cq.Workplane('YZ', origin=(HORN_DISC[0] - 1, -PY, W_AXIS)).circle(5.4).extrude(10)))
    body = body.cut(cq.Workplane('YZ', origin=(HORN_DISC[0] - 1, -PY, W_AXIS)).circle(P.SCREW_CLEAR / 2).extrude(30))
    return body


def frame():
    """PLA: elbow hub, forearm = cradle for the flat servo, floor under the gears, fixed finger block. Prints on its
    inner face (the floor) without supports."""
    z_in = P.FOREARM_IN
    hub = Point(0, 0).buffer(9.5, quad_segs=32)
    body = _solid(hub, z_in, z_in + 7.0).union(P.cyl(0, 0, 8.6, z_in + 6.7, z_in + 8.5))
    # cradle around the servo (and its ears), from the floor up to the servo's outer face
    cr = Polygon([(SERVO_U[0] - WALL, SERVO_V[0] - WALL), (SERVO_FRONT + WALL, SERVO_V[0] - WALL),
                  (SERVO_FRONT + WALL, SERVO_V[1] + WALL), (SERVO_U[0] - WALL, SERVO_V[1] + WALL)])
    ears = Polygon([(EAR_U[0] - WALL, SERVO_V[0] - P.EAR_EACH - WALL), (SERVO_FRONT + WALL, SERVO_V[0] - P.EAR_EACH - WALL),
                    (SERVO_FRONT + WALL, SERVO_V[1] + P.EAR_EACH + WALL), (EAR_U[0] - WALL, SERVO_V[1] + P.EAR_EACH + WALL)])
    neck = Polygon([(0, -8.0), (SERVO_U[0], -11.0), (SERVO_U[0], 11.0), (0, 8.0)])
    body = body.union(_solid(P.rounded(unary_union([cr, ears]), 2.0), FLOOR[0], SERVO_W[1] + 0.2))
    body = body.union(_solid(P.rounded(neck, 1.5), z_in, z_in + 7.0))
    # floor under the gears, to the finger pivot (boss for the axle screw) and the fixed finger block
    fixed_tpu, tongue = finger_shapes(+1)
    block = Polygon([(SERVO_FRONT + WALL - 1, 3.2), (PX + 1.5, 3.2), _pt(+1, V2.ROOT[0] - 0.4, CONTACT_ROOT - 0.2),
                     _pt(+1, V2.ROOT[0] - 0.4, CONTACT_ROOT - ROOT_WIDTH + 0.2), (PX - 3, 17.5), (SERVO_FRONT + WALL - 1, SERVO_V[1] + P.EAR_EACH + WALL)])
    block = P.rounded(block, 1.5)
    floor = unary_union([block, Point(PX, -PY).buffer(5.5),
                         Polygon([(SERVO_FRONT, -PY - 7), (PX, -PY - 5.5), (PX, 3.5), (SERVO_FRONT, 3.5)])])
    body = body.union(_solid(P.rounded(floor, 1.0), FLOOR[0], FLOOR[1]))
    body = body.union(_solid(block, FLOOR[0], W1))
    body = body.union(P.cyl(PX, -PY, 4.0, AXLE_BOTTOM, FLOOR[1]))      # axle boss (below: well outside the elbow)
    # fixed finger seat and tongue
    body = body.cut(_solid(Polygon(fixed_tpu.exterior).buffer(0.3), W0 - 1, W1 + 0.3))
    body = body.union(_solid(tongue, W0 + 0.3, W1 - 0.3)).cut(_screw_across(+1, P.SCREW_PILOT))
    # servo pocket: cut later (after the strap bosses); the output end goes through a U-slot in the front wall
    slot = (cq.Workplane('YZ', origin=(SERVO_FRONT - 1, -PY, W_AXIS)).circle(3.9).extrude(WALL + 6)
            .union(P.box(SERVO_FRONT - 1, SERVO_FRONT + WALL + 5, -PY - 3.9, -PY + 3.9, W_AXIS, 40)))
    body = body.cut(slot)
    # room for the pinion and its disc, the finger gear and hub, the moving finger's swing
    body = body.cut(cq.Workplane('YZ', origin=(HORN_DISC[0] - 0.6, -PY, W_AXIS)).circle(7.6).extrude(PINION_FRONT - HORN_DISC[0] + 1.2))
    gb = _G.BoundingBox()
    body = body.cut(P.cyl(PX, -PY, 9.0, FLOOR[1] + 0.01, 40))
    swing = Polygon([(PX - 3, 2.6), (PX + 60, 2.6), (PX + 60, -80), (PX - 3, -80)])
    body = body.cut(_solid(swing, FLOOR[1] + 0.01, 40))
    # strap bosses beside the servo (2 x M2 pilot holes from the outer side)
    for u, v in STRAP_SCREWS:
        body = body.union(_solid(P.rounded(Polygon([(u - 3.4, v - 3.0), (u + 3.4, v - 3.0), (u + 3.4, v + 3.0), (u - 3.4, v + 3.0)])
                                           .union(Polygon([(u - 3.4, v), (u + 3.4, v), (u + 3.4, -PY), (u - 3.4, -PY)])), 1.2),
                                 FLOOR[0], SERVO_W[1] + 0.2))
        body = body.cut(P.cyl(u, v, P.SCREW_PILOT / 2, SERVO_W[1] - 7.5, 40))
    f = P.FIT
    body = body.cut(P.box(SERVO_U[0] - f, SERVO_U[1] + f, SERVO_V[0] - f, SERVO_V[1] + f, SERVO_W[0], 40))
    body = body.cut(P.box(EAR_U[0] - f, EAR_U[1] + f, SERVO_V[0] - P.EAR_EACH - f, SERVO_V[1] + P.EAR_EACH + f, SERVO_W[0], 40))
    # cable: a wide slot at the servo's far bottom corner (cable on the bottom face or the end face: both fit), out to
    # a zip-tie tab; from there a loose loop over the elbow to the zip tie on the neck yoke
    body = body.cut(P.box(SERVO_U[0] - WALL - 1, SERVO_U[0] + 5.0, SERVO_V[1] - 9.0, SERVO_V[1] + WALL + 1, SERVO_W[0] + 1.5, 40))
    tu, tv = CABLE_TAB
    tab = P.rounded(Polygon([(tu - 4, tv - 3.5), (tu + 4, tv - 3.5), (tu + 4, tv + 3.0), (tu - 4, tv + 3.0)]), 1.5)
    body = body.union(_solid(tab, FLOOR[0], FLOOR[0] + 3.5))
    body = body.cut(P.box(tu - 1.6, tu + 1.6, tv - 0.6, tv + 1.0, FLOOR[0] - 1, FLOOR[0] + 5))      # 2.5 mm zip tie
    # hinge: sleeve up through the finger hub, M3 clearance, countersink underneath
    body = body.union(P.cyl(PX, -PY, SLEEVE_R, FLOOR[1] - 0.01, SLEEVE_TOP))
    body = body.cut(P.cyl(PX, -PY, BOLT_R, -5, 40))
    csk = (cq.Workplane('XY', origin=(PX, -PY, AXLE_BOTTOM - 0.01)).circle(CSK_R).workplane(offset=CSK_H)
           .circle(BOLT_R).loft())
    body = body.cut(csk)
    # elbow: servo arm pocket and screw (inner face), as crab_parts.forearm_claw_local
    horn = (cq.Workplane('XY', origin=(0, 0, z_in - 1)).circle(P.HORN_HUB_R + 0.15).extrude(P.HORN_T + 1)
            .union(P.box(0, P.HORN_ARM_L + 0.2, -P.HORN_ARM_W / 2 - 0.15, P.HORN_ARM_W / 2 + 0.15, z_in - 1, z_in + P.HORN_T)))
    body = body.cut(horn).cut(P.cyl(0, 0, P.SCREW_CLEAR / 2, z_in - 1, z_in + 20))
    body = body.cut(P.cyl(0, 0, P.SCREW_HEAD / 2 + 0.2, z_in + P.HORN_T + 1.2, z_in + 20))
    return body


def servo_strap():
    """PLA: bar over the pincer servo, screwed to the two bosses beside it (2 x M2 x 8)."""
    (u0, v0), (u1, v1) = STRAP_SCREWS
    bar = P.rounded(Polygon([(u0 - STRAP_W / 2, v0 - 3.0), (u0 + STRAP_W / 2, v0 - 3.0),
                             (u1 + STRAP_W / 2, v1 + 3.0), (u1 - STRAP_W / 2, v1 + 3.0)]), 2.0)
    z0 = SERVO_W[1] + 0.2
    body = _solid(bar, z0, z0 + STRAP_T)
    for u, v in STRAP_SCREWS:
        body = body.cut(P.cyl(u, v, P.SCREW_CLEAR / 2, z0 - 1, z0 + 5))
    return body


def servo_body():
    s = P.box(SERVO_U[0], SERVO_U[1], SERVO_V[0], SERVO_V[1], SERVO_W[0], SERVO_W[1])
    s = s.union(P.box(EAR_U[1] - 4.5, EAR_U[1] - 2.5, SERVO_V[0] - P.EAR_EACH, SERVO_V[1] + P.EAR_EACH, SERVO_W[0], SERVO_W[1]))
    return s.union(cq.Workplane('YZ', origin=(SERVO_FRONT, -PY, W_AXIS)).circle(3.0).extrude(HORN_DISC[0] - SERVO_FRONT + 0.01))


def rotate_finger(shape, deg):
    return shape.rotate((PX, -PY, 0), (PX, -PY, 1), deg)


def rotate_servo(shape, deg):
    return shape.rotate((0, -PY, W_AXIS), (1, -PY, W_AXIS), deg)
