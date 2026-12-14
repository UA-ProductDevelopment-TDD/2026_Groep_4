"""Crab claw v2 for Bittle X: two soft Fin Ray fingers (Bambu TPU for AMS) on a PLA hand with its own pincer servo.

Three Petoi servos: the head servo swings the arm (servo 0), the elbow servo lifts it (servo 1), and a third servo in the
hand opens and closes the moving finger (servo 2; 0 closed, negative opens, as in Crab Studio).

The fingers are not solid: like a fish fin (Fin Ray effect) they are two thin walls joined by slanted ribs. Pressed by a
cigarette butt the finger bends around it instead of pushing it away, so it grips a butt lying across, along or
diagonal to the claw. The contact faces have small ridges, the tips are thin enough to slide under a butt on the floor.

Coordinates (mm), as crab_parts.py: u along the arm (elbow servo shaft at u = v = 0), v up in the claw's plane,
w outward from the elbow servo's top face. Every part here is built in these coordinates; build_claw_v2.py lays them flat
for printing and puts them in the simulator model.
"""
import math

import cadquery as cq
import numpy as np
from shapely.geometry import LineString, Point, Polygon
from shapely.ops import unary_union
from shapely import affinity

import crab_parts as P

# ------------------------------------------------------------------------------------------------ layout
PX = 46.0               # pincer servo shaft (moving finger pivot) along the arm
PY = 9.0                # fingers' pivots this far either side of the claw axis (moving below, fixed above)
REACH = 42.0            # pivot to finger tip
AXIS_DEG = math.degrees(math.atan2(PY - 0.3, REACH))   # fingers point slightly toward each other: tips meet
OPEN_DEG = 50           # servo 2 from 0 (closed) to -50 (open): about 36 mm between the tips
W0, W1 = 3.6, 15.6      # finger layer (12 mm thick: a butt along w is held too)
SERVO_TOP = W1 + P.BOSS_H + 0.1          # pincer servo top face (output side faces the fingers)
SERVO_BOTTOM = SERVO_TOP + P.SERVO_H
FLOOR0 = W1 + 0.5       # hand floor over the moving finger (the servo boss passes through it)
HAND_TOP = SERVO_BOTTOM + 0.4            # lid sits here
LID_T = 3.2
HAND_U = (20.5, 59.5)   # hand from the back wall to over the finger roots (servo with ears fits inside)
HAND_V = (-18.5, 17.5)
MOUTH_U = 37.0          # in the finger layer the hand is open from here on (moving finger swings freely)

# fingers (Fin Ray), TPU
TONGUE = (4.0, 13.0)    # PLA tongue along the finger axis (from the pivot) that the TPU finger snaps over
TONGUE_W = (4.2, 6.0)   # tongue width at its root / end: dovetail, the TPU stretches over it
ROOT = (3.0, 16.0)      # solid TPU root around the tongue
WALL = 0.9              # contact and outer walls (two lines of a 0.4 nozzle with a little overlap)
RIB = 0.8               # ribs
RIBS = (0.10, 0.27, 0.44, 0.61, 0.78)    # where the ribs leave the contact wall (share of the soft part)
RIB_LEAN = 3.0          # mm: the outer end of each rib is this much nearer the root (fin ray lean)
ROOT_WIDTH = 9.5        # finger depth (contact face to back) at the root of the soft part
TIP_WIDTH = 1.6
CONTACT_ROOT, CONTACT_TIP = 3.0, 0.15    # contact face offset from the finger axis (tips touch when closed)
RIDGE_R = 0.5           # grip ridges on the contact face
FIT = 0.15              # TPU slot clearance around the tongue


def _axis(side):
    """Pivot, unit axis and unit normal toward the other finger. side +1 = fixed (above), -1 = moving (below)."""
    pivot = np.array([PX, side * PY])
    a = math.radians(-side * AXIS_DEG)
    axis = np.array([math.cos(a), math.sin(a)])
    toward = np.array([axis[1], -axis[0]]) if side > 0 else np.array([-axis[1], axis[0]])
    return pivot, axis, toward


def _pt(side, s, n):
    pivot, axis, toward = _axis(side)
    return tuple(pivot + s * axis + n * toward)


def finger_shapes(side):
    """2-D shapes of one finger, closed: (tpu, tongue). n > 0 = the contact side (toward the other finger)."""
    s0, s1 = ROOT[1], REACH
    ts = np.linspace(0, 1, 60)

    def contact(t):
        return CONTACT_ROOT * (1 - t) + CONTACT_TIP * t + 0.6 * math.sin(math.pi * t) * (1 - t)

    def width(t):
        return TIP_WIDTH + (ROOT_WIDTH - TIP_WIDTH) * (1 - t ** 1.7)
    # outline: root block + soft part, contact edge then back along the (convex) outer edge
    c_edge = [_pt(side, s0 + (s1 - s0) * t, contact(t)) for t in ts]
    o_edge = [_pt(side, s0 + (s1 - s0) * t, contact(t) - width(t)) for t in ts[::-1]]
    soft = Polygon(c_edge + o_edge).buffer(0.6, quad_segs=12).buffer(-0.6, quad_segs=12)
    root = Polygon([_pt(side, ROOT[0], CONTACT_ROOT), _pt(side, s0 + 0.5, CONTACT_ROOT),
                    _pt(side, s0 + 0.5, CONTACT_ROOT - ROOT_WIDTH), _pt(side, ROOT[0], CONTACT_ROOT - ROOT_WIDTH)])
    root = root.buffer(1.2, quad_segs=12).buffer(-1.2, quad_segs=12)
    outline = unary_union([soft, root])
    # skeleton: walls, slanted ribs, solid tip
    walls = soft.difference(soft.buffer(-WALL, quad_segs=12))
    ribs = []
    for t in RIBS:
        s = s0 + (s1 - s0) * t
        ribs.append(LineString([_pt(side, s, contact(t)), _pt(side, s - RIB_LEAN, contact(t) - width(t) - 1)]).buffer(RIB / 2, cap_style=2))
    tip = Point(_pt(side, s1 - 1.6, contact(1) - TIP_WIDTH / 2)).buffer(2.2)
    ridges = [Point(_pt(side, s0 + (s1 - s0) * t, contact(t))).buffer(RIDGE_R, quad_segs=8) for t in np.arange(0.06, 0.96, 0.075)]
    tpu = unary_union([walls, root, unary_union(ribs).intersection(soft), tip.intersection(soft)] + ridges)
    # tongue (PLA) and the slot for it in the TPU root
    def dovetail(grow):
        a = TONGUE_W[0] / 2 + grow
        b = TONGUE_W[1] / 2 + grow
        return Polygon([_pt(side, TONGUE[0] - 2, -a), _pt(side, TONGUE[1] + grow, -b),
                        _pt(side, TONGUE[1] + grow, b), _pt(side, TONGUE[0] - 2, a)])
    # tongue centred on the root's middle line
    shift = (CONTACT_ROOT - ROOT_WIDTH / 2)
    pivot, axis, toward = _axis(side)
    move = toward * shift
    tongue = affinity.translate(dovetail(0), *move)
    slot = affinity.translate(dovetail(FIT), *move)
    tpu = tpu.difference(slot)
    return tpu, tongue


def _solid(poly, z0, z1):
    return P.poly_to_solid(poly, z0, z1, smooth=False, spacing=0.3)


def finger_tpu(side):
    """One TPU finger (closed position). A cross hole for an optional M2 screw goes through root and tongue."""
    tpu, _ = finger_shapes(side)
    body = _solid(tpu, W0, W1)
    return body.cut(_screw_across(side, P.SCREW_CLEAR))


def _screw_across(side, d):
    pivot, axis, toward = _axis(side)
    c = np.array(_pt(side, (TONGUE[0] + TONGUE[1]) / 2 + 1, CONTACT_ROOT - ROOT_WIDTH / 2))
    a = math.degrees(math.atan2(toward[1], toward[0]))
    cylinder = cq.Workplane('XY').cylinder(30, d / 2, direct=(math.cos(math.radians(a)), math.sin(math.radians(a)), 0))
    return cylinder.translate((c[0], c[1], (W0 + W1) / 2))


def moving_hub():
    """PLA hub on the pincer servo's arm, with the tongue for the moving finger (closed position)."""
    _, tongue = finger_shapes(-1)
    pivot = (PX, -PY)
    disc = Point(pivot).buffer(7.6, quad_segs=32)
    neck = LineString([pivot, _pt(-1, TONGUE[0] + 1, CONTACT_ROOT - ROOT_WIDTH / 2)]).buffer(3.4)
    plate = P.rounded(unary_union([disc, neck]), 1.0)
    hub = _solid(plate, W0 + 0.6, W1).union(_solid(tongue, W0 + 0.3, W1 - 0.3))
    # servo arm pocket in the top (servo side), screw from below with its head sunk in
    horn = (cq.Workplane('XY', origin=(PX, -PY, W1 - P.HORN_T)).circle(P.HORN_HUB_R + 0.15).extrude(P.HORN_T + 1)
            .union(cq.Workplane('XY').box(P.HORN_ARM_L + 0.2, P.HORN_ARM_W + 0.3, P.HORN_T + 1, centered=(False, True, False))
                   .rotate((0, 0, 0), (0, 0, 1), 180).translate((PX, -PY, W1 - P.HORN_T))))
    hub = hub.cut(horn).cut(P.cyl(PX, -PY, P.SCREW_CLEAR / 2, W0 - 1, W1 + 1))
    hub = hub.cut(P.cyl(PX, -PY, P.SCREW_HEAD / 2 + 0.2, W0 - 1, W1 - P.HORN_T - 1.6))
    return hub.cut(_screw_across(-1, P.SCREW_PILOT))


# the hand: a swollen crab-claw palm. Cross-sections along the arm: flat on the inner face (prints without supports
# on the outside), vertical lower sides, a rounded (superellipse) back. (u, half width, top) at each section.
HAND_SECTIONS = [(16.5, 8.0, 20.0), (20.0, 14.0, 34.0), (25.0, 18.0, 44.0), (33.0, 20.0, 48.5), (43.0, 19.8, 48.5),
                 (52.0, 18.5, 47.0), (57.5, 15.5, 40.0), (62.5, 10.5, 27.0), (64.5, 7.0, 21.0)]
HAND_VC = -1.0          # middle of the hand across (v)
HAND_E = 3.2            # squareness of the rounded back (2 = ellipse)


def _section(u, half, top, n=44):
    """One cross-section (v-w plane at u): straight sides from the inner face up to the shoulder, rounded top."""
    shoulder = min(24.0, top - 6.0)
    r = 2.5
    pts = [(HAND_VC + half - r + r * math.cos(t), W0 + r - r * math.sin(t)) for t in np.linspace(math.pi / 2, 0, 5)][::-1]
    pts = [(HAND_VC + half, W0 + r), (HAND_VC + half, shoulder)]
    for t in np.linspace(0, math.pi, n)[1:-1]:
        c, sn = math.cos(t), math.sin(t)
        pts.append((HAND_VC + half * np.sign(c) * abs(c) ** (2 / HAND_E), shoulder + (top - shoulder) * sn ** (2 / HAND_E)))
    pts += [(HAND_VC - half, shoulder), (HAND_VC - half, W0 + r)]
    for t in np.linspace(math.pi, 1.5 * math.pi, 5):          # rounded bottom corners
        pts.append((HAND_VC - half + r + r * math.cos(t), W0 + r + r * math.sin(t)))
    for t in np.linspace(1.5 * math.pi, 2 * math.pi, 5):
        pts.append((HAND_VC + half - r + r * math.cos(t), W0 + r + r * math.sin(t)))
    return [cq.Vector(u, v, w) for v, w in pts]


def _dome():
    wires = []
    for u, half, top in HAND_SECTIONS:
        pts = _section(u, half, top)
        wires.append(cq.Wire.makePolygon(pts + [pts[0]]))
    body = cq.Solid.makeLoft(wires, False)
    return cq.Workplane().add(body).union(P.box(-100, 200, -100, 100, W0 - 20, W0)).cut(P.box(-100, 200, -100, 100, W0 - 20, W0))


SERVO_U = (PX - (P.SERVO_L - P.SHAFT_FROM_END), PX + P.SHAFT_FROM_END)
SERVO_V = (-PY - P.SERVO_W / 2, -PY + P.SERVO_W / 2)


def servo_pocket():
    """Pincer servo, upside down (output toward the fingers), pushed in from the inner face (open there)."""
    f = P.FIT
    body = P.box(SERVO_U[0] - f, SERVO_U[1] + f, SERVO_V[0] - f, SERVO_V[1] + f, W0 - 5, SERVO_BOTTOM + f)
    ears = P.box(SERVO_U[0] - f - P.EAR_EACH, SERVO_U[1] + f + P.EAR_EACH, SERVO_V[0] - f, SERVO_V[1] + f,
                 W0 - 5, SERVO_TOP + P.EAR_DEPTH)
    # cable: leaves the servo's bottom at the far end, out through the back of the hand
    cable = P.box(10.0, SERVO_U[0] + 4, -PY - 3.2, -PY + 3.2, SERVO_BOTTOM - 6, SERVO_BOTTOM + 1.5)
    # two M2 pinch screws through the lower (-v) wall
    holes = None
    for u in (SERVO_U[0] + 5, SERVO_U[1] - 6):
        h = cq.Workplane('XZ', origin=(u, 0, SERVO_TOP + 12)).circle(P.SCREW_PILOT / 2).extrude(40)
        holes = h if holes is None else holes.union(h)
    return body.union(ears).union(cable).union(holes)


def hand():
    """PLA: elbow hub, forearm and the rounded hand around the pincer servo, with the fixed finger's tongue.
    Prints on its flat inner face (supports on the build plate for the mouth and the servo pocket)."""
    z_in = P.FOREARM_IN
    arm2d = P.rounded(unary_union([Point(0, 0).buffer(9.5, quad_segs=32),
                                   Polygon([(0, -8.0), (24.0, -11.5), (24.0, 10.5), (0, 8.0)])]), 2.0)
    body = _solid(arm2d, z_in, z_in + 7.0).union(P.cyl(0, 0, 8.6, z_in + 6.7, z_in + 8.5))
    body = body.union(_dome())
    # mouth: the moving finger and its hub swing here; both finger roots sit under the hood
    mouth = P.box(MOUTH_U, 200, -200, 3.2, W0 - 5, FLOOR0)
    mouth = mouth.union(P.box(PX + 3.5, 200, -200, 200, W0 - 5, FLOOR0))
    body = body.cut(mouth)
    fixed_tpu, tongue = finger_shapes(+1)
    seat = Polygon(fixed_tpu.exterior).buffer(0.3)                      # room for the fixed finger's TPU root
    body = body.cut(_solid(seat, W0 - 1, W1 + 0.3))
    body = body.union(_solid(tongue, W0 + 0.3, W1 - 0.3)).cut(_screw_across(+1, P.SCREW_PILOT))
    body = body.cut(servo_pocket())
    # elbow: servo arm pocket and screw (inner face), as in crab_parts.forearm_claw_local
    horn = (cq.Workplane('XY', origin=(0, 0, z_in - 1)).circle(P.HORN_HUB_R + 0.15).extrude(P.HORN_T + 1)
            .union(P.box(0, P.HORN_ARM_L + 0.2, -P.HORN_ARM_W / 2 - 0.15, P.HORN_ARM_W / 2 + 0.15, z_in - 1, z_in + P.HORN_T)))
    body = body.cut(horn).cut(P.cyl(0, 0, P.SCREW_CLEAR / 2, z_in - 1, z_in + 20))
    body = body.cut(P.cyl(0, 0, P.SCREW_HEAD / 2 + 0.2, z_in + P.HORN_T + 1.2, z_in + 20))
    body = body.cut(cq.Workplane('XY', origin=(0, 0, z_in + 7.5)).circle(7.6).circle(6.8).extrude(1))
    return body


def rotate_about_pivot(shape, deg):
    """Moving parts opened by deg (negative = open), about the pincer servo shaft."""
    return shape.rotate((PX, -PY, 0), (PX, -PY, 1), deg)


def servo_body():
    """The pincer servo (for checking and the simulator)."""
    x0, x1 = PX - (P.SERVO_L - P.SHAFT_FROM_END), PX + P.SHAFT_FROM_END
    s = P.box(x0, x1, -PY - P.SERVO_W / 2, -PY + P.SERVO_W / 2, SERVO_TOP, SERVO_BOTTOM)
    return s.union(P.cyl(PX, -PY, 3.0, W1 + 0.1, SERVO_TOP + 0.01))
