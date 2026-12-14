"""Crab claw v9: end-claw prototype, PLA fingers with a TPU 95A sock.

Same frame, servo, pinion, pivot sleeve and cap as v8 (claw_v8.py). Each finger is now two parts:

- PLA finger: everything that has to be stiff. Moving finger: bevel gear + pivot hub + root + a long spine (the solid
  back of the v8 finger). Fixed finger: root on the frame (2 x M2.5 from below, heads sunk in) + the same spine.
- TPU 95A sock: slides over the spine from its tip like a sock. Back wall along the spine, round tip loop (skin only),
  and the wavy gripping skin with a hollow behind it against the spine's front face. At its open end a small floor
  runs under the spine; one M2.5 round-head x 7 from below through that floor into the spine pins it on.

The skin is SKIN_WALLS walls thick (3: 1.26 mm, 4: 1.68 mm).
Coordinates as claw_v5/v8 (claw-unit frame): u along the claw, v across (moving finger at -v), w up. Finger layer w 5..17.
"""
import math

import cadquery as cq
import numpy as np
from shapely import affinity
from shapely.geometry import Point, Polygon, box as _box
from shapely.ops import unary_union

import claw_v5 as C5
import claw_v8 as C8
import crab_parts as P

PX, PY, W0, W1 = C8.PX, C8.PY, C8.W0, C8.W1
LINE_W = 0.42
CAP = 1.6                      # sock floor under the spine (the spine starts CAP above the finger's underside)
CAP_L = 7.0                    # length of that floor
U_SOCK0 = PX + 9.0             # sock starts here (clear of the 15-tooth gear, r 8)
FIT = 0.1                      # sock inside vs spine
SPINE_MIN = 2.4                # spine ends where it gets thinner than this
PIN_HEAD_R, PIN_HEAD_H = 5.4 / 2, 2.6


def configure(walls):
    """Set the v8 finger shape for a skin of `walls` walls (the sock's walls)."""
    C8.SKIN_T = walls * LINE_W
    C8.U_SKIN0 = U_SOCK0 + 2.0
    C8.POCKET = (2.0, 1.3)
    C8.TIP_FLEX = 9.0
    return C8.SKIN_T


def _half(u0, u1):
    return _box(u0, -1, u1, 40)


def spine_d():
    """Spine outline in (u, d): from inside the root to near the tip, between the hollow and the sock's back wall."""
    t = C8.SKIN_T
    u_be = C8.U_TIP - C8.TIP_FLEX
    us = np.linspace(U_SOCK0 - 1.5, u_be - t, 300)
    lo = np.array([C8.d_in(u) for u in us])
    hi = np.array([C8.d_out(u) - t for u in us])
    ok = hi - lo >= SPINE_MIN
    n = int(np.argmin(ok)) if not ok.all() else len(us)
    us, lo, hi = us[:n], lo[:n], hi[:n]
    poly = Polygon(list(zip(us, lo)) + list(zip(us[::-1], hi[::-1])))
    r = (hi[-1] - lo[-1]) / 2
    return unary_union([poly, Point(us[-1], (hi[-1] + lo[-1]) / 2).buffer(r, quad_segs=16)])


def pin_d():
    sp = spine_d()
    u = U_SOCK0 + CAP_L / 2
    lo, hi = C8.d_in(u), C8.d_out(u) - C8.SKIN_T
    return u, (lo + hi) / 2


def mirror(g, side):
    """(u, d) -> (u, v): moving finger at -v (side -1), fixed at +v (side +1)."""
    return g if side > 0 else affinity.scale(g, 1, -1, origin=(0, 0))


def sock_2d(side, walls=3):
    """Sock outline. 3 walls = the base shape; more walls thicken the skin and tip loop inward (into the hollow), so
    every sock fits the same PLA spine and the fingers still meet at the same place."""
    f = C8.finger_2d().intersection(_half(U_SOCK0, 200))
    spine = spine_d().buffer(FIT)
    s = f.difference(spine)
    if walls > 3:
        outline = Polygon(f.exterior)
        s = unary_union([s, s.buffer((walls - 3) * LINE_W, join_style=1).intersection(outline).difference(spine)])
    return mirror(s, side)


def _ex(poly, z0, z1):
    return C5._solid(poly, z0, z1)


def sock(side, walls=3):
    """TPU 95A sock (print floor down)."""
    s = _ex(sock_2d(side, walls), W0, W1)
    floor = mirror(spine_d().buffer(FIT + 0.05).intersection(_half(U_SOCK0, U_SOCK0 + CAP_L)), side)
    s = s.union(_ex(floor, W0, W0 + CAP))
    u, d = pin_d()
    return s.cut(P.cyl(u, side * d, C8.M25_CLEAR / 2, W0 - 1, W0 + CAP + 1))


def _spine3d(side):
    s = _ex(mirror(spine_d(), side), W0 + CAP, W1)
    u, d = pin_d()
    return s.cut(P.cyl(u, side * d, C8.M25_PILOT / 2, W0, W0 + CAP + 6.0))


def moving_finger_pla():
    """PLA: bevel gear + hub + root + spine (print top face down, gear teeth up)."""
    gb = C5._G.BoundingBox()
    hub = Point(PX, -PY).buffer(6.0, quad_segs=32)
    root = mirror(C8.finger_2d().intersection(_half(0, U_SOCK0)), -1)
    body = _ex(unary_union([root, hub]), W0, W1).union(_ex(hub, gb.zmax - 0.3, W1)).union(_spine3d(-1))
    pb = C5._PIN.BoundingBox()
    sweep = cq.Workplane('YZ', origin=(pb.xmin - 1.0, -PY, C5.W_AXIS)).circle((pb.zmax - pb.zmin) / 2 + 0.5).extrude(pb.xmax - pb.xmin + 1.6)
    holder = cq.Workplane('YZ', origin=(C5.HOLDER_U[0] - 1.0, -PY, C5.W_AXIS)).circle(C5.HOLDER_R + 0.6).extrude(pb.xmin - C5.HOLDER_U[0] + 1.2)
    room = sweep.union(holder)
    for a in np.arange(0, C8.OPEN_DEG + 15.1, 2.5):
        body = body.cut(room.rotate((PX, -PY, 0), (PX, -PY, 1), a))
    body = body.cut(P.box(20, C8.PIN_CLEAR_U, -25, 3, gb.zmax - 0.02, 40))
    body = body.union(cq.Workplane().add(C5._G))
    return body.cut(P.cyl(PX, -PY, C8.BORE_R, -5, 40))


def fixed_finger_pla():
    """PLA: fixed finger root (on the frame, 2 x M2.5 from below) + spine."""
    root = C8.fixed_2d().intersection(_half(0, U_SOCK0))
    body = _ex(root, W0, W1).union(_spine3d(+1))
    for u, v in C8.FIXED_SCREWS:
        body = body.cut(P.cyl(u, v, C8.M25_PILOT / 2, W0 - 1, W0 + 6.0))
    return body


def pin_head(side):
    """The pin screw's head under the sock floor (for clearance checks)."""
    u, d = pin_d()
    return P.cyl(u, side * d, PIN_HEAD_R, W0 - PIN_HEAD_H, W0)


configure(3)                   # the PLA spine and the base sock: 3-wall shape

frame, servo_pinion, servo_strap, cap = C8.frame, C8.servo_pinion, C8.servo_strap, C8.cap
pincer_servo, servo_arm, open_finger = C8.pincer_servo, C8.servo_arm, C8.open_finger
