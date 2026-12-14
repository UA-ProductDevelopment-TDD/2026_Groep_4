"""Crab claw v10: PLA fingers with a closed TPU 95A sock.

Same frame, servo, pinion, gear, pivot sleeve and cap as v9 (claw_v9.py / claw_v8.py). The TPU sock is now a closed
sleeve, open only at its root end, that slides over the PLA spine:

- the spine sits in its own cavity (top, bottom, back and front all TPU); a vent hole in the top at the far end of
  that cavity lets the air out while the sock slides on.
- in front of the spine: a thin TPU inner wall, the sealed hollow (air cushion), and the wavy gripping skin, which
  runs on around the round tip loop (skin only) to the back wall.
- one M2.5 round-head x 7 from the top through the sock into the spine pins it at the root.

Printed flat (bottom down): the top bridges over the spine cavity and the hollow.
Coordinates as claw_v5/v8: u along the claw, v across (moving finger at -v), w up. Finger layer w 5..17.
"""
import cadquery as cq
import numpy as np
from shapely.geometry import Point, Polygon
from shapely.ops import unary_union

import claw_v5 as C5
import claw_v8 as C8
import claw_v9 as C9
import crab_parts as P

PX, PY, W0, W1 = C8.PX, C8.PY, C8.W0, C8.W1
LINE_W = C9.LINE_W
TB = 1.2                      # sock top and bottom (6 layers of 0.2)
TB_SOFT = 0.8                 # 2-wall sock: top and bottom over the air cushion (4 layers)
INNER = 2 * LINE_W            # TPU wall between the spine and the air cushion
FIT = 0.1                     # cavity vs spine (sideways and up/down)
U_SOCK0 = C9.U_SOCK0          # sock's open end (clear of the gear)
SPINE_MIN = 2.6
PIN_FROM_ROOT = 3.5           # pin this far into the sock
VENT_R = 0.8
HEAD_R, HEAD_H = 5.4 / 2, 2.6

C9.configure(3)               # base finger shape: 3-wall skin and back wall


def spine_d():
    """Spine outline (u, d): from inside the root to near the tip, behind the inner wall and inside the back wall."""
    t = C8.SKIN_T
    u_be = C8.U_TIP - C8.TIP_FLEX
    us = np.linspace(U_SOCK0 - 1.5, u_be - t, 300)
    lo = np.array([C8.d_in(u) + INNER + FIT for u in us]) - FIT
    hi = np.array([C8.d_out(u) - t for u in us])
    ok = hi - lo >= SPINE_MIN
    n = int(np.argmin(ok)) if not ok.all() else len(us)
    us, lo, hi = us[:n], lo[:n], hi[:n]
    poly = Polygon(list(zip(us, lo)) + list(zip(us[::-1], hi[::-1])))
    r = (hi[-1] - lo[-1]) / 2
    return unary_union([poly, Point(us[-1], (hi[-1] + lo[-1]) / 2).buffer(r, quad_segs=16)])


def pin_d():
    u = U_SOCK0 + PIN_FROM_ROOT
    return u, (C8.d_in(u) + INNER + C8.d_out(u) - C8.SKIN_T) / 2


def vent_d():
    sp = spine_d()
    u_end = sp.bounds[2] - 2.0
    col = sp.intersection(C9._half(u_end - 0.05, u_end + 0.05))
    return u_end, col.centroid.y


def _ex(poly, z0, z1):
    return C5._solid(poly, z0, z1)


def sock(side, walls=3):
    """TPU 95A closed sock (print bottom down)."""
    f = C8.finger_2d().intersection(C9._half(U_SOCK0, 200))
    outline = Polygon(f.exterior)
    cavity = spine_d().buffer(FIT)
    band = f.difference(cavity)
    if walls > 3:                                     # thicker skin / tip loop, inward into the cushion
        band = unary_union([band, band.buffer((walls - 3) * LINE_W, join_style=1).intersection(outline).difference(cavity)])
    cushion = unary_union([Polygon(h) for g in getattr(band, 'geoms', [band]) for h in g.interiors])
    if walls < 3:                                     # thinner skin / tip loop: taken off on the cushion side;
        keep = cavity.buffer(INNER + 0.05)            # the inner wall and the back wall stay as they are
        band = band.difference(cushion.buffer((3 - walls) * LINE_W, join_style=1).difference(keep))
        cushion = unary_union([Polygon(h) for g in getattr(band, 'geoms', [band]) for h in g.interiors])
    m = lambda g: C9.mirror(g, side)                  # noqa: E731
    s = _ex(m(band), W0, W1)
    s = s.union(_ex(m(outline), W0, W0 + TB)).union(_ex(m(outline), W1 - TB, W1))
    if walls < 3:                                     # and thinner top and bottom over the cushion
        s = s.cut(_ex(m(cushion), W0 + TB_SOFT, W1 - TB_SOFT))
    s = s.cut(_ex(m(cavity.intersection(C9._half(U_SOCK0 - 5, 200))), W0 + TB - FIT, W1 - TB + FIT))
    u, d = pin_d()
    s = s.cut(P.cyl(u, side * d, C8.M25_CLEAR / 2, W1 - TB - 1, W1 + 1))
    vu, vd = vent_d()
    return s.cut(P.cyl(vu, side * vd, VENT_R, W1 - TB - 1, W1 + 1))


def _spine3d(side):
    s = _ex(C9.mirror(spine_d(), side), W0 + TB, W1 - TB)
    u, d = pin_d()
    return s.cut(P.cyl(u, side * d, C8.M25_PILOT / 2, W1 - TB - 6.5, W1))


def moving_finger_pla():
    C9._spine3d = _spine3d
    return C9.moving_finger_pla()


def fixed_finger_pla():
    C9._spine3d = _spine3d
    return C9.fixed_finger_pla()


def pin_head(side):
    u, d = pin_d()
    return P.cyl(u, side * d, HEAD_R, W1, W1 + HEAD_H)


frame, servo_pinion, servo_strap, cap = C8.frame, C8.servo_pinion, C8.servo_strap, C8.cap
pincer_servo, servo_arm, open_finger, mirror = C8.pincer_servo, C8.servo_arm, C8.open_finger, C9.mirror
