"""Crab claw v8: end-claw prototype, one Petoi P1S servo, both fingers TPU.

Layout of claw v5/v6 (claw_v5.py): the pincer servo lies flat in a PLA frame, its shaft toward the finger pivot, and a
12-tooth PLA bevel pinion on its cross arm turns a 15-tooth bevel gear that is printed onto the moving finger.

Both fingers (Bambu TPU for AMS, normal infill) are built the same way: a solid back from the root nearly to the tip,
and a wavy skin 2 walls thick (0.85 mm) on the gripping side with a hollow behind it. The skin runs on around the round
tip and joins the back there, so the tip is skin only and flexes where the fingers close. Closed, the fingers meet
along their whole length (crest to crest, GAP apart).

- moving finger: TPU + its bevel gear in one print, turns on a PLA sleeve of the frame; an M2.5 round-head screw and
  a small PLA cap on the sleeve hold it on.
- fixed finger: TPU, sits on the frame, 2 x M2.5 round-head (7 mm) from the frame's underside, heads sunk in.

Coordinates as claw_v5 (claw-unit frame): u along the claw (fingers toward +u), v across (moving finger at -v), w up from
the frame's flat underside. Finger layer w 5..17. Closed, the fingers meet on v = 0.
"""
import math

import cadquery as cq
import numpy as np
from shapely.geometry import LineString, Point, Polygon
from shapely.ops import unary_union

import claw_v5 as C5
import crab_parts as P
import p1s as S

# ------------------------------------------------------------------------------------------------ layout
PX, PY = C5.PX, C5.PY                 # moving finger pivot at (PX, -PY)
W0, W1 = C5.W0, C5.W1                 # finger layer
REACH = 42.0                          # pivot to tip along u
U_TIP = PX + REACH
OPEN_DEG = 45.0

# finger
GAP = 0.1                             # each finger's crests stop this far from v = 0 when closed
SKIN_T = 0.85                         # 2 walls (Bambu TPU line width ~0.42)
WAVE_A = 0.5                          # wave depth 2A (crests on the contact line)
WAVE_P = 4.6
TIP_R = 2.7                           # round tip: the skin loop
TIP_FLEX = 8.0                        # last part of the finger that is skin only
U_SKIN0 = PX + 3.0                    # gripping skin starts here (solid root before it)
ROOT_D = 15.0                         # finger back at the root (distance from v = 0)
POCKET = (2.2, 1.4)                   # hollow behind the gripping skin, root -> tip

# pivot: PLA sleeve of the frame, M2.5 screw into its top with a PLA cap that holds the finger down
SLEEVE_R = 2.75
BORE_R = 3.0
SLEEVE_TOP = W1 + 0.2
CAP_R, CAP_T = 4.6, 1.2
M25_PILOT = 2.1                       # M2.5 self-tapping (PLA and TPU)
M25_CLEAR = 2.9
HEAD_R, HEAD_H = 5.4 / 2, 2.7         # round head 5 x 2.5, sunk in
FIXED_SCREWS = [(28.5, 8.0), (36.0, 8.0)]

PIN_CLEAR_U = 36.8                    # bevel pinion (PLA) reaches u 36.2: TPU above the gear stays behind this


# ------------------------------------------------------------------------------------------------ 2D finger
def d_out(u):
    """Back of the finger (distance from v = 0), root -> tip; reaches the tip loop's outer side at U_TIP - TIP_R."""
    uc = U_TIP - TIP_R
    x = np.clip((u - PX) / (uc - PX), 0, 1)
    return GAP + 2 * TIP_R + (ROOT_D - GAP - 2 * TIP_R) * (1 - x ** 2.2)


def wave(u):
    u0, u1 = U_SKIN0, U_TIP - TIP_R
    if u <= u0 or u >= u1:
        return 0.0
    fade = min(1.0, (u - u0) / 2.5) * min(1.0, (u1 - u) / 4.0)
    return fade * WAVE_A * (1 - math.cos(2 * math.pi * (u - u0) / WAVE_P))


def pocket(u):
    x = np.clip((u - U_SKIN0) / (U_TIP - U_SKIN0), 0, 1)
    return POCKET[0] + (POCKET[1] - POCKET[0]) * x


def d_in(u):
    """Front face of the solid back (behind the hollow)."""
    return GAP + 2 * WAVE_A + SKIN_T + pocket(u)


def finger_2d():
    """The finger as (d along -v for the moving finger, u): solid root + back, wavy skin around the tip. Closed."""
    h = SKIN_T / 2
    uc = U_TIP - TIP_R
    u_be = U_TIP - TIP_FLEX                                       # back ends here
    us = np.linspace(PX, uc, 400)
    # solid back (rounded end)
    ub = us[us <= u_be]
    back = Polygon([(u, d_in(u)) for u in ub] + [(u, d_out(u)) for u in ub[::-1]])
    r_end = (d_out(u_be) - d_in(u_be)) / 2
    back = unary_union([back, Point(u_be, (d_out(u_be) + d_in(u_be)) / 2).buffer(r_end, quad_segs=16)])
    # root: solid from the pivot to where the skin starts
    ur = us[us <= U_SKIN0 + 0.6]
    root = Polygon([(ur[0], GAP + 0.6), (ur[-1], GAP)] + [(u, d_out(u)) for u in ur[::-1]])
    # skin centre line: gripping side (wavy) -> round tip -> back side, ending inside the back
    line = [(u, GAP + wave(u) + h) for u in us if u >= U_SKIN0 - 0.5]
    line += [(uc + (TIP_R - h) * math.sin(a), GAP + TIP_R - (TIP_R - h) * math.cos(a)) for a in np.linspace(0, math.pi, 40)[1:-1]]
    line += [(u, d_out(u) - h) for u in us[::-1] if u >= u_be - 2.0]
    skin = LineString(line).buffer(h, cap_style=2, join_style=1, quad_segs=8)
    return unary_union([root, back, skin]).buffer(0.25, join_style=1).buffer(-0.25, join_style=1)


def moving_2d():
    """Moving finger outline in (u, v), closed, without hub and gear."""
    from shapely import affinity
    return affinity.scale(finger_2d(), 1, -1, origin=(0, 0))


def fixed_2d():
    """Fixed finger outline in (u, v): the same finger mirrored to +v, with its root carried back over the frame."""
    f = finger_2d()
    base = Polygon([(24.4, 1.0), (PX - 2.0, 1.0), (PX - 1.0, GAP), (PX + 1.0, GAP), (PX + 1.0, ROOT_D),
                    (24.4, ROOT_D)])
    return unary_union([f, base]).buffer(0.8, join_style=1).buffer(-0.8, join_style=1)


# ------------------------------------------------------------------------------------------------ 3D parts
def _solid(poly, z0, z1):
    return C5._solid(poly, z0, z1)


def moving_finger():
    """TPU: moving finger + 15-tooth bevel gear + hub, one print (top face down, gear teeth up)."""
    gb = C5._G.BoundingBox()
    hub = Point(PX, -PY).buffer(6.0, quad_segs=32)
    body = _solid(unary_union([moving_2d(), hub]), W0, W1)
    body = body.union(_solid(hub, gb.zmax - 0.3, W1))
    # room for the turning pinion (its swept cylinder + 0.5), then the gear that meshes with it
    pb = C5._PIN.BoundingBox()
    sweep = cq.Workplane('YZ', origin=(pb.xmin - 1.0, -PY, C5.W_AXIS)).circle((pb.zmax - pb.zmin) / 2 + 0.5).extrude(pb.xmax - pb.xmin + 1.6)
    holder = cq.Workplane('YZ', origin=(C5.HOLDER_U[0] - 1.0, -PY, C5.W_AXIS)).circle(C5.HOLDER_R + 0.6).extrude(pb.xmin - C5.HOLDER_U[0] + 1.2)
    # the finger turns, the pinion does not: cut what the pinion (and its holder) sweeps through, seen from the finger,
    # over the whole opening (finger -OPEN -> pinion +OPEN relative to the finger) plus a margin
    room = sweep.union(holder)
    for a in np.arange(0, OPEN_DEG + 15.1, 2.5):
        body = body.cut(room.rotate((PX, -PY, 0), (PX, -PY, 1), a))
    body = body.cut(P.box(20, PIN_CLEAR_U, -25, 3, gb.zmax - 0.02, 40))
    body = body.union(cq.Workplane().add(C5._G))
    return body.cut(P.cyl(PX, -PY, BORE_R, -5, 40))


def fixed_finger():
    """TPU: fixed finger, 2 x M2.5 pilot holes from below."""
    body = _solid(fixed_2d(), W0, W1)
    for u, v in FIXED_SCREWS:
        body = body.cut(P.cyl(u, v, M25_PILOT / 2, W0 - 1, W0 + 6.0))
    return body


def cap():
    """PLA cap on the sleeve: holds the moving finger down (M2.5 x 7 through it into the sleeve)."""
    c = P.cyl(PX, -PY, CAP_R, SLEEVE_TOP, SLEEVE_TOP + CAP_T)
    return c.cut(P.cyl(PX, -PY, M25_CLEAR / 2, SLEEVE_TOP - 1, SLEEVE_TOP + 5))


TAB_U = (-11.0, 1.0)
TAB_W = (0.0, 4.0)
MOUNT_HOLES = [(-5.5, -9.0), (-5.5, 3.0)]


def frame():
    """PLA: claw_v5 frame (servo cradle, pinion room, pivot boss), new pivot sleeve, flat seat for the fixed TPU finger,
    mounting tab (2 x M3) at the back."""
    loc = C5.servo_loc()
    body = _solid(C5.unit_outline(), C5.FLOOR[0], C5.SERVO_W[1] + 0.2)
    seat = Polygon([(C5.SERVO_FRONT + C5.WALL - 1, 1.0), (PX + 1.5, 1.0), (PX + 1.5, 6.0), (PX - 3, ROOT_D + 1.5),
                    (C5.SERVO_FRONT + C5.WALL - 1, ROOT_D + 1.5)])
    seat = P.rounded(seat, 1.5)
    floor = unary_union([seat, Point(PX, -PY).buffer(5.5),
                         Polygon([(C5.SERVO_FRONT, -PY - 9.5), (PX, -PY - 5.5), (PX, 1.5), (C5.SERVO_FRONT, 1.5)])])
    body = body.union(_solid(P.rounded(floor, 1.0), C5.FLOOR[0], C5.FLOOR[1]))
    body = body.union(_solid(seat, C5.FLOOR[0], W0))                                   # fixed finger sits on w = W0
    body = body.union(P.cyl(PX, -PY, 4.0, C5.FLOOR[0], C5.BOSS_TOP))
    tab = P.rounded(Polygon([(TAB_U[0], C5.SERVO_V[0] - C5.WALL), (TAB_U[1] + 2, C5.SERVO_V[0] - C5.WALL),
                             (TAB_U[1] + 2, C5.SERVO_V[1] + C5.WALL), (TAB_U[0], C5.SERVO_V[1] + C5.WALL)]), 3.0)
    body = body.union(_solid(tab, *TAB_W))
    # room for the fixed finger, the pinion holder (swept), the gear and the moving finger
    body = body.cut(_solid(fixed_2d().buffer(0.3), W0, 40))
    body = body.cut(C5.unit_cuts())
    body = body.cut(P.cyl(PX, -PY, 9.0, C5.BOSS_TOP + 0.01, 40))
    body = body.cut(_solid(Polygon([(PX - 3, 0.6), (PX + 60, 0.6), (PX + 60, -80), (PX - 3, -80)]), C5.FLOOR[1] + 0.01, 40))
    for u, v in C5.STRAP_SCREWS:
        body = body.cut(P.cyl(u, v, P.SCREW_PILOT / 2, C5.STRAP_Z - 7.5, 40))
    # pivot boss + sleeve (after the cuts above, which clear the gear's room down to the floor), M2.5 pilot in its top
    body = body.union(P.cyl(PX, -PY, 4.0, C5.FLOOR[0], C5.BOSS_TOP))
    body = body.union(P.cyl(PX, -PY, SLEEVE_R, C5.BOSS_TOP - 0.01, SLEEVE_TOP))
    body = body.cut(P.cyl(PX, -PY, M25_PILOT / 2, SLEEVE_TOP - 6.5, SLEEVE_TOP + 1))
    # fixed finger screws from the underside, heads sunk in
    for u, v in FIXED_SCREWS:
        body = body.cut(P.cyl(u, v, HEAD_R, -1, HEAD_H)).cut(P.cyl(u, v, M25_CLEAR / 2, -1, W0 + 1))
    for u, v in MOUNT_HOLES:
        body = body.cut(P.cyl(u, v, 3.4 / 2, -1, 10))
    return body


def servo_pinion():
    return C5.servo_pinion_unit()


def servo_strap():
    return C5.strap_unit()


def pincer_servo():
    return C5.servo_unit()


def servo_arm():
    return C5.servo_arm_unit()


def open_finger(shape, deg):
    """Moving finger opened by deg (negative = open, toward -v)."""
    s = shape.val() if hasattr(shape, 'val') else shape
    return cq.Workplane().add(s.rotate((PX, -PY, 0), (PX, -PY, 1), deg))
