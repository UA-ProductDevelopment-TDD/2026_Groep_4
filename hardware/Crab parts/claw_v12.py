"""Crab claw v12 (pincer v6): as v11, slimmer and shorter.

- pinion level with the servo shaft: its front face is the spline's end (+0.2), the M2 head sits on it; the servo
  moves ~3 mm closer to the pivot.
- frame only as thick as the servo + a 2 mm base plate under it (no material below that).

v11 notes:
Crab claw v11 (pincer v5): compact end-claw, pinion straight on the servo spline, fixed finger part of the frame.

Fingers and socks as v10 (claw_v10.py): PLA finger with spine + closed TPU 95A sock. New here:

- servo pinion: the 12-tooth bevel pinion sits straight on the servo's output spline (Petoi's 25-tooth spline bore) and is held by the
  small M2 screw that comes with the Petoi servo (head 5 mm, thread 3.8 mm) in a counterbore in its front. No cross
  arm, no holder; the servo moves 4 mm closer to the pivot.
- frame: no mounting tab, the fixed finger (root + spine) is part of the frame print, no screws.
- cable: a slot open to the top at both ends of the servo (the P1S cable leaves at the shaft end, the P2S at the far
  end), at the cable's height, through the frame's side wall.

Servo modelled as the P1S (p1s.py); the P2S has the same body.
Coordinates as claw_v5..v10: u along the claw (fingers toward +u), v across (moving finger at -v), w up from the
frame's underside. Pivot of the moving finger at (PX, -PY), pinion axis at v = -PY, w = W_AXIS.
"""
import json
from pathlib import Path

import cadquery as cq
import numpy as np
from shapely.geometry import Point, Polygon, box as _box
from shapely.ops import unary_union

import claw_v5 as C5
import claw_v8 as C8
import claw_v9 as C9
import claw_v10 as C10
import crab_parts as P
import p1s as S

PX, PY, W0, W1 = C8.PX, C8.PY, C8.W0, C8.W1

# --- gear level with the finger's underside: the moving finger prints flat on its bottom, gear teeth up --------
_g0 = C5._G.BoundingBox().zmin
C5.W_AXIS = C5.W_AXIS + (W0 - _g0)            # pinion axis (and servo) raised so the gear's back sits at w = W0
C5._G, C5._PIN = C5._gears()
W_AXIS = C5.W_AXIS
BOSS_TOP = W0 - 0.4                           # pivot boss under the gear
PIVOT_CLEARANCE = 0.2                         # sleeve vs the moving finger's bore (on the diameter)
C8.BORE_R = C8.SLEEVE_R + PIVOT_CLEARANCE / 2
WALL = 2.0
FLOOR = 1.6
TOP = max(W1 + 0.4, W_AXIS - S.X[0] + 0.2)   # frame top (servo's top side + 0.2)
BASE_T = 2.0
BASE = W_AXIS - S.X[1] - 0.2 - BASE_T         # frame underside: 2 mm under the servo

# --- pinion straight on the spline ------------------------------------------------------------------------------
PB = C5._PIN.BoundingBox()         # 12-tooth pinion, u 32.70..36.21 (large end at the back)
SCREW_CLEAR_D = 2.3
HEAD_D, HEAD_H = 5.6, 1.7          # counterbore for the 5 mm M2 head
PROUD = 0.2                        # pinion front face this far beyond the spline end, so the screw head clamps it
GAP_BOSS = 0.1
SPLINE_TOP = S.SPLINE_TOP          # 7.5 above the servo's top face
SERVO_FRONT = PB.xmax - (SPLINE_TOP + PROUD)   # servo top face (u): pinion front = shaft end + PROUD
HUB_R = 4.6                        # pinion hub behind the teeth


def servo_loc():
    """Servo frame (p1s.py) -> claw unit frame: shaft along +u at (v -PY, w W_AXIS), servo x -> -w, y -> +v."""
    return cq.Location(cq.Plane(origin=(SERVO_FRONT, -PY, W_AXIS), xDir=(0, 0, -1), normal=(1, 0, 0)))


def _in_servo(shape):
    s = shape.val() if hasattr(shape, 'val') else shape
    return cq.Workplane().add(s.moved(servo_loc()))


SERVO_U = (SERVO_FRONT + S.Z[0], SERVO_FRONT)
SERVO_V = (-PY + S.Y[0], -PY + S.Y[1])
EAR_U = (SERVO_FRONT + S.EAR_Z[0], SERVO_FRONT + S.EAR_Z[1])
EAR_V = (-PY + S.EAR_Y[0], -PY + S.EAR_Y[1])


SPLINE = json.loads((Path(__file__).resolve().parent / 'p1s_spline_outline.json').read_text())
SPLINE_FIT = 0.05                  # the spline bore is Petoi's own (25 teeth, from their servo arm), grown by this


def spline_bore(fit=SPLINE_FIT):
    """25-tooth internal spline of Petoi's servo arm (tips r 2.25, roots r 2.62), grown by `fit`."""
    poly = Polygon(SPLINE).buffer(fit, join_style=2)
    return [(float(x), float(y)) for x, y in list(poly.exterior.coords)[:-1]]


def servo_pinion(fit=SPLINE_FIT):
    """PLA: 12-tooth bevel pinion + hub on the servo spline (Petoi's 25-tooth spline), M2 screw from the front."""
    z0 = S.BOSS_H + GAP_BOSS
    hub = cq.Workplane('XY', origin=(0, 0, z0)).circle(HUB_R).extrude(PB.xmin - SERVO_FRONT - z0 + 0.3)
    body = cq.Workplane().add(C5._PIN).union(_in_servo(hub))
    cut = cq.Workplane('XY', origin=(0, 0, z0 - 1)).polyline(spline_bore(fit)).close().extrude(SPLINE_TOP - z0 + 1)
    cut = cut.union(cq.Workplane('XY', origin=(0, 0, SPLINE_TOP - 0.1)).circle(SCREW_CLEAR_D / 2).extrude(5))
    return body.cut(_in_servo(cut))


def screw_head():
    """The M2 head on the pinion's front (turns with the pinion, round: a fixed room)."""
    return cq.Workplane('YZ', origin=(PB.xmax, -PY, W_AXIS)).circle(HEAD_D / 2).extrude(HEAD_H)


def pinion_room(extra=0.6):
    """What the turning pinion (and its hub) sweeps, + extra."""
    r = (PB.zmax - PB.zmin) / 2 + extra
    room = cq.Workplane('YZ', origin=(SERVO_FRONT + S.BOSS_H - 0.2, -PY, W_AXIS)).circle(r).extrude(PB.xmax - SERVO_FRONT - S.BOSS_H + 0.2 + extra)
    head = cq.Workplane('YZ', origin=(PB.xmax, -PY, W_AXIS)).circle(HEAD_D / 2 + 0.3).extrude(HEAD_H + 0.3)
    return room.union(head)


# --- strap over the servo (2 x M2 x 8, as v5) --------------------------------------------------------------------
STRAP_U = SERVO_FRONT - 9.0
STRAP_SCREWS = [(STRAP_U, SERVO_V[0] - 3.0), (STRAP_U, SERVO_V[1] + 3.0)]
STRAP_W, STRAP_T = 6.0, 1.6


def servo_strap():
    (u0, v0), (u1, v1) = STRAP_SCREWS
    bar = P.rounded(Polygon([(u0 - STRAP_W / 2, v0 - 3.0), (u0 + STRAP_W / 2, v0 - 3.0),
                             (u1 + STRAP_W / 2, v1 + 3.0), (u1 - STRAP_W / 2, v1 + 3.0)]), 2.0)
    body = C5._solid(bar, TOP, TOP + STRAP_T)
    for u, v in STRAP_SCREWS:
        body = body.cut(P.cyl(u, v, P.SCREW_CLEAR / 2, TOP - 1, TOP + 5))
    return body


# --- frame with the fixed finger ---------------------------------------------------------------------------------
CABLE_W = (W_AXIS - S.CABLE_X[1] - 0.6, W_AXIS - S.CABLE_X[0] + 0.6)          # cable height band (+fit)
CABLE_U = (SERVO_FRONT + S.CABLE_Z[0] - 0.5, SERVO_FRONT + S.CABLE_Z[1] + 0.5)


def frame_outline():
    cradle = _box(SERVO_U[0] - WALL, SERVO_V[0] - WALL, SERVO_FRONT, SERVO_V[1] + WALL)
    ears = _box(EAR_U[0] - WALL, EAR_V[0] - WALL, EAR_U[1] + WALL, EAR_V[1] + WALL)
    bosses = [Point(u, v).buffer(3.0) for u, v in STRAP_SCREWS]
    front = _box(SERVO_FRONT - 1, SERVO_V[0] - WALL, PX + 1.5, C8.ROOT_D + 1.0)
    return P.rounded(unary_union([cradle, ears, front] + bosses), 1.5)


def fixed_root_2d():
    """The fixed finger's PLA root (up to where the sock starts), carried back into the frame."""
    root = C8.fixed_2d().intersection(_box(0, -1, C10.U_SOCK0, 40))
    return root.union(_box(SERVO_FRONT, 1.0, PX + 1.5, C8.ROOT_D))


def frame():
    """PLA: servo cradle + fixed finger (root and spine) + pivot sleeve, one print, flat on its underside.
    Only as thick as the servo + a 2 mm base plate under it. Support only under the fixed finger's spine."""
    body = C5._solid(frame_outline(), BASE, TOP)
    body = body.union(C5._solid(fixed_root_2d(), BASE, W1))
    # base plate under the moving finger and the gear (up to just under the gear)
    plate = unary_union([Point(PX, -PY).buffer(11.0), _box(SERVO_FRONT - 1, -PY - 11.0, PX + 3.0, 0.6)])
    body = body.union(C5._solid(P.rounded(plate, 1.5), BASE, BOSS_TOP))
    # fixed finger: cut its top down to the finger layer beyond the servo, add the spine
    body = body.cut(C5._solid(_box(PX - 3.5, 0.6, 200, 40), W1, 40))
    body = body.union(C10._spine3d(+1))
    # room: servo (slides in from the top), pinion + screw head, gear, moving finger
    body = body.cut(_in_servo(S.pocket(open_to=40, cable_out=0.5, side=-1)))
    body = body.cut(pinion_room())
    r = (PB.zmax - PB.zmin) / 2 + 0.6                      # pinion room open to the top: servo drops straight in
    body = body.cut(P.box(SERVO_FRONT, PB.xmax + HEAD_H + 0.3, -PY - r, -PY + r, W_AXIS, 40))
    body = body.cut(P.box(SERVO_U[0] - WALL - 1, SERVO_U[0] + 0.5, SERVO_V[0] + 0.8, SERVO_V[1] - 0.8, BASE + BASE_T, 40))
    body = body.cut(P.cyl(PX, -PY, 9.0, BOSS_TOP + 0.01, 40))
    body = body.cut(C5._solid(Polygon([(PX - 3, 0.6), (PX + 60, 0.6), (PX + 60, -80), (PX - 3, -80)]), BOSS_TOP, 40))
    for v0, v1 in ((SERVO_V[0] - 10, SERVO_V[0] + 0.5), (SERVO_V[1] - 0.5, SERVO_V[1] + 10)):
        body = body.cut(P.box(*CABLE_U, v0, v1, CABLE_W[0], 40))
    for u, v in STRAP_SCREWS:
        body = body.cut(P.cyl(u, v, P.SCREW_PILOT / 2, TOP - 7.5, 40))
    # pivot sleeve on the base plate, M2.5 pilot for the cap screw
    body = body.union(P.cyl(PX, -PY, C8.SLEEVE_R, BOSS_TOP - 0.01, C8.SLEEVE_TOP))
    body = body.cut(P.cyl(PX, -PY, C8.M25_PILOT / 2, C8.SLEEVE_TOP - 6.5, C8.SLEEVE_TOP + 1))
    return body.cut(P.box(-50, 200, -80, 80, BASE - 20, BASE))


def moving_finger_pla():
    """PLA: bevel gear + hub + root + spine (as v10), with room for the pinion swept over the opening."""
    body = C10.moving_finger_pla()
    room = pinion_room(0.6)
    for a in np.arange(0, C8.OPEN_DEG + 15.1, 2.5):
        body = body.cut(room.rotate((PX, -PY, 0), (PX, -PY, 1), a))
    return body.union(cq.Workplane().add(C5._G)).cut(P.cyl(PX, -PY, C8.BORE_R, -5, 40))


def sock(side, walls=3):
    return C10.sock(side, walls)


def pincer_servo():
    return _in_servo(S.servo())


cap, open_finger, pin_head = C8.cap, C8.open_finger, C10.pin_head


def rotate_pinion(shape, finger_deg):
    """Pinion turned along with the finger (gears 12:15)."""
    return shape.rotate((0, -PY, W_AXIS), (1, -PY, W_AXIS), -finger_deg * 15 / 12)


# --- soft sock: grip-side edges rounded (the skin bends round into the top and bottom) ---------------------------
GRIP_R = 2.0                       # fillet radius on the grip side (top and bottom edges)
LAYER = 0.2


def _sock_regions(walls):
    """Sock 2-D regions in finger coords (u, d), as claw_v10.sock builds them: outline, band, cavity, cushion."""
    f = C8.finger_2d().intersection(C9._half(C10.U_SOCK0, 200))
    outline = Polygon(f.exterior)
    cavity = C10.spine_d().buffer(C10.FIT)
    band = f.difference(cavity)
    cushion = unary_union([Polygon(h) for g in getattr(band, 'geoms', [band]) for h in g.interiors])
    if walls < 3:
        keep = cavity.buffer(C10.INNER + 0.05)
        band = band.difference(cushion.buffer((3 - walls) * C10.LINE_W, join_style=1).difference(keep))
        cushion = unary_union([Polygon(h) for g in getattr(band, 'geoms', [band]) for h in g.interiors])
    return outline, band, cavity, cushion


def soft_sock(side, walls=2, r=GRIP_R):
    """TPU 95A sock with its grip-side top and bottom edges rounded (radius r). Built in 0.2 mm layers in the
    rounded zones (as it prints); the skin keeps its thickness round the bend (the cushion follows the curve)."""
    outline, band, cavity, cushion = _sock_regions(walls)
    t = walls * C10.LINE_W
    grip_out = _box(C10.U_SOCK0 - 1, -20, 200, 1.4).difference(outline)          # outside, on the grip side
    tb_soft = C10.TB_SOFT if walls < 3 else C10.TB
    z_cav = (W0 + C10.TB - C10.FIT, W1 - C10.TB + C10.FIT)
    z_cus = (W0 + tb_soft, W1 - tb_soft)
    m = lambda g: C9.mirror(g, side)                                               # noqa: E731

    def section(z, inset):
        s = outline
        if z_cav[0] < z < z_cav[1]:
            s = s.difference(cavity)
        cus = cushion
        if inset > 0:
            s = s.difference(grip_out.buffer(inset, join_style=1))
            cus = cushion.difference(grip_out.buffer(inset + t, join_style=1))
        if z_cus[0] < z < z_cus[1]:
            s = s.difference(cus)
        return s

    body = None
    zs = list(np.arange(W0, W0 + r - 1e-6, LAYER)) + [W0 + r] + list(np.arange(W1 - r, W1 - 1e-6, LAYER)) + [W1]
    edges = sorted(set(round(z, 4) for z in zs))
    for z0, z1 in zip(edges[:-1], edges[1:]):
        zc = (z0 + z1) / 2
        dz = min(zc - W0, W1 - zc)                                                # distance from the face
        inset = r - np.sqrt(max(r * r - (r - dz) ** 2, 0)) if dz < r else 0.0
        if dz >= r - 1e-6 and (z1 - z0) > LAYER + 1e-6:                          # the straight middle part
            inset = 0.0
        sl = C5._solid(m(section(zc, inset)), z0, z1)
        body = sl if body is None else body.union(sl)
    u, d = C10.pin_d()
    body = body.cut(P.cyl(u, side * d, C8.M25_CLEAR / 2, W1 - C10.TB - 1, W1 + 1))
    vu, vd = C10.vent_d()
    return body.cut(P.cyl(vu, side * vd, C10.VENT_R, W1 - C10.TB - 1, W1 + 1))
