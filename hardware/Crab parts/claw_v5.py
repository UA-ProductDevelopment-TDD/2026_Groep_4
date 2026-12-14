"""Crab claw v5: built around the real Petoi P1S servo (p1s.py, from Petoi's own CAD model).

One printed frame = forearm + claw. The forearm hub sits on the elbow servo's cross arm (screwed like Bittle's legs);
from there the claw is angled (KAP degrees) like a crab's claw on its wrist. In the claw the pincer servo lies flat,
its shaft toward the finger pivot, and turns the moving finger through bevel gears (12 -> 15 teeth). TPU Fin Ray
fingers as before.

Coordinates (mm). Forearm frame: origin on the elbow servo shaft at the servo's top face, u along the forearm,
w along the elbow shaft (outward, away from the elbow servo), v = w x u. The claw unit is built in its own frame
(u' along the claw, origin at the back of the claw, same w) and placed at (F, 0) turned by KAP.
"""
import math

import cadquery as cq
import cq_gears
import numpy as np
from shapely.geometry import LineString, MultiPoint, Point, Polygon
from shapely.ops import unary_union
from shapely import affinity

import crab_parts as P
import claw_v2 as V2
import p1s as S

# ---------------------------------------------------------------------------------------------------- layout
F = 12.0                        # elbow shaft to the back of the claw unit, along the forearm
KAP = 45.0                      # claw turned this much from the forearm (positive: toward +v)
W_AXIS = 11.0                   # pincer servo shaft height (claw middle); the pinion's servo arm needs r 9 around it
FLOOR = (0.0, 1.6)
WALL = 2.2
PY = V2.PY                      # 9: moving finger pivot at v' = -PY, fixed finger at +PY
W0, W1 = W_AXIS - 6.0, W_AXIS + 6.0
HUB_DISC_R = 5.0
PAIR = cq_gears.BevelGearPair(module=1.0, gear_teeth=15, pinion_teeth=12, face_width=3.0, backlash=0.15, clearance=0.15)
GEAR_RATIO = 12 / 15
PIN_TO_PIVOT = 8.21             # finger pivot ahead of the pinion's back face (from the gear pair)
ARM_TOP = S.ARM_TOP_Z[1] + 0.5  # servo arm (and its screw head) end this far ahead of the pincer servo's top face
SERVO_FRONT = WALL + (S.Y[1] - S.Y[0]) * 0 + (S.Z[1] - S.Z[0]) + 0.0   # placeholder, set below
SERVO_FRONT = WALL + (S.Z[1] - S.Z[0])          # back wall, then the servo body (19.7) up to its top face
PINION_BACK = SERVO_FRONT + ARM_TOP
PX = PINION_BACK + PIN_TO_PIVOT


def _cfg():
    """claw_v2's finger code reads these module settings: set them for v5 every time (other claw versions change them)."""
    V2.PX, V2.W0, V2.W1 = PX, W0, W1
    V2.ROOT = (6.5, 16.5)          # TPU root starts clear of the finger hub (r 5 around the 6 mm sleeve)
    V2.TONGUE = (6.0, 14.0)


_cfg()
from claw_v2 import finger_shapes, _solid, _screw_across, _pt, CONTACT_ROOT, ROOT_WIDTH, TONGUE, OPEN_DEG  # noqa: E402

SERVO_U = (SERVO_FRONT + S.Z[0], SERVO_FRONT)
SERVO_V = (-PY + S.Y[0], -PY + S.Y[1])
SERVO_W = (W_AXIS + S.X[0], W_AXIS + S.X[1])
EAR_U = (SERVO_FRONT + S.EAR_Z[0], SERVO_FRONT + S.EAR_Z[1])
EAR_V = (-PY + S.EAR_Y[0], -PY + S.EAR_Y[1])
HOLDER_R = 8.6                  # pinion holder (cross arm inside), sweeps r HOLDER_R as it turns
HOLDER_U = (SERVO_FRONT + 3.8, PINION_BACK + 0.3)
# hinge: countersunk M3 from the underside (flush), PLA sleeve of the frame through the finger hub, washer + nut on top
BOLT_R = 3.4 / 2
SLEEVE_R = 2.75
HUB_BORE_R = SLEEVE_R + 0.25
SLEEVE_TOP = W1 + 0.2
CSK_R, CSK_H = 3.25, 1.9
BOSS_TOP = 3.2
# strap over the pincer servo, 2 x M2 x 8 into bosses beside it
STRAP_T, STRAP_W = 1.6, 6.0
STRAP_U = SERVO_FRONT - 9.0
STRAP_SCREWS = [(STRAP_U, SERVO_V[0] - 3.2), (STRAP_U, SERVO_V[1] + 3.2)]
STRAP_Z = SERVO_W[1] + 0.2
# forearm hub on the elbow servo's cross arm
HUB_R = 10.5
HUB_FACE = 3.9                  # inner face of the arm pocket (the servo's boss is 3.5 tall)
HUB_TOP = 13.0


def servo_loc():
    """Pincer servo frame -> claw-unit frame: shaft along +u', long side along +v', thin side along -w."""
    return cq.Location(cq.Plane(origin=(SERVO_FRONT, -PY, W_AXIS), xDir=(0, 0, -1), normal=(1, 0, 0)))


def to_forearm(shape):
    """Claw unit frame -> forearm frame."""
    s = shape.val() if hasattr(shape, 'val') else shape
    return cq.Workplane().add(s.rotate((0, 0, 0), (0, 0, 1), KAP).moved(cq.Location(cq.Vector(F, 0, 0))))


def unit_to_forearm_2d(p):
    a = math.radians(KAP)
    u, v = p
    return (F + u * math.cos(a) - v * math.sin(a), u * math.sin(a) + v * math.cos(a))


PIVOT = None                    # finger pivot in the forearm frame (set below)


def _gears():
    asm = PAIR.assemble()
    out = {}
    for ch in asm.children:
        sh = (ch.obj.val() if hasattr(ch.obj, 'val') else ch.obj).moved(ch.loc)
        out[ch.name] = sh.moved(cq.Location(cq.Vector(PX, -PY, W_AXIS - PAIR.gear.cone_h)))
    return out['gear'], out['pinion']


_G, _PIN = _gears()
PIVOT = unit_to_forearm_2d((PX, -PY))


def set_layout(f, kap):
    """Forearm length and claw angle (the arm version sets these)."""
    global F, KAP, PIVOT
    F, KAP = float(f), float(kap)
    PIVOT = unit_to_forearm_2d((PX, -PY))


# ----------------------------------------------------------------------------------------- claw unit parts
def finger_gear_hub_unit():
    _cfg()
    _, tongue = finger_shapes(-1)
    pivot = (PX, -PY)
    neck = LineString([pivot, _pt(-1, TONGUE[0] + 1, CONTACT_ROOT - ROOT_WIDTH / 2)]).buffer(3.3)
    hub2d = P.rounded(unary_union([Point(pivot).buffer(HUB_DISC_R, quad_segs=32), neck]), 0.8)
    gb = _G.BoundingBox()
    body = cq.Workplane().add(_G).union(_solid(hub2d, gb.zmax - 0.3, W1))
    body = body.union(_solid(tongue, W0 + 0.3, W1 - 0.3))
    pb = _PIN.BoundingBox()
    body = body.cut(P.box(pb.xmin - 5, pb.xmax + 0.5, -PY - 9, -PY + 9, gb.zmax - 0.31, W1 + 1)
                    .cut(P.cyl(PX, -PY, 30, -5, 40).cut(P.cyl(PX, -PY, HUB_DISC_R, -5, 40))))
    tpu, _ = finger_shapes(-1)
    body = body.cut(_solid(Polygon(tpu.exterior).buffer(0.3), W0 - 1, W1 + 0.3)).union(_solid(tongue, W0 + 0.3, W1 - 0.3))
    body = body.cut(P.cyl(PX, -PY, HUB_BORE_R, -5, 30))
    return body.cut(_screw_across(-1, P.SCREW_PILOT))


def servo_pinion_unit():
    """12-tooth bevel pinion with the holder for the pincer servo's cross arm (arm pressed in, centre screw)."""
    loc = servo_loc()
    holder = cq.Workplane('XY', origin=(0, 0, HOLDER_U[0] - SERVO_FRONT)).circle(HOLDER_R).extrude(HOLDER_U[1] - HOLDER_U[0])
    holder = holder.cut(S.arm_pocket(HOLDER_U[0] - SERVO_FRONT, screw=True))
    body = cq.Workplane().add(_PIN).union(cq.Workplane().add(holder.val().moved(loc)))
    screw = cq.Workplane('XY', origin=(0, 0, S.ARM_TOP_Z[1])).circle(2.3).extrude(30)       # driver through the pinion
    return body.cut(cq.Workplane().add(screw.val().moved(loc)))


def strap_unit():
    (u0, v0), (u1, v1) = STRAP_SCREWS
    bar = P.rounded(Polygon([(u0 - STRAP_W / 2, v0 - 3.0), (u0 + STRAP_W / 2, v0 - 3.0),
                             (u1 + STRAP_W / 2, v1 + 3.0), (u1 - STRAP_W / 2, v1 + 3.0)]), 2.0)
    body = _solid(bar, STRAP_Z, STRAP_Z + STRAP_T)
    for u, v in STRAP_SCREWS:
        body = body.cut(P.cyl(u, v, P.SCREW_CLEAR / 2, STRAP_Z - 1, STRAP_Z + 5))
    return body


def unit_outline():
    _cfg()
    """2-D outline of the claw unit's PLA frame (cradle, ears, fixed finger block, floor to the pivot)."""
    cr = Polygon([(0, SERVO_V[0] - WALL), (SERVO_FRONT + WALL, SERVO_V[0] - WALL),
                  (SERVO_FRONT + WALL, SERVO_V[1] + WALL), (0, SERVO_V[1] + WALL)])
    ears = Polygon([(EAR_U[0] - WALL, EAR_V[0] - WALL), (SERVO_FRONT + WALL, EAR_V[0] - WALL),
                    (SERVO_FRONT + WALL, EAR_V[1] + WALL), (EAR_U[0] - WALL, EAR_V[1] + WALL)])
    bosses = [Point(u, v).buffer(3.2) for u, v in STRAP_SCREWS]
    return P.rounded(unary_union([cr, ears] + bosses), 2.0)


def frame_unit():
    _cfg()
    fixed_tpu, tongue = finger_shapes(+1)
    body = _solid(unit_outline(), FLOOR[0], SERVO_W[1] + 0.2)
    block = Polygon([(SERVO_FRONT + WALL - 1, 3.2), (PX + 1.5, 3.2), _pt(+1, V2.ROOT[0] - 0.4, CONTACT_ROOT - 0.2),
                     _pt(+1, V2.ROOT[0] - 0.4, CONTACT_ROOT - ROOT_WIDTH + 0.2), (PX - 3, 17.5),
                     (SERVO_FRONT + WALL - 1, EAR_V[1] + WALL)])
    block = P.rounded(block, 1.5)
    floor = unary_union([block, Point(PX, -PY).buffer(5.5),
                         Polygon([(SERVO_FRONT, -PY - 9.5), (PX, -PY - 5.5), (PX, 3.5), (SERVO_FRONT, 3.5)])])
    body = body.union(_solid(P.rounded(floor, 1.0), FLOOR[0], FLOOR[1]))
    body = body.union(_solid(block, FLOOR[0], W1))
    body = body.union(P.cyl(PX, -PY, 4.0, FLOOR[0], BOSS_TOP))
    body = body.cut(_solid(Polygon(fixed_tpu.exterior).buffer(0.3), W0 - 1, W1 + 0.3))
    body = body.union(_solid(tongue, W0 + 0.3, W1 - 0.3)).cut(_screw_across(+1, P.SCREW_PILOT))
    # room for the pinion holder (swept), the finger gear, the moving finger
    loc = servo_loc()
    sweep = cq.Workplane('XY', origin=(0, 0, HOLDER_U[0] - SERVO_FRONT - 0.4)).circle(HOLDER_R + 0.6).extrude(PINION_BACK - HOLDER_U[0] + 4.2)
    body = body.cut(cq.Workplane().add(sweep.val().moved(loc)))
    body = body.cut(P.cyl(PX, -PY, 9.0, BOSS_TOP + 0.01, 40))
    body = body.cut(_solid(Polygon([(PX - 3, 2.6), (PX + 60, 2.6), (PX + 60, -80), (PX - 3, -80)]), FLOOR[1] + 0.01, 40))
    # servo pocket (slides in from the top), cable out of the shaft end toward -v'
    body = body.cut(cq.Workplane().add(S.pocket(open_to=40, cable_out=14, side=-1).val().moved(loc)))
    for u, v in STRAP_SCREWS:
        body = body.cut(P.cyl(u, v, P.SCREW_PILOT / 2, STRAP_Z - 7.5, 40))
    # hinge
    body = body.union(P.cyl(PX, -PY, SLEEVE_R, BOSS_TOP - 0.01, SLEEVE_TOP))
    body = body.cut(P.cyl(PX, -PY, BOLT_R, -5, 40))
    csk = (cq.Workplane('XY', origin=(PX, -PY, FLOOR[0] - 0.01)).circle(CSK_R).workplane(offset=CSK_H).circle(BOLT_R).loft())
    return body.cut(csk)


def servo_unit():
    return cq.Workplane().add(S.servo().val().moved(servo_loc()))


def servo_arm_unit():
    return cq.Workplane().add(S.arm().val().moved(servo_loc()))


# ------------------------------------------------------------------------------------------- forearm
def forearm():
    """Hub on the elbow servo's cross arm, joined smoothly to the back of the claw unit."""
    back = [unit_to_forearm_2d(p) for p in ((0, SERVO_V[0] - WALL + 2), (0, SERVO_V[1] + WALL - 2), (7, SERVO_V[0] - WALL + 1),
                                            (7, SERVO_V[1] + WALL - 1))]
    web = MultiPoint([*back]).convex_hull.union(Point(0, 0).buffer(HUB_R)).convex_hull
    web = P.rounded(web, 3.0)
    body = _solid(web, FLOOR[0], HUB_TOP)
    body = body.union(P.cyl(0, 0, HUB_R, FLOOR[0], HUB_TOP))
    body = body.cut(P.cyl(0, 0, S.BOSS_R + 0.5, -1, HUB_FACE))                      # elbow servo boss
    body = body.cut(S.arm_pocket(HUB_FACE, screw=True)).cut(S.arm_screw_holes(HUB_FACE))
    return body


def unit_cuts():
    """Everything that must stay empty in the claw unit (cut again after the forearm is joined on)."""
    loc = servo_loc()
    c = cq.Workplane().add(S.pocket(open_to=40, cable_out=14, side=-1).val().moved(loc))
    sweep = cq.Workplane('XY', origin=(0, 0, HOLDER_U[0] - SERVO_FRONT - 0.4)).circle(HOLDER_R + 0.6).extrude(PINION_BACK - HOLDER_U[0] + 4.2)
    return c.union(cq.Workplane().add(sweep.val().moved(loc)))


def frame():
    """PLA: forearm + claw unit frame, one print (flat on its inner face, w = 0)."""
    return forearm().union(to_forearm(frame_unit())).cut(to_forearm(unit_cuts()))


def finger_gear_hub():
    return to_forearm(finger_gear_hub_unit())


def servo_pinion():
    return to_forearm(servo_pinion_unit())


def servo_strap():
    return to_forearm(strap_unit())


def pincer_servo():
    return to_forearm(servo_unit())


def finger_tpu_unit(side):
    _cfg()
    return V2.finger_tpu(side)


def finger_tpu(side):
    return to_forearm(finger_tpu_unit(side))


def rotate_finger(shape, deg):
    s = shape.val() if hasattr(shape, 'val') else shape
    return cq.Workplane().add(s.rotate((PIVOT[0], PIVOT[1], 0), (PIVOT[0], PIVOT[1], 1), deg))


def pinion_axis():
    """Pinion axis (point, direction) in the forearm frame."""
    a = math.radians(KAP)
    p = unit_to_forearm_2d((0, -PY))
    return (p[0], p[1], W_AXIS), (math.cos(a), math.sin(a), 0)


def rotate_pinion(shape, deg):
    (x, y, z), (dx, dy, dz) = pinion_axis()
    s = shape.val() if hasattr(shape, 'val') else shape
    return cq.Workplane().add(s.rotate((x, y, z), (x + dx, y + dy, z + dz), deg))
