"""Crab arm v6: neck yoke (arm swing servo 0 + elbow servo 3) and where everything sits on the robot.

All three servos are Petoi P1S (p1s.py, measured from Petoi's own CAD model).

    servo 0  arm swing: the old head servo, in Bittle's neck (its arm stays in Bittle's neck piece)
    servo 3  elbow: plug it into servo slot 3 (Petoi's firmware lets slot 3 turn -120..120; slot 1 only -85..85)
    servo 2  pincer: in the claw (claw_v5.py)

The elbow sits at the crab's front-right corner (in front of the dog's left front leg), its shaft turned 20 degrees
from the crab's middle plane. Like a fiddler crab's big claw: walking, the claw is held up in front of that corner,
pointing forward and away from the body. To pick up, the arm swings 20 degrees toward the middle and the claw comes
down in front of the crab; to drop, it goes up over the top and opens above the shell behind the eyes.

Body frame (mm), as crab_parts.py: x = dog's right (crab's back), y = dog's head (crab's right), z = up.
"""
import math

import cadquery as cq
import numpy as np

import crab_parts as P
import p1s as S

NECK = np.array([0.277, 47.725, 11.839])          # arm swing servo: shaft axis on its top face (= simulator neck joint)
NECK_AXIS = np.array([0.0, 0.5, 0.866025])        # pointing up out of the body; the servo's output points down
ELBOW_PHI = 20.0                                  # elbow shaft turned this much from -y toward -x (0: claw in the middle plane)
ELBOW = np.array([-85.0, 40.0, 10.0])             # elbow servo top face centre
ELBOW_W = np.array([-math.sin(math.radians(ELBOW_PHI)), -math.cos(math.radians(ELBOW_PHI)), 0.0])   # shaft, toward the claw
ELBOW_H = np.cross(ELBOW_W, [0.0, 0.0, 1.0]) / np.linalg.norm(np.cross(ELBOW_W, [0.0, 0.0, 1.0]))     # level, in the claw's plane (forward)
ELBOW_ZERO_DEG = 60.0                             # forearm direction at servo 3 = 0: 60 degrees up from level-forward
ELBOW_SIGN = 1                                    # servo +: forearm goes up and over toward the back
FOREARM_F, FOREARM_KAP = 15.0, 40.0               # claw_v5 layout: back of the claw 15 mm from the elbow, claw turned 40 deg
WALL = 2.2


def unit(v):
    v = np.asarray(v, float)
    return v / np.linalg.norm(v)


def pan_servo_axes():
    """Arm swing servo frame in the body frame: z = output (down into the neck), y = long side (toward the elbow)."""
    z = -NECK_AXIS
    toward = np.array([-1.0, -0.09, 0.0])
    y = unit(toward - (toward @ NECK_AXIS) * NECK_AXIS)
    x = np.cross(y, z)
    return x, y, z


def elbow_servo_axes():
    """Elbow servo frame: z = output (toward the claw), y = long side (straight up: clear of the leg behind it)."""
    z = ELBOW_W
    y = np.array([0.0, 0.0, 1.0])
    x = np.cross(y, z)
    return x, y, z


def loc(origin, axes):
    x, y, z = axes
    return cq.Location(cq.Plane(origin=tuple(map(float, origin)), xDir=tuple(map(float, x)), normal=tuple(map(float, z))))


def place(shape, origin, axes):
    s = shape.val() if hasattr(shape, 'val') else shape
    return cq.Workplane().add(s.moved(loc(origin, axes)))


def forearm_axes(servo_deg=0.0):
    """Forearm frame (u, v, w) in the body frame for an elbow servo angle."""
    a = math.radians(ELBOW_ZERO_DEG + ELBOW_SIGN * servo_deg)
    u = math.cos(a) * ELBOW_H + math.sin(a) * np.array([0.0, 0.0, 1.0])
    w = ELBOW_W
    v = np.cross(w, u)
    return u, v, w


def forearm_to_body(shape, servo_deg=0.0):
    u, v, w = forearm_axes(servo_deg)
    s = shape.val() if hasattr(shape, 'val') else shape
    return cq.Workplane().add(s.moved(cq.Location(cq.Plane(origin=tuple(ELBOW), xDir=tuple(u), normal=tuple(w)))))


# ------------------------------------------------------------------------------------------------ yoke
def cradle(pocket_side, wall=WALL, ear_screws=True):
    """Servo holder in the servo frame: a rounded block around body and ears, open on one side (x), the pocket
    cut out. Returns (outer, cut)."""
    f = S.FIT
    x0, x1 = S.X[0] - f - wall, S.X[1] + f + wall
    outer = (cq.Workplane('XY').box(x1 - x0, S.EAR_Y[1] - S.EAR_Y[0] + 2 * wall, -S.Z[0] + wall, centered=False)
             .translate((x0, S.EAR_Y[0] - wall, S.Z[0] - wall)))
    outer = outer.edges('|X').fillet(3.0)
    # below the ears the block only needs to hug the body: trim the ear width there
    trim_lo = S.box(x0 - 1, x1 + 1, S.EAR_Y[0] - wall - 1, S.Y[0] - f - wall, S.Z[0] - wall - 1, S.EAR_Z[0] - 7.0)
    trim_hi = S.box(x0 - 1, x1 + 1, S.Y[1] + f + wall, S.EAR_Y[1] + wall + 1, S.Z[0] - wall - 1, S.EAR_Z[0] - 7.0)
    outer = outer.cut(trim_lo).cut(trim_hi)
    cut = S.pocket(open_to=40, cable_out=20, side=pocket_side)
    if ear_screws:
        cut = cut.union(S.ear_screw_holes(depth=6.0))
    return outer, cut


def sweep_tube(points, rx, ry):
    return P.sweep_tube(points, rx, ry)


YOKE_PATH = [(-84.0, 52.0, 26.0), (-72.0, 53.0, 36.0), (-52.0, 52.0, 37.0), (-30.0, 50.0, 34.0), (-12.0, 49.0, 29.0)]


def yoke():
    """PLA: holds the arm swing servo (in Bittle's neck) and the elbow servo, joined by a smooth arm."""
    pan_axes = pan_servo_axes()
    el_axes = elbow_servo_axes()
    po, pc = cradle(pocket_side=-1)                 # arm swing servo slides in from the front (+y side)
    eo, ec = cradle(pocket_side=-1)                 # elbow servo drops in from above
    body = place(po, NECK, pan_axes).union(place(eo, ELBOW, el_axes))
    body = body.union(sweep_tube(YOKE_PATH, 6.5, 4.5))
    for p_ in (YOKE_PATH[0], YOKE_PATH[-1]):
        body = body.union(cq.Workplane('XY').sphere(6.0).translate(p_))
    body = body.cut(place(pc, NECK, pan_axes)).cut(place(ec, ELBOW, el_axes))
    # keep clear of Bittle's neck piece and frame below the arm swing servo
    body = body.cut(S.box(-14, 14, 36, 64.8, -20, 14.8))
    # zip-tie slots (2.5 mm ties) through the arm for the elbow and pincer servo cables
    for k in (1, 3):
        a, b = np.array(YOKE_PATH[k - 1]), np.array(YOKE_PATH[k + 1])
        t = unit(b - a)
        slot = cq.Workplane('XY').box(3.4, 1.6, 30).val()
        body = body.cut(cq.Workplane().add(slot.moved(cq.Location(cq.Plane(origin=tuple(YOKE_PATH[k]), xDir=tuple(t), normal=(0, 0, 1))))))
    solids = sorted(body.val().Solids(), key=lambda s: s.Volume(), reverse=True)
    if len(solids) > 1:
        print(f'yoke: dropped {len(solids) - 1} loose piece(s) of {sum(s.Volume() for s in solids[1:]):.0f} mm3')
    return cq.Workplane().add(solids[0])


def pan_servo():
    return place(S.servo(), NECK, pan_servo_axes())


def elbow_servo():
    return place(S.servo(), ELBOW, elbow_servo_axes())


def elbow_arm():
    return place(S.arm(), ELBOW, elbow_servo_axes())
