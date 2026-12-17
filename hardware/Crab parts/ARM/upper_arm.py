"""Upper arm v1: screws onto the shoulder servo's cross arm (shoulder_v3 mount) and holds the elbow P1S
at its far end, shaft pointing outward along the arm (elbow rolls the claw: level <-> straight down).
Body frame mm (x = dog's right, y = dog's head, z up), REST pose (arm level toward the crab's front = -x)."""
import numpy as np, cadquery as cq
import p1s as S
import shoulder_v3 as SH

SH_SHAFT = SH.SHAFT                          # (0, 63.65, 22.93), axis +y
FACE = 4.0                                   # inner face of the hub above the servo boss (shoulder servo frame z)
TOP = 13.0                                   # outer face (servo arm ring + centre screw head)
Y0, Y1 = SH_SHAFT[1] + FACE, SH_SHAFT[1] + TOP
ZC = SH_SHAFT[2]
HUB_R = 10.0
BEAM_H = 11.0
ELBOW_X = -80.0                              # elbow servo output face (shaft origin), body x
WALL = 2.2
FIT = 0.2
ELBOW = np.array([ELBOW_X, Y0 + S.X[1] + FIT + WALL, ZC])   # cradle flush with the inner face: prints flat on it


def sh_loc():
    return SH.servo_loc()


def el_loc():
    # elbow servo frame: z (shaft out) = -x body, y (long side) = +z body (servo body goes up), x = -y body
    return cq.Location(cq.Plane(origin=tuple(ELBOW), xDir=(0, -1, 0), normal=(-1, 0, 0)))


def box(x0, x1, y0, y1, z0, z1):
    return cq.Workplane('XY').box(x1 - x0, y1 - y0, z1 - z0, centered=False).translate((x0, y0, z0))


# elbow cradle in the elbow servo frame: ears sit ON its top face (z = ear bottom), 2 x M2 ear screws
CR_X = (S.X[0] - FIT - WALL, S.X[1] + FIT + WALL)
CR_Y = (S.EAR_Y[0], S.EAR_Y[1])
CR_Z = (S.Z[0] - FIT - WALL, S.EAR_Z[0])


def cradle_local():
    c = box(CR_X[0], CR_X[1], CR_Y[0], CR_Y[1], CR_Z[0], CR_Z[1])
    c = c.edges('|Z').fillet(2.0)
    return c


def cradle_cuts_local():
    f = FIT
    p = box(S.X[0] - f, S.X[1] + f, S.Y[0] - f, S.Y[1] + f, S.Z[0] - f, 5)              # servo drops in along its shaft
    p = p.union(box(S.CABLE_X[0] - 0.5, S.CABLE_X[1] + 0.5, CR_Y[0] - 1, S.Y[0] + 1,     # cable stub out of the shaft end
                    S.CABLE_Z[0] - 0.4, 5))
    return p.union(S.ear_screw_holes(depth=6.0))


def arm():
    # beam + hub, a plate in the x-z plane between y Y0..Y1
    beam_x1 = ELBOW_X - CR_Z[0] - 1.0         # reaches into the cradle's back
    hub = cq.Workplane('XZ', origin=(0, Y1, 0)).center(0, ZC).circle(HUB_R).extrude(Y1 - Y0)
    beam = box(beam_x1 - 0.0, 0, Y0, Y1, ZC - BEAM_H / 2, ZC + BEAM_H / 2)
    beam = box(ELBOW_X + 8, 0, Y0, Y1, ZC - BEAM_H / 2, ZC + BEAM_H / 2)
    body = hub.union(beam)
    body = body.union(cq.Workplane().add(cradle_local().val().moved(el_loc())))
    body = body.edges('|Y').fillet(1.5) if False else body
    # shoulder servo arm pocket + 2 screws beside it, from the servo side
    body = body.cut(cq.Workplane().add(S.arm_pocket(FACE, screw=True).val().moved(sh_loc())))
    body = body.cut(cq.Workplane().add(S.arm_screw_holes(FACE).val().moved(sh_loc())))
    body = body.cut(cq.Workplane().add(cradle_cuts_local().val().moved(el_loc())))
    return body


def elbow_servo():
    return cq.Workplane().add(S.servo().val().moved(el_loc()))


def elbow_horn():
    return cq.Workplane().add(S.arm().val().moved(el_loc()))


if __name__ == '__main__':
    a = arm()
    print('valid', a.val().isValid(), a.val().BoundingBox().xmin, a.val().BoundingBox().xmax,
          a.val().BoundingBox().ymin, a.val().BoundingBox().ymax, a.val().BoundingBox().zmin, a.val().BoundingBox().zmax)
