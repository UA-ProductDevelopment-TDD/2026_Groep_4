"""Arm v4: as v3 (elbow shaft straight into the claw), but the upper arm is one smooth swept tube from the shoulder
hub round the body side and down to the elbow cradle (organic, prints with supports), and the claw tip goes just into
the sand: sand surface ~9 mm above the feet points (discs sit on top), tip ~1.5 mm below it.
Motion: rest -> elbow turns the claw down (90) -> shoulder lowers to -18."""
import numpy as np, cadquery as cq
import p1s as S
import upper_arm as V1
import arm_v3 as A3

SHAFT, ZC, FACE, TOP, Y0, Y1 = A3.SHAFT, A3.ZC, A3.FACE, A3.TOP, A3.Y0, A3.Y1
GRAB, TILT, AXIS_UV, CLAW_TIP_U = A3.GRAB, A3.TILT, A3.AXIS_UV, A3.CLAW_TIP_U
FLOOR_Z = -97.6
SAND_Z = FLOOR_Z + 9.0
TIP_Z = SAND_Z - 1.5
E_GRAB = np.array([-81.0, -AXIS_UV[1], TIP_Z + (CLAW_TIP_U - AXIS_UV[0])])
E_REST = A3.rot_y(E_GRAB, -GRAB)
N_REST, X_REST = A3.N_REST, A3.X_REST
TUBE_R = 6.0
YM = (Y0 + Y1) / 2


def el_loc():
    return cq.Location(cq.Plane(origin=tuple(E_REST), xDir=tuple(X_REST), normal=tuple(N_REST)))


def to_body(local):
    return cq.Workplane().add(local.val().moved(el_loc()))


def el_pt(p):
    """elbow servo frame point -> body"""
    p = np.asarray(p, float)
    Y = np.cross(N_REST, X_REST)
    return E_REST + p[0] * X_REST + p[1] * Y + p[2] * N_REST


def path_pts():
    end = el_pt((0.0, 8.0, -14.0))            # inside the cradle, behind the servo's middle
    pre = el_pt((2.0, 24.0, -16.0))
    return [(-4.0, YM, ZC), (-40.0, YM, ZC + 1.0), (-68.0, YM - 6.0, ZC - 1.0), (-79.0, 44.0, 14.0),
            (-81.0, 30.0, 0.0), tuple(pre), tuple(end)]


def tube():
    pts = [cq.Vector(*p) for p in path_pts()]
    path = cq.Workplane().spline(pts, includeCurrent=False).val()
    t0 = (pts[1] - pts[0]).normalized()
    prof = cq.Workplane(cq.Plane(origin=pts[0], xDir=cq.Vector(0, 1, 0).cross(t0).normalized() if abs(t0.y) < .9 else cq.Vector(1, 0, 0), normal=t0)).circle(TUBE_R)
    return prof.sweep(cq.Workplane().add(path), isFrenet=False, transition='round')


def arm():
    hub = cq.Workplane('XZ', origin=(0, Y1, 0)).center(0, ZC).circle(10.0).extrude(Y1 - Y0)
    hub = hub.faces('<Y or >Y').edges().fillet(1.5)
    cr = V1.cradle_local().edges('not |Z').fillet(1.2)
    body = hub.union(tube()).union(to_body(cr))
    body = body.cut(cq.Workplane().add(S.arm_pocket(FACE, screw=True).val().moved(V1.sh_loc())))
    body = body.cut(cq.Workplane().add(S.arm_screw_holes(FACE).val().moved(V1.sh_loc())))
    body = body.cut(to_body(V1.cradle_cuts_local()))
    body = body.cut(to_body(V1.box(-60, 60, -60, 60, 0.2, 60)))
    return body


def claw_frame():
    return A3.claw_frame()


def elbow_servo():
    return to_body(S.servo())


def claw_parts():
    loc = A3.claw_loc_local()
    C = A3.C
    parts = {'claw_frame': claw_frame(), 'claw_servo': C.pincer_servo(), 'moving_finger': C.moving_finger_pla()}
    return {k: to_body(cq.Workplane().add(v.val().moved(loc))) for k, v in parts.items()}


if __name__ == '__main__':
    print('E_GRAB', E_GRAB.round(1), 'E_REST', E_REST.round(1))
    a = arm(); print('arm valid', a.val().isValid(), len(a.solids().vals()))
