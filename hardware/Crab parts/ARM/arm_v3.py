"""Arm v3 (Milan): no forearm. The elbow servo's shaft + cross arm go straight into the claw's underside at the solid
block between the claw servo and the pivot. The claw only reaches ~38 mm past that axis, so the upper arm carries the
elbow lower: hub -> radial beam (in the hub plane, level at rest) -> run back along the body side -> drop leg down
between the legs -> elbow cradle (servo flat along y, shaft at the tail-side end, tilted so it is level at grab).
Body frame mm, REST pose."""
import numpy as np, cadquery as cq
import p1s as S
import shoulder_v3 as SH
import upper_arm as V1
import claw_v15 as C
import claw_v12 as C12

SHAFT = SH.SHAFT
ZC = SHAFT[2]
FACE, TOP = V1.FACE, V1.TOP
Y0, Y1 = SHAFT[1] + FACE, SHAFT[1] + TOP
GRAB = -18.0
TILT = -GRAB
AXIS_UV = (34.0, 7.6)                         # elbow axis in the claw (u, v)
CLAW_TIP_U = 71.6
GROUND_Z, TIP_CLEAR = -97.6, 3.0
E_GRAB = np.array([-81.0, -AXIS_UV[1], GROUND_Z + TIP_CLEAR + (CLAW_TIP_U - AXIS_UV[0])])
RUN_X = (-80.0, -72.0)
BEAM_H = 11.0
LEG_Y = 8.0                                    # drop leg thickness along y


def rot_y(p, deg, c=SHAFT):
    a = np.radians(deg)
    R = np.array([[np.cos(a), 0, np.sin(a)], [0, 1, 0], [-np.sin(a), 0, np.cos(a)]])
    return c + R @ (np.asarray(p) - c)


E_REST = rot_y(E_GRAB, -GRAB)
N_REST = np.array([-np.cos(np.radians(TILT)), 0, np.sin(np.radians(TILT))])
X_REST = np.array([np.sin(np.radians(TILT)), 0, np.cos(np.radians(TILT))])


def el_loc():
    return cq.Location(cq.Plane(origin=tuple(E_REST), xDir=tuple(X_REST), normal=tuple(N_REST)))


box = V1.box


def to_body(local):
    return cq.Workplane().add(local.val().moved(el_loc()))


def arm():
    hub = cq.Workplane('XZ', origin=(0, Y1, 0)).center(0, ZC).circle(10.0).extrude(Y1 - Y0)
    beam = box(RUN_X[0], 0, Y0, Y1, ZC - BEAM_H / 2, ZC + BEAM_H / 2)
    # cradle in the servo frame: servo long side along +y from the shaft; leg joins its +y end
    cr = V1.cradle_local()
    body = hub.union(beam).union(to_body(cr))
    # drop leg: from the run down to the cradle's back (servo frame z = CR_Z[0]), at the cradle's +y end
    ly1 = E_REST[1] + S.EAR_Y[1]
    ly0 = ly1 - LEG_Y
    back = np.array(E_REST) - N_REST * (-V1.CR_Z[0]) * 0.55          # a point on the cradle's back half
    leg_pts = [(RUN_X[0], ZC + BEAM_H / 2), (RUN_X[1], ZC + BEAM_H / 2),
               (back[0] + 8, back[2] - 2), (back[0] - 4, back[2] - 2)]
    leg = cq.Workplane('XZ', origin=(0, ly1, 0)).polyline(leg_pts).close().extrude(ly1 - ly0)
    run = box(RUN_X[0], RUN_X[1], ly0, Y1, ZC - BEAM_H / 2, ZC + BEAM_H / 2)
    body = body.union(run).union(leg)
    body = body.cut(cq.Workplane().add(S.arm_pocket(FACE, screw=True).val().moved(V1.sh_loc())))
    body = body.cut(cq.Workplane().add(S.arm_screw_holes(FACE).val().moved(V1.sh_loc())))
    body = body.cut(to_body(V1.cradle_cuts_local()))
    body = body.cut(to_body(V1.box(-60, 60, -60, 60, 0.2, 60)))        # nothing beyond the servo face
    return body


def claw_loc_local():
    """claw (u, v, w) -> elbow servo frame: turned 180 deg about the axis, underside on z = FACE"""
    return cq.Location(cq.Vector(AXIS_UV[0], AXIS_UV[1], FACE - C12.BASE), cq.Vector(0, 0, 1), 180)


def claw_frame():
    """claw v14 frame + a socket on the elbow servo's spline teeth from the underside (no white arm), stock M2 centre
    screw from the top"""
    fr = C.frame()
    inv = cq.Location(cq.Vector(AXIS_UV[0], AXIS_UV[1], C12.BASE - FACE), cq.Vector(0, 0, 1), 180)
    pocket = cq.Workplane().add(S.spline_socket(FACE).val().moved(inv))
    return fr.cut(pocket)


def elbow_servo():
    return to_body(S.servo())


def claw_parts():
    loc = claw_loc_local()
    parts = {'claw_frame': claw_frame(), 'claw_servo': C.pincer_servo(), 'moving_finger': C.moving_finger_pla()}
    return {k: to_body(cq.Workplane().add(v.val().moved(loc))) for k, v in parts.items()}


if __name__ == '__main__':
    print('E_GRAB', E_GRAB.round(1), 'E_REST', E_REST.round(1))
    a = arm(); print('arm valid', a.val().isValid())
    f = claw_frame(); print('frame valid', f.val().isValid())
