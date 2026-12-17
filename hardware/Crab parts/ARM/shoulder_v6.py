"""Shoulder mount v6 (Milan's review of v5): servo slides in from the nose side; real ears 4.5 mm past the body
ends, 1.6 thick, 2 factory screws into solid blocks behind them; no cable stub (his P2S has none); roof one level;
back chamfered down over the plug = a tall boss for the M2.5 x 7 from below; clamp plate 1.5 mm."""
import numpy as np, cadquery as cq
import p1s as S
import shoulder_v3 as V3
import shoulder_v5 as V5
from shoulder_v3 import (box, SX, SZ, FIT, WALL, FLOOR_T, PLATE_TOP, PLATE_BOT, ARCH_Y, HOLE_Y, M25_PILOT, M25_CLEAR,
                         zcyl, servo, horn, LIP_Y)

EAR_L, EAR_T = 4.5, 1.6
EAR_Y = (V3.EAR_Y[0], V3.EAR_Y[0] + EAR_T + 2 * FIT)       # back face of the ears = holder front face
BODY_Z = (SZ[0] + FIT, SZ[1] - FIT)                          # servo body ends (bottom / top) 4.79 / 29.06
EAR_Z = (BODY_Z[0] - EAR_L - FIT, BODY_Z[1] + EAR_L + FIT)
SCREW_Z = (BODY_Z[1] + EAR_L - 2.0, BODY_Z[0] - EAR_L + 2.0)   # screw 2 mm in from each ear tip
FACE_T = 8.0
ROOF = 35.5                                                  # one level over everything
PILOT = 1.6
CONN = (11.0, 4.5)
CONN_Z = BODY_Z[1] - 4.5 + 0.5
CLAMP_T = 1.5
CHAMFER = 45.0                                               # back slope from the floor over the plug up to the back wall


def mount():
    body = V3.mount()
    x0, x1 = SX[0] - WALL, SX[1] + WALL
    floor_top = PLATE_TOP + FLOOR_T
    y_back = HOLE_Y - 5.8
    h = (ARCH_Y - y_back) * np.tan(np.radians(CHAMFER))
    wedge = (cq.Workplane('YZ', origin=(x0, 0, 0))
             .polyline([(y_back, PLATE_TOP), (ARCH_Y + 0.5, PLATE_TOP), (ARCH_Y + 0.5, floor_top + h), (y_back, floor_top)])
             .close().extrude(x1 - x0))
    body = body.union(wedge)
    body = body.union(box(x0, x1, ARCH_Y, EAR_Y[0], PLATE_TOP, ROOF))
    body = body.union(box(x0, x1, EAR_Y[0] - FACE_T, EAR_Y[0], -0.4, PLATE_TOP + 0.1))           # over the black lip
    body = body.union(box(x0, x1, LIP_Y + 0.3, EAR_Y[0], EAR_Z[0] - FLOOR_T, PLATE_TOP + 0.1))   # in front of it
    body = body.edges('|Y and >Z').fillet(2.0)
    # slide-in path: body silhouette and ears, swept forward; nothing in front of the ear face within the servo width
    body = body.cut(V5.body_sweep(servo_shown()))
    body = body.cut(box(SX[0], SX[1], EAR_Y[0], 120, EAR_Z[0], EAR_Z[1]))
    body = body.cut(box(SX[0], SX[1], EAR_Y[0], 120, EAR_Z[0] - FLOOR_T - 1, 80))
    # cable: out of the top-back corner, backward through the back for the connector
    body = body.cut(box(-CONN[0] / 2, CONN[0] / 2, ARCH_Y - 20, 52.0, CONN_Z, CONN_Z + CONN[1]).intersect(
        box(-20, 20, ARCH_Y - 20, ARCH_Y + 9, -50, 80)))
    for z in SCREW_Z:
        body = body.cut(cq.Workplane('XZ', origin=(0, EAR_Y[0] + 0.1, 0)).center(0, z).circle(PILOT / 2).extrude(6.5))
    # M2.5 x 7 from below: clamp 1.5 + plate 1.9 -> 3.6 mm into the boss; pilot 5 deep
    body = body.cut(zcyl(0, HOLE_Y, M25_PILOT / 2, PLATE_BOT - 1, PLATE_TOP + 5.0))
    return body


def clamp():
    x0, x1, y0, y1 = V3.CLAMP
    body = box(x0, x1, y0, y1, PLATE_BOT - CLAMP_T, PLATE_BOT - 0.05).edges('|Z').fillet(2.0)
    return body.cut(zcyl(0, HOLE_Y, M25_CLEAR / 2, PLATE_BOT - 5, PLATE_BOT + 1))


def servo_shown():
    """factory P1S model, cable stub removed and ears drawn 4.5 x 1.6 (Milan's P2S)"""
    s = servo().cut(box(-20, 20, V3.SY[0] - 5, EAR_Y[0] - 0.2, BODY_Z[1] + 0.05, 60))
    s = s.cut(box(-20, 20, EAR_Y[0] - 0.01, EAR_Y[1] + 0.5, -20, BODY_Z[0] - 0.05)).cut(box(-20, 20, EAR_Y[0] - 0.01, EAR_Y[1] + 0.5, BODY_Z[1] + 0.05, 60))
    e = box(S.X[0], S.X[1], EAR_Y[0] + FIT, EAR_Y[0] + FIT + EAR_T, BODY_Z[0] - EAR_L, BODY_Z[1] + EAR_L)
    for z in SCREW_Z:
        e = e.cut(cq.Workplane('XZ', origin=(0, EAR_Y[1] + 1, 0)).center(0, z).circle(1.1).extrude(5))
    return s.union(e)


if __name__ == '__main__':
    m = mount(); print('valid', m.val().isValid(), 'screws', np.round(SCREW_Z, 2), 'ears', np.round(EAR_Z, 2))
