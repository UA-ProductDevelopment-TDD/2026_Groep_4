"""Arm v8: v7 (plate A 19 mm shorter, elbow 30 mm toward the nose) + elbow 18 mm higher
(claw tip ~30 mm above the feet at shoulder -18 in crab stance) + plate B as one straight strut
from the A joint to the servo pad (no zigzag)."""
import numpy as np
from shapely.geometry import LineString, Point, box as sbox
from shapely.ops import unary_union
import arm_v4 as A4
DX, DY, DZ = 29.0, 1.4, 28.5      # DY 1.4: claw jaws on the body centre line at grab (real shaft is +6.2 in y)
A4.E_REST += np.array([DX, DY, DZ])
A4.E_GRAB += np.array([DX, DY, DZ])
import arm_v6 as A
import p1s as S, crab_parts as P
assert A.E_REST is A4.E_REST


def b_2d():
    j = [A.to_servo(np.array([A.a_end_x(z), A.YM, z])) for z in (A.ZC - 6, A.ZC + 13)]
    jc = (j[0] + j[1]) / 2
    pad = P.rounded(sbox(-11.5, S.EAR_Y[0] - 3, 11.5, S.EAR_Y[1] + 3), 4.0)
    tab = Point(jc[0], jc[1]).buffer(12.0).union(sbox(jc[0] - 12, jc[1] - 12, jc[0] + 12, jc[1] + 5.5))
    strut = LineString([(jc[0], jc[1]), (4.0, 6.0)]).buffer(9.0, cap_style=1)
    shape = unary_union([pad, tab, strut])
    shape = shape.intersection(sbox(-100, -100, 100, A.to_servo(np.array([0, A.Y1, 0]))[1]))
    return P.rounded(shape, 2.5), jc


A.b_2d = b_2d
plate_a, plate_b, plate_b_local, elbow_servo = A.plate_a, A.plate_b, A.plate_b_local, A4.elbow_servo

if __name__ == '__main__':
    a, b = plate_a(), plate_b()
    print('A', a.val().isValid(), round(a.val().Volume()), 'B', b.val().isValid(), round(b.val().Volume()))
    print('E_REST', A4.E_REST.round(1), 'jc', b_2d()[1].round(1))

# Claw v16 (17 Dec): elbow socket on the jaws' centre line -> the claw hangs centred under the elbow servo.
import arm_v3 as A3, claw_v16 as C16
A3.AXIS_UV = C16.AXIS_UV
A3.claw_frame = C16.frame
