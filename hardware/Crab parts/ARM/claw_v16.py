"""Claw v16 (Milan 17 Dec): elbow spline socket on the jaws' centre line (v = 0) instead of 7.6 mm off it.
The socket sits in the corner between the claw servo, the pinion and the finger gear; the frame is filled in
around it (Milan: the gear teeth on that side are never in mesh). Pinion and finger gear keep 0.5 mm clearance
over the whole opening. Everything else as v15."""
import cadquery as cq
import claw_v15 as C
import claw_v12 as C12
import claw_v8 as C8
import claw_v5 as C5
import crab_parts as P
import p1s as S
import upper_arm as V1

AXIS_UV = (32.5, 0.0)
FACE = V1.FACE
BOSS_R = 2.61 + 1.6
GEAR_ROOM_R = 8.0 + 0.5
PIN_ROOM_R = 6.7 + 0.4


def frame():
    fr = C.frame()
    base = C12.BASE
    boss = P.cyl(AXIS_UV[0], AXIS_UV[1], BOSS_R, base, base + 4.4)
    boss = boss.cut(P.cyl(C8.PX, -C8.PY, GEAR_ROOM_R, base + 1.0, base + 10))
    pin = (cq.Workplane('YZ', origin=(30.6, -C8.PY, C12.W_AXIS)).circle(PIN_ROOM_R).extrude(36.7 - 30.6))
    boss = boss.cut(pin)
    boss = boss.cut(P.box(-50, C12.SERVO_FRONT + 0.3, -60, 60, -10, 40))       # claw servo stays clear
    fr = fr.union(boss)
    inv = cq.Location(cq.Vector(AXIS_UV[0], AXIS_UV[1], base - FACE), cq.Vector(0, 0, 1), 180)
    return fr.cut(cq.Workplane().add(S.spline_socket(FACE).val().moved(inv)))


if __name__ == '__main__':
    f = frame(); print('valid', f.val().isValid(), 'vol', round(f.val().Volume()), 'v15', round(C.frame().val().Volume()))
