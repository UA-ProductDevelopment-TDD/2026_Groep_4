"""Crab claw v15: as v14, but the servo only 1 mm back from v13 (Milan 16 Dec: v14 2 mm gave the moving finger too
much play). Everything else as v14:

Milan (15 Dec): the pivot is too close to the servo and its output shaft; they collide. Move it ~2 mm away.
The fingers, gear, pinion teeth and socks stay where they are; the servo (and everything that holds it: pocket,
strap, cable slots, cradle) moves 2 mm back (-u). The pinion gets a 2 mm longer hub so it still sits on the full
spline. Gear mesh is unchanged.
"""
import claw_v13 as C13
import claw_v12 as C12
import claw_v8 as C8
import crab_parts as P

SERVO_BACK = 1.0
S = C12.S

C12.SERVO_FRONT -= SERVO_BACK
SERVO_FRONT = C12.SERVO_FRONT
C13.SERVO_FRONT = SERVO_FRONT
C12.SERVO_U = (SERVO_FRONT + S.Z[0], SERVO_FRONT)
C12.EAR_U = (SERVO_FRONT + S.EAR_Z[0], SERVO_FRONT + S.EAR_Z[1])
C12.STRAP_U = SERVO_FRONT - 9.0
C12.STRAP_SCREWS = [(C12.STRAP_U, C12.SERVO_V[0] - 3.0), (C12.STRAP_U, C12.SERVO_V[1] + 3.0)]
C12.CABLE_U = (SERVO_FRONT + S.CABLE_Z[0] - 0.5, SERVO_FRONT + S.CABLE_Z[1] + 0.5)

PX, PY = C8.PX, C8.PY


def frame():
    body = C12.frame()
    body = body.cut(P.box(SERVO_FRONT, PX + 12, -60, -PY, C12.BOSS_TOP, 40))
    body = body.union(P.cyl(PX, -PY, C8.SLEEVE_R, C12.BOSS_TOP - 0.01, C8.SLEEVE_TOP))
    return body.cut(P.cyl(PX, -PY, C8.M25_PILOT / 2, C8.SLEEVE_TOP - 6.5, C8.SLEEVE_TOP + 1))


moving_finger_pla = C13.moving_finger_pla
servo_pinion, servo_strap, cap, pincer_servo = C12.servo_pinion, C12.servo_strap, C12.cap, C12.pincer_servo
open_finger, rotate_pinion, pin_head = C12.open_finger, C12.rotate_pinion, C12.pin_head


# --- TPU socks: smooth surfaces instead of 0.2 mm slices (same shape and fit) -----------------------------------
import sock_smooth as SS                     # noqa: E402


def sock(side, walls=2):
    s = SS.sock(side, walls)
    if side < 0:                             # the moving one is cut clear of its gear and hub (as v13)
        gb = C13.C5._G.BoundingBox()
        s = s.cut(P.cyl(PX, -PY, C13.GEAR_R + 0.5, C8.W0 - 1, gb.zmax + 0.4))
        s = s.cut(P.cyl(PX, -PY, 6.0 + 0.3, C8.W0 - 1, C8.W1 + 1))
    return s
