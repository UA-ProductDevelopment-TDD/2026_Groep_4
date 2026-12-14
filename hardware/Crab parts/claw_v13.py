"""Crab claw v13 (pincer v7): as v12, shorter, and without what is not needed.

- socks start 2.7 mm earlier (at the moving finger's hub), same length: fingers and claw 2.7 mm shorter.
  The moving sock has a cut-out underneath where the gear turns.
- no M2 screw on the pinion (it is pressed on the spline): no room for a screw head in the moving finger.
- frame: the side wall beside the pinion (moving finger side) is gone; the base plate stays.
"""
import numpy as np

import claw_v8 as C8
import claw_v9 as C9
import claw_v10 as C10

SOCK_EARLIER = 2.7
C9.U_SOCK0 -= SOCK_EARLIER
C10.U_SOCK0 = C9.U_SOCK0
C8.REACH -= SOCK_EARLIER
C8.U_TIP = C8.PX + C8.REACH
C9.configure(3)

import cadquery as cq                      # noqa: E402

import claw_v5 as C5                       # noqa: E402
import claw_v12 as C12                     # noqa: E402
import crab_parts as P                     # noqa: E402

PX, PY, W0, W1 = C8.PX, C8.PY, C8.W0, C8.W1
W_AXIS, PB, SERVO_FRONT = C12.W_AXIS, C12.PB, C12.SERVO_FRONT


def pinion_room(extra=0.6):
    """What the turning pinion sweeps (no screw head any more)."""
    r = (PB.zmax - PB.zmin) / 2 + extra
    return cq.Workplane('YZ', origin=(SERVO_FRONT + C12.S.BOSS_H - 0.2, -PY, W_AXIS)).circle(r).extrude(
        PB.xmax - SERVO_FRONT - C12.S.BOSS_H + 0.2 + extra)


C12.pinion_room = pinion_room


def frame():
    body = C12.frame()
    # no side wall beside the pinion on the moving finger's side (base plate stays)
    body = body.cut(P.box(SERVO_FRONT, PX + 12, -60, -PY, C12.BOSS_TOP, 40))
    # pivot sleeve back in full (the cut above went through its middle), M2.5 pilot for the cap screw
    body = body.union(P.cyl(PX, -PY, C8.SLEEVE_R, C12.BOSS_TOP - 0.01, C8.SLEEVE_TOP))
    return body.cut(P.cyl(PX, -PY, C8.M25_PILOT / 2, C8.SLEEVE_TOP - 6.5, C8.SLEEVE_TOP + 1))


def moving_finger_pla():
    return C12.moving_finger_pla()


GEAR_R = (C5._G.BoundingBox().xmax - C5._G.BoundingBox().xmin) / 2


def sock(side, walls=2):
    """Soft TPU sock (as v12). The moving one is cut clear of its gear and hub (they turn together)."""
    s = C12.soft_sock(side, walls)
    if side < 0:
        gb = C5._G.BoundingBox()
        s = s.cut(P.cyl(PX, -PY, GEAR_R + 0.5, W0 - 1, gb.zmax + 0.4))
        s = s.cut(P.cyl(PX, -PY, 6.0 + 0.3, W0 - 1, W1 + 1))
    return s


servo_pinion, servo_strap, cap, pincer_servo = C12.servo_pinion, C12.servo_strap, C12.cap, C12.pincer_servo
open_finger, rotate_pinion, pin_head = C12.open_finger, C12.rotate_pinion, C12.pin_head
