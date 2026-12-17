"""Shoulder mount v4 = v3 (servo drops in from the top, ears in slots, front lip) + the factory self-tapping
screw through the LOWER ear: clearance through the front lip, pilot into the ear holder behind the ear.
That locks the servo: lip (forward), cradle (back, sides), screw (up). The upper ear can't take a screw: behind it
is the path the servo body drops through (front insertion fails too: the cable stub passes where that screw would be)."""
import numpy as np, cadquery as cq
import p1s as S
from shoulder_v3 import *          # noqa: F401,F403
import shoulder_v3 as V3

LOW_SLOT = S.EAR_SLOTS[1]          # servo y 20.25 -> the lower ear


def mount():
    body = V3.mount()
    z = SHAFT_Z - LOW_SLOT
    body = body.cut(cq.Workplane('XZ', origin=(0, EAR_Y[1] + LIP + 1, 0)).center(0, z).circle(1.2).extrude(LIP + 1.2))
    body = body.cut(cq.Workplane('XZ', origin=(0, EAR_Y[0] + 0.1, 0)).center(0, z).circle(0.85).extrude(6.0))
    return body


servo, clamp = V3.servo, V3.clamp

if __name__ == '__main__':
    m = mount(); print('valid', m.val().isValid())
