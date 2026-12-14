"""Crab claw v7: end-claw prototype, one Petoi P1S servo, direct drive (no gears).

The moving finger (dactyl) sits straight on the servo's cross arm and turns about the servo shaft; the fixed finger is
bolted to the housing that holds the servo. Both fingers are TPU (Bambu TPU for AMS), solid, except for the gripping
face: a thin wavy skin, 2 walls wide (0.85 mm with a 0.4 nozzle), with a hollow pocket behind it, so the skin gives
around the cigarette butt (see the sketch: solid back, 2-layer wavy inner face).

Servo frame (mm), as in p1s.py: origin on the shaft at the servo's top face, z along the shaft (out), y along the
servo's long side, x across. Fingers point to -y and lie in z 12..24; the moving finger opens toward -x.

Parts
  claw7_housing      PLA/PETG  holds the servo (slides in from -x, 2 x M2 self-tapping through the ears), fixed
                               finger on its pedestal, tab with 2 x M3 holes at the back for mounting
  claw7_hub          PLA/PETG  on the servo's cross arm (2 x M2 x 8 beside the arm + centre screw), carries the dactyl
  claw7_fixed_tpu    TPU       fixed finger, 2 x M2.5 x 20 countersunk into the pedestal
  claw7_dactyl_tpu   TPU       moving finger, 2 x M2.5 x 20 countersunk into the hub
"""
import math
from pathlib import Path

import cadquery as cq
import numpy as np
from shapely.geometry import LineString, Point, Polygon, box as _box
from shapely.ops import unary_union

import p1s as S

# ------------------------------------------------------------------------------------------------ parameters
Z_J = (12.0, 24.0)          # both fingers: depth 12 mm along the shaft
X_C = 12.0                  # contact plane between the fingers (closed)
GAP = 0.3                   # each skin's crests stop this far from the contact plane when closed (0.6 total)
SKIN_T = 0.85               # 2 walls: Bambu TPU line width ~0.42
WAVE_A = 0.6                # wave: skin goes from the crest to 2*A deeper
WAVE_N = 5                  # number of waves along the grip
POCKET = 2.2                # hollow behind the skin (at the deepest trough it is POCKET, at a crest POCKET + 2A)
Y_ROOT, Y_TIP, Y_END = -14.0, -46.0, -50.0   # skin from Y_ROOT to Y_TIP, then the solid tip to Y_END
OPEN_DEG = 45.0             # moving finger open (servo turns the finger toward -x)

HUB_R = 10.3                # PLA hub on the cross arm (arm screws reach r 9.9)
HUB_Z = (3.9, Z_J[0])       # its inner face clears the servo boss (3.5)
PED_X0 = 12.6               # housing pedestal starts here (hub r 10.3: 2.3 clearance)

# screws
M25_CLEAR, M25_PILOT = 2.9, 2.15     # through the TPU / self-tapping into PLA
M25_CSK_D, M25_CSK_H = 5.0, 1.5      # countersunk head (90 deg, ~4.7 mm) + a little spare
M3_CLEAR = 3.4

FIXED_SCREWS = [(17.6, -5.0), (17.6, 15.0)]
DACTYL_SCREWS = [(4.4, -11.0), (4.6, -24.0)]


# ------------------------------------------------------------------------------------------------ helpers
def solid(poly, z0, z1):
    """Shapely polygon (or MultiPolygon) -> cadquery solid between z0 and z1."""
    polys = list(poly.geoms) if poly.geom_type == 'MultiPolygon' else [poly]
    out = None
    for p in polys:
        pts = [(float(x), float(y)) for x, y in list(p.exterior.coords)[:-1]]
        s = cq.Workplane('XY', origin=(0, 0, z0)).polyline(pts).close().extrude(z1 - z0)
        for hole in p.interiors:
            hp = [(float(x), float(y)) for x, y in list(hole.coords)[:-1]]
            s = s.cut(cq.Workplane('XY', origin=(0, 0, z0 - 1)).polyline(hp).close().extrude(z1 - z0 + 2))
        out = s if out is None else out.union(s)
    return out


def sbox(x0, x1, y0, y1):
    return _box(min(x0, x1), min(y0, y1), max(x0, x1), max(y0, y1))


def cyl(x, y, r, z0, z1):
    return cq.Workplane('XY', origin=(x, y, z0)).circle(r).extrude(z1 - z0)


def cbox(x0, x1, y0, y1, z0, z1):
    return S.box(x0, x1, y0, y1, z0, z1)


def rounded(poly, r):
    return poly.buffer(-r, join_style=1).buffer(r, join_style=1)


def wave(y):
    """Depth of the gripping surface behind its crest line (0 at the crests, 2A at the troughs)."""
    return WAVE_A * (1 - np.cos(2 * np.pi * WAVE_N * (y - Y_ROOT) / (Y_ROOT - Y_TIP)))


def skin(side):
    """The wavy skin as a 2D strip. side +1: fixed finger (grips toward -x), -1: dactyl (grips toward +x)."""
    ys = np.linspace(Y_ROOT + 0.4, Y_TIP - 0.4, 400)
    crest = X_C + side * GAP
    xc = crest + side * (wave(ys) + SKIN_T / 2)
    return LineString(list(zip(xc, ys))).buffer(SKIN_T / 2, cap_style=2, join_style=1)


def csk_screw(x, y, z_top, length=20.0, pilot_from=None):
    """Countersunk M2.5 from the top face z_top down: head cone, clearance in the TPU, pilot below pilot_from."""
    cut = cq.Solid.makeCone(M25_CSK_D / 2 + 0.01, M25_CLEAR / 2, (M25_CSK_D - M25_CLEAR) / 2,
                            cq.Vector(x, y, z_top), cq.Vector(0, 0, -1))
    c = cq.Workplane('XY').add(cut).union(cyl(x, y, M25_CSK_D / 2, z_top - 0.01, z_top + 5))
    c = c.union(cyl(x, y, M25_CLEAR / 2, z_top - (Z_J[1] - Z_J[0]) - 0.01, z_top))
    if pilot_from is not None:
        c = c.union(cyl(x, y, M25_PILOT / 2, z_top - length - 1.5, pilot_from + 0.01))
    return c


# ------------------------------------------------------------------------------------------------ 2D outlines
def arc(cx, cy, r, a0, a1, n=16):
    return [(cx + r * math.cos(math.radians(a)), cy + r * math.sin(math.radians(a))) for a in np.linspace(a0, a1, n)]


TIP_R = 5.0


def fixed_outline():
    xi = X_C + GAP                                               # gripping crest line
    core_in = xi + 2 * WAVE_A + SKIN_T + POCKET                  # back of the pocket
    xo_tip = 21.0
    outer = Polygon([(xi, 25.0), (22.5, 25.0), (22.5, Y_ROOT), (xo_tip, Y_END + TIP_R)]
                    + arc(xo_tip - TIP_R, Y_END + TIP_R, TIP_R, 0, -90) + [(xi, Y_END)])
    pocket = sbox(xi + 0.01, core_in, Y_TIP, Y_ROOT)
    return rounded(unary_union([outer.difference(pocket), skin(+1)]), 0.3)


def dactyl_outline():
    xi = X_C - GAP
    core_in = xi - 2 * WAVE_A - SKIN_T - POCKET
    xo_tip = 2.5
    finger = Polygon([(xi, -2.0), (xi, Y_END)] + arc(xo_tip + TIP_R, Y_END + TIP_R, TIP_R, -90, -180)
                     + [(0.6, Y_ROOT), (0.6, -2.0)])
    root = Point(0, 0).buffer(HUB_R - 0.3).intersection(sbox(-20, 20, -20, -2.0))
    pocket = sbox(core_in, xi - 0.01, Y_TIP, Y_ROOT)
    outer = unary_union([finger, root])
    return rounded(unary_union([outer.difference(pocket), skin(-1)]), 0.3)


# ------------------------------------------------------------------------------------------------ parts
def fixed_finger():
    f = solid(fixed_outline(), *Z_J)
    for x, y in FIXED_SCREWS:
        f = f.cut(csk_screw(x, y, Z_J[1]))
    return f


def dactyl():
    d = solid(dactyl_outline(), *Z_J)
    for x, y in DACTYL_SCREWS:
        d = d.cut(csk_screw(x, y, Z_J[1]))
    d = d.cut(cyl(0, 0, 2.6, Z_J[0] - 1, Z_J[1] + 1))        # reach the servo's centre screw
    return d


def hub():
    tongue = Polygon([(1.0, 0), (7.2, 0), (7.2, -24.0), (6.2, -27.5), (3.0, -27.5), (1.0, -24.0)])
    plan = unary_union([Point(0, 0).buffer(HUB_R), tongue.buffer(0.0)])
    h = solid(rounded(plan, 0.8), *HUB_Z)
    h = h.cut(S.arm_pocket(HUB_Z[0]))
    h = h.cut(S.arm_screw_holes(HUB_Z[0]))
    for x, y in DACTYL_SCREWS:
        h = h.cut(cyl(x, y, M25_PILOT / 2, HUB_Z[0] - 1, HUB_Z[1] + 1))
    return h


BLOCK = dict(x=(-8.4, 22.5), y=(-13.5, 25.0), z=(-22.0, 0.0))
TAB = dict(y=(25.0, 34.0), z=(-22.0, -17.0))
MOUNT_HOLES = [(1.0, 29.5), (15.0, 29.5)]


def housing():
    (x0, x1), (y0, y1), (z0, z1) = BLOCK['x'], BLOCK['y'], BLOCK['z']
    base = solid(rounded(sbox(x0, x1, y0, y1), 2.0), z0, z1)
    ped = solid(rounded(sbox(PED_X0, x1, y0, y1), 1.5).union(sbox(PED_X0 + 3, x1, y0 + 3, y1)), z1 - 1, Z_J[0])
    tab = solid(rounded(sbox(x0, x1, y1 - 3, TAB['y'][1]), 2.0), *TAB['z'])
    h = base.union(ped).union(tab)
    h = h.cut(S.pocket(open_to=40, cable_out=14, side=-1))
    for y in S.EAR_SLOTS:                                          # screwdriver to the ear screws
        h = h.cut(cyl(0, y, 2.3, S.EAR_Z[1] - 0.05, 1.0))
    h = h.cut(S.ear_screw_holes(depth=6.0))
    for x, y in FIXED_SCREWS:                                      # M2.5 pilots, 8 mm of thread in the PLA
        h = h.cut(cyl(x, y, M25_PILOT / 2, Z_J[0] - 9.5, Z_J[0] + 1))
    for x, y in MOUNT_HOLES:
        h = h.cut(cyl(x, y, M3_CLEAR / 2, TAB['z'][0] - 1, TAB['z'][1] + 1))
    return h


def rot(shape, deg):
    """Turn a moving part about the servo shaft (negative = open)."""
    return shape.rotate((0, 0, 0), (0, 0, 1), deg)


def moving(deg):
    return rot(hub().union(dactyl()), deg)
