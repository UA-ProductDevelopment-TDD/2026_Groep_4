"""Crab arm shoulder block v1: the dog-head servo (Petoi P1S) on the front tab of the yellow belly plate,
its shaft level and pointing forward (dog's nose direction), so the upper arm swings up/down in the cross plane
toward the crab's front (dog's left).

Frame = Petoi Bittle_BatteryTrack.stl (belly plate): x lateral (-x = dog's left = crab front), y up, z = body axis
(+z = dog's head). Plate 1.89..3.79 thick; front tab with a keyed round hole (r 5, 4 notches) at (0, 40.65), where
Petoi's neck clip snaps in.

Two printed parts clamp the tab:
  block  (top): servo cradle + a keyed boss down through the tab hole (cannot turn)
  clamp  (bottom): plate under the tab, 2 x M2.5 x 7 round head screws from below up into the boss
Servo: dropped in from the top, held by a strap (2 x M2.5 x 7) across its top end; ears rest on the cradle's front.
"""
import json
from pathlib import Path

import cadquery as cq
import numpy as np
import trimesh
from shapely.geometry import Point, Polygon

import p1s as S

HERE = Path(__file__).resolve().parent
PLATE_BOT, PLATE_TOP = 1.89, 3.79
HOLE_C = (0.0, 40.65)                 # (x, z)
FIT = 0.15

# M2.5 x 7 round head (as the claw)
M25_CLEAR, M25_PILOT = 2.8, 2.1
HEAD_D, HEAD_H = 5.6, 2.8

FLANGE_T = 2.5                        # block floor on the tab
CLAMP_T = 3.5                         # clamp under the tab
SCREWS = [(-3.0, 40.65), (3.0, 40.65)]
WALL = 2.2


def _tab_hole():
    """The tab hole (smallest over the plate's thickness: it narrows a little toward the top) and the plate outline."""
    b = trimesh.load(HERE / 'petoi' / 'Bittle_BatteryTrack.stl')
    hole, plate = None, None
    for y in np.linspace(PLATE_BOT + 0.05, PLATE_TOP - 0.05, 9):
        s = b.section(plane_origin=(0, y, 0), plane_normal=(0, 1, 0))
        p2, _ = s.to_2D(to_2D=np.array([[1, 0, 0, 0], [0, 0, 1, 0], [0, -1, 0, 0], [0, 0, 0, 1]]))
        for poly in p2.polygons_full:
            for h in poly.interiors:
                H = Polygon(h)
                if H.distance(Point(*HOLE_C)) < 1:
                    hole = H if hole is None else hole.intersection(H)
                    plate = plate or poly
    return hole, plate


HOLE, PLATE2D = _tab_hole()


def _xz(poly, y0, y1):
    """Extrude a 2-D (x, z) polygon from y0 up to y1."""
    pts = [(float(x), float(z)) for x, z in list(poly.exterior.coords)[:-1]]      # XZ workplane: local y = +z, normal -y
    return cq.Workplane('XZ', origin=(0, y0, 0)).polyline(pts).close().extrude(-(y1 - y0))


def _box(x0, x1, y0, y1, z0, z1):
    return cq.Workplane('XY').box(x1 - x0, y1 - y0, z1 - z0, centered=False).translate((x0, y0, z0))


def _ycyl(x, z, r, y0, y1):
    return cq.Workplane('XZ', origin=(x, y0, z)).circle(r).extrude(-(y1 - y0))


# --- servo placement: shaft level along +z; servo y (long side) -> down, so the shaft sits near the top end ------
EAR_BOTTOM = PLATE_TOP + FLANGE_T + 0.3              # the ears reach 4.2 mm past the servo's far end
SHAFT_Y = EAR_BOTTOM + S.EAR_Y[1]                    # shaft 22.3 above the ears' lower end
BAR_Z = 34.5                                         # the plate's cross bar + posts stand up to z 34.2: stay in front
FACE_Z = BAR_Z + WALL + 0.15 - S.Z[0] + 0.1          # servo output face (top face): back wall just clear of the bar
SHAFT = np.array([0.0, SHAFT_Y, FACE_Z])


def servo_loc():
    # servo frame: x -> x, y -> -y, z -> +z ; origin at the shaft on the top face
    return cq.Location(cq.Plane(origin=tuple(SHAFT), xDir=(1, 0, 0), normal=(0, 0, 1)).rotated((0, 0, 180)) if False else
                       cq.Plane(origin=tuple(SHAFT), xDir=(-1, 0, 0), normal=(0, 0, 1)))


def servo():
    return cq.Workplane().add(S.servo().val().moved(servo_loc()))


def horn():
    return cq.Workplane().add(S.arm().val().moved(servo_loc()))


# servo body in this frame
SX = (S.X[0] - FIT, S.X[1] + FIT)
SY = (SHAFT_Y - S.Y[1] - FIT, SHAFT_Y - S.Y[0] + FIT)     # bottom .. top
SZ = (FACE_Z + S.Z[0] - FIT, FACE_Z + FIT)
EAR_Z = (FACE_Z + S.EAR_Z[0] - FIT, FACE_Z + S.EAR_Z[1] + FIT)
EAR_Y = (SHAFT_Y - S.EAR_Y[1] - FIT, SHAFT_Y - S.EAR_Y[0] + FIT)
CRADLE_TOP = SY[1] - FIT - 0.3                       # walls stop just under the servo's top end; strap on top
CRADLE_FRONT = EAR_Z[0]                              # ears rest on the cradle's front face
STRAP_Z = FACE_Z - 8.5                               # between the cable stub (12.4..13.9 behind the face) and the ears
STRAP_W = 5.0
STRAP_SCREWS = [(SX[0] - WALL - 2.2, STRAP_Z), (SX[1] + WALL + 2.2, STRAP_Z)]


def block():
    """Top part: floor on the tab, keyed boss through the hole, servo cradle."""
    floor_poly = Point(*HOLE_C).buffer(9.5, quad_segs=32).union(
        Polygon([(SX[0] - WALL, SZ[0] - WALL), (SX[1] + WALL, SZ[0] - WALL),
                 (SX[1] + WALL, CRADLE_FRONT), (SX[0] - WALL, CRADLE_FRONT)]))
    floor_poly = floor_poly.intersection(Polygon([(-50, BAR_Z), (50, BAR_Z), (50, 200), (-50, 200)]))
    body = _xz(floor_poly, PLATE_TOP, PLATE_TOP + FLANGE_T)
    body = body.union(_xz(HOLE.buffer(-FIT, join_style=2), PLATE_BOT + 0.05, PLATE_TOP + 0.01))   # keyed boss
    # cradle: walls round the servo (back, both sides), up to under the servo top; screw bosses for the strap
    cradle = _box(SX[0] - WALL, SX[1] + WALL, PLATE_TOP, CRADLE_TOP, SZ[0] - WALL, CRADLE_FRONT)
    for x, z in STRAP_SCREWS:
        cradle = cradle.union(_ycyl(x, z, 3.0, PLATE_TOP, CRADLE_TOP))
        cradle = cradle.union(_box(x if x < 0 else SX[1], x if x > 0 else SX[0], PLATE_TOP, CRADLE_TOP, z - 3.0, z + 3.0))
    body = body.union(cradle)
    # servo room (drops in from the top), ears, cable out of the top end
    body = body.cut(_box(*SX, SY[0], 60, *SZ))
    body = body.cut(_box(SX[0], SX[1], EAR_Y[0], 60, EAR_Z[0], EAR_Z[1] + 5))
    for x, z in STRAP_SCREWS:
        body = body.cut(_ycyl(x, z, M25_PILOT / 2, CRADLE_TOP - 7.5, CRADLE_TOP + 1))
    for x, z in SCREWS:                                  # clamp screws come up into the boss and floor
        body = body.cut(_ycyl(x, z, M25_PILOT / 2, PLATE_BOT - 1, PLATE_TOP + FLANGE_T - 0.6))
    return body


def clamp():
    """Bottom part under the tab; two M2.5 x 7 from below, heads sunk in."""
    poly = Point(*HOLE_C).buffer(9.5, quad_segs=32).intersection(Polygon(PLATE2D.exterior).buffer(-0.3))   # stays under the tab
    body = _xz(poly, PLATE_BOT - CLAMP_T, PLATE_BOT)
    for x, z in SCREWS:
        body = body.cut(_ycyl(x, z, M25_CLEAR / 2, PLATE_BOT - CLAMP_T - 1, PLATE_BOT + 1))
        body = body.cut(_ycyl(x, z, HEAD_D / 2, PLATE_BOT - CLAMP_T - 1, PLATE_BOT - CLAMP_T + HEAD_H))
    return body


def strap():
    (x0, z), (x1, _) = STRAP_SCREWS
    y0 = SY[1] + 0.05                                     # rests on the servo's top end
    body = _box(x0 - 3.0, x1 + 3.0, y0, y0 + 2.5, z - STRAP_W / 2, z + STRAP_W / 2)
    body = body.union(_box(x0 - 3.0, SX[0] - 0.2, CRADLE_TOP + 0.05, y0 + 0.01, z - STRAP_W / 2, z + STRAP_W / 2))
    body = body.union(_box(SX[1] + 0.2, x1 + 3.0, CRADLE_TOP + 0.05, y0 + 0.01, z - STRAP_W / 2, z + STRAP_W / 2))
    for x, z in STRAP_SCREWS:
        body = body.cut(_ycyl(x, z, M25_CLEAR / 2, 0, 60))
    return body
