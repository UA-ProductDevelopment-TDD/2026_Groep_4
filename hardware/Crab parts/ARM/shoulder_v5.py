"""Shoulder mount v5 (Milan's mark-up of v4): the servo SLIDES IN from the nose side (along -y), back end first,
until both ears sit flat on the front face of the holder. 2 factory self-tapping screws go from the front through
the ears' U-slots into pilot holes behind them. Nothing in front of the ears (no lip). The holder closes over the
servo's top and fills in behind its slanted back (follows the motor's shape). Plug on the tab, leg on the rod and
the clamp plate are unchanged from v3."""
import numpy as np, cadquery as cq
from shapely.geometry import Polygon, box as sbox
from shapely.ops import unary_union
from shapely import affinity
import p1s as S
import shoulder_v3 as V3
from shoulder_v3 import (box, SX, SY, SZ, EAR_Y, EAR_Z, SHAFT_Z, FACE_Y, FIT, WALL, FLOOR_T, PLATE_TOP, ARCH_Y,
                         CABLE_Y, HOLE_Y, ROD, servo, horn, clamp)

ROOF = EAR_Z[1] + 0.6                 # top of the holder: level with the ears' upper tips
FACE_T = 8.0                          # solid screw block behind the ears
BOSS_TOP = 36.0                       # block over the upper ear stands higher: >= 3.5 mm solid round the upper screw
CONN = (11.0, 4.5)                    # connector hole through the back (connector ~10 x 3.5)
CONN_Z = 27.0
PILOT = 1.6
SCREW_YS = (-9.57, 20.6)              # screw centres in the ears' U-slots (servo frame y) -> body z 32.5 / 2.3
SCREW_Z = tuple(SHAFT_Z - y for y in SCREW_YS)
STUB_TOP = SHAFT_Z - (S.Y[0] - 2.0) + 0.15          # cable stub sticks 2 mm out of the servo's top end


def body_sweep(solid=None):
    """the servo body's side silhouette (y-z), swept forward (+y) = the path it takes sliding in"""
    from mesh_util import to_mesh
    m = to_mesh(servo() if solid is None else solid, 0.05)
    polys = []
    for x in np.linspace(S.X[0] + 0.3, S.X[1] - 0.3, 7):
        sec = m.section(plane_origin=(x, 0, 0), plane_normal=(1, 0, 0))
        for e in sec.discrete:
            p = Polygon(e[:, 1:3]).buffer(0)
            if p.area > 1:
                polys.append(p)
    sil = unary_union(polys).intersection(sbox(0, SZ[0] - 1, FACE_Y + 0.01, SZ[1] + 1)).buffer(FIT, join_style=2)
    sw = unary_union([affinity.translate(sil, d, 0) for d in np.arange(0, 70, 0.4)])
    sw = sw.buffer(0.05).buffer(-0.05)
    if sw.geom_type != 'Polygon':
        sw = max(sw.geoms, key=lambda g: g.area)
    pts = [(float(a), float(b)) for a, b in list(sw.exterior.coords)[:-1]]
    return cq.Workplane('YZ', origin=(SX[0], 0, 0)).polyline(pts).close().extrude(SX[1] - SX[0])


def mount():
    body = V3.mount()
    x0, x1 = SX[0] - WALL, SX[1] + WALL
    hug = box(x0, x1, ARCH_Y, EAR_Y[0], PLATE_TOP, ROOF)
    hug = hug.edges('|Y and >Z').fillet(2.0)
    body = body.union(hug)
    body = body.union(box(x0, x1, EAR_Y[0] - FACE_T, EAR_Y[0], EAR_Z[0] - FLOOR_T, PLATE_TOP + 0.1))
    body = body.union(box(x0, x1, EAR_Y[0] - FACE_T, EAR_Y[0], ROOF - 3, BOSS_TOP).edges('|Y and >Z').fillet(2.0))
    # slide-in path: body silhouette, ears, cable stub (everything forward of where each part sits)
    body = body.cut(body_sweep())
    body = body.cut(box(SX[0], SX[1], EAR_Y[0], 120, EAR_Z[0], EAR_Z[1]))
    body = body.cut(box(S.CABLE_X[0] - 0.45, S.CABLE_X[1] + 0.45, CABLE_Y[0], 120, SZ[1] - 1, STUB_TOP))
    # nothing left in front of the ear face within the servo's width (v3's lip)
    body = body.cut(box(SX[0], SX[1], EAR_Y[0], 120, EAR_Z[0] - FLOOR_T - 1, 80))
    # cable: leaves the top-back corner backward -> hole through the back for the connector to pass
    body = body.cut(box(-CONN[0] / 2, CONN[0] / 2, ARCH_Y - 5, CABLE_Y[1], CONN_Z, CONN_Z + CONN[1]))
    for z in SCREW_Z:
        body = body.cut(cq.Workplane('XZ', origin=(0, EAR_Y[0] + 0.1, 0)).center(0, z).circle(PILOT / 2).extrude(FACE_T - 1.0))
    return body


if __name__ == '__main__':
    m = mount(); print('valid', m.val().isValid(), 'screw z', np.round(SCREW_Z, 2), 'stub top', round(STUB_TOP, 2))
