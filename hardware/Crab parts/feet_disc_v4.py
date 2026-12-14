"""Crab sand feet: disc v4 for the v3 legs. 30 mm across, 4 mm lower on the leg, and drafted so sand falls out.

The v3 legs stay as they are: same hinge hole, same screw (1 x M2.5 round head x 7 mm per foot, in from the
counterbored ear; it cuts its thread in the leg, both ears turn on it).

Changes from the v3 disc, after walking in the sand (sand got between the leg and the disc and jammed the hinge):
- the disc is 30 mm across (was 22) and 2 mm thick, its bottom edge rounded off so it slides over the sand;
- it sits 4 mm lower on the leg (the hinge stays where it is: the ears are 4 mm longer), so the point sticks out
  9 mm under it (was 13);
- drafted: the opening round the leg is 1.5 mm wide (each side) at the hinge and widens steadily all the way down,
  through the ears and through the disc itself, to 4 mm at the bottom of the disc. Sand that gets in falls out
  underneath, nothing narrows on its way down. The ears lean out with the draft (they keep their thickness);
- a 2.5 mm fillet all round the foot of each ear where it stands on the disc (the layers there would break);
- only a small ring round the screw hole (the boss, 6 mm across) still reaches to 0.3 mm from the leg, so the disc
  stays square on the leg and the 7 mm screw still reaches.

Shank frame (mm) as in feet_v3.py: x across the leg (leg faces x = 6.7 and 10.2 at the hinge), y in the leg's plane
(centre y = 6.08), z along the leg (knee z = 6.1, hinge z = 49.5, point z = 67.6; down = +z).
"""
from pathlib import Path

import cadquery as cq
import numpy as np
import trimesh
from shapely.geometry import Polygon

import feet_v3 as V3

HERE = Path(__file__).resolve().parent
Y0 = V3.Y0
PIVOT_Z = V3.PIVOT_Z                     # stays: the hole in the leg
WX0, WX1 = V3.WEB_X                      # the leg's faces at the hinge
DROP = 4.0                               # the disc sits this much lower than the v3 disc
DISC_D, DISC_T = 30.0, 2.0
DISC_BOTTOM = V3.DISC_BOTTOM + DROP
DISC_TOP = DISC_BOTTOM - DISC_T
PROTRUDE = V3.TIP_Z - DISC_BOTTOM
TOP_CHAMFER, BOTTOM_ROUND = .8, .6
GAP_PIVOT, GAP_BOTTOM = 1.5, 4.0         # opening round the leg, each side: at the hinge -> at the bottom of the disc
EAR_T = 2.5                              # ear thickness (x), all the way down
EAR_R = 5.0                              # ear round the hinge (2 mm of ear round the screw head)
EAR_HALF = 5.5                           # ear width each side of the hinge where it meets the disc (y)
ROOT_R = 2.5                             # fillet where the ears meet the disc (all round each ear)
BOSS_R, BOSS_GAP = 3.0, V3.GAP           # ring round the hole, and its gap to the leg (as the v3 disc)
HOLE = V3.HOLE_FREE                      # both ears turn freely on the screw
HEAD_D = V3.HEAD_D
HEAD_SEAT = V3.EAR_HEAD[0] + V3.HEAD_SINK  # x where the screw head sits (as before, so the 7 mm screw reaches)
SWING = 15.0                             # the leg's swing the opening is made for (each way), before the room round it


def gap(z):
    """Opening round the leg at height z (each side): GAP_PIVOT down to the hinge, then widening to GAP_BOTTOM."""
    return GAP_PIVOT + (GAP_BOTTOM - GAP_PIVOT) * float(np.clip((z - PIVOT_Z) / (DISC_BOTTOM - PIVOT_Z), 0, 1))


def prism_xz(points, y0, y1):
    """Polygon in (x, z), extruded along y."""
    m = trimesh.creation.extrude_polygon(Polygon(points), y1 - y0)       # polygon in (x, y'), along z'
    m.apply_transform(np.array([[1, 0, 0, 0], [0, 0, 1, y0], [0, 1, 0, 0], [0, 0, 0, 1]], float))
    return m


def prism_yz(points, x0, x1):
    """Polygon in (y, z), extruded along x."""
    m = trimesh.creation.extrude_polygon(Polygon(points), x1 - x0)
    m.apply_transform(np.array([[0, 0, 1, x0], [1, 0, 0, 0], [0, 1, 0, 0], [0, 0, 0, 1]], float))
    return m


def cyl_x(x0, x1, r, y=Y0, z=PIVOT_Z):
    c = trimesh.creation.cylinder(radius=r, height=x1 - x0, sections=96)
    c.apply_transform(trimesh.transformations.rotation_matrix(np.pi / 2, [0, 1, 0]))
    c.apply_translation([(x0 + x1) / 2, y, z])
    return c


def plate():
    cx = (WX0 + WX1) / 2
    s = (cq.Workplane('XY').workplane(offset=DISC_TOP).center(cx, Y0).circle(DISC_D / 2).extrude(DISC_T)
         .edges('<Z').chamfer(TOP_CHAMFER).edges('>Z').fillet(BOTTOM_ROUND))     # z down: '<Z' is the top
    v, f = s.val().tessellate(.01, .1)
    m = trimesh.Trimesh([(p.x, p.y, p.z) for p in v], f, process=True)
    m.merge_vertices()
    return m


def ear(side):
    """side -1: the screw-head ear (x below the leg), +1: the far ear. Its inner face follows the draft, its outer face
    leans out with it (same thickness)."""
    top = PIVOT_Z - EAR_R - .5
    zs = np.linspace(top, DISC_TOP + .4, 30)
    face = WX0 if side < 0 else WX1
    inner = [(face + side * gap(z), z) for z in zs]
    outer = [(x + side * EAR_T, z) for x, z in inner]
    outline = inner + outer[::-1]
    side_view = [(Y0 + EAR_R * np.cos(a), PIVOT_Z + EAR_R * np.sin(a)) for a in np.linspace(np.pi, 2 * np.pi, 33)]
    side_view += [(Y0 + EAR_HALF, DISC_TOP + .4), (Y0 - EAR_HALF, DISC_TOP + .4)]
    a = prism_xz(outline, Y0 - 20, Y0 + 20)
    b = prism_yz(side_view, min(p[0] for p in outline) - 1, max(p[0] for p in outline) + 1)
    return trimesh.boolean.intersection([a, b], engine='manifold')


def swept_leg_y(z_levels):
    """Where the leg (below the hinge) can be, in the disc's own frame, while the disc turns +-SWING: y range per z."""
    zs = np.linspace(PIVOT_Z, V3.TIP_Z, 300)
    pts = np.array([(y, z) for z in zs for y in np.linspace(V3.left_edge(z), V3.right_edge(z), 25)])
    lo = np.full(len(z_levels), np.inf)
    hi = np.full(len(z_levels), -np.inf)
    step = z_levels[1] - z_levels[0]
    for deg in np.linspace(-SWING, SWING, 31):
        a = np.radians(deg)
        dy, dz = pts[:, 0] - Y0, pts[:, 1] - PIVOT_Z
        y = Y0 + dy * np.cos(a) - dz * np.sin(a)
        z = PIVOT_Z + dy * np.sin(a) + dz * np.cos(a)
        for i, zl in enumerate(z_levels):                 # everything within a step of this level
            sel = np.abs(z - zl) <= step
            if sel.any():
                lo[i] = min(lo[i], y[sel].min())
                hi[i] = max(hi[i], y[sel].max())
    lo[~np.isfinite(lo)] = Y0
    hi[~np.isfinite(hi)] = Y0
    return lo, hi


def loft(rings):
    """Closed solid through a stack of rectangles (4 corners each, same order)."""
    V = np.array(rings, float).reshape(-1, 3)
    F = []
    n = len(rings)
    for i in range(n - 1):
        for j in range(4):
            a, b = i * 4 + j, i * 4 + (j + 1) % 4
            c, d = (i + 1) * 4 + (j + 1) % 4, (i + 1) * 4 + j
            F += [(a, b, c), (a, c, d)]
    F += [(0, 2, 1), (0, 3, 2)]
    k = (n - 1) * 4
    F += [(k, k + 1, k + 2), (k, k + 2, k + 3)]
    m = trimesh.Trimesh(V, F, process=True)
    trimesh.repair.fix_normals(m)
    return m


def opening():
    """The room round the leg: between the ears (inner faces exactly on the draft, also where the fillets are) and the
    hole through the disc, where x and y both widen with the draft down to the bottom."""
    z_levels = np.linspace(DISC_TOP - .5, DISC_BOTTOM + 1.0, 40)
    lo, hi = swept_leg_y(z_levels)
    hole = []
    for z, a, b in zip(z_levels, lo, hi):
        g = gap(z)
        hole.append([(WX0 - g, a - g, z), (WX1 + g, a - g, z), (WX1 + g, b + g, z), (WX0 - g, b + g, z)])
    w = EAR_HALF + ROOT_R + 2
    between = []
    for z in np.linspace(PIVOT_Z - EAR_R - 1, DISC_TOP - .3, 30):
        g = gap(z)
        between.append([(WX0 - g, Y0 - w, z), (WX1 + g, Y0 - w, z), (WX1 + g, Y0 + w, z), (WX0 - g, Y0 + w, z)])
    return trimesh.boolean.union([loft(hole), loft(between)], engine='manifold')


def root_fillet(e):
    """A fillet all round the foot of an ear, where it stands on the disc (radius ROOT_R, in 0.2 mm steps: one per
    print layer). The ears are printed upright on the disc: without it the layers at the foot break off easily."""
    steps = int(round(ROOT_R / .2))
    slabs = []
    for k in range(steps):
        h0, h1 = k * ROOT_R / steps, (k + 1) * ROOT_R / steps
        h = (h0 + h1) / 2
        grow = ROOT_R - np.sqrt(max(0., ROOT_R ** 2 - (ROOT_R - h) ** 2))       # quarter-circle profile
        z = DISC_TOP - h1
        sec = e.section(plane_origin=[0, 0, z], plane_normal=[0, 0, 1])
        if sec is None:
            continue
        poly = sec.to_planar(to_2D=np.eye(4))[0].polygons_full
        for pg in poly:
            pg = pg.buffer(grow, join_style=1)
            slab = trimesh.creation.extrude_polygon(pg, h1 - h0 + .02)      # along +z from z = 0
            slab.apply_translation([0, 0, z - .01])
            slabs.append(slab)
    return trimesh.boolean.union(slabs, engine='manifold')


def disc():
    ears = [ear(-1), ear(+1)]
    body = trimesh.boolean.union([plate()] + ears + [root_fillet(e) for e in ears], engine='manifold')
    body = trimesh.boolean.difference([body, opening()], engine='manifold')
    # bosses: a ring round the hole on each ear's inner face, to BOSS_GAP from the leg
    head_in, far_in = WX0 - GAP_PIVOT, WX1 + GAP_PIVOT
    bosses = [cyl_x(head_in - 1., WX0 - BOSS_GAP, BOSS_R), cyl_x(WX1 + BOSS_GAP, far_in + 1., BOSS_R)]
    body = trimesh.boolean.union([body] + bosses, engine='manifold')
    # the screw: free hole through both, counterbore for the head down to where it sat before
    head_out = head_in - EAR_T
    holes = [cyl_x(head_out - 1, WX1 + 10, HOLE / 2), cyl_x(head_out - 1, HEAD_SEAT, HEAD_D / 2)]
    return trimesh.boolean.difference([body] + holes, engine='manifold')


def swing_check(d, leg):
    """Overlap (mm^3) of disc and leg with the disc turned by each angle: 0 = free."""
    out = []
    for deg in (0, 10, 15, 20, 25, 30, 35, 40, 45):
        m = d.copy()
        m.apply_transform(trimesh.transformations.rotation_matrix(np.radians(deg), [1, 0, 0], [0, Y0, PIVOT_Z]))
        i = trimesh.boolean.intersection([m, leg], engine='manifold')
        out.append((deg, 0. if i.is_empty else round(float(i.volume), 2)))
    return out


def build(out=HERE / 'print'):
    out.mkdir(exist_ok=True)
    d = disc()
    d.export(out / 'feet4_disc.stl')
    p = d.copy()                                       # print: flat bottom on the bed, ears up
    p.apply_transform(trimesh.transformations.rotation_matrix(np.pi, [1, 0, 0]))
    p.apply_translation(-p.bounds[0])
    p.export(out / 'feet4_disc_print.stl')
    return d


if __name__ == '__main__':
    d = build()
    print('disc: watertight', d.is_watertight, 'volume', round(d.volume, 1), 'size', np.ptp(d.bounds, axis=0).round(2).tolist())
    print('point under the disc', round(PROTRUDE, 1), 'mm; opening', GAP_PIVOT, '->', GAP_BOTTOM, 'mm')
    print('free to turn (overlap mm3 by angle):', swing_check(d, V3.leg()))
