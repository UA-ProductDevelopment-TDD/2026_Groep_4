"""Crab sand feet v2: the same feet as v1 (feet_v1.py), but each lower leg is one smooth part: the servo frame flows
into the pointed leg in continuous curves, with rounded edges all round, and no step between Petoi's shank and the
new leg.

The servo pocket is Petoi's own, exactly: the opening, the middle rib with the cable notch and the two M2 screw holes
for the servo's ears are cut with Petoi's lower leg itself (Bittle_shank.stl, PetoiCamp/NonCodeFiles), so the knee
servo fits exactly as in the original part (checked against the P1S model: the same press fit on the rib, nothing
else touches). Outside, the frame keeps Petoi's outline, which runs on into the leg; the leg gets thinner in a smooth
curve on its free face (the other face stays flat for the print bed), down to the hinge and the point.
The disc, the hinge (M2.5 x 7) and all sizes at the hinge and the point are the same as v1: v1 discs fit.

Shank frame (mm): x across the frame (6.7..14.7, print bed face x = 6.7; the servo's ears sit on the x = 14.7 face,
its horn faces +x), y in the leg's plane (servo centre line y = 6.08), z along the leg (knee shaft z = 6.1,
tip z = 59.6).
"""
from pathlib import Path

import numpy as np
import trimesh
import triangle

import feet_v1 as V1

HERE = Path(__file__).resolve().parent
Y0, TIP_Z, PIVOT_Z = V1.Y0, V1.TIP_Z, V1.PIVOT_Z
BAND = (6.7, 14.7)
WEB_X = V1.WEB_X
LEG_L, LEG_R = Y0 - V1.WEB_W / 2, Y0 + V1.WEB_W / 2      # leg edges at the hinge (y)
LEG_Z = 44.0                  # the leg has its hinge width from here down
TAPER_Z = PIVOT_Z + 2.5       # and narrows to the point from here (as v1)
BLEND = (22.0, LEG_Z)         # Petoi's frame outline turns into the leg between these heights
THIN = (28.0, 43.0)           # the free face comes down from 8 mm to 2.5 mm between these heights
EDGE_R = 0.8                  # rounded edges (as Petoi's)
Y_MIRROR = 6.105              # leg B = leg A mirrored about this plane: the P1S is a few hundredths of a mm wider on one side, so B
                              # holds the servo exactly like A (same press fit on the rib and the wall)
STEP = 0.25                   # outline point spacing, mm


def smooth(t):
    t = np.clip(t, 0, 1)
    return t * t * t * (t * (6 * t - 15) + 10)


def half_point(z):
    t = (z - TAPER_Z) / (TIP_Z - TAPER_Z)
    return (V1.WEB_W / 2) * (1 - t) ** 1.35 + .35 * t      # ends in a 0.7 mm wide rounded point


def right_edge(z):
    if z >= TAPER_Z:
        return Y0 + half_point(z)
    if z >= LEG_Z:
        return LEG_R
    frame = 15.5 if z <= 5.3 else 15.5 - (z - 5.3) * (15.5 - 13.0) / (29 - 5.3)       # Petoi's slanted side
    return frame + (LEG_R - frame) * smooth((z - BLEND[0]) / (BLEND[1] - BLEND[0]))


def left_edge(z):
    if z >= TAPER_Z:
        return Y0 - half_point(z)
    if z >= LEG_Z:
        return LEG_L
    return -1.5 + (LEG_L + 1.5) * smooth((z - BLEND[0]) / (BLEND[1] - BLEND[0]))


def free_face(z):
    """x of the free face (the bed face is x = 6.7)."""
    if z <= TAPER_Z:
        return BAND[1] + (WEB_X[1] - BAND[1]) * smooth((z - THIN[0]) / (THIN[1] - THIN[0]))
    return WEB_X[1] + (BAND[0] + 1.0 - WEB_X[1]) * (z - TAPER_Z) / (TIP_Z - TAPER_Z)


def outline():
    """Closed outline in (y, z), counter-clockwise seen from +x, evenly spaced, starting at the point."""
    zs = np.linspace(TIP_Z, 0, 800)
    right = [(right_edge(z), z) for z in zs]
    sec = trimesh.load(HERE / 'Bittle_shank.stl').section(plane_origin=[10.7, 0, 0], plane_normal=[1, 0, 0])
    o = np.array(max(sec.discrete, key=lambda e: np.ptp(np.array(e)[:, 2])))[:, 1:]   # Petoi's frame bottom
    bottom = o[o[:, 1] < -.02]
    bottom = [tuple(p) for p in bottom[np.argsort(-bottom[:, 0])]]
    left = [(left_edge(z), z) for z in zs[::-1]]
    pts = np.array(right + bottom + left[:-1])
    d = np.r_[0, np.cumsum(np.linalg.norm(np.diff(np.vstack([pts, pts[:1]]), axis=0), axis=1))]
    s = np.arange(0, d[-1] - STEP / 2, STEP)
    out = np.c_[np.interp(s, d, np.r_[pts[:, 0], pts[0, 0]]), np.interp(s, d, np.r_[pts[:, 1], pts[0, 1]])]
    # orientation: make it counter-clockwise in (y, z)
    area = .5 * np.sum(out[:, 0] * np.roll(out[:, 1], -1) - np.roll(out[:, 0], -1) * out[:, 1])
    return out if area > 0 else out[::-1]


def body_mesh(k=7):
    """The leg's solid without the servo pocket: Petoi's outline, extruded from the bed face to the free face, with
    rounded edges (radius EDGE_R, less where the leg is thin)."""
    P = outline()
    n = len(P)
    tang = np.roll(P, -1, 0) - np.roll(P, 1, 0)
    tang /= np.linalg.norm(tang, axis=1)[:, None]
    normal = np.c_[tang[:, 1], -tang[:, 0]]                    # outward for a counter-clockwise outline
    z = P[:, 1]
    x1 = np.array([free_face(v) for v in z])
    width = np.array([right_edge(v) - left_edge(v) if v > 0 else 17. for v in z])
    r = np.maximum(.12, np.minimum.reduce([np.full(n, EDGE_R), .4 * (x1 - BAND[0]), .3 * width]))
    phis = np.linspace(0, np.pi / 2, k)
    ring = []                                                  # per outline point: bed rounding, then free rounding
    for phi in phis:
        ring.append((BAND[0] + r * (1 - np.cos(phi)), r * (1 - np.sin(phi))))
    for phi in phis[::-1]:
        ring.append((x1 - r * (1 - np.cos(phi)), r * (1 - np.sin(phi))))
    m = len(ring)
    V = np.zeros((n, m, 3))
    for j, (xx, off) in enumerate(ring):
        V[:, j, 0] = xx
        V[:, j, 1:] = P - off[:, None] * normal
    F = []
    idx = lambda i, j: (i % n) * m + j
    for i in range(n):
        for j in range(m - 1):
            a, b, c, d = idx(i, j), idx(i + 1, j), idx(i + 1, j + 1), idx(i, j + 1)
            F += [(a, b, c), (a, c, d)]
    verts = V.reshape(-1, 3)
    # caps: the inset outline, triangulated with points inside (the free face is curved)
    inset = V[:, 0, 1:]
    seg = np.c_[np.arange(n), (np.arange(n) + 1) % n]
    tri = triangle.triangulate({'vertices': inset, 'segments': seg}, 'pYq25a0.6')
    tv, tf = tri['vertices'], tri['triangles']
    assert np.allclose(tv[:n], inset)
    extra = tv[n:]
    base = len(verts)
    bed_extra = np.c_[np.full(len(extra), BAND[0]), extra]
    free_extra = np.c_[[free_face(v) for v in extra[:, 1]], extra]
    verts = np.vstack([verts, bed_extra, free_extra])
    ne = len(extra)

    def map_bed(i):
        return idx(i, 0) if i < n else base + (i - n)

    def map_free(i):
        return idx(i, m - 1) if i < n else base + ne + (i - n)
    for a, b, c in tf:
        F.append((map_bed(a), map_bed(c), map_bed(b)))
        F.append((map_free(a), map_free(b), map_free(c)))
    mesh = trimesh.Trimesh(verts, np.array(F), process=True)
    mesh.merge_vertices()
    trimesh.repair.fix_normals(mesh)
    return mesh


def servo_pocket(body):
    """Petoi's servo pocket, exactly: everything inside the frame that Petoi's own part leaves empty (opening, rib
    with cable notch, ear screw holes)."""
    petoi = trimesh.load(HERE / 'Bittle_shank.stl')
    box = trimesh.creation.box(bounds=[[6.5, -0.3, -2.6], [14.9, 14.3, 26.8]])
    inside = trimesh.boolean.intersection([box, body], engine='manifold')
    return trimesh.boolean.difference([inside, petoi], engine='manifold')


def leg():
    body = body_mesh()
    hinge = trimesh.creation.cylinder(radius=V1.HOLE_FREE / 2, height=20, sections=48)
    hinge.apply_transform(trimesh.transformations.rotation_matrix(np.pi / 2, [0, 1, 0]))
    hinge.apply_translation([10.7, Y0, PIVOT_Z])
    return trimesh.boolean.difference([body, servo_pocket(body), hinge], engine='manifold')


def build(out=HERE / 'print'):
    out.mkdir(exist_ok=True)
    a = leg()
    b = a.copy()
    b.apply_transform(trimesh.transformations.reflection_matrix([0, Y_MIRROR, 0], [0, 1, 0]))
    a.export(out / 'feet2_leg_A.stl')
    b.export(out / 'feet2_leg_B.stl')
    for m, name in ((a.copy(), 'A'), (b.copy(), 'B')):          # as printed: flat face (x = 6.7) on the bed
        m.apply_transform(trimesh.transformations.rotation_matrix(-np.pi / 2, [0, 1, 0]))
        m.apply_translation(-m.bounds[0])
        m.export(out / f'feet2_leg_{name}_print.stl')
    return a, b


if __name__ == '__main__':
    a, b = build()
    for n, m in (('A', a), ('B', b)):
        print('leg', n, 'watertight', m.is_watertight, 'volume', round(m.volume, 1), 'bounds', m.bounds.round(2).tolist())
