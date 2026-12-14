"""Crab sand feet v3: v2 (one smooth part, Petoi's exact servo pocket) with a longer point and a stronger hinge.

Changes from v2, after printing and fitting one:
- the leg is 8 mm longer (61.5 mm from the knee axis to the point); the hinge and the disc stay where they were, so
  the point now sticks out 13 mm under the disc;
- the hinge screw threads into the LEG, not into the disc. The leg prints flat, so the screw cuts its thread across
  the print layers (strong); in v1/v2 it cut into the disc's upright ear, along its layers, which can split it. Both
  disc ears now turn freely on the screw (3.0 mm holes);
- the leg is thicker and wider at the hinge (3.5 x 8 mm, was 2.5 x 7), with more material round the hole, and the
  point is thicker (1.6 mm at the tip, was 1.0).

Hinge: 1 x M2.5 round head x 7 mm per foot. In from the side of the recessed ear (the leg's flat side): through that
ear, then it cuts its thread through the leg (3.5 mm), and its end carries the other ear. Screw it in until the disc
still swings freely; the thread in the leg holds the screw where it is.

Shank frame (mm): x across the frame (6.7..14.7, print bed face x = 6.7; the servo's ears sit on the x = 14.7 face),
y in the leg's plane (servo centre line y = 6.08), z along the leg (knee shaft z = 6.1, tip z = 67.6).
"""
from pathlib import Path

import cadquery as cq
import numpy as np
import trimesh
import triangle

HERE = Path(__file__).resolve().parent
SHANK_STL = HERE / 'Bittle_shank.stl'

Y0 = 6.08                     # servo / leg centre line
KNEE_Z = 6.1
LEG_LENGTH = 61.5             # knee axis to the point (Petoi's foot: 53.5)
TIP_Z = KNEE_Z + LEG_LENGTH
BAND = (6.7, 14.7)            # Petoi's frame (x); bed face x = 6.7
# disc and hinge: where they were in v1/v2
DISC_D, DISC_T = 22.0, 1.6
DISC_BOTTOM = KNEE_Z + 53.5 - 5.0
DISC_TOP = DISC_BOTTOM - DISC_T
PIVOT_Z = DISC_TOP - 3.5
PROTRUDE = TIP_Z - DISC_BOTTOM
WEB_T, WEB_W = 3.5, 8.0       # leg at the hinge: thickness (x, from the bed face), width (y)
WEB_X = (BAND[0], BAND[0] + WEB_T)
GAP = 0.3                     # ear to leg
EAR_R = 3.8
HOLE_FREE, HOLE_PILOT = 3.0, 2.2                   # M2.5: turns freely (ears) / self-tapping across the layers (leg)
HEAD_D, HEAD_SINK = 5.6, 1.3                       # round head 5 x 2.5
EAR_HEAD = (WEB_X[0] - GAP - (1.0 + HEAD_SINK), WEB_X[0] - GAP)   # bed side, recess for the head (1.0 under it)
SCREW_L = 7.0
EAR_END = (WEB_X[1] + GAP, EAR_HEAD[0] + HEAD_SINK + SCREW_L)      # far side: rides on the screw's end
SWING = 30.0
SLOT_CLEAR = 0.35
# leg shape
LEG_Z = PIVOT_Z - 5.5         # full hinge width from here down
TAPER_Z = PIVOT_Z + 3.0       # point starts here
TIP_HALF, TIP_T = .45, 1.6    # point: 0.9 mm wide, 1.6 mm thick
BLEND = (22.0, LEG_Z)         # Petoi's frame outline turns into the leg between these heights
THIN = (28.0, 43.0)           # the free face comes down from 8 mm to 3.5 mm between these heights
EDGE_R = 0.8
STEP = 0.25
Y_MIRROR = 6.105              # leg B = A mirrored here (holds the P1S exactly like A)


def smooth(t):
    t = np.clip(t, 0, 1)
    return t * t * t * (t * (6 * t - 15) + 10)


def half_point(z):
    t = np.clip((z - TAPER_Z) / (TIP_Z - TAPER_Z), 0, 1)
    return (WEB_W / 2) * (1 - t) ** 1.25 + TIP_HALF * t


def right_edge(z):
    if z >= TAPER_Z:
        return Y0 + half_point(z)
    if z >= LEG_Z:
        return Y0 + WEB_W / 2
    frame = 15.5 if z <= 5.3 else 15.5 - (z - 5.3) * (15.5 - 13.0) / (29 - 5.3)        # Petoi's slanted side
    return frame + (Y0 + WEB_W / 2 - frame) * smooth((z - BLEND[0]) / (BLEND[1] - BLEND[0]))


def left_edge(z):
    if z >= TAPER_Z:
        return Y0 - half_point(z)
    if z >= LEG_Z:
        return Y0 - WEB_W / 2
    return -1.5 + (Y0 - WEB_W / 2 + 1.5) * smooth((z - BLEND[0]) / (BLEND[1] - BLEND[0]))


def free_face(z):
    if z <= TAPER_Z:
        return BAND[1] + (WEB_X[1] - BAND[1]) * smooth((z - THIN[0]) / (THIN[1] - THIN[0]))
    return WEB_X[1] + (BAND[0] + TIP_T - WEB_X[1]) * (z - TAPER_Z) / (TIP_Z - TAPER_Z)


def outline():
    """Closed outline in (y, z), counter-clockwise, evenly spaced, starting at the point."""
    zs = np.linspace(TIP_Z, 0, 900)
    right = [(right_edge(z), z) for z in zs]
    sec = trimesh.load(SHANK_STL).section(plane_origin=[10.7, 0, 0], plane_normal=[1, 0, 0])
    o = np.array(max(sec.discrete, key=lambda e: np.ptp(np.array(e)[:, 2])))[:, 1:]   # Petoi's frame bottom
    bottom = o[o[:, 1] < -.02]
    bottom = [tuple(p) for p in bottom[np.argsort(-bottom[:, 0])]]
    left = [(left_edge(z), z) for z in zs[::-1]]
    cap = [(Y0 + TIP_HALF * np.cos(a), TIP_Z + TIP_HALF * np.sin(a)) for a in np.linspace(np.pi, 0, 9)[1:-1]]   # round point
    pts = np.array(right + bottom + left + cap)
    d = np.r_[0, np.cumsum(np.linalg.norm(np.diff(np.vstack([pts, pts[:1]]), axis=0), axis=1))]
    s = np.arange(0, d[-1] - STEP / 2, STEP)
    out = np.c_[np.interp(s, d, np.r_[pts[:, 0], pts[0, 0]]), np.interp(s, d, np.r_[pts[:, 1], pts[0, 1]])]
    area = .5 * np.sum(out[:, 0] * np.roll(out[:, 1], -1) - np.roll(out[:, 0], -1) * out[:, 1])
    return out if area > 0 else out[::-1]


def body_mesh(k=7):
    """The leg without the servo pocket: the outline from the bed face to the free face, rounded edges."""
    P = outline()
    n = len(P)
    tang = np.roll(P, -1, 0) - np.roll(P, 1, 0)
    tang /= np.linalg.norm(tang, axis=1)[:, None]
    normal = np.c_[tang[:, 1], -tang[:, 0]]
    z = P[:, 1]
    x1 = np.array([free_face(min(v, TIP_Z)) for v in z])
    width = np.array([right_edge(v) - left_edge(v) if 0 < v <= TIP_Z else (17. if v <= 0 else 2 * TIP_HALF) for v in z])
    r = np.maximum(.1, np.minimum.reduce([np.full(n, EDGE_R), .4 * (x1 - BAND[0]), .22 * width]))
    phis = np.linspace(0, np.pi / 2, k)
    ring = [(BAND[0] + r * (1 - np.cos(f)), r * (1 - np.sin(f))) for f in phis]
    ring += [(x1 - r * (1 - np.cos(f)), r * (1 - np.sin(f))) for f in phis[::-1]]
    m = len(ring)
    V = np.zeros((n, m, 3))
    for j, (xx, off) in enumerate(ring):
        V[:, j, 0] = xx
        V[:, j, 1:] = P - off[:, None] * normal
    idx = lambda i, j: (i % n) * m + j
    F = []
    for i in range(n):
        for j in range(m - 1):
            a, b, c, d = idx(i, j), idx(i + 1, j), idx(i + 1, j + 1), idx(i, j + 1)
            F += [(a, b, c), (a, c, d)]
    verts = V.reshape(-1, 3)
    inset = V[:, 0, 1:]
    seg = np.c_[np.arange(n), (np.arange(n) + 1) % n]
    tri = triangle.triangulate({'vertices': inset, 'segments': seg}, 'pYq25a0.6')
    tv, tf = tri['vertices'], tri['triangles']
    extra = tv[n:]
    base, ne = len(verts), len(extra)
    verts = np.vstack([verts, np.c_[np.full(ne, BAND[0]), extra], np.c_[[free_face(min(v, TIP_Z)) for v in extra[:, 1]], extra]])
    mb = lambda i: idx(i, 0) if i < n else base + i - n
    mf = lambda i: idx(i, m - 1) if i < n else base + ne + i - n
    for a, b, c in tf:
        F.append((mb(a), mb(c), mb(b)))
        F.append((mf(a), mf(b), mf(c)))
    mesh = trimesh.Trimesh(verts, np.array(F), process=True)
    mesh.merge_vertices()
    trimesh.repair.fix_normals(mesh)
    return mesh


def servo_pocket(body):
    """Petoi's servo pocket, exactly (opening, rib with cable notch, the M2 holes for the servo's ears)."""
    petoi = trimesh.load(SHANK_STL)
    box = trimesh.creation.box(bounds=[[6.5, -0.3, -2.6], [14.9, 14.3, 26.8]])
    inside = trimesh.boolean.intersection([box, body], engine='manifold')
    return trimesh.boolean.difference([inside, petoi], engine='manifold')


def leg():
    body = body_mesh()
    pilot = trimesh.creation.cylinder(radius=HOLE_PILOT / 2, height=20, sections=48)
    pilot.apply_transform(trimesh.transformations.rotation_matrix(np.pi / 2, [0, 1, 0]))
    pilot.apply_translation([10.7, Y0, PIVOT_Z])
    return trimesh.boolean.difference([body, servo_pocket(body), pilot], engine='manifold')


# ---- disc ---------------------------------------------------------------------------------------------------------
def yz_profile(points, x0, x1):
    return cq.Workplane('YZ', origin=(x0, 0, 0)).polyline(points).close().extrude(x1 - x0)


def point_solid(clear):
    """The leg below the ears (the part that goes through the disc), a little bigger, for the disc's slot."""
    zs = np.linspace(PIVOT_Z + 2.0, TIP_Z, 40)
    pts = [(left_edge(z) - clear, z) for z in zs] + [(right_edge(z) + clear, z) for z in zs[::-1]]
    cx = min(clear, GAP - .05)                          # across: stay clear of the ears
    return yz_profile(pts, WEB_X[0] - cx, WEB_X[1] + cx)


def disc():
    cx = (WEB_X[0] + WEB_X[1]) / 2
    plate = (cq.Workplane('XY').workplane(offset=DISC_TOP).center(cx, Y0).circle(DISC_D / 2).extrude(DISC_T)
             .edges('>Z').chamfer(.5))
    ear = [(Y0 + EAR_R * np.cos(a), PIVOT_Z + EAR_R * np.sin(a)) for a in np.linspace(np.pi, 2 * np.pi, 15)]
    ear += [(Y0 + 4.6, DISC_TOP + .3), (Y0 - 4.6, DISC_TOP + .3)]
    body = plate
    for x0, x1 in (EAR_HEAD, EAR_END):
        body = body.union(yz_profile(ear, x0, x1))
    hole = cq.Workplane('YZ', origin=(EAR_HEAD[0] - 1, 0, 0)).center(Y0, PIVOT_Z).circle(HOLE_FREE / 2).extrude(EAR_END[1] - EAR_HEAD[0] + 2)
    head = cq.Workplane('YZ', origin=(EAR_HEAD[0] - 1, 0, 0)).center(Y0, PIVOT_Z).circle(HEAD_D / 2).extrude(1 + HEAD_SINK)
    body = body.cut(hole).cut(head)
    room = None
    sp = point_solid(SLOT_CLEAR)
    for deg in np.linspace(-SWING, SWING, 13):
        r = sp.rotate((0, Y0, PIVOT_Z), (1, Y0, PIVOT_Z), deg)
        room = r if room is None else room.union(r)
    return body.cut(room)


def to_mesh(shape, tol=.02):
    v, f = shape.val().tessellate(tol, .2)
    return trimesh.Trimesh([(p.x, p.y, p.z) for p in v], f, process=True)


def build(out=HERE / 'print'):
    out.mkdir(exist_ok=True)
    a = leg()
    b = a.copy()
    b.apply_transform(trimesh.transformations.reflection_matrix([0, Y_MIRROR, 0], [0, 1, 0]))
    d_cq = disc()
    d = to_mesh(d_cq)
    cq.exporters.export(d_cq, str(out / 'feet3_disc.step'))
    for m, name in ((a, 'leg_A'), (b, 'leg_B'), (d, 'disc')):
        m.export(out / f'feet3_{name}.stl')
        p = m.copy()
        if name == 'disc':                     # flat side down, ears up
            p.apply_transform(trimesh.transformations.rotation_matrix(np.pi, [1, 0, 0]))
        else:                                  # flat face (x = 6.7) down
            p.apply_transform(trimesh.transformations.rotation_matrix(-np.pi / 2, [0, 1, 0]))
        p.apply_translation(-p.bounds[0])
        p.export(out / f'feet3_{name}_print.stl')
    return a, b, d


if __name__ == '__main__':
    a, b, d = build()
    for n, m in (('leg A', a), ('leg B', b), ('disc', d)):
        print(n, 'watertight', m.is_watertight, 'volume', round(m.volume, 1), 'bounds', m.bounds.round(2).tolist())
    print('point below the disc', PROTRUDE, 'mm; screw: head seat x', EAR_HEAD[0] + HEAD_SINK, 'end x', EAR_END[1],
          '; thread in the leg', WEB_T, 'mm')
