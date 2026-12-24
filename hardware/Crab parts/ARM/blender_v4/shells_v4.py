# Crab arm shells v4: three smooth round base shapes (Milan's sketch), hollow, sliding over the functional parts.
#   SHELL claw       : round palm over the claw; only the TPU socks stick out. Clamps the servo (replaces the strap).
#   SHELL knee       : bean that wraps the corner between plate A and plate B.
#   SHELL upper arm  : round shell over plate A; the knee comes out of its end.
# Run inside Blender (scene from build_scene.py). Parts are never modified.
import bpy, bmesh, os, math, json
import numpy as np
from mathutils import Matrix, Vector
from mathutils.bvhtree import BVHTree
D = r"C:/Users/milan/Documents/GitHub/2026_Groep_4/hardware/Crab parts/ARM/blender_v4"
exec(open(os.path.join(D, 'arm_covers.py')).read())      # helpers: set_pose, piv, prism, slices, bake, render, ...
WALL, SEG, RINGS = 1.8, 40, 36
# stations: centre, then radii a+ (outer side), a- (inner side), b+ (up), b- (down)
CLAW = dict(n=2.4, c0=(-2.5, 7.0), st=[   # u, a+ (-v side), a- (+v side), b+ (w up), b- (w down); centre (v -2.5, w 7)
    (-5, 5, 5, 4, 3), (-3, 14, 14, 10, 5), (2, 21.5, 21.5, 16.5, 6.5), (10, 25.5, 25, 19.5, 7), (20, 26.5, 26, 20.5, 7),
    (30, 26, 25, 20, 7), (39, 24.5, 24, 19, 7), (46, 23, 22.5, 17.5, 7), (52, 21.5, 21, 16, 6.5)])
UPPER = dict(n=2.4, st=[   # x, y, z, a+ (front, +y), a- (back), b+ , b-
    (16, 76.9, 23, 4, 2, 7, 7), (13, 76.9, 23, 9.5, 3, 14.5, 14), (6, 76.9, 23, 12.5, 3, 18, 17), (-4, 76.9, 23.3, 13, 3, 18, 16.5),
    (-18, 76.9, 24.3, 13, 3, 17.5, 15.5), (-34, 76.9, 25.6, 14, 3, 18.2, 16), (-48, 76.9, 26.7, 14.5, 3, 19, 16.5),
    (-58, 76.9, 27, 15, 3, 19.5, 17.5), (-67, 76.9, 27, 15, 3, 19.5, 18), (-73.5, 76.9, 27, 12, 3, 15.5, 14.5), (-76.5, 76.9, 27, 5, 2, 7, 7)])
KNEE = dict(n=2.3, st=[    # x, y, z (on plate B's mid-plane), a+ (outward, along B's normal), a- (inward), b+, b- (along B's height)
    (-63.2, 88.5, 27, 3, 3, 6, 6), (-63.2, 85.5, 27, 7, 5.5, 13, 13), (-63.2, 79, 27, 8.5, 6.5, 16.5, 16.5), (-63, 70, 26.9, 8.5, 6, 17, 17),
    (-61, 59, 24.8, 8, 6, 16.5, 16.5), (-58.5, 49, 21.6, 8, 5.5, 16, 16), (-56.8, 40, 19, 8, 5.5, 15.5, 15.5),
    (-56, 33, 17.3, 7.5, 5, 14.5, 14.5), (-55.7, 28, 16.5, 3, 3, 6, 6)])
B_UP = (0.3090170, 0, 0.9510565)      # plate B's height direction (the plate leans 18 deg)
E_AX = (np.array([-60.2897, 0, 6.3872]), np.array([-0.9510565, 0, 0.3090170]))   # elbow axis: point, direction
SOCKET_GAP = 2.0
def cr(p0, p1, p2, p3, t):
    return 0.5 * ((2 * p1) + (-p0 + p2) * t + (2 * p0 - 5 * p1 + 4 * p2 - p3) * t * t + (-p0 + 3 * p1 - 3 * p2 + p3) * t ** 3)
def loft4(name, stations, up, parent, n=2.4, color=(.85, .35, .2, 1)):
    """stations: rows (x,y,z, a+,a-,b+,b-) world mm at rest. Section axes: A = t x up, B = A x t."""
    set_pose(); S = [np.array(s, float) for s in stations]; P = [S[0]] + S + [S[-1]]; rows = []
    for i in range(RINGS):
        u = i / (RINGS - 1) * (len(S) - 1); k = min(int(u), len(S) - 2)
        rows.append(cr(P[k], P[k + 1], P[k + 2], P[k + 3], u - k))
    rows = np.array(rows); C = rows[:, :3]; T = np.gradient(C, axis=0); up = np.array(up, float)
    bm = bmesh.new(); rings = []
    for r, t in zip(rows, T):
        t = t / np.linalg.norm(t); A = np.cross(t, up); A /= np.linalg.norm(A); B = np.cross(A, t); vs = []
        for j in range(SEG):
            th = 2 * math.pi * j / SEG; ca, sn = math.cos(th), math.sin(th)
            ra = max(r[3] if ca >= 0 else r[4], .3); rb = max(r[5] if sn >= 0 else r[6], .3)
            vs.append(bm.verts.new(r[:3] + ra * np.sign(ca) * abs(ca) ** (2 / n) * A + rb * np.sign(sn) * abs(sn) ** (2 / n) * B))
        rings.append(vs)
    for i in range(RINGS - 1):
        for j in range(SEG):
            bm.faces.new((rings[i][j], rings[i][(j + 1) % SEG], rings[i + 1][(j + 1) % SEG], rings[i + 1][j]))
    for vs, c, rev in ((rings[0], C[0] - (C[1] - C[0]) * 0.4, True), (rings[-1], C[-1] + (C[-1] - C[-2]) * 0.4, False)):
        pv = bm.verts.new(c)
        for j in range(SEG):
            f = (vs[j], vs[(j + 1) % SEG], pv); bm.faces.new(f[::-1] if rev else f)
    bmesh.ops.recalc_face_normals(bm, faces=bm.faces)
    cov = bpy.data.collections.get('crab_covers')
    o = mesh_obj(name, bm, cov, parent, Matrix.Identity(4))
    mat = bpy.data.materials.get('cover') or bpy.data.materials.new('cover'); mat.diffuse_color = color; o.data.materials.append(mat)
    o.modifiers.new('smooth', 'SUBSURF').levels = 1
    for p in o.data.polygons: p.use_smooth = True
    return o
def outers():
    M = claw_M(); el = piv('ELBOW'); sh = piv('SHOULDER')
    v0, w0 = CLAW['c0']; wa = np.array(M.col[2][:3])
    st = [list(M @ Vector((u, v0, w0))) + [ap, am, bp, bmn] for u, ap, am, bp, bmn in CLAW['st']]
    return (loft4('OUTER claw', st, wa, el, CLAW['n']), loft4('OUTER knee', KNEE['st'], B_UP, sh, KNEE['n']),
            loft4('OUTER upper arm', UPPER['st'], (0, 0, 1), sh, UPPER['n']))
def poke(outer, part_names, region=None):
    """how many part vertices stick out of (or come within WALL of) the outer skin: must be 0 where covered."""
    dg = bpy.context.evaluated_depsgraph_get(); ev = outer.evaluated_get(dg); bm = bmesh.new(); bm.from_mesh(ev.to_mesh()); ev.to_mesh_clear()
    bm.transform(outer.matrix_world); bm.normal_update(); bvh = BVHTree.FromBMesh(bm); out = {}
    for n in part_names:
        o = bpy.data.objects[n]; bad = 0; worst = 0
        for v in list(o.data.vertices)[::3]:
            p = o.matrix_world @ v.co
            if region and not region(p): continue
            loc, nor, idx, dist = bvh.find_nearest(p)
            inside = (p - loc).dot(nor) < 0
            d = dist if inside else -dist
            if d < WALL: bad += 1; worst = min(worst, d - WALL) if bad > 1 else d - WALL
        if bad: out[n[-14:]] = (bad, round(worst, 1))
    bm.free(); return out
def palm_radius():
    """largest distance from the elbow axis of the palm's back half (the part that swings past the knee)."""
    set_pose(); o = bpy.data.objects['OUTER claw']; dg = bpy.context.evaluated_depsgraph_get(); ev = o.evaluated_get(dg); me = ev.to_mesh()
    V = np.array([list(o.matrix_world @ v.co) for v in me.vertices]); ev.to_mesh_clear()
    E, N = E_AX; d = V - E; d = d - np.outer(d @ N, N); back = d[:, 1] > 0
    return float(np.linalg.norm(d[back], axis=1).max())
def shell_from(outer, name, cutters, coll_name):
    """hollow: outer skin minus (inner offset) minus cutters. Leaves `outer` hidden as the editable source."""
    cc = bpy.data.collections[coll_name]; parent = outer.parent
    inner = offset_copy(outer, f'{name} inner', -WALL, cc, parent)
    old = bpy.data.objects.get(name)
    if old: bpy.data.objects.remove(old)
    o = bpy.data.objects.new(name, outer.data.copy()); bpy.data.collections['crab_covers'].objects.link(o)
    o.parent = parent; o.matrix_parent_inverse = Matrix.Identity(4); o.matrix_basis = outer.matrix_basis.copy()
    o.modifiers.new('smooth', 'SUBSURF').levels = 1
    return o, inner
def finish(o, cutters, outer):
    cutters = [c for c in cutters if c]
    hide(cutters); n = bake(o, cutters, solver='MANIFOLD')
    for p in o.data.polygons: p.use_smooth = True
    outer.hide_set(True); outer.hide_render = True
    bm = bmesh.new(); bm.from_mesh(o.data); vol = bm.calc_volume(); bm.free()
    return {'faces': n, 'cm3': round(vol / 1000, 1)}
FRONT_U4, BACK_W4 = 48.0, 3.5
def make_claw():
    set_pose(); M = claw_M(); el = piv('ELBOW'); cc = cutters_coll('claw_cutters'); outer = bpy.data.objects['OUTER claw']
    o, inner = shell_from(outer, 'SHELL claw', None, 'claw_cutters'); cut = []
    get = lambda n: local_pts(bpy.data.objects[n], M)
    for n in ('claw__claw_frame', 'claw__pinion', 'claw__pivot_cap', 'claw__sock_fixed', 'claw__Open_CASCADE_STEP_translator_7_9_5_1',
              'claw__Open_CASCADE_STEP_translator_7_9_5_2', 'claw__Open_CASCADE_STEP_translator_7_9_5_3'):
        P = get(n); P = P[P[:, 0] < FRONT_U4 + 8]
        if len(P) < 4: continue
        for i, S in enumerate(slices(P, 6 if 'frame' in n else 2)): cut.append(mesh_obj(f'cutC {n[6:]} {i}', prism(S), cc, el, M))
    F = np.vstack([get(n) for n in ('claw__moving_finger', 'claw__sock_moving')]); F = F[F[:, 0] < FRONT_U4 + 10]
    for a in range(0, -55, -11):
        for i, S in enumerate(slices(F, 2)):
            cut.append(mesh_obj(f'cutC finger {a} {i}', prism(np.vstack([rot_w(S, a), rot_w(S, max(a - 11, -55))])), cc, el, M))
    box = lambda nm, lo, hi: mesh_obj(nm, box_bm(lo, hi), cc, el, M)
    cut += [box('cutC back', (-30, -50, -30), (90, 50, BACK_W4)), box('cutC front', (FRONT_U4, -50, -30), (100, 50, 50))]
    ring = [(32.5 + 13 * math.cos(k * math.pi / 12), 13 * math.sin(k * math.pi / 12), w) for k in range(24) for w in (-12.0, 5.5)]
    cut.append(mesh_obj('cutC elbow boss', prism(ring, gap=0.0, down=-12.0), cc, el, M))
    # solid posts stay around the 2 screw holes (down to the frame top), M2 clearance holes through the roof
    posts = []
    for i, (u, v) in enumerate(SCREWS):
        ring = [(u + 3.2 * math.cos(k * math.pi / 8), v + 3.2 * math.sin(k * math.pi / 8), w) for k in range(16) for w in (18.4, 45.0)]
        posts.append(mesh_obj(f'post {i}', prism(ring, gap=0.0, down=18.4), cc, el, M))
        ring = [(u + 1.15 * math.cos(k * math.pi / 8), v + 1.15 * math.sin(k * math.pi / 8), w) for k in range(16) for w in (17.0, 45.0)]
        cut.append(mesh_obj(f'cutC screw {i}', prism(ring, gap=0.0, down=17.0), cc, el, M))
    bake(inner, posts, solver='MANIFOLD')
    for p in posts: bpy.data.objects.remove(p)
    return o, finish(o, cut + [inner], outer)
def make_knee():
    set_pose(); sh = piv('SHOULDER'); cc = cutters_coll('knee_cutters'); outer = bpy.data.objects['OUTER knee']
    o, inner = shell_from(outer, 'SHELL knee', None, 'knee_cutters'); cut = []
    for i, S in enumerate(slices(world_pts(bpy.data.objects['arm__Plate_B']), 8, axis=1)):
        cut.append(world_obj(f'cutK B {i}', prism_dir(S, (0.951, 0, -0.309), 60), cc, sh))
    for i, S in enumerate(slices(world_pts(bpy.data.objects['arm__Plate_A']), 6)):
        cut.append(world_obj(f'cutK A {i}', prism_dir(S, (1, 0, 0), 1), cc, sh))
    # concave socket: the knee ends on a cylinder around the elbow axis, just outside the palm's swing
    r = palm_radius() + SOCKET_GAP; E, N = E_AX; X = np.cross(N, (0, 1, 0)); X /= np.linalg.norm(X)
    ring = [E + r * (math.cos(k * math.pi / 24) * np.array((0, 1., 0)) + math.sin(k * math.pi / 24) * X) + h * N for k in range(48) for h in (-70, 70)]
    bm = bmesh.new()
    for q in ring: bm.verts.new(q)
    bmesh.ops.convex_hull(bm, input=bm.verts); bmesh.ops.recalc_face_normals(bm, faces=bm.faces)
    cut.append(world_obj('cutK socket', bm, cc, sh))
    return o, finish(o, cut + [inner], outer)
def make_upper():
    set_pose(); sh = piv('SHOULDER'); cc = cutters_coll('upper_cutters'); outer = bpy.data.objects['OUTER upper arm']
    o, inner = shell_from(outer, 'SHELL upper arm', None, 'upper_cutters'); cut = []
    for i, S in enumerate(slices(world_pts(bpy.data.objects['arm__Plate_A']), 6)):
        cut.append(world_obj(f'cutU A {i}', prism_dir(S, (0, -1, 0), 40), cc, sh))
    cut.append(world_obj('cutU back', box_bm((-120, 0, -60), (40, 74.5, 90)), cc, sh))
    cut.append(offset_copy(bpy.data.objects['OUTER knee'], 'cutU knee', 0.5, cc, sh))
    return o, finish(o, cut + [inner], outer)
def check2(cover, movers, clear=0.3, maxv=3000):
    set_pose(); V = np.array([list(cover.matrix_world @ v.co) + [1] for v in cover.data.vertices])
    if len(V) > maxv: V = V[np.random.default_rng(0).choice(len(V), maxv, replace=False)]
    cp = frame_of(cover); worst = {}
    for label, hulls, pp, poses in movers:
        for s, e in poses:
            X = V @ rel(cp, pp, s, e).T; n = sum(int(((X @ pl.T).max(1) < clear).sum()) for pl in hulls)
            if n: worst[f'{label} {s},{e}'] = n
    return worst
def views(tag):
    R = os.path.join(D, 'renders'); os.makedirs(R, exist_ok=True)
    render(os.path.join(R, f'{tag}_rest.png'))
    render(os.path.join(R, f'{tag}_grab.png'), cam_loc=(-280, 150, 90), target=(-50, 30, -20), s=-18, e=-90)
    render(os.path.join(R, f'{tag}_top.png'), cam_loc=(-150, 60, 300), target=(-45, 30, 10))
