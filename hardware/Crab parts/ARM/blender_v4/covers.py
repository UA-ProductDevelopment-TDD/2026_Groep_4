# Organic cover shells for the crab arm. Run inside Blender after build_scene.py.
# build_covers(): lofted rings from shells_v1.json (+ claw servo shell), each parented to its pivot.
# push_clear(cover, movers): moves cover vertices toward their ring centre until no moving part
# (sliced convex hulls + clearance) touches them anywhere in the joint range. Parts are never changed.
import bpy, bmesh, json, os, math
import numpy as np
from mathutils import Matrix, Vector
D = r"C:/Users/milan/Documents/GitHub/2026_Groep_4/hardware/Crab parts/ARM/blender_v4"
SEG, RINGS = 32, 22
def piv(n): return bpy.data.objects[n + ' pivot (rotate Z)']
def set_pose(s=0, e=0):
    piv('SHOULDER').rotation_euler.z = math.radians(s); piv('ELBOW').rotation_euler.z = math.radians(e)
    bpy.context.view_layer.update()
def cr(p0, p1, p2, p3, t):
    return 0.5 * ((2 * p1) + (-p0 + p2) * t + (2 * p0 - 5 * p1 + 4 * p2 - p3) * t * t + (-p0 + 3 * p1 - 3 * p2 + p3) * t ** 3)
def loft(name, secs, parent, n=2.0):
    """secs: list of (centre, axisA, axisB, sa, sb) in world mm at rest pose."""
    set_pose()
    S = [np.array(list(c) + [sa, sb], float) for c, A, B, sa, sb in secs]
    A = np.array(secs[0][1], float); B = np.array(secs[0][2], float)
    ax = np.cross(A, B)
    P = [S[0]] + S + [S[-1]]
    rows = []
    for i in range(RINGS):
        u = i / (RINGS - 1) * (len(S) - 1); k = min(int(u), len(S) - 2); t = u - k
        rows.append(cr(P[k], P[k + 1], P[k + 2], P[k + 3], t))
    bm = bmesh.new(); ring_v = []; cen = []
    for r in rows:
        c = r[:3]; sa, sb = max(r[3], .5), max(r[4], .5); vs = []
        for j in range(SEG):
            th = 2 * math.pi * j / SEG; ca, sn = math.cos(th), math.sin(th)
            x = sa * np.sign(ca) * abs(ca) ** (2 / n); y = sb * np.sign(sn) * abs(sn) ** (2 / n)
            vs.append(bm.verts.new(c + x * A + y * B)); cen.append(c)
        ring_v.append(vs)
    for i in range(RINGS - 1):
        for j in range(SEG):
            a, b = ring_v[i][j], ring_v[i][(j + 1) % SEG]; c, d = ring_v[i + 1][(j + 1) % SEG], ring_v[i + 1][j]
            bm.faces.new((a, b, c, d))
    d0 = rows[1][:3] - rows[0][:3]; d1 = rows[-1][:3] - rows[-2][:3]
    for vs, c, dd, sz, rev in ((ring_v[0], rows[0], -d0, rows[0], True), (ring_v[-1], rows[-1], d1, rows[-1], False)):
        pole = c[:3] + dd / (np.linalg.norm(dd) + 1e-9) * 0.35 * min(sz[3], sz[4])
        pv = bm.verts.new(pole); cen.append(c[:3])
        for j in range(SEG):
            f = (vs[j], vs[(j + 1) % SEG], pv)
            bm.faces.new(f[::-1] if rev else f)
    bmesh.ops.recalc_face_normals(bm, faces=bm.faces)
    me = bpy.data.meshes.new(name); bm.to_mesh(me); bm.free()
    att = me.attributes.new('ring_c', 'FLOAT_VECTOR', 'POINT')
    for i, c in enumerate(cen): att.data[i].vector = Vector(c)  # world coords at rest
    old = bpy.data.objects.get(name)
    if old: bpy.data.objects.remove(old)
    o = bpy.data.objects.new(name, me); bpy.data.collections['crab_covers'].objects.link(o)
    o.parent = parent; o.matrix_parent_inverse = Matrix.Identity(4); o.matrix_basis = parent.matrix_world.inverted()
    mat = bpy.data.materials.get('cover') or bpy.data.materials.new('cover'); mat.diffuse_color = (.85, .35, .2, 1)
    me.materials.append(mat)
    sub = o.modifiers.new('smooth', 'SUBSURF'); sub.levels = 2; sub.render_levels = 2
    for p in me.polygons: p.use_smooth = True
    return o
# v2 (Milan's 20:07 sketch): round upper arm over plate A with a shoulder bulb, a banana "bean" over plate B
# whose rounded start sits inside the upper arm's end like a knee, and a claw-servo cover on the strap screws.
UPPER = [  # x, centre y, half y, centre z, half z   (world mm, rest pose)
    (13, 80.0, 4.0, 23.0, 7.0), (8, 80.5, 9.5, 23.0, 15.5), (0, 80.5, 11.0, 23.5, 17.5), (-9, 80.0, 9.0, 24.5, 14.0),
    (-22, 80.0, 9.5, 25.5, 14.5), (-38, 79.5, 10.5, 26.5, 15.5), (-52, 79.0, 11.5, 27.0, 17.0), (-61, 79.0, 11.0, 27.0, 16.0),
    (-65, 79.0, 7.0, 27.0, 10.0)]
BEAN = [  # y, centre x, half x, centre z, half z.  Near the elbow it stays on the inner side (x > -59):
          # the claw cover sweeps a disc of r ~38 mm around the elbow axis just outside plate B.
    (86, -62.0, 5.0, 27.0, 7.0), (80, -62.0, 9.0, 27.0, 12.5), (70, -61.0, 10.5, 26.0, 14.0), (56, -59.0, 11.0, 22.5, 14.5),
    (44, -54.5, 10.5, 17.0, 14.0), (32, -48.5, 9.0, 10.0, 13.0), (20, -46.5, 10.5, 6.0, 13.0), (8, -47.0, 12.0, 4.0, 12.5),
    (-4, -47.0, 11.0, 4.0, 11.0), (-12, -47.5, 8.0, 4.0, 8.0), (-17, -48.0, 4.0, 4.0, 4.0)]
CLAW = [  # u, half v, half w   around (v -3, w 12.5) in claw-local mm
    (2, 7, 5), (5, 14, 9), (10, 18.5, 11), (18.5, 19.5, 11.5), (25, 18.5, 11), (28.5, 14, 9), (30.5, 7, 5)]
CLAW_SCREWS = [(18.55, -18.1), (18.55, 12.1)]   # strap screw holes (u, v), claw-local, from Fusion
def build_covers():
    loft('COVER upper arm', [((x, cy, cz), (0, 1, 0), (0, 0, 1), sy, sz) for x, cy, sy, cz, sz in UPPER], piv('SHOULDER'), n=2.2)
    loft('COVER elbow bean', [((cx, y, cz), (1, 0, 0), (0, 0, 1), sx, sz) for y, cx, sx, cz, sz in BEAN], piv('SHOULDER'), n=2.2)
    M = Matrix(json.load(open(os.path.join(D, 'parts', 'parts.json')))['world_mm']['claw__claw_frame'])
    va = np.array(M.col[1][:3]); wa = np.array(M.col[2][:3])
    loft('COVER claw servo', [(list(M @ Vector((u, -3.0, 12.5))), va, wa, sv, sw) for u, sv, sw in CLAW], piv('ELBOW'), n=2.6)
    # screw markers: M2 through the cover top into the strap holes (longer screws than now)
    for i, (u, v) in enumerate(CLAW_SCREWS):
        n = f'CLAW COVER screw {i + 1} (M2 marker)'
        old = bpy.data.objects.get(n)
        if old: bpy.data.objects.remove(old)
        bm = bmesh.new(); bmesh.ops.create_cone(bm, cap_ends=True, segments=16, radius1=1.0, radius2=1.0, depth=6)
        me = bpy.data.meshes.new(n); bm.to_mesh(me); bm.free()
        o = bpy.data.objects.new(n, me); bpy.data.collections['crab_covers'].objects.link(o)
        W = M @ Matrix.Translation((u, v, 22.9)) @ Matrix.Identity(4)
        el = piv('ELBOW'); o.parent = el; o.matrix_parent_inverse = Matrix.Identity(4); o.matrix_basis = el.matrix_world.inverted() @ W
        o.display_type = 'WIRE'
    set_pose()
# ---------- clearance ----------
def hull_planes(pts):
    bm = bmesh.new()
    for p in pts: bm.verts.new(p)
    bmesh.ops.convex_hull(bm, input=bm.verts)
    bmesh.ops.delete(bm, geom=[v for v in bm.verts if not v.link_faces], context='VERTS')
    if len(bm.faces) < 4: bm.free(); return None
    c = sum((v.co for v in bm.verts), Vector()) / len(bm.verts); pl = []
    for f in bm.faces:
        n = f.normal.copy()
        if n.length < 0.5: continue
        if n.dot(f.calc_center_median() - c) < 0: n = -n
        pl.append(list(n) + [-n.dot(f.verts[0].co)])
    bm.free(); pl = np.array(pl)
    if (pl[:, :3] @ np.array(c) + pl[:, 3]).max() > -0.2: return None   # flat / degenerate
    return pl
def sliced_hulls(objs, slices=5):
    """convex hulls of slices (along the longest principal axis) of the parts, world coords at rest pose."""
    set_pose(); out = []
    for o in objs:
        P = np.array([list(o.matrix_world @ v.co) for v in o.data.vertices])
        if len(P) < 4: continue
        c = P.mean(0); _, _, vt = np.linalg.svd(P - c, full_matrices=False); t = (P - c) @ vt[0]
        edges = np.linspace(t.min(), t.max(), slices + 1); pad = (t.max() - t.min()) / slices * 0.1
        for i in range(slices):
            m = (t >= edges[i] - pad) & (t <= edges[i + 1] + pad)
            if m.sum() >= 4:
                Q = P[m]
                if len(Q) > 400: Q = Q[np.random.default_rng(0).choice(len(Q), 400, replace=False)]
                h = hull_planes(Q)
                if h is not None: out.append(h)
    return out
def frame_of(o):
    while o and not o.name.endswith('pivot (rotate Z)'): o = o.parent
    return o
def rel(cover_piv, part_piv, s, e):
    """matrix taking cover rest-world points to the part's rest-world coords at pose (s,e)."""
    set_pose(); Fr = cover_piv.matrix_world.copy() if cover_piv else Matrix(); Gr = part_piv.matrix_world.copy() if part_piv else Matrix()
    set_pose(s, e); F = cover_piv.matrix_world.copy() if cover_piv else Matrix(); G = part_piv.matrix_world.copy() if part_piv else Matrix()
    set_pose(); return np.array(Gr @ G.inverted() @ F @ Fr.inverted())
def push_clear(cover, movers, clear=1.5, step=0.94, min_scale=0.2):
    """movers: list of (hull planes list, part pivot or None, poses list of (s,e))."""
    set_pose(); me = cover.data
    W = np.array(cover.matrix_world); V0 = np.array([list(v.co) + [1] for v in me.vertices]) @ W.T
    C = np.array([list(a.vector) for a in me.attributes['ring_c'].data])
    cp = frame_of(cover)
    mats = []
    for hulls, pp, poses in movers:
        for s, e in poses: mats.append((rel(cp, pp, s, e), hulls))
    k = np.ones(len(V0)); hit_any = np.zeros(len(V0), bool)
    for it in range(60):
        V = C + (V0[:, :3] - C) * k[:, None]; Vh = np.c_[V, np.ones(len(V))]
        bad = np.zeros(len(V), bool)
        for T, hulls in mats:
            X = Vh @ T.T
            for pl in hulls:
                bad |= ((X @ pl.T).max(1) < clear)
        if not bad.any(): break
        hit_any |= bad; k[bad] *= step
        if (k < min_scale).any(): k = np.maximum(k, min_scale)
    V = C + (V0[:, :3] - C) * k[:, None]; Wi = np.linalg.inv(W)
    L = np.c_[V, np.ones(len(V))] @ Wi.T
    for i, v in enumerate(me.vertices): v.co = Vector(L[i, :3])
    me.update()
    return {'moved': int(hit_any.sum()), 'still_bad': int(bad.sum()), 'iters': it, 'min_k': round(float(k.min()), 2)}
def check(cover, movers, clear=0.3):
    """count smoothed (evaluated) cover vertices that come within `clear` of a moving part."""
    set_pose(); dg = bpy.context.evaluated_depsgraph_get(); ev = cover.evaluated_get(dg); me = ev.to_mesh()
    V = np.array([list(cover.matrix_world @ v.co) + [1] for v in me.vertices]); ev.to_mesh_clear()
    cp = frame_of(cover); worst = {}
    for label, hulls, pp, poses in movers:
        for s, e in poses:
            X = V @ rel(cp, pp, s, e).T
            n = sum(int(((X @ pl.T).max(1) < clear).sum()) for pl in hulls)
            if n: worst[f'{label} {s},{e}'] = n
    return worst
from mathutils.kdtree import KDTree
def push_eval(cover, movers, clear=0.8, step=0.95, budget_s=25, rad=4.0):
    """like push_clear but tests the smoothed (subsurf) surface; shrinks cage vertices near the bad spots.
    movers: list of (hulls, part pivot, poses). Stops after budget_s; call again until 'bad' is 0."""
    import time; t0 = time.time(); me = cover.data
    C = np.array([list(a.vector) for a in me.attributes['ring_c'].data]); W = np.array(cover.matrix_world); Wi = np.linalg.inv(W)
    cp = frame_of(cover); mats = [(rel(cp, pp, s, e), h) for h, pp, poses in movers for s, e in poses]
    it = 0
    while True:
        set_pose(); dg = bpy.context.evaluated_depsgraph_get(); ev = cover.evaluated_get(dg); em = ev.to_mesh()
        V = np.array([list(cover.matrix_world @ v.co) + [1] for v in em.vertices]); ev.to_mesh_clear()
        bad = np.zeros(len(V), bool)
        for T, hulls in mats:
            X = V @ T.T
            for pl in hulls: bad |= ((X @ pl.T).max(1) < clear)
        nb = int(bad.sum())
        if nb == 0 or time.time() - t0 > budget_s: return {'bad': nb, 'iters': it}
        cage = np.array([list(cover.matrix_world @ v.co) for v in me.vertices]); kd = KDTree(len(cage))
        for i, c in enumerate(cage): kd.insert(c, i)
        kd.balance(); sel = set()
        for p in V[bad, :3]:
            for _, i, _ in kd.find_range(p, rad): sel.add(i)
            sel.add(kd.find(p)[1])
        idx = np.array(sorted(sel)); cage[idx] = C[idx] + (cage[idx] - C[idx]) * step
        L = np.c_[cage, np.ones(len(cage))] @ Wi.T
        for i in idx: me.vertices[i].co = Vector(L[i, :3])
        me.update(); it += 1
def render(path, cam_loc=(-260, 170, 190), target=(-45, 35, 5), s=0, e=0, lens=50, res=(1400, 1000)):
    """Workbench render through a separate camera; leaves the user's viewport alone."""
    sc = bpy.context.scene; set_pose(s, e)
    cam = bpy.data.objects.get('RENDER cam')
    if not cam:
        cam = bpy.data.objects.new('RENDER cam', bpy.data.cameras.new('RENDER cam')); sc.collection.objects.link(cam)
    cam.data.lens = lens; cam.data.clip_end = 5000; cam.location = cam_loc
    d = Vector(target) - Vector(cam_loc); cam.rotation_euler = d.to_track_quat('-Z', 'Y').to_euler()
    old = (sc.camera, sc.render.engine, sc.render.resolution_x, sc.render.resolution_y, sc.render.filepath)
    sc.camera = cam; sc.render.engine = 'BLENDER_WORKBENCH'; sc.render.resolution_x, sc.render.resolution_y = res
    sh = sc.display.shading; sh.light = 'STUDIO'; sh.color_type = 'MATERIAL'; sh.show_cavity = True
    sc.render.filepath = path; bpy.ops.render.render(write_still=True)
    sc.camera, sc.render.engine, sc.render.resolution_x, sc.render.resolution_y, sc.render.filepath = old
    set_pose()
def relax(cover, region=None, factor=0.5, reps=6):
    """smooth dents left by push_clear; region(world_xyz) -> bool picks the vertices to relax."""
    me = cover.data; bm = bmesh.new(); bm.from_mesh(me); W = cover.matrix_world
    vs = [v for v in bm.verts if region is None or region(W @ v.co)]
    for _ in range(reps): bmesh.ops.smooth_vert(bm, verts=vs, factor=factor, use_axis_x=True, use_axis_y=True, use_axis_z=True)
    bm.to_mesh(me); bm.free(); me.update(); return len(vs)
