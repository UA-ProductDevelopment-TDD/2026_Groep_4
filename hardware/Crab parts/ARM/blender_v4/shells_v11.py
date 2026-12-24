# Crab arm shells v11 (20 Dec). v10's computed shell fitted but looked like a box lid. v11 = a real EGG (curved in length, width and
# height, closing in a nose over the fingers), computed the same way (cloud optimiser over every measured part point, >= 1.2 mm wall):
# 45.6 wide x 58 long x 19.9 thick. The PLA claw frame is NOT modified at all (original object, no trimmed copy), nor is the servo. Mouth: open below w 18 in front of u 47.3; the nose carries on as a brow over the socks.
import bpy, bmesh, os, math, json
import numpy as np
D = r"C:/Users/milan/Documents/GitHub/2026_Groep_4/hardware/Crab parts/ARM/blender_v4"
exec(open(os.path.join(D, 'shells_v10.py')).read())
EGG11 = json.loads('''{"w0": 13.495, "T": [[-0.911, -2.492, 3.287, 2.909, 8.71, 2.4], [-0.665, -2.354, 5.683, 4.117, 12.326, 2.4], [-0.218, -2.218, 8.042, 5.131, 15.362, 2.4], [0.454, -2.087, 10.316, 6.008, 17.99, 2.4], [1.46, -1.952, 12.67, 6.845, 20.495, 2.4], [2.802, -1.823, 14.91, 7.589, 22.723, 2.4], [4.592, -1.699, 17.066, 8.268, 24.756, 2.4], [7.053, -1.579, 19.149, 8.894, 26.631, 2.4], [10.184, -1.479, 20.895, 9.401, 28.147, 2.4], [13.764, -1.411, 22.077, 9.734, 29.146, 2.4], [17.566, -1.377, 22.671, 9.9, 29.641, 2.4], [21.369, -1.369, 22.807, 9.937, 29.753, 2.4], [24.216, -1.369, 22.804, 9.937, 29.751, 2.4], [27.063, -1.37, 22.786, 9.932, 29.736, 2.4], [29.909, -1.373, 22.732, 9.917, 29.692, 2.4], [32.756, -1.38, 22.619, 9.885, 29.598, 2.4], [35.603, -1.391, 22.42, 9.83, 29.432, 2.4], [38.45, -1.409, 22.102, 9.741, 29.167, 2.4], [41.296, -1.437, 21.626, 9.608, 28.767, 2.4], [44.143, -1.477, 20.934, 9.412, 28.18, 2.4], [48.057, -1.561, 19.459, 8.985, 26.904, 2.4], [50.904, -1.659, 17.759, 8.479, 25.389, 2.4], [53.039, -1.77, 15.837, 7.885, 23.609, 2.4], [54.64, -1.895, 13.651, 7.176, 21.487, 2.4], [55.708, -2.027, 11.368, 6.39, 19.133, 2.4], [56.419, -2.175, 8.784, 5.426, 16.246, 2.4], [56.811, -2.345, 5.834, 4.186, 12.532, 2.4]]}''')
EGG11['T'] = [[u, vc, a + 0.2, ht, hb, n] for u, vc, a, ht, hb, n in EGG11['T']]
def dense_co(o, spacing=0.7):
    """object-space points ON the surface (vertices + a grid over every triangle). The CAD meshes have huge flat triangles, so
    vertices alone miss whole walls once the points are cut into slices (that let the shell run through the frame's side wall)."""
    me = o.data; me.calc_loop_triangles(); V = np.empty(len(me.vertices) * 3); me.vertices.foreach_get('co', V); V = V.reshape(-1, 3)
    T = np.empty(len(me.loop_triangles) * 3, dtype=np.int32); me.loop_triangles.foreach_get('vertices', T); T = T.reshape(-1, 3)
    if len(T) > 60000: return V
    A, B, C = V[T[:, 0]], V[T[:, 1]], V[T[:, 2]]
    L = np.maximum.reduce([np.linalg.norm(B - A, axis=1), np.linalg.norm(C - B, axis=1), np.linalg.norm(A - C, axis=1)])
    N = np.clip(np.ceil(L / spacing).astype(int), 1, 150); out = [V]
    for n in np.unique(N):
        if n < 2: continue
        m = N == n; ij = np.array([(i, j) for i in range(n + 1) for j in range(n + 1 - i)], float) / n
        out.append((A[m][:, None, :] + (B[m] - A[m])[:, None, :] * ij[None, :, :1] + (C[m] - A[m])[:, None, :] * ij[None, :, 1:]).reshape(-1, 3))
    return np.unique(np.round(np.vstack(out), 3), axis=0)
def _xf(P, Mx):
    Mx = np.array(Mx); return P @ Mx[:3, :3].T + Mx[:3, 3]
def local_pts(o, M): return _xf(dense_co(o), M.inverted() @ o.matrix_world)
def world_pts(o): return _xf(dense_co(o), o.matrix_world)
MOUTH_U, MOUTH_W = 47.3, 18.0
def voxel(o, size=0.25):
    m = o.modifiers.new('vox', 'REMESH'); m.mode = 'VOXEL'; m.voxel_size = size; m.adaptivity = 0.0; m.use_smooth_shade = True
    me = bpy.data.meshes.new_from_object(o.evaluated_get(bpy.context.evaluated_depsgraph_get())); o.modifiers.clear(); o.data = me
    me.materials.append(bpy.data.materials.get('cover')); return mesh_volume(me)
def make_claw11():
    set_pose(); M = claw_M(); el = piv('ELBOW'); cc = cutters_coll('claw_cutters'); T = EGG11['T']; w0 = EGG11['w0']; res = {}
    outer = loft_table('OUTER claw', T, w0, el, M)
    fr = bpy.data.objects['claw__claw_frame']; fr.hide_set(False); fr.hide_render = False     # the frame is NOT modified any more
    old = bpy.data.objects.get('claw frame TRIMMED')
    if old: bpy.data.objects.remove(old)
    o = solid_from(outer, 'SHELL claw'); o.modifiers['smooth'].levels = 1; cut = []
    get = lambda n: local_pts(bpy.data.objects[n], M)
    for n, k, gap in (('claw__claw_frame', 8, FRAME_GAP), ('claw__pinion', 2, 0.5), ('claw__pivot_cap', 2, 0.5), ('claw__sock_fixed', 3, 0.6),
                      ('claw__Open_CASCADE_STEP_translator_7_9_5_1', 2, 0.35), ('claw__Open_CASCADE_STEP_translator_7_9_5_2', 2, 0.4),
                      ('claw__Open_CASCADE_STEP_translator_7_9_5_3', 1, 0.4)):
        P = get(n); P = P[P[:, 0] < 62]
        if 'frame' in n: P = P[P[:, 0] < 50.5]
        if len(P) < 4: continue
        for i, S in enumerate(slices(P, k)): cut.append(mesh_obj(f'cutC {n[-8:]} {i}', prism(S, gap=gap), cc, el, M))
    ring = []
    for u, vc, a, ht, hb, n in T:
        if ht > ROOF_W - w0 + 0.05:
            ac = a * (1 - ((ROOF_W - w0) / ht) ** n) ** (1 / n); ring += [(u, vc - ac, w) for w in (-12.0, 45.0)] + [(u, vc + ac, w) for w in (-12.0, 45.0)]
    roof = mesh_obj('roof core', prism(ring, gap=0.0, down=-12.0), cc, el, M)
    F = np.vstack([get(n) for n in ('claw__moving_finger', 'claw__sock_moving')]); F = F[F[:, 0] < 62]
    STEP = 5.8
    for j in range(10):                                   # 0..-58 (3 deg over-travel), 0.8 mm clearance
        a = -STEP * j
        for i, S in enumerate(slices(F, 4)):
            S2 = np.vstack([rot_w(S, a), rot_w(S, a - STEP)])
            cut.append(mesh_obj(f'cutC finger {j} {i}', prism(S2, gap=0.8), cc, el, M))
            full = mesh_obj(f'cutC fingerfull {j} {i}', prism(np.vstack([S2, np.c_[S2[:, :2], np.full(len(S2), 45.0)]]), gap=0.8), cc, el, M)
            if full:
                _apply(full, roof, 'DIFFERENCE', 'EXACT')
                if len(full.data.polygons) >= 4: cut.append(full)
                else: bpy.data.objects.remove(full)
    P = get('claw__claw_frame'); P = P[(P[:, 2] > 16.0) & (P[:, 0] < 46.0)]       # the frame's top faces again in fine slices (a thin fin was left between two coarse ones)
    for i, S in enumerate(slices(P, 20)): cut.append(mesh_obj(f'cutC frame top {i}', prism(S, gap=FRAME_GAP, down=14.0), cc, el, M))
    cut.append(mesh_obj('cutC back', box_bm((-30, -60, -40), (90, 60, BACK_W4)), cc, el, M))
    cut.append(mesh_obj('cutC mouth', box_bm((MOUTH_U, -60, -40), (120, 60, MOUTH_W)), cc, el, M))
    ring = [(32.5 + 13 * math.cos(k * math.pi / 12), 13 * math.sin(k * math.pi / 12), w) for k in range(24) for w in (-12.0, 5.5)]
    cut.append(mesh_obj('cutC elbow boss', prism(ring, gap=0.0, down=-12.0), cc, el, M))
    for i, (u, v) in enumerate(SCREWS):
        ring = [(u + 1.15 * math.cos(k * math.pi / 8), v + 1.15 * math.sin(k * math.pi / 8), w) for k in range(16) for w in (16.0, 45.0)]
        cut.append(mesh_obj(f'cutC screw {i}', prism(ring, gap=0.0, down=16.0), cc, el, M))
    cut = [c for c in cut if c]
    hide([roof]); res.update(finish(o, cut, outer))
    v, nm = voxel(o); res.update(cm3=round(v / 1000, 1), faces=len(o.data.polygons), nonmanifold=nm); return o, res
def build11():
    outers5(); r = {}
    o, r['claw'] = make_claw11(); f = make_fore10(); r['fore'] = f[1]; r['socket_r'] = f[2]; r['fore_vox'] = voxel(f[0], 0.3); r['upper'] = make_upper5()[1]
    return r
def _tree(o, Mx):
    from mathutils.bvhtree import BVHTree
    bm = bmesh.new(); bm.from_mesh(o.data); bm.transform(Mx); t = BVHTree.FromBMesh(bm); bm.free(); return t
def _inside(tree, p):
    n = 0
    for d in (Vector((0.31, 0.2, 0.93)), Vector((-0.4, 0.83, 0.39)), Vector((0.7, -0.6, 0.39))):
        c = 0; q = Vector(p)
        while True:
            h = tree.ray_cast(q, d, 500)
            if h[0] is None: break
            c += 1; q = h[0] + d * 1e-4
        n += c % 2
    return n >= 2
def _chk(tree, P, cap=9000):
    P = P[::max(1, len(P) // cap)]; ds = np.array([tree.find_nearest(Vector(p))[3] for p in P]); ins = sum(_inside(tree, p) for p in P[ds < 1.0])
    return dict(n=len(P), inside=int(ins), min=round(float(ds.min()), 2), p5=round(float(np.percentile(ds, 5)), 2))
def fit_report():
    """dense surface points of every part against the baked shells: points inside shell material (must be 0) and the smallest gap."""
    set_pose(); M = claw_M(); r = {}; o = bpy.data.objects['SHELL claw']; t = _tree(o, M.inverted() @ o.matrix_world)
    get = lambda n: local_pts(bpy.data.objects[n], M)
    for n in ('claw__claw_frame', 'claw__Open_CASCADE_STEP_translator_7_9_5_1', 'claw__Open_CASCADE_STEP_translator_7_9_5_2', 'claw__sock_fixed', 'claw__pinion', 'claw__pivot_cap'):
        P = get(n); r[n[6:20]] = _chk(t, P[P[:, 0] < 60])
    F = np.vstack([get(n) for n in ('claw__moving_finger', 'claw__sock_moving')]); F = F[F[:, 0] < 60]
    r['finger'] = {a: (lambda c: (c['inside'], c['min']))(_chk(t, rot_w(F, a), 5000)) for a in (0, -11, -22, -33, -44, -55)}
    for sn, parts in (('SHELL forearm', ('arm__Plate_A', 'arm__Plate_B')), ('SHELL upper arm', ('arm__Plate_A',))):
        s = bpy.data.objects[sn]; t2 = _tree(s, s.matrix_world)
        for pn in parts: r[sn[6:] + ' / ' + pn[5:]] = _chk(t2, world_pts(bpy.data.objects[pn]))
    return r
