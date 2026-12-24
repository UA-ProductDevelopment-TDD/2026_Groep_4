# Crab arm shells v10 (Milan 20 Dec: "way too big, claw comes through, give it a real printable thickness").
# The claw shell is no longer guessed: its section table EGG10 was computed (cloud optimiser over every measured part point) as the
# smallest round shell with >= 1.2 mm wall over: servo, pinion, pivot cap, moving finger root, the frame floor, the frame in front of
# the servo and the fixed-finger root. Only the TOP EDGES of the frame (w > 12, u < 44) are chamfered -> 'claw frame TRIMMED'.
# Back = arc about the elbow axis (even gap to the forearm cup). Mouth = flat lip at u 52 where the socks come out.
import bpy, bmesh, os, math, json
import numpy as np
from mathutils import Vector
D = r"C:/Users/milan/Documents/GitHub/2026_Groep_4/hardware/Crab parts/ARM/blender_v4"
exec(open(os.path.join(D, 'shells_v9.py')).read())
EGG10 = json.loads('''{"w0": 13.148, "um": 52.0, "T": [[-4.419, -0.0, 2.979, 2.398, 7.67, 2.4], [-4.089, -0.005, 5.747, 3.798, 12.15, 2.4], [-3.539, -0.033, 8.485, 4.989, 15.96, 2.4], [-2.739, -0.129, 11.152, 6.041, 19.324, 2.4], [-1.539, -0.375, 13.815, 7.018, 22.449, 2.4], [-0.039, -0.76, 15.935, 7.755, 24.809, 2.4], [1.961, -1.247, 17.643, 8.328, 26.641, 2.4], [4.461, -1.712, 18.857, 8.726, 27.912, 2.4], [7.461, -2.08, 19.664, 8.985, 28.743, 2.4], [11.461, -2.369, 20.236, 9.167, 29.325, 2.4], [15.244, -2.528, 20.529, 9.26, 29.622, 2.4], [19.026, -2.624, 20.703, 9.315, 29.797, 2.4], [22.808, -2.684, 20.807, 9.348, 29.903, 2.4], [26.59, -2.718, 20.868, 9.367, 29.964, 2.4], [30.372, -2.735, 20.897, 9.375, 29.991, 2.4], [34.154, -2.737, 20.892, 9.374, 29.988, 2.4], [37.936, -2.734, 20.858, 9.364, 29.954, 2.4], [41.718, -2.73, 20.792, 9.343, 29.887, 2.4], [45.5, -2.722, 20.687, 9.31, 29.781, 2.4], [46.8, -2.667, 20.628, 9.241, 29.781, 2.543], [47.97, -2.518, 20.47, 9.054, 29.781, 2.775], [49.01, -2.291, 20.23, 8.77, 29.781, 3.035], [49.92, -1.996, 19.916, 8.4, 29.781, 3.297], [50.7, -1.633, 19.532, 7.946, 29.781, 3.545], [51.35, -1.186, 19.058, 7.386, 29.781, 3.766], [51.74, -0.762, 18.608, 6.855, 29.781, 3.905], [52.0, 0.0, 17.8, 5.9, 29.781, 4.0], [53.2, 0.0, 17.8, 5.9, 29.781, 4.0]]}''')
MIN_WALL, FRAME_GAP, ROOF_W = 1.05, 0.4, 19.5     # ROOF_W = finger top 17 + 0.5 gap + 2 mm roof
def _hull_offset(pts, gap):
    """convex hull of ALL points, then every face pushed out by exactly `gap` (true clearance; the old prism() subsampled points and
    pushed radially, which left ~0 clearance on long parts)."""
    P = np.unique(np.round(np.asarray(pts, float), 2), axis=0)
    bm = bmesh.new()
    for p in P: bm.verts.new(p)
    bmesh.ops.convex_hull(bm, input=bm.verts)
    bmesh.ops.delete(bm, geom=[v for v in bm.verts if not v.link_faces], context='VERTS')
    bmesh.ops.recalc_face_normals(bm, faces=bm.faces); bm.normal_update()
    if len(bm.faces) < 4 or abs(bm.calc_volume()) < 1.0: bm.free(); return None
    if gap > 0:
        moves = []
        for v in bm.verts:
            N = np.unique(np.round(np.array([list(f.normal) for f in v.link_faces]), 3), axis=0)
            d = np.linalg.lstsq(N, np.full(len(N), gap), rcond=None)[0]; L = np.linalg.norm(d)
            if L > 3 * gap: d *= 3 * gap / L
            moves.append(d)
        for v, d in zip(bm.verts, moves): v.co += Vector(d)
    return bm
def prism(P, gap=GAP, down=-12.0):
    P = np.asarray(P, float); return _hull_offset(np.vstack([P, np.c_[P[:, 0], P[:, 1], np.full(len(P), down)]]), gap)
def prism_dir(P, d, far, gap=GAP):
    P = np.asarray(P, float); return _hull_offset(np.vstack([P, P + np.asarray(d) * far]), gap)
def loft_table(name, T, w0, parent, M, seg=72, coll=None, shrink=0.0):
    """rows (u, v centre, half width, height above w0, depth below w0, section exponent) in claw coords."""
    bm = bmesh.new(); rings = []
    for u, vc, a, ht, hb, n in T:
        a, ht, hb = max(a - shrink, 0.3), max(ht - shrink, 0.3), max(hb - shrink, 0.3); vs = []
        for j in range(seg):
            th = 2 * math.pi * j / seg; c, s = math.cos(th), math.sin(th); H = ht if s >= 0 else hb
            vs.append(bm.verts.new((u, vc + a * math.copysign(abs(c) ** (2 / n), c), w0 + H * math.copysign(abs(s) ** (2 / n), s))))
        rings.append(vs)
    for i in range(len(rings) - 1):
        for j in range(seg): bm.faces.new((rings[i][j], rings[i][(j + 1) % seg], rings[i + 1][(j + 1) % seg], rings[i + 1][j]))
    for vs, c in ((rings[0], (T[0][0] - 0.25, T[0][1], w0)), (rings[-1], (T[-1][0], T[-1][1], w0))):
        pv = bm.verts.new(c)
        for j in range(seg): bm.faces.new((vs[j], vs[(j + 1) % seg], pv))
    bmesh.ops.recalc_face_normals(bm, faces=bm.faces)
    o = mesh_obj(name, bm, coll or bpy.data.collections['crab_covers'], parent, M)
    if coll: return o
    mat = bpy.data.materials.get('cover'); o.data.materials.append(mat)
    o.modifiers.new('smooth', 'SUBSURF').levels = 1
    for p in o.data.polygons: p.use_smooth = True
    return o
def cyl_about_elbow(r, name, cc, sh):
    E, N = E_AX; X = np.cross(N, (0, 1, 0)); X /= np.linalg.norm(X)
    ring = [E + r * (math.cos(k * math.pi / 32) * np.array((0, 1., 0)) + math.sin(k * math.pi / 32) * X) + h * N for k in range(64) for h in (-70, 70)]
    bm = bmesh.new()
    for q in ring: bm.verts.new(q)
    bmesh.ops.convex_hull(bm, input=bm.verts); bmesh.ops.recalc_face_normals(bm, faces=bm.faces)
    return world_obj(name, bm, cc, sh)
def mesh_volume(me):
    bm = bmesh.new(); bm.from_mesh(me); bmesh.ops.recalc_face_normals(bm, faces=bm.faces); v = abs(bm.calc_volume()); nm = sum(1 for e in bm.edges if not e.is_manifold); bm.free(); return v, nm
def make_claw10():
    set_pose(); M = claw_M(); el = piv('ELBOW'); cc = cutters_coll('claw_cutters'); T = EGG10['T']; w0 = EGG10['w0']; res = {}
    outer = loft_table('OUTER claw', T, w0, el, M)
    # --- frame: chamfer only its top edges (w > 12, u < 44) where they come closer than wall + gap to the skin
    fr = bpy.data.objects['claw__claw_frame']; fr.hide_set(False)
    core = loft_table('claw core', [r for r in T if r[0] < 51.9], w0, el, M, coll=cc, shrink=MIN_WALL + FRAME_GAP)   # clean analytic core
    zone = mesh_obj('trim zone', box_bm((-30, -60, 12.0), (44.0, 60, 45)), cc, el, M); _apply(zone, core, 'DIFFERENCE', 'EXACT')
    old = bpy.data.objects.get('claw frame TRIMMED')
    if old: bpy.data.objects.remove(old)
    t = fr.copy(); t.data = fr.data.copy(); t.name = 'claw frame TRIMMED'; fr.users_collection[0].objects.link(t); _apply(t, zone, 'DIFFERENCE', 'EXACT')
    v0, nm0 = mesh_volume(fr.data); v1, nm1 = mesh_volume(t.data)
    P0 = local_pts(fr, M); P1 = local_pts(t, M)
    zv = mesh_volume(zone.data)[0]
    res['frame'] = dict(zone_mm3=round(zv), mm3=round(v0), trimmed_mm3=round(v1), removed_mm3=round(v0 - v1), nonmanifold=nm1,
                        low_pts=(int((P0[:, 2] < 11.9).sum()), int((P1[:, 2] < 11.9).sum())), front_pts=(int((P0[:, 0] > 44.1).sum()), int((P1[:, 0] > 44.1).sum())))
    fr.hide_render = True; fr.hide_set(True)
    # --- shell = solid egg minus every part swept straight down (so it drops on from above)
    o = solid_from(outer, 'SHELL claw'); o.modifiers['smooth'].levels = 1; cut = []
    get = lambda n: local_pts(bpy.data.objects[n], M)
    for n, k, gap in (('claw frame TRIMMED', 8, FRAME_GAP), ('claw__pinion', 2, 0.5), ('claw__pivot_cap', 2, 0.5), ('claw__sock_fixed', 3, 0.6),
                      ('claw__Open_CASCADE_STEP_translator_7_9_5_1', 2, 0.35), ('claw__Open_CASCADE_STEP_translator_7_9_5_2', 2, 0.4),
                      ('claw__Open_CASCADE_STEP_translator_7_9_5_3', 1, 0.4)):
        P = get(n); P = P[P[:, 0] < 60]
        if 'frame' in n: P = P[P[:, 0] < 50.5]
        if len(P) < 4: continue
        for i, S in enumerate(slices(P, k)): cut.append(mesh_obj(f'cutC {n[-8:]} {i}', prism(S, gap=gap), cc, el, M))
    # moving finger: its opening sweep. Under a roof where the dome leaves >= 1.2 mm above the finger, full height where it would not.
    ring = []
    for u, vc, a, ht, hb, n in T:
        if ht > ROOF_W - w0 + 0.05:
            ac = a * (1 - ((ROOF_W - w0) / ht) ** n) ** (1 / n); ring += [(u, vc - ac, w) for w in (-12.0, 45.0)] + [(u, vc + ac, w) for w in (-12.0, 45.0)]
    roof = mesh_obj('roof core', prism(ring, gap=0.0, down=-12.0), cc, el, M)
    F = np.vstack([get(n) for n in ('claw__moving_finger', 'claw__sock_moving')]); F = F[F[:, 0] < 60]
    for a in range(0, -58, -11):                         # 0..-55 plus 3 deg over-travel, 0.8 mm clearance
        for i, S in enumerate(slices(F, 4)):
            S2 = np.vstack([rot_w(S, a), rot_w(S, max(a - 11, -58))])
            cut.append(mesh_obj(f'cutC finger {a} {i}', prism(S2, gap=0.8), cc, el, M))
            full = mesh_obj(f'cutC fingerfull {a} {i}', prism(np.vstack([S2, np.c_[S2[:, :2], np.full(len(S2), 45.0)]]), gap=0.8), cc, el, M)
            if full:
                _apply(full, roof, 'DIFFERENCE', 'EXACT')
                if len(full.data.polygons) >= 4: cut.append(full)
                else: bpy.data.objects.remove(full)
    cut.append(mesh_obj('cutC back', box_bm((-30, -60, -40), (90, 60, BACK_W4)), cc, el, M))
    cut.append(mesh_obj('cutC mouth', box_bm((EGG10['um'], -60, -40), (120, 60, 60)), cc, el, M))
    ring = [(32.5 + 13 * math.cos(k * math.pi / 12), 13 * math.sin(k * math.pi / 12), w) for k in range(24) for w in (-12.0, 5.5)]
    cut.append(mesh_obj('cutC elbow boss', prism(ring, gap=0.0, down=-12.0), cc, el, M))
    for i, (u, v) in enumerate(SCREWS):      # M2 through hole + flat seat for the head (>= 1 mm of shell under it)
        for nm, r, w_from in (('screw', 1.15, 16.0),):      # no counterbore: the pan head sits on the dome
            ring = [(u + r * math.cos(k * math.pi / 8), v + r * math.sin(k * math.pi / 8), w) for k in range(16) for w in (w_from, 45.0)]
            cut.append(mesh_obj(f'cutC {nm} {i}', prism(ring, gap=0.0, down=w_from), cc, el, M))
    hide([core, zone, roof]); res.update(finish(o, cut, outer))
    # voxel remesh (0.25 mm): one clean watertight printable solid, no leftover internal faces from the booleans
    m = o.modifiers.new('vox', 'REMESH'); m.mode = 'VOXEL'; m.voxel_size = 0.25; m.adaptivity = 0.0; m.use_smooth_shade = True
    me = bpy.data.meshes.new_from_object(o.evaluated_get(bpy.context.evaluated_depsgraph_get())); o.modifiers.clear(); o.data = me
    me.materials.append(bpy.data.materials.get('cover'))
    v, nm = mesh_volume(me); res.update(cm3=round(v / 1000, 1), faces=len(me.polygons), nonmanifold=nm); return o, res
def make_fore10():
    """as v5/v9, but the end toward the claw is CLOSED by a cup wall (no open pipe end); only plate B passes through it."""
    set_pose(); sh = piv('SHOULDER'); cc = cutters_coll('forearm_cutters'); outer = bpy.data.objects['OUTER forearm']
    o, inner = shell_from(outer, 'SHELL forearm', None, 'forearm_cutters'); cut = []
    for i, S in enumerate(slices(world_pts(bpy.data.objects['arm__Plate_B']), 8, axis=1)): cut.append(world_obj(f'cutF B {i}', prism_dir(S, SLIDE, 60), cc, sh))
    for i, S in enumerate(slices(world_pts(bpy.data.objects['arm__Plate_A']), 6)): cut.append(world_obj(f'cutF A {i}', prism_dir(S, SLIDE, 60), cc, sh))
    r = palm_radius() + SOCKET_GAP
    big = cyl_about_elbow(r + WALL, 'cup wall', cc, sh); _apply(inner, big, 'DIFFERENCE', 'EXACT')
    cut.append(cyl_about_elbow(r, 'cutF socket', cc, sh)); hide([big])
    return o, finish(o, cut + [inner], outer), round(r, 1)
def wall_report(o, outer_name='OUTER claw', floor_w=4.2, step=5):
    """true printed wall: from every outer-skin face of the baked shell, ray straight inward to the next surface."""
    from mathutils.bvhtree import BVHTree
    set_pose(); M = claw_M(); Mi = M.inverted(); outer = bpy.data.objects[outer_name]; outer.hide_set(False)
    dg = bpy.context.evaluated_depsgraph_get(); ev = outer.evaluated_get(dg); b0 = bmesh.new(); b0.from_mesh(ev.to_mesh()); ev.to_mesh_clear()
    b0.transform(outer.matrix_world); t0 = BVHTree.FromBMesh(b0)
    bm = bmesh.new(); bm.from_mesh(o.data); bm.transform(o.matrix_world); bm.normal_update(); bmesh.ops.recalc_face_normals(bm, faces=bm.faces); t1 = BVHTree.FromBMesh(bm)
    th = []; area = []; loc = []
    for f in list(bm.faces)[::step]:
        c = f.calc_center_median()
        if t0.find_nearest(c)[3] > 0.2: continue
        q = Mi @ c
        if q[2] < floor_w: continue
        hit = t1.ray_cast(c - f.normal * 0.03, -f.normal, 60.0)
        d = hit[3] + 0.03 if hit[0] is not None else 60.0
        th.append(d); area.append(f.calc_area()); loc.append((round(q[0], 1), round(q[1], 1), round(q[2], 1)))
    bm.free(); b0.free(); outer.hide_set(True); th = np.array(th); area = np.array(area); A = area.sum()
    i = np.argsort(th)[:6]
    return dict(faces=len(th), min=round(float(th.min()), 2), pct_below_0_8=round(float(area[th < 0.8].sum() / A * 100), 2),
                pct_below_1_2=round(float(area[th < 1.15].sum() / A * 100), 2), median=round(float(np.median(th)), 1), thinnest=[(round(float(th[k]), 2), loc[k]) for k in i])
def build10():
    outers5(); r = {}
    o, r['claw'] = make_claw10(); f = make_fore10(); r['fore'] = f[1]; r['socket_r'] = f[2]; r['upper'] = make_upper5()[1]
    return r
