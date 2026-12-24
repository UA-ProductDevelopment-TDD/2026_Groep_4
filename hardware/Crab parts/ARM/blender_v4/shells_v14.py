# Crab arm shells v14 (Milan 20 Dec 19:06: v13 "ugliest thing", "look at the first reference, model it cleanly, round, soft,
# don't go too far in"). Shell 2 restarted as ONE CLOSED LOFT with no cut by the claw's swing at all:
#  - seen square on plate B its outline is the sketch's: top edge running into a rounded nose, the claw-side flank following the
#    claw's swing 1.4 mm outside it (the hollow waist), a round belly below. The skin itself closes round at that end.
#  - sections stay upright along plate B (loft_up), so the outline is exactly what the END table says.
#  - no tongue under the claw, no rolled lip, no fillet cutters, no local smoothing.
import bpy, bmesh, os, math
import numpy as np
D = r"C:/Users/milan/Documents/GitHub/2026_Groep_4/hardware/Crab parts/ARM/blender_v4"
exec(open(os.path.join(D, 'shells_v13.py')).read())
START14 = [   # world x, y, z, a+ (outer), a- (inner), b+ (up along B), b- (belly): along plate A and round the corner
    (-26, 76.9, 25.3, 3, 2, 5, 5), (-29, 76.9, 25.5, 7.5, 3, 11, 11), (-38, 76.9, 26.1, 9.5, 3, 13.5, 13.5), (-47, 76.7, 26.6, 11.5, 3.5, 15.5, 16.5),
    (-54.5, 75.5, 27, 13.5, 4, 17, 19.5), (-60.3, 72, 27, 14.5, 4.5, 18, 22), (-62.6, 65, 26.5, 14, 5, 19, 25)]
def end14(a0=57.0, a1=30.5):
    """the claw end as smooth functions (no hand-placed kinks). s runs 0..1 from a0 to the nose tip a1 (mm from the elbow axis along plate B).
    top edge sinks 3.5 mm; total height, bulge and back close like an ellipse, so the belly sweeps up into the nose in one soft curve."""
    out = []
    for s_ in (0, .15, .3, .42, .54, .64, .73, .81, .88, .94, .985):
        a = a0 + (a1 - a0) * s_; top = 36.5 - 3.5 * s_ ** 2; H = 47.5 * (1 - s_ ** 2.2) ** 0.65; low = top - H; bc = low + 0.58 * H
        out.append((a, bc, 6.4 * (1 - s_) ** 1.6, 13.5 * (1 - s_ ** 2.5) ** 0.5, 5.5 * (1 - s_ ** 4) ** 0.5, top - bc, bc - low))
    return out
END14 = end14()
FORE_N14, RINGS14, UP_FROM = 2.25, 130, 5.0
def fore_stations():
    E, N = E_AX; e1 = np.array((0, 1., 0)); e2 = np.array(B_UP)
    return [list(q) for q in START14] + [list(E + a * e1 + b * e2 + h * N) + [ap, am, bp, bm_] for a, b, h, ap, am, bp, bm_ in END14]
def loft_up(name, stations, up, parent, n, rings=RINGS14, mat=True):
    """as loft4, but from station UP_FROM on every section contains `up` exactly (the path's rise along `up` does not tilt the sections)."""
    set_pose(); S = [np.array(s, float) for s in stations]; P = [S[0]] + S + [S[-1]]; rows = []
    for i in range(rings):
        u = i / (rings - 1) * (len(S) - 1); k = min(int(u), len(S) - 2); rows.append(cr(P[k], P[k + 1], P[k + 2], P[k + 3], u - k))
    rows = np.array(rows); C = rows[:, :3]; T = np.gradient(C, axis=0); up = np.array(up, float)
    w = np.clip((np.arange(rings) / (rings - 1) * (len(S) - 1) - UP_FROM) / 2.0, 0, 1); w = w * w * (3 - 2 * w)     # upright only from station UP_FROM on
    T = T - np.outer((T @ up) * w, up)
    bm = bmesh.new(); ringsv = []
    for r, t in zip(rows, T):
        t = t / np.linalg.norm(t); A = np.cross(t, up); A /= np.linalg.norm(A); Bv = np.cross(A, t); Bv /= np.linalg.norm(Bv); vs = []
        for j in range(SEG):
            th = 2 * math.pi * j / SEG; ca, sn = math.cos(th), math.sin(th)
            ra = max(r[3] if ca >= 0 else r[4], .3); rb = max(r[5] if sn >= 0 else r[6], .3)
            vs.append(bm.verts.new(r[:3] + ra * np.sign(ca) * abs(ca) ** (2 / n) * A + rb * np.sign(sn) * abs(sn) ** (2 / n) * Bv))
        ringsv.append(vs)
    for i in range(rings - 1):
        for j in range(SEG): bm.faces.new((ringsv[i][j], ringsv[i][(j + 1) % SEG], ringsv[i + 1][(j + 1) % SEG], ringsv[i + 1][j]))
    for vs, c in ((ringsv[0], C[0] - (C[1] - C[0]) * 0.4), (ringsv[-1], C[-1] + (C[-1] - C[-2]) * 1.2)):
        pv = bm.verts.new(c)
        for j in range(SEG): bm.faces.new((vs[j], vs[(j + 1) % SEG], pv))
    bmesh.ops.recalc_face_normals(bm, faces=bm.faces)
    o = mesh_obj(name, bm, bpy.data.collections.get('crab_covers'), parent, Matrix.Identity(4))
    if mat: o.data.materials.append(bpy.data.materials.get('cover'))
    o.modifiers.new('smooth', 'SUBSURF').levels = 1
    for p in o.data.polygons: p.use_smooth = True
    return o
def swing_clearance(o, r_claw, h_min=2.8):
    """smallest distance from the elbow axis of any point of o that is high enough to meet the claw (h > h_min), minus the claw's swing radius."""
    E, N = E_AX; dg = bpy.context.evaluated_depsgraph_get(); ev = o.evaluated_get(dg); me = ev.to_mesh()
    V = np.array([list(o.matrix_world @ v.co) for v in me.vertices]); ev.to_mesh_clear(); d = V - E; h = d @ N; rho = np.linalg.norm(d - np.outer(h, N), axis=1)
    return round(float(rho[h > h_min].min() - r_claw), 2)
def make_fore14(r_claw=34.4):
    set_pose(); sh = piv('SHOULDER'); cc = cutters_coll('forearm_cutters'); st = fore_stations()
    outer = loft_up('OUTER forearm', st, B_UP, sh, FORE_N14); res = dict(air_to_claw_swing=swing_clearance(outer, r_claw))
    old = bpy.data.objects.get('SHELL forearm')
    if old: bpy.data.objects.remove(old)
    o = bpy.data.objects.new('SHELL forearm', outer.data.copy()); bpy.data.collections['crab_covers'].objects.link(o)
    o.parent = sh; o.matrix_parent_inverse = Matrix.Identity(4); o.matrix_basis = outer.matrix_basis.copy(); o.modifiers.new('smooth', 'SUBSURF').levels = 1
    ist = [list(q[:3]) + [v - WALL for v in q[3:]] for q in st if min(q[3:]) - WALL >= 1.5]      # hollow = the same loft, WALL smaller
    inner = loft_up('SHELL forearm inner', ist, B_UP, sh, FORE_N14, mat=False); cut = [inner]
    for i, S in enumerate(slices(world_pts(bpy.data.objects['arm__Plate_B']), 8, axis=1)): cut.append(world_obj(f'cutF B {i}', prism_dir(S, SLIDE, 60), cc, sh))
    for i, S in enumerate(slices(world_pts(bpy.data.objects['arm__Plate_A']), 6)): cut.append(world_obj(f'cutF A {i}', prism_dir(S, SLIDE, 60), cc, sh))
    res.update(finish(o, cut, outer)); res['vox'] = voxel(o, 0.25); return o, res
def build14():
    outers5(); r = {}
    o, r['claw'] = make_claw11(); r['fore'] = make_fore14()[1]; r['upper'] = make_upper5()[1]
    return r
