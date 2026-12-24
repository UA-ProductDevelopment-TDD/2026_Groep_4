# Crab arm shells v12 (Milan 20 Dec 18:48: "look at what the A/B shell does toward the claw: it goes over the front of plate B, then
# gently curves inwards and drops down towards the claw. There is more to it than a bend cut out of it").
# Shell 2's claw end is no longer a full-thickness pipe sawn off by the claw's swing circle. Its skin now rolls down onto plate B as it
# nears the claw (quarter-round over ROLL mm), and its upper edge stays high to the end, so the end reads as in the sketch:
# a nose along B's upper edge, a hollow waist where the claw's round back sits, and the belly below.
import bpy, bmesh, os, math
import numpy as np
D = r"C:/Users/milan/Documents/GitHub/2026_Groep_4/hardware/Crab parts/ARM/blender_v4"
exec(open(os.path.join(D, 'shells_v11.py')).read())
FORE = dict(n=2.2, st=[    # x, y, z, a+ (outer), a- (inner), b+ (up along B), b- (belly)
    (-26, 76.9, 25.3, 3, 2, 5, 5), (-29, 76.9, 25.5, 7.5, 3, 11, 11), (-38, 76.9, 26.1, 9.5, 3, 13.5, 13.5), (-47, 76.7, 26.6, 11, 3.5, 15.5, 16),
    (-54.5, 75.5, 27, 12.8, 4, 17, 18.5), (-60.3, 72, 27, 14, 4.5, 18, 21), (-62.6, 65, 26.5, 12.5, 5, 19, 23.5), (-61.2, 57, 24.4, 11.5, 5.5, 20, 25.5),
    (-59, 49, 21.8, 11, 5.5, 20.5, 26), (-57.2, 41, 19.3, 10.5, 5.5, 21, 25.5), (-56.2, 33, 17.4, 10, 5, 21.5, 23.5), (-55.6, 26, 16, 9.5, 5, 20.5, 19),
    (-55.2, 19, 14.6, 9, 5, 17.5, 13.5), (-55.0, 12, 13.2, 6, 4, 11, 8)])
ROLL, LIP_OVER_B = 17.0, 2.4          # the skin comes down over the last ROLL mm before the claw's swing circle, to LIP_OVER_B above plate B
def round_end(outer, r_socket):
    """bake the loft's smoothing, then roll its outer side down onto plate B toward the elbow axis (see header)."""
    set_pose(); E, N = E_AX
    me = bpy.data.meshes.new_from_object(outer.evaluated_get(bpy.context.evaluated_depsgraph_get())); outer.modifiers.clear(); outer.data = me
    outer.modifiers.new('smooth', 'SUBSURF').levels = 1
    for p in me.polygons: p.use_smooth = True
    P = world_pts(bpy.data.objects['arm__Plate_B']); hB = (P - E) @ N; ys = np.arange(-14, 82, 2.0)
    top = np.array([hB[np.abs(P[:, 1] - y) < 4.0].max() if (np.abs(P[:, 1] - y) < 4.0).any() else -9 for y in ys])     # B's outer face along its length
    Mw = np.array(outer.matrix_world); Mi = np.linalg.inv(Mw); n = len(me.vertices); co = np.empty(n * 3); me.vertices.foreach_get('co', co)
    W = co.reshape(-1, 3) @ Mw[:3, :3].T + Mw[:3, 3]; d = W - E; h = d @ N; rad = d - np.outer(h, N); rho = np.linalg.norm(rad, axis=1)
    hL = np.interp(W[:, 1], ys, top) + LIP_OVER_B
    t = np.clip((rho - (r_socket - 1.0)) / ROLL, 0, 1); f = (1 - (1 - t) ** 2.2) ** (1 / 2.2)
    h2 = np.where(h > hL, hL + (h - hL) * f, h); W2 = E + rad + np.outer(h2, N)
    me.vertices.foreach_set('co', (W2 @ Mi[:3, :3].T + Mi[:3, 3]).ravel()); me.update()
    return dict(moved=int((np.abs(h2 - h) > 0.01).sum()), lip_h=[round(float(top[(ys > 20) & (ys < 45)].min()), 1), round(float(top[(ys > 20) & (ys < 45)].max()), 1)])
NOSE_R = 5.0
def nose_fillet(outer, r, cc, sh, rf=NOSE_R, shrink=0.0, tag='nose'):
    """cutters that round the nose (where the shell's upper edge meets the claw's swing circle) with radius rf, seen square on plate B."""
    E, N = E_AX; e1 = np.array((0, 1., 0)); e2 = np.array(B_UP); dg = bpy.context.evaluated_depsgraph_get(); ev = outer.evaluated_get(dg); me = ev.to_mesh()
    V = np.array([list(outer.matrix_world @ v.co) for v in me.vertices]); ev.to_mesh_clear(); d = V - E; A = d @ e1; B = d @ e2
    aa = np.arange(0, 60, 1.0); top = np.array([B[np.abs(A - a) < 1.0].max() if (np.abs(A - a) < 1.0).any() else np.nan for a in aa])
    ok = ~np.isnan(top); g = aa[ok] ** 2 + top[ok] ** 2 - r * r; i = int(np.argmax(g > 0)); at, bt = aa[ok][i], top[ok][i]          # tip (a, b)
    sel = ok & (aa > at + 2) & (aa < at + 14); k, c0 = np.polyfit(aa[sel], top[sel], 1); nrm = np.array((-k, 1.0)) / math.hypot(k, 1)   # upper edge: b = k a + c0
    best = None
    for ph in np.linspace(0, math.pi / 2, 2000):
        C = (r + rf) * np.array((math.cos(ph), math.sin(ph))); dist = (k * C[0] + c0 - C[1]) / math.hypot(k, 1)       # C below the edge by dist
        if best is None or abs(dist - rf) < best[0]: best = (abs(dist - rf), C)
    C = best[1]; A1 = C * r / (r + rf); A2 = C + rf * nrm; T = C + (np.array((at, bt)) - C) * 3.0
    a1 = math.atan2(*(A1 - C)[::-1]); a2 = math.atan2(*(A2 - C)[::-1])
    if a2 - a1 > math.pi: a2 -= 2 * math.pi
    if a1 - a2 > math.pi: a2 += 2 * math.pi
    sp = 0.5 if shrink else 0.0; arc = [C + (rf - shrink) * np.array((math.cos(t), math.sin(t))) for t in np.linspace(min(a1, a2) - sp, max(a1, a2) + sp, 13)]; out = []
    for j in range(12):
        bm = bmesh.new()
        for q in (T, arc[j], arc[j + 1]):
            for hh in (-70, 70): bm.verts.new(E + q[0] * e1 + q[1] * e2 + hh * N)
        bmesh.ops.convex_hull(bm, input=bm.verts); bmesh.ops.recalc_face_normals(bm, faces=bm.faces); out.append(world_obj(f'cutF {tag} {j}', bm, cc, sh))
    return out, dict(tip=[round(float(at), 1), round(float(bt), 1)], centre=[round(float(C[0]), 1), round(float(C[1]), 1)])
def make_fore12(r=None):
    """forearm shell alone (claw and upper arm untouched). r = claw swing radius + gap (default: measured from 'OUTER claw')."""
    set_pose(); sh = piv('SHOULDER'); cc = cutters_coll('forearm_cutters')
    r = r or palm_radius() + SOCKET_GAP
    outer = loft4('OUTER forearm', FORE['st'], B_UP, sh, FORE['n']); res = dict(roll=round_end(outer, r))
    o, inner = shell_from(outer, 'SHELL forearm', None, 'forearm_cutters'); cut = []
    for i, S in enumerate(slices(world_pts(bpy.data.objects['arm__Plate_B']), 8, axis=1)): cut.append(world_obj(f'cutF B {i}', prism_dir(S, SLIDE, 60), cc, sh))
    for i, S in enumerate(slices(world_pts(bpy.data.objects['arm__Plate_A']), 6)): cut.append(world_obj(f'cutF A {i}', prism_dir(S, SLIDE, 60), cc, sh))
    big = cyl_about_elbow(r + WALL, 'cup wall', cc, sh); _apply(inner, big, 'DIFFERENCE', 'EXACT')
    m = inner.modifiers.new('vox', 'REMESH'); m.mode = 'VOXEL'; m.voxel_size = 0.35       # the rolled end folds the offset skin: make it one clean solid again
    inner.data = bpy.data.meshes.new_from_object(inner.evaluated_get(bpy.context.evaluated_depsgraph_get())); inner.modifiers.clear()
    for c in nose_fillet(outer, r, cc, sh, shrink=WALL, tag='nose inner')[0]: _apply(inner, c, 'DIFFERENCE', 'MANIFOLD'); bpy.data.objects.remove(c)   # keep the nose tip solid
    res['inner_cm3'] = round(mesh_volume(inner.data)[0] / 1000, 1)
    cut.append(cyl_about_elbow(r, 'cutF socket', cc, sh)); hide([big])
    nc, res['nose'] = nose_fillet(outer, r, cc, sh); cut += nc
    res.update(finish(o, cut + [inner], outer)); res['vox'] = voxel(o, 0.25)
    E, N = E_AX; tip = res['nose']['tip']; Mw = o.matrix_world; bm = bmesh.new(); bm.from_mesh(o.data)       # soften the crease around the rounded nose
    vs = [v for v in bm.verts if (lambda d: math.hypot(d @ np.array((0, 1., 0)) - tip[0], d @ np.array(B_UP) - tip[1]) < 9.0)(np.array(Mw @ v.co) - E)]
    for i in range(10): bmesh.ops.smooth_vert(bm, verts=vs, factor=0.5, use_axis_x=True, use_axis_y=True, use_axis_z=True)
    bm.to_mesh(o.data); bm.free(); o.data.update()
    res['socket_r'] = round(r, 1); return o, res
def build12():
    outers5(); r = {}
    o, r['claw'] = make_claw11(); r['fore'] = make_fore12()[1]; r['upper'] = make_upper5()[1]
    return r
