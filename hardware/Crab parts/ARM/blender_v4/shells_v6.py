# Crab arm shells v6 (Milan 18 Dec 17:28): follow the sketch.
#   SHELL claw    : an EGG. Round back on a circle about the elbow axis, fattest in the middle, blunt mouth where the socks come out.
#   SHELL forearm : a BEAN. One flowing bend around the corner, belly hanging below plate B, nose on top toward the claw.
#   SHELL upper arm: as v5. (The lobe at the shoulder in the sketch is a separate part on the mount: later.)
import bpy, bmesh, os, math
import numpy as np
D = r"C:/Users/milan/Documents/GitHub/2026_Groep_4/hardware/Crab parts/ARM/blender_v4"
exec(open(os.path.join(D, 'shells_v5.py')).read())
EGG_R, EGG_W, PIV_U = 37.5, 26.0, 32.5        # back radius about the elbow axis, half width, elbow axis u
def egg_stations():
    v0 = -2.6; rows = []
    #        u,   half width cap, b+ (above w 8), b-
    prof = [(-4.6, 99, 4.0), (-3.2, 99, 7.5), (-0.5, 99, 11.6), (3.5, 99, 13.8), (8.5, 99, 14.5), (15, EGG_W, 14.7), (23, EGG_W - .5, 14.7),
            (31, EGG_W - 1.8, 14.4), (38, EGG_W - 3.2, 14.1), (44, EGG_W - 4.8, 13.8), (49, EGG_W - 6.2, 13.4), (53, EGG_W - 8.5, 12.2), (55.5, EGG_W - 13, 8.5)]
    for u, cap, bp in prof:
        arc = math.sqrt(max(EGG_R ** 2 - (PIV_U - u) ** 2, 1.0))
        ap = min(arc, cap - v0, EGG_W - v0) + v0 if cap > 90 else cap     # -v side: outline at v = -(a+ - v0)... centre v0
        am = min(arc, cap + v0, EGG_W + v0) - v0 if cap > 90 else cap
        rows.append((u, max(ap, 2), max(am, 2), bp, 7.0))
    return rows
CLAW = dict(n=2.3, c0=(-2.6, 8.0), st=egg_stations())
FORE = dict(n=2.2, st=[    # x, y, z, a+ (outer side of the bend), a- (inner), b+ (up along B), b- (down: the belly)
    (-26, 76.9, 25.3, 3, 2, 5, 5), (-29, 76.9, 25.5, 7.5, 3, 11, 11), (-38, 76.9, 26.1, 9.5, 3, 13.5, 13.5), (-47, 76.7, 26.6, 10.5, 3.5, 15, 15.5),
    (-54.5, 75.5, 27, 12.4, 4, 16, 17), (-60.3, 72, 27, 13.6, 4.5, 16.5, 19), (-62.6, 65, 26.5, 11.8, 5, 17, 21), (-61.2, 57, 24.4, 10.5, 5.5, 17, 23),
    (-59, 49, 21.8, 9.5, 5.5, 16.5, 23.5), (-57.2, 41, 19.3, 9.5, 5.5, 16, 22), (-56.2, 33, 17.4, 9, 5, 15, 19), (-54.9, 25, 19.4, 7.5, 4.5, 12, 13),
    (-54.5, 18, 20.5, 4, 3, 6, 6)])
CORE = 1.3      # skin that always stays over the PLA frame; where the frame would come closer, the FRAME gets trimmed (Milan allowed that)
def make_claw6():
    set_pose(); M = claw_M(); el = piv('ELBOW'); cc = cutters_coll('claw_cutters'); outer = bpy.data.objects['OUTER claw']
    o = solid_from(outer, 'SHELL claw'); cut = []
    core = offset_copy(outer, 'claw core', -CORE, cc, el)
    get = lambda n: local_pts(bpy.data.objects[n], M)
    for n, k, gap in (('claw__claw_frame', 8, 0.3), ('claw__pinion', 2, 0.5), ('claw__pivot_cap', 2, 0.5), ('claw__sock_fixed', 3, 0.4),
                      ('claw__Open_CASCADE_STEP_translator_7_9_5_1', 2, 0.2), ('claw__Open_CASCADE_STEP_translator_7_9_5_2', 2, 0.4)):
        P = get(n); P = P[P[:, 0] < 62]
        if len(P) < 4: continue
        if 'frame' in n: P = P[P[:, 0] < 50.5]          # the fixed finger is under its sock
        for i, S in enumerate(slices(P, k)):
            c = mesh_obj(f'cutC {n[6:]} {i}', prism(S, gap=gap), cc, el, M)
            if 'frame' in n:
                m = c.modifiers.new('clip', 'BOOLEAN'); m.operation = 'INTERSECT'; m.object = core; m.solver = 'MANIFOLD'
                me = bpy.data.meshes.new_from_object(c.evaluated_get(bpy.context.evaluated_depsgraph_get())); c.modifiers.clear(); c.data = me
                if len(me.polygons) < 4: bpy.data.objects.remove(c); continue
            cut.append(c)
    F = np.vstack([get(n) for n in ('claw__moving_finger', 'claw__sock_moving')]); F = F[F[:, 0] < 64]
    for a in range(0, -55, -11):
        for i, S in enumerate(slices(F, 3)):
            cut.append(mesh_obj(f'cutC finger {a} {i}', prism(np.vstack([rot_w(S, a), rot_w(S, max(a - 11, -55))]), gap=0.5), cc, el, M))
    cut.append(mesh_obj('cutC back', box_bm((-30, -50, -30), (90, 50, BACK_W4)), cc, el, M))
    ring = [(32.5 + 13 * math.cos(k * math.pi / 12), 13 * math.sin(k * math.pi / 12), w) for k in range(24) for w in (-12.0, 5.5)]
    cut.append(mesh_obj('cutC elbow boss', prism(ring, gap=0.0, down=-12.0), cc, el, M))
    for i, (u, v) in enumerate(SCREWS):
        for nm, r, w0 in (('screw', 1.15, 16.0), ('head', 2.2, 20.6)):
            ring = [(u + r * math.cos(k * math.pi / 8), v + r * math.sin(k * math.pi / 8), w) for k in range(16) for w in (w0, 45.0)]
            cut.append(mesh_obj(f'cutC {nm} {i}', prism(ring, gap=0.0, down=w0), cc, el, M))
    hide([core]); return o, finish(o, cut, outer)
def frame_trim():
    """where the PLA frame would have to be trimmed: frame points closer than CORE to the egg skin (claw coords u, v, w)."""
    set_pose(); M = claw_M(); Mi = M.inverted(); outer = bpy.data.objects['OUTER claw']; outer.hide_set(False)
    dg = bpy.context.evaluated_depsgraph_get(); ev = outer.evaluated_get(dg); bm = bmesh.new(); bm.from_mesh(ev.to_mesh()); ev.to_mesh_clear()
    bm.transform(outer.matrix_world); bm.normal_update(); bvh = BVHTree.FromBMesh(bm); out = []
    for n in ('claw__claw_frame', 'claw__Open_CASCADE_STEP_translator_7_9_5_1'):
        o = bpy.data.objects[n]; worst = 0; pts = []
        for v in o.data.vertices:
            p = o.matrix_world @ v.co; q = Mi @ p
            if q[0] > 50.5 or q[2] < 4.5: continue
            loc, nor, idx, dist = bvh.find_nearest(p); d = dist if (p - loc).dot(nor) < 0 else -dist
            if d < CORE: pts.append((round(q[0]), round(q[1]), round(q[2]))); worst = max(worst, CORE - d)
        out.append((n[-10:], len(pts), round(worst, 1), sorted(set(pts))[:40]))
    bm.free(); outer.hide_set(True); return out
def build6():
    outers5(); r = {}
    r['claw'] = make_claw6()[1]; f = make_fore5(); r['fore'] = f[1]; r['socket_r'] = f[2]; r['upper'] = make_upper5()[1]
    return r
