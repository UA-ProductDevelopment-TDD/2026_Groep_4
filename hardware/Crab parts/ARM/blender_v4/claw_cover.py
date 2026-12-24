# Claw cover v3: a hollow palm shell that slides over the whole claw from the outer side (claw-local +w).
# Open back (w < BACK_W, the plate-B side), open front (u > FRONT_U) where the black TPU socks come out,
# cavity = every claw part projected along w (so it slides straight on) + the moving finger's opening sweep.
# Sits on the servo strap; the 2 strap M2 screws go through its roof. Run inside Blender after covers.py.
import bpy, bmesh, json, os, math
import numpy as np
from mathutils import Matrix, Vector
D = r"C:/Users/milan/Documents/GitHub/2026_Groep_4/hardware/Crab parts/ARM/blender_v4"
exec(open(os.path.join(D, 'covers.py')).read())
BACK_W, FRONT_U, GAP = 3.5, 47.0, 0.4
PIVOT = (40.91, -9.0)              # moving finger pivot (u, v), axis along w
OPEN = (0, -55)                    # finger opening range, deg (negative = opens away from the fixed finger)
SCREWS = [(18.55, -18.1), (18.55, 12.1)]
PALM = [  # u, half v, half w  around (v -2.5, w 9), superellipse
    (0.5, 9, 7), (3.5, 19, 13.5), (10, 22.5, 15.5), (20, 23.5, 16), (30, 23.5, 16), (40, 22.5, 15.5), (50, 21.5, 15)]
C0 = (-2.5, 9.0)
def claw_M():
    return Matrix(json.load(open(os.path.join(D, 'parts', 'parts.json')))['world_mm']['claw__claw_frame'])
def local_pts(o, M):
    Mi = M.inverted() @ o.matrix_world
    return np.array([list(Mi @ v.co) for v in o.data.vertices])
def mesh_obj(name, bm, coll, parent, M):
    if bm is None: return None
    me = bpy.data.meshes.new(name); bm.to_mesh(me); bm.free()
    old = bpy.data.objects.get(name)
    if old: bpy.data.objects.remove(old)
    o = bpy.data.objects.new(name, me); coll.objects.link(o)
    o.parent = parent; o.matrix_parent_inverse = Matrix.Identity(4); o.matrix_basis = parent.matrix_world.inverted() @ M
    return o
def prism(P, gap=GAP, down=-12.0):
    """convex hull of points P (claw-local) grown by gap and extended straight down to w=down."""
    P = np.asarray(P)
    if len(P) > 500: P = P[np.random.default_rng(1).choice(len(P), 500, replace=False)]
    Q = np.vstack([P, np.c_[P[:, 0], P[:, 1], np.full(len(P), down)]])
    bm = bmesh.new()
    for p in Q: bm.verts.new(p)
    bmesh.ops.convex_hull(bm, input=bm.verts)
    bmesh.ops.delete(bm, geom=[v for v in bm.verts if not v.link_faces], context='VERTS')
    bmesh.ops.recalc_face_normals(bm, faces=bm.faces); bm.normal_update()
    c = sum((v.co for v in bm.verts), Vector()) / len(bm.verts)
    for v in bm.verts: v.co += (v.co - c).normalized() * gap
    if len(bm.faces) < 4 or abs(bm.calc_volume()) < 1.0: bm.free(); return None
    return bm
def slices(P, n, axis=0):
    t = P[:, axis]; e = np.linspace(t.min(), t.max(), n + 1); out = []
    for i in range(n):
        m = (t >= e[i] - 0.5) & (t <= e[i + 1] + 0.5)
        if m.sum() >= 4: out.append(P[m])
    return out
def rot_w(P, deg):
    a = math.radians(deg); c, s = math.cos(a), math.sin(a); Q = P.copy()
    du, dv = P[:, 0] - PIVOT[0], P[:, 1] - PIVOT[1]
    Q[:, 0] = PIVOT[0] + c * du - s * dv; Q[:, 1] = PIVOT[1] + s * du + c * dv; return Q
def build():
    set_pose(); M = claw_M(); el = piv('ELBOW')
    cc = bpy.data.collections.get('claw_cover_cutters') or bpy.data.collections.new('claw_cover_cutters')
    if cc.name not in bpy.data.collections['crab_covers'].children: bpy.data.collections['crab_covers'].children.link(cc)
    for o in list(cc.objects): bpy.data.objects.remove(o)
    cutters = []
    get = lambda n: local_pts(bpy.data.objects[n], M)
    static = ['claw__claw_frame', 'claw__servo_strap', 'claw__pinion', 'claw__pivot_cap', 'claw__sock_fixed',
              'claw__Open_CASCADE_STEP_translator_7_9_5_1', 'claw__Open_CASCADE_STEP_translator_7_9_5_2',
              'claw__Open_CASCADE_STEP_translator_7_9_5_3']
    for n in static:
        P = get(n); P = P[P[:, 0] < FRONT_U + 8]
        if len(P) < 4: continue
        for i, S in enumerate(slices(P, 6 if 'frame' in n else 2)):
            cutters.append(mesh_obj(f'cut {n[6:]} {i}', prism(S), cc, el, M))
    # moving finger + its sock + cap, swept over the opening range (hull per 10 deg step, per slice)
    F = np.vstack([get(n) for n in ('claw__moving_finger', 'claw__sock_moving')]); F = F[F[:, 0] < FRONT_U + 10]
    for a in range(OPEN[0], OPEN[1] - 1, -11):
        for i, S in enumerate(slices(F, 2)):
            S2 = np.vstack([rot_w(S, a), rot_w(S, max(a - 11, OPEN[1]))])
            cutters.append(mesh_obj(f'cut finger {a} {i}', prism(S2), cc, el, M))
    # back + front opening
    for name, lo, hi in (('cut back', (-20, -40, -30), (80, 40, BACK_W)), ('cut front', (FRONT_U, -40, -30), (90, 40, 40))):
        bm = bmesh.new(); bmesh.ops.create_cube(bm, size=1)
        for v in bm.verts: v.co = Vector([lo[k] if v.co[k] < 0 else hi[k] for k in range(3)])
        bmesh.ops.recalc_face_normals(bm, faces=bm.faces)
        cutters.append(mesh_obj(name, bm, cc, el, M))
    # elbow servo boss under the claw: keep the cover's back rim 1.5 mm higher around the elbow axis
    ring = [(32.5 + 13 * math.cos(k * math.pi / 12), 13 * math.sin(k * math.pi / 12), w) for k in range(24) for w in (-12.0, 5.5)]
    cutters.append(mesh_obj('cut elbow boss', prism(ring, gap=0.0, down=-12.0), cc, el, M))
    for i, (u, v) in enumerate(SCREWS):
        ring = [(u + 1.1 * math.cos(k * math.pi / 8), v + 1.1 * math.sin(k * math.pi / 8), w) for k in range(16) for w in (19.0, 34.0)]
        bm = prism(ring, gap=0.0, down=19.0)
        cutters.append(mesh_obj(f'cut screw {i + 1}', bm, cc, el, M))
    cutters = [o for o in cutters if o is not None]
    for o in cutters: o.display_type = 'WIRE'; o.hide_render = True; o.hide_set(True)
    # outer palm
    va = np.array(M.col[1][:3]); wa = np.array(M.col[2][:3])
    shell = loft('COVER claw', [(list(M @ Vector((u, C0[0], C0[1]))), va, wa, sv, sw) for u, sv, sw in PALM], el, n=3.0)
    for k in ('COVER claw servo', 'CLAW COVER screw 1 (M2 marker)', 'CLAW COVER screw 2 (M2 marker)'):
        if bpy.data.objects.get(k): bpy.data.objects.remove(bpy.data.objects[k])
    set_pose(); return shell, cutters
def bake(obj, cutters, solver='EXACT'):
    """apply subsurf + boolean cuts without operators (works in any mode): result replaces obj's mesh."""
    for c in cutters:
        m = obj.modifiers.new('cut ' + c.name, 'BOOLEAN'); m.operation = 'DIFFERENCE'; m.object = c; m.solver = solver
    dg = bpy.context.evaluated_depsgraph_get(); ev = obj.evaluated_get(dg)
    me = bpy.data.meshes.new_from_object(ev); old = obj.data; obj.data = me
    for m in list(obj.modifiers): obj.modifiers.remove(m)
    if old.users == 0: bpy.data.meshes.remove(old)
    return len(me.polygons)
WALL_C = 1.8
def hollow_claw():
    """rebuild the claw cover as a 1.8 mm shell; solid columns (r 3) stay around the 2 strap screws."""
    shell, cut = build(); set_pose(); M = claw_M(); el = piv('ELBOW'); cc = bpy.data.collections['claw_cover_cutters']
    dg = bpy.context.evaluated_depsgraph_get(); ev = shell.evaluated_get(dg)
    bm = bmesh.new(); bm.from_mesh(ev.to_mesh()); ev.to_mesh_clear(); bm.normal_update()
    for v in bm.verts: v.co += v.normal * -WALL_C
    bm.transform(shell.matrix_world)
    inner = mesh_obj('cut inner', bm, cc, el, Matrix.Identity(4))
    bosses = []
    for i, (u, v) in enumerate(SCREWS):
        ring = [(u + 3.0 * math.cos(k * math.pi / 8), v + 3.0 * math.sin(k * math.pi / 8), w) for k in range(16) for w in (19.9, 40.0)]
        bosses.append(mesh_obj(f'boss {i + 1}', prism(ring, gap=0.0, down=19.9), cc, el, M))
    bake(inner, bosses, solver='MANIFOLD')
    for b in bosses: bpy.data.objects.remove(b)
    cut.append(inner)
    for o in cut: o.display_type = 'WIRE'; o.hide_render = True; o.hide_set(True)
    return shell, bake(shell, cut, solver='MANIFOLD')
