# Arm covers v3: hollow shells (wall WALL) that slide onto the functional parts.
#  upper arm  = shell over plate A, open toward the body (y < A_BACK_Y); the lower arm comes out of it.
#  lower arm  = curved shell over plate B + elbow servo, open toward the body (x > B_BACK_X).
# cavities = parts projected along the slide direction, so each shell slides straight on.
import bpy, bmesh, os, math
import numpy as np
from mathutils import Matrix, Vector
D = r"C:/Users/milan/Documents/GitHub/2026_Groep_4/hardware/Crab parts/ARM/blender_v4"
exec(open(os.path.join(D, 'claw_cover.py')).read())
WALL, A_BACK_Y, B_BACK_X = 1.8, 73.9, -44.0
def world_pts(o):
    return np.array([list(o.matrix_world @ v.co) for v in o.data.vertices])
def prism_dir(P, d, far, gap=GAP):
    """hull of P (world) grown by gap, swept along unit vector d by `far` mm."""
    P = np.asarray(P)
    if len(P) > 500: P = P[np.random.default_rng(2).choice(len(P), 500, replace=False)]
    Q = np.vstack([P, P + np.asarray(d) * far])
    bm = bmesh.new()
    for p in Q: bm.verts.new(p)
    bmesh.ops.convex_hull(bm, input=bm.verts)
    bmesh.ops.delete(bm, geom=[v for v in bm.verts if not v.link_faces], context='VERTS')
    bmesh.ops.recalc_face_normals(bm, faces=bm.faces)
    c = sum((v.co for v in bm.verts), Vector()) / len(bm.verts)
    for v in bm.verts: v.co += (v.co - c).normalized() * gap
    if len(bm.faces) < 4 or abs(bm.calc_volume()) < 1.0: bm.free(); return None
    return bm
def box_bm(lo, hi):
    bm = bmesh.new(); bmesh.ops.create_cube(bm, size=1)
    for v in bm.verts: v.co = Vector([lo[k] if v.co[k] < 0 else hi[k] for k in range(3)])
    bmesh.ops.recalc_face_normals(bm, faces=bm.faces); return bm
def world_obj(name, bm, coll, parent):
    return mesh_obj(name, bm, coll, parent, Matrix.Identity(4))
def offset_copy(src, name, dist, coll, parent):
    """smoothed (evaluated) copy of src, every vertex moved dist along its normal (negative = inward)."""
    dg = bpy.context.evaluated_depsgraph_get(); ev = src.evaluated_get(dg)
    bm = bmesh.new(); bm.from_mesh(ev.to_mesh()); ev.to_mesh_clear()
    bm.transform(src.matrix_world); bm.normal_update()
    for v in bm.verts: v.co += v.normal * dist
    return world_obj(name, bm, coll, parent)
def cutters_coll(name):
    cc = bpy.data.collections.get(name) or bpy.data.collections.new(name)
    if cc.name not in bpy.data.collections['crab_covers'].children: bpy.data.collections['crab_covers'].children.link(cc)
    for o in list(cc.objects): bpy.data.objects.remove(o)
    return cc
def hide(objs):
    for o in objs:
        if o: o.display_type = 'WIRE'; o.hide_render = True; o.hide_set(True)
def make_arm(which):
    """build one arm shell. Outer lofts must already exist and be pushed clear (covers.py)."""
    set_pose(); sh = piv('SHOULDER')
    if which == 'upper':
        src = bpy.data.objects['COVER upper arm']; cc = cutters_coll('upper_arm_cutters'); name = 'SHELL upper arm'
        cut = []
        for i, S in enumerate(slices(world_pts(bpy.data.objects['arm__Plate_A']), 6)):
            cut.append(world_obj(f'cutA plate {i}', prism_dir(S, (0, -1, 0), 40), cc, sh))
        cut.append(world_obj('cutA back', box_bm((-120, 0, -60), (40, A_BACK_Y, 90)), cc, sh))
        # the lower arm comes out of the upper arm: hollow out room for its start (+0.6 gap)
        cut.append(offset_copy(bpy.data.objects['COVER elbow bean'], 'cutA lower arm', 0.6, cc, sh))
    else:
        src = bpy.data.objects['COVER elbow bean']; cc = cutters_coll('lower_arm_cutters'); name = 'SHELL lower arm'
        cut = []
        for n in ('arm__Plate_B', 'arm__Open_CASCADE_STEP_translator_7_9_1_1', 'arm__Open_CASCADE_STEP_translator_7_9_1_2'):
            for i, S in enumerate(slices(world_pts(bpy.data.objects[n]), 8 if 'Plate' in n else 3, axis=1)):
                cut.append(world_obj(f'cutB {n[5:]} {i}', prism_dir(S, (1, 0, 0), 60), cc, sh))
        cut.append(world_obj('cutB back', box_bm((B_BACK_X, -60, -60), (60, 120, 90)), cc, sh))
    inner = offset_copy(src, f'cut{which[0].upper()} inner', -WALL, cc, sh)
    cut = [c for c in cut if c] + [inner]
    hide(cut)
    old = bpy.data.objects.get(name)
    if old: bpy.data.objects.remove(old)
    o = bpy.data.objects.new(name, src.data.copy()); bpy.data.collections['crab_covers'].objects.link(o)
    o.parent = sh; o.matrix_parent_inverse = Matrix.Identity(4); o.matrix_basis = src.matrix_basis.copy()
    o.modifiers.new('smooth', 'SUBSURF').levels = 2
    n = bake(o, cut, solver='MANIFOLD')
    src.hide_set(True); src.hide_render = True
    return o, n
