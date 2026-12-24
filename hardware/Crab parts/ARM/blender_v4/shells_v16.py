# Crab arm shells v16: shell 2 = MILAN'S OWN SCULPT (20 Dec 19:46), smoothed. His sculpted mesh is kept untouched as 'SHELL forearm MILAN sculpt'
# (hidden) and in crab_arm_shells_v4_MILAN_SCULPT_20dec.blend. Cloud step (/tmp/ms/build.py): his surface -> solid (convex hull per y slice of
# the surface voxels, 0.4 mm grid) -> signed distance, Gaussian smoothing -> v16_outer.ply; hollow = that solid 1.8 mm smaller -> v16_inner.ply.
import bpy, bmesh, os, math
import numpy as np
D = r"C:/Users/milan/Documents/GitHub/2026_Groep_4/hardware/Crab parts/ARM/blender_v4"
exec(open(os.path.join(D, 'shells_v15.py')).read())
B_CLR = 0.25
_DIRS = np.array([d for d in [(1,0,0),(-1,0,0),(0,1,0),(0,-1,0),(0,0,1),(0,0,-1)] + [(i,j,k) for i in (-1,1) for j in (-1,1) for k in (-1,1)]], float)
_DIRS /= np.linalg.norm(_DIRS, axis=1)[:, None]
def _hull_bm(P):
    bm = bmesh.new()
    for p in P: bm.verts.new(p)
    bmesh.ops.convex_hull(bm, input=bm.verts)
    for v in [v for v in bm.verts if not v.link_faces]: bm.verts.remove(v)
    bmesh.ops.recalc_face_normals(bm, faces=bm.faces); return bm
def sweep_hull(S, vec, clr):
    """exact convex hull of a slice swept along vec (prism_dir has flat end caps square to the sweep: on a sloping plate face those make a staircase = teeth on the lip)."""
    b0 = _hull_bm(S); H = np.array([list(v.co) for v in b0.verts]); b0.free()
    Q = np.vstack([H + clr * d for d in _DIRS]); return _hull_bm(np.vstack([Q, Q + np.asarray(vec, float)]))
LIP_MIN, LIP_Y = 1.2, 33.0
def _ply(name, path, parent, coll, mat=False):
    old = bpy.data.objects.get(name)
    if old: bpy.data.objects.remove(old)
    bpy.ops.wm.ply_import(filepath=os.path.join(D, path)); src = bpy.context.selected_objects[0]
    bm = bmesh.new(); bm.from_mesh(src.data); bm.transform(src.matrix_world); bpy.data.objects.remove(src)
    bmesh.ops.recalc_face_normals(bm, faces=bm.faces); o = world_obj(name, bm, coll, parent)
    if mat: o.data.materials.append(bpy.data.materials.get('cover'))
    for p in o.data.polygons: p.use_smooth = True
    return o
def make_fore16(r_claw=34.4):
    set_pose(); sh = piv('SHOULDER'); cc = cutters_coll('forearm_cutters'); cov = bpy.data.collections['crab_covers']
    mil = bpy.data.objects.get('SHELL forearm')
    if mil and not bpy.data.objects.get('SHELL forearm MILAN sculpt'):
        mil.name = 'SHELL forearm MILAN sculpt'; mil.hide_set(True); mil.hide_render = True
    elif mil: bpy.data.objects.remove(mil)
    outer = _ply('OUTER forearm', 'v16_outer.ply', sh, cov, True); res = dict(air_to_claw_swing=swing_clearance(outer, r_claw))
    o = bpy.data.objects.new('SHELL forearm', outer.data.copy()); cov.objects.link(o)
    o.parent = sh; o.matrix_parent_inverse = outer.matrix_parent_inverse.copy(); o.matrix_basis = outer.matrix_basis.copy()
    inner = _ply('SHELL forearm inner', 'v16_inner.ply', sh, cc); cut = [inner]
    PB = world_pts(bpy.data.objects['arm__Plate_B']); ed = np.linspace(PB[:, 1].min(), PB[:, 1].max(), 29)
    for i in range(28):          # slices OVERLAP by 1 mm: without it thin fins stay between the slices and show as teeth on the lip
        S = PB[(PB[:, 1] >= ed[i] - 1.0) & (PB[:, 1] <= ed[i + 1] + 1.0)]
        if len(S) < 8: continue
        cut.append(world_obj(f'cutF B {i}', sweep_hull(S, np.array(SLIDE) * 60, B_CLR), cc, sh))
        # (a slab cut above the plate to stop the lip was tried and removed: it left 0.3 mm skins = teeth)
    for i, S in enumerate(slices(world_pts(bpy.data.objects['arm__Plate_A']), 6)): cut.append(world_obj(f'cutF A {i}', prism_dir(S, SLIDE, 60), cc, sh))
    res.update(finish(o, cut, outer)); res['vox'] = voxel(o, 0.2); return o, res
