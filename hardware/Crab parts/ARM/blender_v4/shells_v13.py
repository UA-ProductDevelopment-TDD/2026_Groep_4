# Crab arm shells v13 (Milan 20 Dec 19:00, red drawing over a screenshot): shell 2 "just a little more like this":
#  - its TOP part slides further out toward the claw: a tongue along plate B's upper edge that carries on inside the claw's swing circle.
#    It can, because it stays below the claw's underside there (tongue top at TONGUE_H above the elbow plane, claw underside at 3.98, so 1.2 mm of air).
#  - the whole shell fuller and rounder: more bulge (a+), more belly (b-), rounder section (n 2.0), longer roll toward the claw.
import bpy, bmesh, os, math
import numpy as np
D = r"C:/Users/milan/Documents/GitHub/2026_Groep_4/hardware/Crab parts/ARM/blender_v4"
exec(open(os.path.join(D, 'shells_v12.py')).read())
FORE = dict(n=2.0, st=[    # x, y, z, a+ (outer), a- (inner), b+ (up along B), b- (belly)
    (-26, 76.9, 25.3, 3, 2, 5, 5), (-29, 76.9, 25.5, 7.5, 3, 11, 11), (-38, 76.9, 26.1, 9.5, 3, 13.5, 13.5), (-47, 76.7, 26.6, 11.5, 3.5, 15.5, 16.5),
    (-54.5, 75.5, 27, 14, 4, 17, 19.5), (-60.3, 72, 27, 16, 4.5, 18, 22.5), (-62.6, 65, 26.5, 15.5, 5, 19, 26), (-61.2, 57, 24.4, 15, 5.5, 20, 28.5),
    (-59, 49, 21.8, 14.5, 5.5, 20.5, 29), (-57.2, 41, 19.3, 13.5, 5.5, 21, 28), (-56.2, 33, 17.4, 12.5, 5, 21.5, 25), (-55.6, 26, 16, 11, 5, 21, 20),
    (-55.2, 19, 14.6, 9, 5, 19.5, 13.5), (-55.0, 12, 13.2, 7, 4.5, 17, 8), (-54.9, 5, 11.8, 6, 4, 13.5, 6), (-54.8, -1, 10.6, 4, 3, 7, 4)])
ROLL, TONGUE_H, TONGUE_B = 22.0, 2.8, 15.0     # tongue: only above TONGUE_B (mm up along B from the elbow axis: clear of the elbow servo), top at TONGUE_H
def socket_cutters(r, cc, sh):
    """the claw's swing space: full cylinder below TONGUE_B, but only above TONGUE_H where the tongue runs."""
    E, N = E_AX; e1 = np.array((0, 1., 0)); e2 = np.array(B_UP); out = []
    for nm, pts, h0 in (('socket low', [(r * math.cos(t), r * math.sin(t)) for t in np.linspace(0, 2 * math.pi, 97) if r * math.sin(t) <= TONGUE_B] +
                         [(s * math.sqrt(r * r - TONGUE_B ** 2), TONGUE_B) for s in (-1, 1)], -70.0),
                        ('socket top', [(r * math.cos(t), r * math.sin(t)) for t in np.linspace(0, 2 * math.pi, 97)], TONGUE_H)):
        bm = bmesh.new()
        for a, b in pts:
            for hh in (h0, 70.0): bm.verts.new(E + a * e1 + b * e2 + hh * N)
        bmesh.ops.convex_hull(bm, input=bm.verts); bmesh.ops.recalc_face_normals(bm, faces=bm.faces); out.append(world_obj(f'cutF {nm}', bm, cc, sh))
    return out
def make_fore13(r=None):
    set_pose(); sh = piv('SHOULDER'); cc = cutters_coll('forearm_cutters')
    r = r or palm_radius() + SOCKET_GAP
    outer = loft4('OUTER forearm', FORE['st'], B_UP, sh, FORE['n']); res = dict(roll=round_end(outer, r))
    o, inner = shell_from(outer, 'SHELL forearm', None, 'forearm_cutters'); cut = []; bpy.data.objects.remove(inner)
    # hollow = the same loft WALL smaller, rolled the same way (a normal-offset copy folds over itself at the rolled end and the boolean drops it)
    g = globals(); lip = g['LIP_OVER_B']; g['LIP_OVER_B'] = lip - WALL
    inner = loft4('SHELL forearm inner', [list(q[:3]) + [max(v - WALL, 0.3) for v in q[3:]] for q in FORE['st']], B_UP, sh, FORE['n']); round_end(inner, r); g['LIP_OVER_B'] = lip
    inner.modifiers.clear(); inner.data.materials.clear()
    for i, S in enumerate(slices(world_pts(bpy.data.objects['arm__Plate_B']), 8, axis=1)): cut.append(world_obj(f'cutF B {i}', prism_dir(S, SLIDE, 60), cc, sh))
    for i, S in enumerate(slices(world_pts(bpy.data.objects['arm__Plate_A']), 6)): cut.append(world_obj(f'cutF A {i}', prism_dir(S, SLIDE, 60), cc, sh))
    big = cyl_about_elbow(r + WALL, 'cup wall', cc, sh); _apply(inner, big, 'DIFFERENCE', 'EXACT')
    res['inner_cm3'] = round(mesh_volume(inner.data)[0] / 1000, 1)
    cut += socket_cutters(r, cc, sh); hide([big])
    res.update(finish(o, cut + [inner], outer)); res['vox'] = voxel(o, 0.25)
    E, N = E_AX; Mw = np.array(o.matrix_world); bm = bmesh.new(); bm.from_mesh(o.data)      # soften the edges where the swing space cuts the skin (outer side only)
    W = np.array([v.co[:] for v in bm.verts]) @ Mw[:3, :3].T + Mw[:3, 3]; d = W - E; h = d @ N; rho = np.linalg.norm(d - np.outer(h, N), axis=1)
    vs = [v for v, ok in zip(bm.verts, (rho < r + 2.5) & (h > 0.5)) if ok]
    for i in range(8): bmesh.ops.smooth_vert(bm, verts=vs, factor=0.5, use_axis_x=True, use_axis_y=True, use_axis_z=True)
    bm.to_mesh(o.data); bm.free(); o.data.update()
    res['socket_r'] = round(r, 1); return o, res
def build13():
    outers5(); r = {}
    o, r['claw'] = make_claw11(); r['fore'] = make_fore13()[1]; r['upper'] = make_upper5()[1]
    return r
