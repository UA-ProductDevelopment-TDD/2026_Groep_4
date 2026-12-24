# Crab arm shells v5 (Milan 18 Dec 17:20): segmented like a crab arm.
#   SHELL 1 upper arm : over plate A, stops well before the corner, open cuff end.
#   SHELL 2 forearm   : comes out of shell 1's cuff, wraps the corner over A's end and plate B, ends in a socket for the claw.
#   SHELL 3 claw      : small, SOLID cover that sits tight on the PLA claw, holds the servo down (no strap), fingers come out.
import bpy, bmesh, os, math
import numpy as np
from mathutils import Matrix, Vector
D = r"C:/Users/milan/Documents/GitHub/2026_Groep_4/hardware/Crab parts/ARM/blender_v4"
exec(open(os.path.join(D, 'shells_v4.py')).read())
CLAW = dict(n=4.0, c0=(-2.6, 6.0), st=[   # u, a+ (-v side), a- (+v side), b+ (w up), b- (w down). Tight on the PLA frame (rounded box).
    (1.5, 7, 7, 6, 2), (4, 19, 19, 14.5, 2.5), (9, 22.3, 22.3, 16.5, 2.5), (16, 23, 23, 17, 2.5), (26, 23, 23, 17, 2.5),
    (36, 22.8, 22.8, 17, 2.5), (44, 22, 22.3, 16.5, 2.5), (49, 20.5, 21, 15.5, 2.5), (53, 15, 16.5, 10.5, 2.5)])
UPPER = dict(n=2.4, st=[   # x, y, z, a+ (front), a- (back), b+, b-
    (16, 76.9, 23, 4, 2, 7, 7), (13, 76.9, 23, 9.5, 3, 14.5, 14), (6, 76.9, 23, 12.5, 3, 18, 17), (-4, 76.9, 23.3, 13, 3, 18, 16.5),
    (-16, 76.9, 24.2, 13, 3, 17.5, 15.8), (-28, 76.9, 25.2, 13.2, 3, 17.8, 16), (-36, 76.9, 25.8, 12.8, 3, 17.5, 15.8),
    (-42, 76.9, 26.2, 11, 3, 15.5, 14.5), (-45, 76.9, 26.4, 6, 2, 8, 8)])
CUFF_X = -39.5
FORE = dict(n=2.3, st=[    # x, y, z, a+ (outer side of the bend), a- (inner side), b+, b-
    (-26, 76.9, 25.3, 3, 2, 5, 5), (-29, 76.9, 25.5, 7.5, 3, 11, 11), (-40, 76.9, 26.2, 9.5, 3, 13.5, 13.5), (-52, 77.2, 27, 10.5, 3, 15.5, 15.5),
    (-61, 76.3, 27, 11.5, 4.5, 17, 17), (-64.5, 68.5, 26.9, 9, 7.5, 17.5, 17), (-61, 59, 24.8, 8, 7.5, 17, 16.5), (-58.5, 49, 21.6, 8, 5.5, 16, 16),
    (-56.8, 40, 19, 8, 5.5, 15.5, 15.5), (-56, 33, 17.3, 7.5, 5, 14.5, 14.5), (-55.7, 28, 16.5, 3, 3, 6, 6)])
SLIDE = np.array([0.951, -1.0, -0.309]) / np.linalg.norm([0.951, -1.0, -0.309])   # forearm shell slides on from the outer corner
def outers5():
    M = claw_M(); el = piv('ELBOW'); sh = piv('SHOULDER'); v0, w0 = CLAW['c0']; wa = np.array(M.col[2][:3])
    st = [list(M @ Vector((u, v0, w0))) + [ap, am, bp, bmn] for u, ap, am, bp, bmn in CLAW['st']]
    for n in ('OUTER knee', 'SHELL knee', 'SHELL claw', 'SHELL upper arm'):
        if bpy.data.objects.get(n): bpy.data.objects.remove(bpy.data.objects[n])
    return (loft4('OUTER claw', st, wa, el, CLAW['n']), loft4('OUTER forearm', FORE['st'], B_UP, sh, FORE['n']),
            loft4('OUTER upper arm', UPPER['st'], (0, 0, 1), sh, UPPER['n']))
def solid_from(outer, name):
    old = bpy.data.objects.get(name)
    if old: bpy.data.objects.remove(old)
    o = bpy.data.objects.new(name, outer.data.copy()); bpy.data.collections['crab_covers'].objects.link(o)
    o.parent = outer.parent; o.matrix_parent_inverse = Matrix.Identity(4); o.matrix_basis = outer.matrix_basis.copy()
    o.modifiers.new('smooth', 'SUBSURF').levels = 2
    return o
def make_claw5():
    set_pose(); M = claw_M(); el = piv('ELBOW'); cc = cutters_coll('claw_cutters'); outer = bpy.data.objects['OUTER claw']
    o = solid_from(outer, 'SHELL claw'); cut = []
    get = lambda n: local_pts(bpy.data.objects[n], M)
    for n, k, gap in (('claw__claw_frame', 8, 0.3), ('claw__pinion', 2, 0.5), ('claw__pivot_cap', 2, 0.5), ('claw__sock_fixed', 3, 0.4),
                      ('claw__Open_CASCADE_STEP_translator_7_9_5_1', 2, 0.2), ('claw__Open_CASCADE_STEP_translator_7_9_5_2', 2, 0.4)):
        P = get(n); P = P[P[:, 0] < 62]
        if len(P) < 4: continue
        for i, S in enumerate(slices(P, k)): cut.append(mesh_obj(f'cutC {n[6:]} {i}', prism(S, gap=gap), cc, el, M))
    F = np.vstack([get(n) for n in ('claw__moving_finger', 'claw__sock_moving')]); F = F[F[:, 0] < 64]
    for a in range(0, -55, -11):
        for i, S in enumerate(slices(F, 3)):
            cut.append(mesh_obj(f'cutC finger {a} {i}', prism(np.vstack([rot_w(S, a), rot_w(S, max(a - 11, -55))]), gap=0.5), cc, el, M))
    cut.append(mesh_obj('cutC back', box_bm((-30, -50, -30), (90, 50, BACK_W4)), cc, el, M))
    ring = [(32.5 + 13 * math.cos(k * math.pi / 12), 13 * math.sin(k * math.pi / 12), w) for k in range(24) for w in (-12.0, 5.5)]
    cut.append(mesh_obj('cutC elbow boss', prism(ring, gap=0.0, down=-12.0), cc, el, M))
    for i, (u, v) in enumerate(SCREWS):      # M2 clearance + head counterbore from the top
        for nm, r, w0 in (('screw', 1.15, 16.0), ('head', 2.2, 20.3)):
            ring = [(u + r * math.cos(k * math.pi / 8), v + r * math.sin(k * math.pi / 8), w) for k in range(16) for w in (w0, 45.0)]
            cut.append(mesh_obj(f'cutC {nm} {i}', prism(ring, gap=0.0, down=w0), cc, el, M))
    return o, finish(o, cut, outer)
def make_fore5():
    set_pose(); sh = piv('SHOULDER'); cc = cutters_coll('forearm_cutters'); outer = bpy.data.objects['OUTER forearm']
    o, inner = shell_from(outer, 'SHELL forearm', None, 'forearm_cutters'); cut = []
    for i, S in enumerate(slices(world_pts(bpy.data.objects['arm__Plate_B']), 8, axis=1)):
        cut.append(world_obj(f'cutF B {i}', prism_dir(S, SLIDE, 60), cc, sh))
    for i, S in enumerate(slices(world_pts(bpy.data.objects['arm__Plate_A']), 6)):
        cut.append(world_obj(f'cutF A {i}', prism_dir(S, SLIDE, 60), cc, sh))
    r = palm_radius() + SOCKET_GAP; E, N = E_AX; X = np.cross(N, (0, 1, 0)); X /= np.linalg.norm(X)
    ring = [E + r * (math.cos(k * math.pi / 24) * np.array((0, 1., 0)) + math.sin(k * math.pi / 24) * X) + h * N for k in range(48) for h in (-70, 70)]
    bm = bmesh.new()
    for q in ring: bm.verts.new(q)
    bmesh.ops.convex_hull(bm, input=bm.verts); bmesh.ops.recalc_face_normals(bm, faces=bm.faces)
    cut.append(world_obj('cutF socket', bm, cc, sh))
    return o, finish(o, cut + [inner], outer), round(r, 1)
def make_upper5():
    set_pose(); sh = piv('SHOULDER'); cc = cutters_coll('upper_cutters'); outer = bpy.data.objects['OUTER upper arm']
    o, inner = shell_from(outer, 'SHELL upper arm', None, 'upper_cutters'); cut = []
    for i, S in enumerate(slices(world_pts(bpy.data.objects['arm__Plate_A']), 6)):
        cut.append(world_obj(f'cutU A {i}', prism_dir(S, (0, -1, 0), 40), cc, sh))
    cut.append(world_obj('cutU back', box_bm((-120, 0, -60), (40, 74.5, 90)), cc, sh))
    cut.append(world_obj('cutU cuff', box_bm((-120, 0, -60), (CUFF_X, 120, 90)), cc, sh))
    f = bpy.data.objects['OUTER forearm']; f.hide_set(False)
    cut.append(offset_copy(f, 'cutU forearm', 0.5, cc, sh)); f.hide_set(True)
    return o, finish(o, cut + [inner], outer)
