# Crab arm shells v9 (Milan 20 Dec):
#  - claw frame: trim ONLY the walls around the servo (his blue zone, u < 33, above the floor). The back/floor, the pivot area and the
#    fixed finger stay exactly as designed. The egg is sized to swallow the untouched front of the frame.
#  - upper arm shell much more bulbous; the second shell comes out of it, broadens toward the claw and cups the egg.
#  - cleanup(): delete every helper object (cutters, lofts, cores) from the file.
import bpy, bmesh, os, math
import numpy as np
D = r"C:/Users/milan/Documents/GitHub/2026_Groep_4/hardware/Crab parts/ARM/blender_v4"
exec(open(os.path.join(D, 'shells_v8.py')).read())
TRIM_U, FINGER_U, FLOOR_W, LOW_W = 33.0, 47.0, 5.8, 12.0
TRIM = False    # the small egg fits over the ORIGINAL frame (thinnest skin 0.5 mm on two top wall edges), so the frame is not modified at all
# Egg sized on the servo (small). Frame rules (Milan's blue/red sketch, 20 Dec): the floor (back) is never cut; the fixed finger (u > 47)
# is never cut; between the servo and the fingers (u 33..47) only the top (w > 12) may be chamfered; around the servo (u < 33) the walls
# may be trimmed. Nothing is ever cut from the servo. In practice only top edges come off.
EGG = dict(uc=19.4, back=24.0, front=40.0, W=23.0, H=12.0, Hb=20.0, p=2.4)
def egg_stations():
    e = EGG; rows = []
    us = [e['uc'] - e['back'] * math.sin(t) for t in np.linspace(math.radians(86), 0, 8)] + \
         [e['uc'] + e['front'] * math.sin(t) for t in np.linspace(0, math.radians(80), 11)[1:]]
    for u in us:
        L = e['back'] if u < e['uc'] else e['front']
        k = max(1 - (abs(u - e['uc']) / L) ** e['p'], 0.0) ** (1 / e['p'])
        rows.append((u, max(e['W'] * k, 1.5), max(e['W'] * k, 1.5), max(e['H'] * k, 1.2), max(e['Hb'] * k, 1.2)))
    return rows
CLAW = dict(n=EGG['p'], c0=(-2.6, 11.0), st=egg_stations())
UPPER = dict(n=2.3, st=[   # x, y, z, a+ (front), a- (back), b+, b-   : bulbous, narrowing to the cuff
    (17, 76.9, 23, 4, 2, 7, 7), (14, 76.9, 23, 11, 3, 15, 15), (7, 76.9, 23, 15, 3, 20, 19.5), (-4, 76.9, 23.3, 17, 3, 22, 21),
    (-16, 76.9, 24.2, 17.5, 3, 22, 20.5), (-27, 76.9, 25.2, 16.5, 3, 20.5, 19), (-35, 76.9, 25.8, 14.5, 3, 18, 17),
    (-41, 76.9, 26.2, 11.5, 3, 15, 14.5), (-44.5, 76.9, 26.4, 6, 2, 8, 8)])
FORE = dict(n=2.2, st=[    # x, y, z, a+ (outer side of the bend), a- (inner), b+ (up along B), b- (down: belly). Broadens toward the claw.
    (-26, 76.9, 25.3, 3, 2, 5, 5), (-29, 76.9, 25.5, 7.5, 3, 11, 11), (-38, 76.9, 26.1, 9.5, 3, 13.5, 13.5), (-47, 76.7, 26.6, 11, 3.5, 15.5, 16),
    (-54.5, 75.5, 27, 12.8, 4, 17, 18.5), (-60.3, 72, 27, 14, 4.5, 18, 21), (-62.6, 65, 26.5, 12.5, 5, 19, 23.5), (-61.2, 57, 24.4, 11.5, 5.5, 20, 25.5),
    (-59, 49, 21.8, 11, 5.5, 20.5, 26), (-57.2, 41, 19.3, 10.5, 5.5, 20.5, 25), (-56.2, 33, 17.4, 10, 5, 20, 23), (-55.6, 26, 16, 9, 5, 18.5, 20),
    (-55.2, 19, 14.6, 6, 4, 11, 12)])
def _apply(o, other, op, solver='EXACT'):
    m = o.modifiers.new('b', 'BOOLEAN'); m.operation = op; m.object = other; m.solver = solver
    me = bpy.data.meshes.new_from_object(o.evaluated_get(bpy.context.evaluated_depsgraph_get())); o.modifiers.clear(); o.data = me; return o
def keep_volume(outer, cc, el, M):
    """the frame may only be removed OUTSIDE this volume: egg core + everything in front of the servo (u > TRIM_U) + the floor."""
    k = offset_copy(outer, 'frame keep', -CORE, cc, el)
    for nm, lo, hi in (('keep fingers', (FINGER_U, -60, -30), (90, 60, 60)), ('keep floor', (-30, -60, -30), (90, 60, FLOOR_W)),
                       ('keep low front', (TRIM_U, -60, -30), (90, 60, LOW_W))):
        b = mesh_obj(nm, box_bm(lo, hi), cc, el, M); _apply(k, b, 'UNION'); bpy.data.objects.remove(b)
    return k
def make_claw9():
    set_pose(); M = claw_M(); el = piv('ELBOW'); cc = cutters_coll('claw_cutters'); outer = bpy.data.objects['OUTER claw']
    o = solid_from(outer, 'SHELL claw'); cut = []; keep = keep_volume(outer, cc, el, M)
    get = lambda n: local_pts(bpy.data.objects[n], M)
    for n, k, gap in (('claw__claw_frame', 8, 0.3), ('claw__pinion', 2, 0.5), ('claw__pivot_cap', 2, 0.5), ('claw__sock_fixed', 3, 0.4),
                      ('claw__Open_CASCADE_STEP_translator_7_9_5_1', 2, 0.2), ('claw__Open_CASCADE_STEP_translator_7_9_5_2', 2, 0.4)):
        P = get(n); P = P[P[:, 0] < 66]
        if len(P) < 4: continue
        if 'frame' in n: P = P[P[:, 0] < 50.5]          # the fixed finger is under its sock
        for i, S in enumerate(slices(P, k)):
            c = mesh_obj(f'cutC {n[6:]} {i}', prism(S, gap=gap), cc, el, M)
            if 'frame' in n and TRIM:
                _apply(c, keep, 'INTERSECT')
                if len(c.data.polygons) < 4: bpy.data.objects.remove(c); continue
            cut.append(c)
    F = np.vstack([get(n) for n in ('claw__moving_finger', 'claw__sock_moving')]); F = F[F[:, 0] < 68]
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
    res = finish(o, cut, outer)
    fr = bpy.data.objects['claw__claw_frame']; old = bpy.data.objects.get('claw frame TRIMMED')
    if old: bpy.data.objects.remove(old)
    fr.hide_render = False; fr.hide_set(False); hide([keep]); return o, res
def build9():
    outers5(); bpy.data.objects['OUTER claw'].hide_set(False); r = {}
    r['claw'] = make_claw9()[1]; f = make_fore5(); r['fore'] = f[1]; r['socket_r'] = f[2]; r['upper'] = make_upper5()[1]
    return r
def cleanup():
    """delete everything that is only a helper: cutters, lofts, cores, empty collections, orphan meshes."""
    n = 0
    for c in list(bpy.data.collections):
        if c.name.endswith('_cutters') or c.name == 'claw_cover_cutters':
            for o in list(c.objects): bpy.data.objects.remove(o); n += 1
            bpy.data.collections.remove(c)
    for o in list(bpy.data.objects):
        if o.name.startswith(('OUTER ', 'COVER ', 'cut', 'post ')) or o.name.endswith(' inner') or o.name in ('claw core', 'frame keep', 'trim zone'):
            bpy.data.objects.remove(o); n += 1
    for me in list(bpy.data.meshes):
        if me.users == 0: bpy.data.meshes.remove(me)
    return n
