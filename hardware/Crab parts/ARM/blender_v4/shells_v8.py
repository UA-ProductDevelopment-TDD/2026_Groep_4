# Crab arm shells v8 (Milan 19 Dec: "better but too big, I can see the corner sticking out; you may remove material from the mount").
# The egg is now sized on the SERVO only (0.6 mm skin at its corners) and also rounds in underneath.
# The PLA claw frame is trimmed to fit inside the egg: 'claw frame TRIMMED' (the original frame object stays in the file, hidden).
import bpy, bmesh, os, math
import numpy as np
D = r"C:/Users/milan/Documents/GitHub/2026_Groep_4/hardware/Crab parts/ARM/blender_v4"
exec(open(os.path.join(D, 'shells_v7.py')).read())
EGG = dict(uc=19.4, back=23.0, front=36.0, W=22.5, H=11.0, p=2.4)
def egg_stations():
    e = EGG; rows = []
    us = [e['uc'] - e['back'] * math.sin(t) for t in np.linspace(math.radians(86), 0, 8)] + \
         [e['uc'] + e['front'] * math.sin(t) for t in np.linspace(0, math.radians(84), 11)[1:]]
    for u in us:
        L = e['back'] if u < e['uc'] else e['front']
        k = max(1 - (abs(u - e['uc']) / L) ** e['p'], 0.0) ** (1 / e['p'])
        rows.append((u, max(e['W'] * k, 1.5), max(e['W'] * k, 1.5), max(e['H'] * k, 1.2), max(e['H'] * k, 1.2)))
    return rows
CLAW = dict(n=EGG['p'], c0=(-2.95, 12.0), st=egg_stations())
def trim_frame():
    """trimmed copy of the PLA claw frame: everything closer than CORE to the egg skin is removed (only where the egg covers it, u < 50.5)."""
    set_pose(); M = claw_M(); el = piv('ELBOW'); cc = bpy.data.collections['claw_cutters']; core = bpy.data.objects['claw core']
    fr = bpy.data.objects['claw__claw_frame']; dg = lambda: bpy.context.evaluated_depsgraph_get()
    zone = mesh_obj('trim zone', box_bm((-30, -60, 3.5), (50.5, 60, 45)), cc, el, M)
    m = zone.modifiers.new('c', 'BOOLEAN'); m.operation = 'DIFFERENCE'; m.object = core; m.solver = 'MANIFOLD'
    zone.data = bpy.data.meshes.new_from_object(zone.evaluated_get(dg())); zone.modifiers.clear()
    old = bpy.data.objects.get('claw frame TRIMMED')
    if old: bpy.data.objects.remove(old)
    fr.hide_set(False); t = fr.copy(); t.data = fr.data.copy(); t.name = 'claw frame TRIMMED'; fr.users_collection[0].objects.link(t)
    m = t.modifiers.new('c', 'BOOLEAN'); m.operation = 'DIFFERENCE'; m.object = zone; m.solver = 'MANIFOLD'
    me = bpy.data.meshes.new_from_object(t.evaluated_get(dg())); t.modifiers.clear(); t.data = me
    vol = lambda mesh: (lambda b: (b.from_mesh(mesh), b.calc_volume(), b.free())[1])(bmesh.new())
    r = {'frame_mm3': round(vol(fr.data)), 'trimmed_mm3': round(vol(me)), 'faces': len(me.polygons)}
    fr.hide_render = True; fr.hide_set(True); hide([zone]); return r
def build8():
    outers5(); bpy.data.objects['OUTER claw'].hide_set(False); r = {'trim': [t[:3] for t in frame_trim()]}
    bpy.data.objects['OUTER claw'].hide_set(False)
    r['claw'] = make_claw6()[1]; r['frame'] = trim_frame(); f = make_fore5(); r['fore'] = f[1]; r['socket_r'] = f[2]; r['upper'] = make_upper5()[1]
    return r
