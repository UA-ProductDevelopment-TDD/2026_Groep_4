# Background Blender: v19 = the arm rebuilt as CLEAN low-poly cage meshes (quads, Subdivision modifier) + Boolean modifiers for the functional cuts.
# Run: blender -b crab_arm_shells_v4.blend --python frame\build_frame_v19.py   (shells file is never saved)
import bpy, bmesh, os, math, json
import numpy as np
from mathutils import Vector, Matrix
D = os.path.dirname(bpy.data.filepath); F = os.path.join(D, 'frame'); R = os.path.join(F, 'renders_v19'); os.makedirs(R, exist_ok=True)
N = np.array((-0.951056, 0, 0.309017)); BUP = np.array((0.309017, 0, 0.951056))
piv = bpy.data.objects['arm__Plate_A'].parent
J = json.load(open(os.path.join(F, 'cages_v19.json')))
def coll(name):
    c = bpy.data.collections.new(name); bpy.context.scene.collection.children.link(c); return c
HID = []
CP = coll('FRAME v19 parts (Tab = edit the cage)'); CH = coll('FRAME v19 helpers (do not delete)')
def put(o, c):
    for cc in list(o.users_collection): cc.objects.unlink(o)
    c.objects.link(o); o.parent = piv; o.matrix_parent_inverse = piv.matrix_world.inverted()
def cage_mesh(name, d):
    me = bpy.data.meshes.new(name); me.from_pydata(d['V'], [], d['F']); me.update()
    for p in me.polygons: p.use_smooth = True
    return me
meF = cage_mesh('cage forearm', J['forearm']); meU = cage_mesh('cage upper arm', J['upper'])
def cutter(k):
    before = set(bpy.data.objects); bpy.ops.wm.ply_import(filepath=os.path.join(F, 'CUT19_%s.ply' % k)); o = (set(bpy.data.objects) - before).pop(); o.name = 'cut ' + k
    put(o, CH); o.display_type = 'WIRE'; o.hide_render = True; HID.append(o); return o
CUT = {k: cutter(k) for k in ('Ybox', 'BackClip', 'BackClipS', 'fill', 'hub', 'SlotT', 'PocketZ', 'Wells', 'PlateA', 'PlateB', 'Kp', 'Kp1', 'Kp2', 'pinsC', 'Bed')}
SOLVER = 'MANIFOLD' if 'MANIFOLD' in [e.identifier for e in bpy.types.BooleanModifier.bl_rna.properties['solver'].enum_items] else 'EXACT'
print('SOLVER', SOLVER, flush=True)
def obj(name, me, c, helper=False):
    o = bpy.data.objects.new(name, me); c.objects.link(o); o.parent = piv; o.matrix_parent_inverse = piv.matrix_world.inverted()
    m = o.modifiers.new('Subdivision', 'SUBSURF'); m.levels = 3; m.render_levels = 3
    if helper: o.display_type = 'WIRE'; o.hide_render = True; HID.append(o)
    return o
def boo(o, op, other, name=None):
    m = o.modifiers.new(name or (op.lower() + ' ' + other.name), 'BOOLEAN'); m.operation = op; m.operand_type = 'OBJECT'; m.object = other; m.solver = SOLVER; return m
def disp(o, d, vg=None):
    m = o.modifiers.new('offset %.2f' % d, 'DISPLACE'); m.direction = 'NORMAL'; m.mid_level = 0.0; m.strength = d
    if vg: m.vertex_group = vg
    return m
fore = obj('FRAME forearm', meF, CP)
vg = fore.vertex_groups.new(name='knuckle'); vg.add(list(range(J['forearm']['knuckle_from'], len(J['forearm']['V']))), 1.0, 'REPLACE')
def fdup(name):
    o = obj(name, meF, CH, True); g = o.vertex_groups.new(name='knuckle'); g.add(list(range(J['forearm']['knuckle_from'], len(J['forearm']['V']))), 1.0, 'REPLACE'); return o
cav = fdup('h mouth cavity (forearm + 0.3)'); disp(cav, 0.3); boo(cav, 'DIFFERENCE', CUT['BackClipS'])
pok = fdup('h pocket in plate A (forearm + 0.3)'); disp(pok, 0.3); boo(pok, 'INTERSECT', CUT['PocketZ'])
fl15 = fdup('h cover underside (forearm - 1.5)'); disp(fl15, -1.5, 'knuckle')
flp = fdup('h recess floor (forearm - 1.65)'); disp(flp, -1.65, 'knuckle'); boo(flp, 'INTERSECT', CUT['Kp2'])
def udup(name):
    return obj(name, meU, CH, True)
uc0 = udup('h upper arm cage (mouth line of the cover recess)'); uc15 = udup('h upper arm cage + 0.15 (mouth line of the cover)'); disp(uc15, 0.15)
boo(CUT['Kp1'], 'DIFFERENCE', uc0, 'stop at the mouth')
boo(fore, 'DIFFERENCE', CUT['Kp1'], 'cover recess'); boo(fore, 'UNION', flp, 'recess floor')
boo(fore, 'DIFFERENCE', CUT['BackClip'], 'flat end inside the mouth'); boo(fore, 'DIFFERENCE', CUT['SlotT'], 'slot for plate A'); boo(fore, 'UNION', CUT['PlateB'], 'plate B (exact)'); boo(fore, 'DIFFERENCE', CUT['Bed'], 'print bed plane (plate B back face)'); boo(fore, 'DIFFERENCE', CUT['Wells'], 'screw wells')
cov = obj('FRAME screw cover', meF, CP); g = cov.vertex_groups.new(name='knuckle')
boo(cov, 'INTERSECT', CUT['Kp'], 'leaf outline'); boo(cov, 'DIFFERENCE', fl15, 'underside'); boo(cov, 'DIFFERENCE', uc15, 'stop at the mouth'); pinh = fdup('h pins (forearm - 0.75, inside the wells)'); disp(pinh, -0.75, 'knuckle'); boo(pinh, 'INTERSECT', CUT['pinsC'])
boo(cov, 'UNION', pinh, 'pins')
upp = obj('FRAME upper arm', meU, CP)
boo(upp, 'DIFFERENCE', CUT['Ybox'], 'flat inner face'); boo(upp, 'DIFFERENCE', CUT['fill'], 'room for plate A'); boo(upp, 'DIFFERENCE', cav, 'mouth (forearm + 0.3)')
boo(upp, 'UNION', CUT['PlateA'], 'plate A (exact)'); boo(upp, 'DIFFERENCE', CUT['hub'], 'hub screw hole'); boo(upp, 'DIFFERENCE', pok, 'pocket for the forearm')
for n in ('SHELL upper arm', 'SHELL forearm', 'arm__Plate_A', 'arm__Plate_B'):
    o = bpy.data.objects[n]; o.hide_render = True; o.hide_viewport = True
bpy.context.view_layer.update()
for o in list(bpy.data.objects):
    if o.name == 'ELBOW axis frame' or o.name.startswith('arm__Open_CASCADE'):
        M = o.matrix_world.copy(); M.translation.x -= 10.0; o.matrix_world = M
bpy.context.view_layer.update()
for o in HID: o.hide_set(True)
bpy.context.view_layer.update()
# evaluate the three parts, report, export STL (true frame, world coordinates)
dg = bpy.context.evaluated_depsgraph_get(); baked = {}
for o in (upp, fore, cov):
    oe = o.evaluated_get(dg); me = bpy.data.meshes.new_from_object(oe, depsgraph=dg); bm = bmesh.new(); bm.from_mesh(me); bm.transform(o.matrix_world)
    nm = sum(1 for e in bm.edges if not e.is_manifold); print('PART', o.name, 'cage verts', len(o.data.vertices), 'cage quads', len(o.data.polygons), 'result verts', len(bm.verts), 'nonmanifold', nm, 'cm3', round(bm.calc_volume() / 1000, 3), flush=True)
    bmesh.ops.triangulate(bm, faces=bm.faces); tm = bpy.data.meshes.new('baked ' + o.name); bm.to_mesh(tm); bm.free(); baked[o.name] = tm
    fn = os.path.join(F, o.name.replace(' ', '_') + '_v19.stl')
    import struct
    with open(fn, 'wb') as fh:
        fh.write(b'\0' * 80); fh.write(struct.pack('<I', len(tm.polygons)))
        for p in tm.polygons:
            fh.write(struct.pack('<3f', *p.normal))
            for vi in p.vertices: fh.write(struct.pack('<3f', *tm.vertices[vi].co))
            fh.write(b'\0\0')
sc = bpy.context.scene; sc.render.engine = 'BLENDER_WORKBENCH'; sh = sc.display.shading; sh.light = 'STUDIO'; sh.color_type = 'OBJECT'; sh.show_shadows = True; sh.show_cavity = False
if sc.world is None: sc.world = bpy.data.worlds.new('w')
sc.world.color = (1, 1, 1); sc.render.film_transparent = False; sc.view_settings.view_transform = 'Standard'
def colr(n):
    for k, c in (('SHELL', (.86, .74, .50, 1)), ('FRAME screw', (.90, .62, .45, 1)), ('FRAME', (.86, .74, .50, 1)), ('claw__claw_frame', (.80, .66, .42, 1)), ('claw__moving_finger', (.80, .66, .42, 1)), ('claw__sock', (.08, .08, .08, 1)), ('claw__Open', (.30, .38, .48, 1)), ('arm__Open', (.30, .38, .48, 1)), ('body__servo', (.30, .38, .48, 1)), ('body__', (.72, .72, .72, 1))):
        if n.startswith(k): return c
    return (.55, .55, .55, 1)
for o in bpy.data.objects:
    if o.type == 'MESH': o.color = colr(o.name)
cam = bpy.data.objects['RENDER cam']; sc.camera = cam; cam.data.type = 'ORTHO'; cam.parent = None; cam.data.clip_end = 2000
sc.render.resolution_x, sc.render.resolution_y = 1500, 1150
def close(tag, views, c=(-68., 68., 22.), sc_=85.0):
    for k, (d, upv) in views.items():
        d = np.array(d, float); upv = np.array(upv, float); z = -d / np.linalg.norm(d); u = upv - (upv @ z) * z; u /= np.linalg.norm(u); x = np.cross(u, z)
        M = Matrix((list(x) + [0], list(u) + [0], list(z) + [0], [0, 0, 0, 1])).transposed(); M.translation = Vector(np.array(c) + z * 400)
        cam.matrix_world = M; cam.data.ortho_scale = sc_; sc.render.filepath = os.path.join(R, f'{tag}_{k}.png'); bpy.ops.render.render(write_still=True)
close('v19', {'q2': ((0.75, 0.45, -0.48), (0, 0, 1)), 'q1': ((0.62, -0.55, -0.56), (0, 0, 1))}, c=(-36., 42., 16.), sc_=175.0)
for o in bpy.data.objects:
    if o.name.startswith('body__'): o.hide_render = True
close('v19', {'side': ((0.0, -1.0, 0.0), (0, 0, 1)), 'faceon': (tuple(-N), (0, 1, 0)), 'inside_forearm': (tuple(N), tuple(BUP))}, c=(-45., 62., 26.), sc_=150.0)
close('v19', {'c_leaf': ((0.9, 0.3, -0.3), (0, 0, 1)), 'c_leaf2': ((0.95, -0.05, -0.31), (0, 0, 1)), 'c_milan1': ((0.8, 0.5, -0.33), (0, 0, 1)), 'c_ridge': ((0.75, -0.6, -0.15), (0, 0, 1)), 'c_clawside': ((-0.35, 0.75, -0.5), (0, 0, 1)), 'c_top': ((0.3, -0.3, -0.9), (0, 0, 1)), 'c_under': ((0.5, 0.25, 0.83), (0, 0, 1)), 'c_inside_top': ((-0.7, 0.5, -0.5), (0, 0, 1)), 'c_inside_low': ((-0.7, 0.35, 0.6), (0, 0, 1))})
close('v19', {'e_milan': ((0.45, 0.8, -0.4), (0, 0, 1)), 'e_out': ((0.9, 0.1, -0.42), (0, 0, 1)), 'e_in': ((-0.9, 0.2, 0.39), (0, 0, 1))}, c=(-72., 42., 12.), sc_=85.0)
close('v19', {'m_green': ((0.15, -1.0, 0.05), (0, 0, 1)), 'm_green2': ((0.55, -0.8, -0.2), (0, 0, 1))}, c=(-70., 80., 24.), sc_=95.0)
close('v19', {'m_front': (tuple(-N), (0, 1, 0)), 'm_front2': ((0.8, 0.35, -0.5), (0, 0, 1)), 'm_low': ((0.6, 0.3, 0.75), (0, 0, 1))}, c=(-66., 48., 14.), sc_=125.0)
close('v19', {'m_bed': ((-0.75, -0.55, 0.37), (0, 0, 1)), 'm_bedside': (tuple(BUP), tuple(N)), 'm_red': ((0.25, -0.2, -0.95), tuple(N)), 'm_red2': ((0.55, 0.65, -0.52), (0, 0, 1))}, c=(-62., 40., 8.), sc_=110.0)
# cover lifted 14 mm: a baked copy (the live cover would change if it were moved, its cutters stay in place)
tmp = bpy.data.objects.new('tmp cover', baked['FRAME screw cover']); sc.collection.objects.link(tmp); tmp.color = colr('FRAME screw'); tmp.location = Vector(N * 14.0); cov.hide_render = True
for p in tmp.data.polygons: p.use_smooth = False
close('v19', {'x_leaf': ((0.9, 0.3, -0.3), (0, 0, 1)), 'x_side': ((0.25, 0.9, -0.2), (0, 0, 1)), 'x_back': ((-0.8, 0.5, -0.3), (0, 0, 1))})
close('v19', {'m_green': ((0.15, -1.0, 0.05), (0, 0, 1)), 'm_green2': ((0.5, -0.85, -0.1), (0, 0, 1))}, c=(-70., 80., 24.), sc_=95.0) if False else None
fore.hide_render = True; tmp.location = Vector((0, 0, 0))
close('v19', {'p_pins1': ((-0.9, -0.3, 0.3), (0, 0, 1)), 'p_pins2': ((-0.3, -0.9, 0.3), (0, 0, 1))}, sc_=60.0)
fore.hide_render = False
bpy.data.objects.remove(tmp); cov.hide_render = False
# wire view of the cages
for o in (upp, fore, cov):
    for m in o.modifiers:
        if m.type == 'SUBSURF': m.show_only_control_edges = True
for o in bpy.data.objects:
    if o.name.startswith('body__'): o.hide_render = False
bpy.context.view_layer.objects.active = fore
bpy.ops.wm.save_as_mainfile(filepath=os.path.join(F, 'crab_arm_frame_v19.blend'), copy=True)
print('DONE', flush=True)
