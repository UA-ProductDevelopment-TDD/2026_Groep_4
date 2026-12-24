# Builds the crab-arm cover scene in Blender from parts/ (Fusion exports) and shells_v1.json.
# Parts are placed with their Fusion world matrices and locked (hide_select) so their geometry stays true.
import bpy, json, os, math
from mathutils import Matrix, Vector
D = os.path.dirname(bpy.data.filepath) if bpy.data.filepath else r"C:/Users/milan/Documents/GitHub/2026_Groep_4/hardware/Crab parts/ARM/blender_v4"
P = os.path.join(D, "parts")
info = json.load(open(os.path.join(P, "parts.json")))
sc = bpy.context.scene
sc.unit_settings.system = 'METRIC'; sc.unit_settings.scale_length = 0.001; sc.unit_settings.length_unit = 'MILLIMETERS'
for o in list(bpy.data.objects): bpy.data.objects.remove(o)
def coll(n):
    c = bpy.data.collections.get(n) or bpy.data.collections.new(n)
    if c.name not in sc.collection.children: sc.collection.children.link(c)
    return c
C = {g: coll('crab_' + g) for g in ('body', 'arm', 'claw', 'covers')}
def frame(origin, z):
    z = Vector(z).normalized(); x = Vector((0, 0, 1)).cross(z)
    if x.length < 1e-6: x = Vector((1, 0, 0))
    x.normalize(); y = z.cross(x)
    m = Matrix((x, y, z)).transposed().to_4x4(); m.translation = Vector(origin); return m
def empty(name, m, parent=None):
    e = bpy.data.objects.new(name, None); e.empty_display_type = 'ARROWS'; e.empty_display_size = 15
    sc.collection.objects.link(e)
    if parent:
        bpy.context.view_layer.update(); e.parent = parent; e.matrix_parent_inverse = Matrix.Identity(4)
        e.matrix_basis = parent.matrix_world.inverted() @ m
    else: e.matrix_world = m
    return e
a = info['axes_mm']
def pivot(name, axis, parent=None):
    # static frame empty (Z = joint axis) + child pivot at identity: rotate the pivot's Z to move the joint
    m = frame(axis[0], Vector(axis[1]) - Vector(axis[0]))
    f = empty(name.split(' ')[0] + ' axis frame', m, parent); f.hide_select = True; f.empty_display_size = 5
    bpy.context.view_layer.update()
    return empty(name, m, f)
sh = pivot('SHOULDER pivot (rotate Z)', a['shoulder'])
bpy.context.view_layer.update()
el = pivot('ELBOW pivot (rotate Z)', a['elbow'], sh)
bpy.context.view_layer.update()
grey = bpy.data.materials.get('part') or bpy.data.materials.new('part'); grey.diffuse_color = (.55, .6, .65, 1)
for name, g in info['parts'].items():
    bpy.ops.wm.stl_import(filepath=os.path.join(P, name + '.stl'))
    o = bpy.context.selected_objects[0]; o.name = name
    for c in o.users_collection: c.objects.unlink(o)
    C[g].objects.link(o)
    o.matrix_world = Matrix(info['world_mm'][name])
    o.data.materials.clear(); o.data.materials.append(grey)
    piv = {'arm': sh, 'claw': el}.get(g)
    if piv:
        bpy.context.view_layer.update(); mw = Matrix(info['world_mm'][name])
        o.parent = piv; o.matrix_parent_inverse = Matrix.Identity(4); o.matrix_basis = piv.matrix_world.inverted() @ mw
    o.hide_select = True
bpy.context.view_layer.update()
