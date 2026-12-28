# Background Blender: put the v3 frame parts (built in the cloud, exact booleans already done) into a new file and render.
# Run: blender -b crab_arm_shells_v4.blend --python frame\build_frame_v3.py   (shells file is never saved)
import bpy, bmesh, os, math
import numpy as np
from mathutils import Vector, Matrix
D = os.path.dirname(bpy.data.filepath); F = os.path.join(D, 'frame'); R = os.path.join(F, 'renders_v3'); os.makedirs(R, exist_ok=True)
N = np.array((-0.951056, 0, 0.309017)); BUP = np.array((0.309017, 0, 0.951056))
piv = bpy.data.objects['arm__Plate_A'].parent; new = []
for fn, name in (('FRAME_upper_arm_v3', 'FRAME upper arm'), ('FRAME_forearm_v3', 'FRAME forearm')):
    before = set(bpy.data.objects); bpy.ops.wm.ply_import(filepath=os.path.join(F, fn + '.ply')); o = (set(bpy.data.objects) - before).pop(); o.name = name
    for mode in (2, 1, 0):
        bm = bmesh.new(); bm.from_mesh(o.data); bmesh.ops.remove_doubles(bm, verts=bm.verts, dist=1e-5)
        if mode == 2: bmesh.ops.dissolve_degenerate(bm, edges=bm.edges, dist=0.02)
        if mode >= 1: bmesh.ops.dissolve_limit(bm, angle_limit=math.radians(1.0), verts=bm.verts, edges=bm.edges)
        if sum(1 for e in bm.edges if not e.is_manifold) == 0: print('CLEAN MODE', name, mode, flush=True); break
        bm.free()
    for e in bm.edges: e.smooth = (len(e.link_faces) == 2 and e.calc_face_angle(0.0) < math.radians(40))
    for f in bm.faces: f.smooth = True
    nm = sum(1 for e in bm.edges if not e.is_manifold); print('PART', name, 'verts', len(bm.verts), 'nonmanifold', nm, 'cm3', round(bm.calc_volume() / 1000, 2), flush=True)
    bm.to_mesh(o.data); bm.free(); o.parent = piv; o.matrix_parent_inverse = piv.matrix_world.inverted(); new.append(o)
for n in ('SHELL upper arm', 'SHELL forearm', 'arm__Plate_A', 'arm__Plate_B'):
    o = bpy.data.objects[n]; o.hide_render = True; o.hide_viewport = True
sc = bpy.context.scene; sc.render.engine = 'BLENDER_WORKBENCH'; sh = sc.display.shading; sh.light = 'STUDIO'; sh.color_type = 'OBJECT'; sh.show_shadows = True; sh.show_cavity = False
if sc.world is None: sc.world = bpy.data.worlds.new('w')
sc.world.color = (1, 1, 1); sc.render.film_transparent = False; sc.view_settings.view_transform = 'Standard'
def colr(n):
    for k, c in (('SHELL', (.86, .74, .50, 1)), ('FRAME', (.86, .74, .50, 1)), ('claw__claw_frame', (.80, .66, .42, 1)), ('claw__moving_finger', (.80, .66, .42, 1)), ('claw__sock', (.08, .08, .08, 1)), ('claw__Open', (.30, .38, .48, 1)), ('arm__Open', (.30, .38, .48, 1)), ('body__servo', (.30, .38, .48, 1)), ('body__', (.72, .72, .72, 1))):
        if n.startswith(k): return c
    return (.55, .55, .55, 1)
for o in bpy.data.objects:
    if o.type == 'MESH': o.color = colr(o.name)
cam = bpy.data.objects['RENDER cam']; sc.camera = cam; cam.data.type = 'ORTHO'; cam.parent = None; cam.data.clip_end = 2000
sc.render.resolution_x, sc.render.resolution_y = 1500, 1150
C = np.array((-36., 42., 16.))
def shoot(tag, views):
    for k, (d, upv) in views.items():
        d = np.array(d, float); upv = np.array(upv, float); z = -d / np.linalg.norm(d); u = upv - (upv @ z) * z; u /= np.linalg.norm(u); x = np.cross(u, z)
        M = Matrix((list(x) + [0], list(u) + [0], list(z) + [0], [0, 0, 0, 1])).transposed(); M.translation = Vector(C + z * 400)
        cam.matrix_world = M; cam.data.ortho_scale = 175.0; sc.render.filepath = os.path.join(R, f'{tag}_{k}.png'); bpy.ops.render.render(write_still=True)
shoot('v3', {'q2': ((0.75, 0.45, -0.48), (0, 0, 1)), 'q1': ((0.62, -0.55, -0.56), (0, 0, 1)), 'top': ((0, 0, -1), (-1, 0, 0))})
for o in bpy.data.objects:
    if o.name.startswith('body__'): o.hide_render = True
shoot('v3', {'inside_forearm': (N, BUP), 'inside_upper': ((0, 1, 0), (0, 0, 1)), 'inside_q': ((-0.7, 0.6, -0.4), (0, 0, 1))})
for o in bpy.data.objects:
    if o.name.startswith('body__'): o.hide_render = False
bpy.ops.wm.save_as_mainfile(filepath=os.path.join(F, 'crab_arm_frame_v3.blend'), copy=True)
print('DONE', flush=True)
