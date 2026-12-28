# Background Blender script: shell-shaped frame parts (upper arm + forearm), v1.
# Run:  blender -b crab_arm_shells_v4.blend --python frame\build_frame_v1.py     (never saves the shells file; writes frame\crab_arm_frame_v1.blend)
import bpy, bmesh, os, json, math, time
import numpy as np
from mathutils import Vector, Matrix
T0 = time.time()
D = os.path.dirname(bpy.data.filepath); F = os.path.join(D, 'frame'); R = os.path.join(F, 'renders'); os.makedirs(R, exist_ok=True)
E = np.array((-60.2897, 0, 6.3872)); N = np.array((-0.951056, 0, 0.309017)); BUP = np.array((0.309017, 0, 0.951056)); AY = np.array((0, 1., 0))
log = {}
def world(a, b, h): return E + a * AY + b * BUP + h * N
def imp(name):
    before = set(bpy.data.objects); bpy.ops.wm.ply_import(filepath=os.path.join(F, name + '.ply')); o = (set(bpy.data.objects) - before).pop(); o.name = name; return o
def baked_copy(src, name):
    me = src.data.copy(); me.transform(src.matrix_world); o = bpy.data.objects.new(name, me); bpy.context.scene.collection.objects.link(o); return o
def cyl(p0, p1, r, seg=64):
    p0 = Vector(p0); p1 = Vector(p1); d = p1 - p0; bm = bmesh.new(); bmesh.ops.create_cone(bm, cap_ends=True, segments=seg, radius1=r, radius2=r, depth=d.length)
    me = bpy.data.meshes.new('cyl'); bm.to_mesh(me); bm.free(); o = bpy.data.objects.new('cyl', me); bpy.context.scene.collection.objects.link(o)
    o.matrix_world = Matrix.Translation((p0 + p1) / 2) @ d.to_track_quat('Z', 'Y').to_matrix().to_4x4(); me.transform(o.matrix_world); o.matrix_world = Matrix(); return o
def box(lo, hi):
    bm = bmesh.new(); bmesh.ops.create_cube(bm, size=1.0); me = bpy.data.meshes.new('box'); bm.to_mesh(me); bm.free()
    lo = Vector(lo); hi = Vector(hi); me.transform(Matrix.Translation((lo + hi) / 2) @ Matrix.Diagonal((*(hi - lo), 1.0))); o = bpy.data.objects.new('box', me); bpy.context.scene.collection.objects.link(o); return o
def boolean(o, c, op, keep=False):
    m = o.modifiers.new('b', 'BOOLEAN'); m.operation = op; m.object = c; m.solver = 'EXACT'
    with bpy.context.temp_override(object=o, active_object=o, selected_objects=[o]): bpy.ops.object.modifier_apply(modifier=m.name)
    if not keep: bpy.data.objects.remove(c, do_unlink=True)
def stats(o):
    bm = bmesh.new(); bm.from_mesh(o.data); bad = [e for e in bm.edges if not e.is_manifold]; nm = len(bad); print('NM', o.name, [tuple(round(c, 2) for c in e.verts[0].co) for e in bad[:12]], flush=True); vol = bm.calc_volume(); bm.free()
    co = np.array([v.co[:] for v in o.data.vertices]); return dict(verts=len(o.data.vertices), nonmanifold=nm, cm3=round(abs(vol) / 1000, 2), lo=co.min(0).round(1).tolist(), hi=co.max(0).round(1).tolist())
A = bpy.data.objects['arm__Plate_A']; B = bpy.data.objects['arm__Plate_B']; piv = A.parent
# ---- upper arm = plate A + shrunk dome + the part of the bean that lies on plate A
up = imp('upper_body'); log['upper_body'] = stats(up)
boolean(up, box((-90, 60, -20), (30, 73.85, 60)), 'DIFFERENCE')            # flat inner face exactly on plate A's inner face
pf = imp('plateA_fill'); pf.data.transform(Matrix.Translation((0, 79.80, 0)) @ Matrix.Diagonal((1, 1.2, 1, 1)) @ Matrix.Translation((0, -79.85, 0))); boolean(up, pf, 'DIFFERENCE')                              # room for the plate itself, so its socket and holes stay as they are
boolean(up, baked_copy(A, 'A copy'), 'UNION')
boolean(up, cyl((0.01, 79.0, 22.93), (0.01, 100, 22.93), 2.3), 'DIFFERENCE')   # hub screw goes in through the dome
up.name = 'FRAME upper arm'; log['upper'] = stats(up); print('upper', log['upper'], round(time.time() - T0), flush=True)
# ---- forearm = plate B + shrunk bean, split from the upper arm on the plane where B is screwed onto A
fo = imp('fore_body'); log['fore_body'] = stats(fo)
boolean(fo, baked_copy(B, 'B copy'), 'UNION')
for a, b in ((76.83, 13.68), (76.84, 24.24)):
    boolean(fo, cyl(world(a, b, 6.0), world(a, b, 9.0), 1.4, 48), 'DIFFERENCE')
    boolean(fo, cyl(world(a, b, 9.0), world(a, b, 70.0), 2.8, 64), 'DIFFERENCE')   # screw + driver go in through the bean
fo.name = 'FRAME forearm'; log['fore'] = stats(fo); print('fore', log['fore'], round(time.time() - T0), flush=True)
for o in (up, fo):
    o.parent = piv; o.matrix_parent_inverse = piv.matrix_world.inverted(); o.color = (.86, .74, .50, 1)
    bm = bmesh.new(); bm.from_mesh(o.data); nm0 = sum(1 for e in bm.edges if not e.is_manifold)
    if nm0:
        bmesh.ops.remove_doubles(bm, verts=bm.verts, dist=0.003); bmesh.ops.dissolve_degenerate(bm, edges=bm.edges, dist=0.001)
        if sum(1 for e in bm.edges if not e.is_manifold) > 0: bm.free(); bm = bmesh.new(); bm.from_mesh(o.data)
    pass
    for e in bm.edges: e.smooth = (len(e.link_faces) == 2 and e.calc_face_angle(0.0) < math.radians(32))
    for f in bm.faces: f.smooth = True
    bm.to_mesh(o.data); bm.free()
log['upper_final'] = stats(up); log['fore_final'] = stats(fo); print('FINAL', log['upper_final'], log['fore_final'], flush=True)
json.dump(log, open(os.path.join(F, 'build_frame_v1.json'), 'w'), indent=1)
# ---- renders: old shells and new parts, same cameras
sc = bpy.context.scene; sc.render.engine = 'BLENDER_WORKBENCH'; sh = sc.display.shading; sh.light = 'STUDIO'; sh.color_type = 'OBJECT'; sh.show_shadows = True; sh.show_cavity = True
if sc.world is None: sc.world = bpy.data.worlds.new('w')
sc.world.color = (1, 1, 1); sc.render.film_transparent = False; sc.view_settings.view_transform = 'Standard'
def colr(n):
    for k, c in (('SHELL', (.86, .74, .50, 1)), ('FRAME', (.86, .74, .50, 1)), ('arm__Plate', (.80, .66, .42, 1)), ('claw__claw_frame', (.80, .66, .42, 1)), ('claw__moving_finger', (.80, .66, .42, 1)), ('claw__sock', (.08, .08, .08, 1)), ('claw__Open', (.30, .38, .48, 1)), ('arm__Open', (.30, .38, .48, 1)), ('body__servo', (.30, .38, .48, 1)), ('body__', (.72, .72, .72, 1))):
        if n.startswith(k): return c
    return (.55, .55, .55, 1)
for o in bpy.data.objects:
    if o.type == 'MESH': o.color = colr(o.name)
cam = bpy.data.objects['RENDER cam']; sc.camera = cam; cam.data.type = 'ORTHO'; cam.parent = None; cam.data.clip_end = 2000
sc.render.resolution_x, sc.render.resolution_y = 1500, 1150
C = np.array((-36., 42., 16.))
views = {'out': (N + 0.0 * AY, BUP), 'top': (np.array((0, 0, -1.)), np.array((-1., 0, 0))), 'front': (np.array((0, -1., 0)), np.array((0, 0, 1.))), 'q1': (np.array((0.62, -0.55, -0.56)), np.array((0, 0, 1.))), 'q2': (np.array((0.75, 0.45, -0.48)), np.array((0, 0, 1.)))}
def shoot(tag):
    for k, (d, upv) in views.items():
        z = -d / np.linalg.norm(d); u = upv - (upv @ z) * z; u /= np.linalg.norm(u); x = np.cross(u, z)
        M = Matrix((list(x) + [0], list(u) + [0], list(z) + [0], [0, 0, 0, 1])).transposed(); M.translation = Vector(C + z * 400)
        cam.matrix_world = M; cam.data.ortho_scale = 175.0; sc.render.filepath = os.path.join(R, f'{tag}_{k}.png'); bpy.ops.render.render(write_still=True)
old = [bpy.data.objects[n] for n in ('SHELL upper arm', 'SHELL forearm')]; new = [up, fo]; plates = [A, B]
for o in new: o.hide_render = True
shoot('old')
for o in old + plates: o.hide_render = True; o.hide_viewport = True
for o in new: o.hide_render = False
shoot('new')
bpy.data.objects['SHELL claw'].hide_render = True; shoot('newbare'); bpy.data.objects['SHELL claw'].hide_render = False
bpy.ops.wm.save_as_mainfile(filepath=os.path.join(F, 'crab_arm_frame_v1.blend'), copy=True)
print('DONE', round(time.time() - T0), flush=True)
