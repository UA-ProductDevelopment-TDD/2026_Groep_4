# background helper: ortho views of the bare arm (shells hidden) + projected part points, for the frame concept sketch. Saves nothing to the .blend.
import bpy, os, json
import numpy as np
from mathutils import Vector, Matrix
D = os.path.dirname(bpy.data.filepath); R = os.path.join(D, 'renders')
for o in bpy.data.objects:
    if o.name.startswith('SHELL'): o.hide_render = True
    if o.name == 'claw__servo_strap': o.hide_render = False
sc = bpy.context.scene; sc.render.engine = 'BLENDER_WORKBENCH'; sh = sc.display.shading; sh.light = 'STUDIO'; sh.color_type = 'OBJECT'; sh.show_shadows = False; sh.show_cavity = True
if sc.world is None: sc.world = bpy.data.worlds.new('w')
sc.world.color = (1, 1, 1); sc.render.film_transparent = False; sc.view_settings.view_transform = 'Standard'
def colr(n):
    for k, c in (('arm__Plate', (.86, .74, .50, 1)), ('claw__claw_frame', (.86, .74, .50, 1)), ('claw__moving_finger', (.80, .66, .42, 1)), ('claw__sock', (.08, .08, .08, 1)), ('claw__Open', (.30, .38, .48, 1)), ('arm__Open', (.30, .38, .48, 1)), ('body__servo', (.30, .38, .48, 1)), ('body__', (.72, .72, .72, 1))):
        if n.startswith(k): return c
    return (.55, .55, .55, 1)
for o in bpy.data.objects:
    if o.type == 'MESH': o.color = colr(o.name)
cam = bpy.data.objects['RENDER cam']; sc.camera = cam; cam.data.type = 'ORTHO'
sc.render.resolution_x, sc.render.resolution_y = 1800, 1350
E = np.array((-60.2897, 0, 6.3872)); N = np.array((-0.951, 0, 0.309)); N /= np.linalg.norm(N); BUP = np.array((0.309, 0, 0.951)); BUP /= np.linalg.norm(BUP)
views = {'sideB': dict(c=E + np.array((0, 22, 0)) + BUP * 8, d=N, up=BUP, s=190.0), 'frontA': dict(c=np.array((-45, 77, 12.)), d=np.array((0, 1., 0)), up=np.array((0, 0, 1.)), s=190.0)}
out = {}
for k, v in views.items():
    z = v['d'] / np.linalg.norm(v['d']); up = v['up'] - (v['up'] @ z) * z; up /= np.linalg.norm(up); x = np.cross(up, z)
    M = Matrix((list(x) + [0], list(up) + [0], list(z) + [0], [0, 0, 0, 1])).transposed(); M.translation = Vector(v['c'] + z * 400)
    cam.parent = None; cam.matrix_world = M; cam.data.ortho_scale = v['s']; cam.data.clip_end = 2000
    sc.render.filepath = os.path.join(R, f'bare_{k}.png'); bpy.ops.render.render(write_still=True)
    pts = {}
    for o in bpy.data.objects:
        if o.type != 'MESH' or o.hide_render or o.name.startswith('SHELL'): continue
        V = np.array([list(o.matrix_world @ w.co) for w in o.data.vertices][::max(1, len(o.data.vertices) // 4000)])
        if len(V): pts[o.name] = np.round(np.stack([(V - v['c']) @ x, (V - v['c']) @ up, (V - v['c']) @ z], 1), 2).tolist()
    out[k] = dict(c=list(map(float, v['c'])), x=list(map(float, x)), up=list(map(float, up)), z=list(map(float, z)), s=v['s'], pts=pts)
json.dump(out, open(os.path.join(D, 'bare_views.json'), 'w'))
print('DONE', sc.render.engine)
