"""Build claw v8: STEP + STL of every part in its print orientation, and the views (claw8_views.png)."""
import sys
from pathlib import Path

import cadquery as cq
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np
from mpl_toolkits.mplot3d.art3d import Poly3DCollection
from shapely import affinity
from shapely.geometry import Point

import claw_v8 as C
from mesh_util import to_mesh

OUT = Path(sys.argv[1] if len(sys.argv) > 1 else 'print')
OUT.mkdir(parents=True, exist_ok=True)


def flat(shape, how):
    s = shape.val() if hasattr(shape, 'val') else shape
    if how == 'flip':
        s = s.rotate((0, 0, 0), (1, 0, 0), 180)
    elif how == 'axis_up':                      # pinion: servo-arm face down
        s = s.rotate((0, 0, 0), (0, 1, 0), -90)
    bb = s.BoundingBox()
    return cq.Workplane().add(s.translate(cq.Vector(-bb.center.x, -bb.center.y, -bb.zmin)))


frame, mov, fix, pin, strap, cap = C.frame(), C.moving_finger(), C.fixed_finger(), C.servo_pinion(), C.servo_strap(), C.cap()
parts = {
    'claw8_frame': (frame, None), 'claw8_moving_finger_tpu': (mov, 'flip'), 'claw8_fixed_finger_tpu': (fix, None),
    'claw8_servo_pinion': (pin, 'axis_up'), 'claw8_servo_strap': (strap, None), 'claw8_pivot_cap': (cap, None),
}
for name, (shape, how) in parts.items():
    p = flat(shape, how)
    cq.exporters.export(p, str(OUT / f'{name}.step'))
    m = to_mesh(p)
    m.export(OUT / f'{name}.stl')
    bb = p.val().BoundingBox()
    print(name, f'{bb.xlen:.1f} x {bb.ylen:.1f} x {bb.zlen:.1f}', 'watertight', m.is_watertight)

# ------------------------------------------------------------------------------------------- views
servo, arm = C.pincer_servo(), C.servo_arm()
COL = dict(frame='#d9a400', pla='#e8c040', fixed='#c8481e', moving='#e05a2a', servo='#333333', arm='#eeeeee')


def draw(ax, shape, color):
    m = to_mesh(shape, tol=0.06)
    tri = m.vertices[m.faces]
    light = np.array([0.35, -0.45, 0.8]); light /= np.linalg.norm(light)
    shade = 0.45 + 0.55 * np.clip(m.face_normals @ light, 0, 1)
    base = np.array(matplotlib.colors.to_rgb(color))
    ax.add_collection3d(Poly3DCollection(tri, facecolors=np.clip(base[None] * shade[:, None], 0, 1), edgecolor='none'))


fig = plt.figure(figsize=(17, 9))
for i, deg in enumerate([0, -C.OPEN_DEG]):
    ax = fig.add_subplot(2, 3, 1 + 3 * i, projection='3d')
    for s, c in [(frame, 'frame'), (fix, 'fixed'), (servo, 'servo'), (pin, 'pla'), (strap, 'pla'), (cap, 'pla'), (arm, 'arm')]:
        draw(ax, s, COL[c])
    draw(ax, C.open_finger(mov, deg), COL['moving'])
    ax.set_xlim(-12, 85); ax.set_ylim(-45, 20); ax.set_zlim(-10, 30); ax.set_box_aspect((97, 65, 40))
    ax.view_init(38, -60); ax.set_axis_off(); ax.set_title('closed' if not deg else f'open {C.OPEN_DEG:.0f} deg')

for i, deg in enumerate([0, -C.OPEN_DEG]):
    ax = fig.add_subplot(2, 3, 2 + 3 * i)
    m = affinity.rotate(C.moving_2d().union(Point(C.PX, -C.PY).buffer(6.0)), deg, origin=(C.PX, -C.PY))
    for poly, c in [(C.fixed_2d(), COL['fixed']), (m, COL['moving'])]:
        for g in getattr(poly, 'geoms', [poly]):
            ax.fill(*g.exterior.xy, color=c)
            for h in g.interiors:
                ax.fill(*h.xy, color='white')
    ax.add_patch(plt.Circle((C.PX, -C.PY), C.BORE_R, color='white'))
    for u, v in C.FIXED_SCREWS:
        ax.add_patch(plt.Circle((u, v), 1.05, color='k'))
    if deg:
        ax.add_patch(plt.Circle((64, -7), 4.0, color='#f2e6c9', ec='#a08050'))
    ax.set_aspect('equal'); ax.grid(alpha=0.3); ax.set_xlim(22, 86)
    ax.set_title(('closed' if not deg else 'open, 8 mm butt') + ' - fingers from above (mm)')

ax = fig.add_subplot(1, 3, 3)
for poly, c in [(C.fixed_2d(), COL['fixed']), (C.moving_2d(), COL['moving'])]:
    ax.fill(*poly.exterior.xy, color=c)
    for h in poly.interiors:
        ax.fill(*h.xy, color='white')
ax.set_xlim(62, 84); ax.set_ylim(-9, 9); ax.set_aspect('equal'); ax.grid(alpha=0.3)
ax.set_title(f'tip: skin only, {C.SKIN_T} mm (2 walls)\nskin-only zone {C.TIP_FLEX:.0f} mm, closed gap {2 * C.GAP} mm')
plt.tight_layout()
plt.savefig(OUT / 'claw8_views.png', dpi=105)
print('views ok')
