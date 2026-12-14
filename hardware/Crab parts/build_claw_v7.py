"""Build claw v7: STEP + STL of every part in its print orientation, and the views (claw7_views.png)."""
import sys
from pathlib import Path

import cadquery as cq
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np
from mpl_toolkits.mplot3d.art3d import Poly3DCollection

import claw_v7 as C
from mesh_util import to_mesh

OUT = Path(sys.argv[1] if len(sys.argv) > 1 else 'print')
OUT.mkdir(parents=True, exist_ok=True)

parts = {
    'claw7_housing': (C.housing(), lambda s: s.translate((0, 0, -C.BLOCK['z'][0]))),
    'claw7_hub': (C.hub(), lambda s: s.rotate((0, 0, 0), (1, 0, 0), 180).translate((0, 0, C.HUB_Z[1]))),
    'claw7_fixed_tpu': (C.fixed_finger(), lambda s: s.translate((0, 0, -C.Z_J[0]))),
    'claw7_dactyl_tpu': (C.dactyl(), lambda s: s.translate((0, 0, -C.Z_J[0]))),
}
for name, (shape, orient) in parts.items():
    p = orient(shape)
    cq.exporters.export(p, str(OUT / f'{name}.step'))
    to_mesh(p).export(OUT / f'{name}.stl')
    bb = p.val().BoundingBox()
    print(name, f'{bb.xlen:.1f} x {bb.ylen:.1f} x {bb.zlen:.1f} mm', 'z0', round(bb.zmin, 2))

# ---------------------------------------------------------------------------------------------- views
servo, arm = C.S.servo(), C.S.arm()
COL = {'housing': '#d9a400', 'hub': '#e0b030', 'fixed': '#c8481e', 'dactyl': '#e05a2a', 'servo': '#333333', 'arm': '#eeeeee'}


def draw(ax, shape, color, alpha=1.0):
    m = to_mesh(shape, tol=0.08)
    tri = m.vertices[m.faces]
    n = m.face_normals
    light = np.array([0.4, -0.5, 0.75]); light /= np.linalg.norm(light)
    shade = 0.45 + 0.55 * np.clip(n @ light, 0, 1)
    base = np.array(matplotlib.colors.to_rgb(color))
    pc = Poly3DCollection(tri, facecolors=np.clip(base[None] * shade[:, None], 0, 1), edgecolor='none', alpha=alpha)
    ax.add_collection3d(pc)


fig = plt.figure(figsize=(16, 9))
H, F, D, U = C.housing(), C.fixed_finger(), C.dactyl(), C.hub()
for i, (deg, title) in enumerate([(0, 'closed'), (-C.OPEN_DEG, f'open {C.OPEN_DEG:.0f} deg')]):
    ax = fig.add_subplot(2, 3, 1 + 3 * i, projection='3d')
    for s, c in [(H, 'housing'), (F, 'fixed'), (servo, 'servo')]:
        draw(ax, s, COL[c])
    draw(ax, C.rot(U, deg), COL['hub']); draw(ax, C.rot(D, deg), COL['dactyl']); draw(ax, C.rot(arm, deg), COL['arm'])
    ax.set_xlim(-30, 30); ax.set_ylim(-55, 35); ax.set_zlim(-25, 30); ax.set_box_aspect((60, 90, 55))
    ax.view_init(28, -130); ax.set_axis_off(); ax.set_title(title)

# top views with a cigarette butt (8 mm) between the jaws
for i, deg in enumerate([0, -C.OPEN_DEG]):
    ax = fig.add_subplot(2, 3, 2 + 3 * i)
    from shapely import affinity
    for poly, c in [(C.fixed_outline(), COL['fixed']), (affinity.rotate(C.dactyl_outline(), deg, origin=(0, 0)), COL['dactyl'])]:
        for g in (poly.geoms if poly.geom_type == 'MultiPolygon' else [poly]):
            ax.fill(*g.exterior.xy, color=c, alpha=0.85)
            for h in g.interiors:
                ax.fill(*h.xy, color='white')
    ax.add_patch(plt.Circle((0, 0), C.HUB_R, fill=False, ls='--', color='grey'))
    if deg:
        ax.add_patch(plt.Circle((C.X_C - 2, -32), 4.0, color='#f2e6c9', ec='#a08050'))
    ax.set_aspect('equal'); ax.set_xlim(-35, 30); ax.set_ylim(-55, 28); ax.grid(alpha=0.3)
    ax.set_title(('closed' if not deg else 'open, 8 mm butt') + ' - top view (mm)')

# section through the fingers at mid depth
ax = fig.add_subplot(1, 3, 3)
for poly, c in [(C.fixed_outline(), COL['fixed']), (C.dactyl_outline(), COL['dactyl'])]:
    ax.fill(*poly.exterior.xy, color=c)
    for h in poly.interiors:
        ax.fill(*h.xy, color='white')
ax.set_xlim(6, 18.5); ax.set_ylim(-50.5, -10); ax.set_aspect('equal'); ax.grid(alpha=0.3)
ax.set_title(f'grip faces: skin {C.SKIN_T} mm (2 walls),\npocket {C.POCKET} mm, wave {2*C.WAVE_A} mm, closed gap {2*C.GAP} mm')
plt.tight_layout()
plt.savefig(OUT / 'claw7_views.png', dpi=110)
print('views ok')
