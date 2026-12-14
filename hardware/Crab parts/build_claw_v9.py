"""Build claw v9: STEP + STL of every part in its print orientation, and the views (claw9_views.png)."""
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

import claw_v8 as C8
import claw_v9 as C
from mesh_util import to_mesh

OUT = Path(sys.argv[1] if len(sys.argv) > 1 else 'print')
OUT.mkdir(parents=True, exist_ok=True)


def flat(shape, how):
    s = shape.val() if hasattr(shape, 'val') else shape
    if how == 'flip':
        s = s.rotate((0, 0, 0), (1, 0, 0), 180)
    elif how == 'axis_up':
        s = s.rotate((0, 0, 0), (0, 1, 0), -90)
    bb = s.BoundingBox()
    return cq.Workplane().add(s.translate(cq.Vector(-bb.center.x, -bb.center.y, -bb.zmin)))


frame, mp, fp = C.frame(), C.moving_finger_pla(), C.fixed_finger_pla()
pin, strap, cap = C.servo_pinion(), C.servo_strap(), C.cap()
socks = {(side, w): C.sock(side, w) for side in (-1, 1) for w in (3, 4)}
parts = {
    'claw9_frame_pla': (frame, None),
    'claw9_moving_finger_pla': (mp, 'flip'),
    'claw9_fixed_finger_pla': (fp, 'flip'),
    'claw9_servo_pinion_pla': (pin, 'axis_up'),
    'claw9_servo_strap_pla': (strap, None),
    'claw9_pivot_cap_pla': (cap, None),
}
for w in (3, 4):
    parts[f'claw9_moving_sock_tpu_{w}walls'] = (socks[(-1, w)], None)
    parts[f'claw9_fixed_sock_tpu_{w}walls'] = (socks[(1, w)], None)
for name, (shape, how) in parts.items():
    p = flat(shape, how)
    cq.exporters.export(p, str(OUT / f'{name}.step'))
    m = to_mesh(p)
    m.export(OUT / f'{name}.stl')
    bb = p.val().BoundingBox()
    print(name, f'{bb.xlen:.1f} x {bb.ylen:.1f} x {bb.zlen:.1f}', 'solids', len(p.solids().vals()), 'watertight', m.is_watertight)

# ------------------------------------------------------------------------------------------- views
servo, arm = C.pincer_servo(), C.servo_arm()
COL = dict(frame='#d9a400', pla='#e8c040', sock='#e05a2a', sockf='#c8481e', servo='#333333', arm='#eeeeee')


def draw(ax, shape, color):
    m = to_mesh(shape, tol=0.06)
    tri = m.vertices[m.faces]
    light = np.array([0.35, -0.45, 0.8]); light /= np.linalg.norm(light)
    shade = 0.45 + 0.55 * np.clip(m.face_normals @ light, 0, 1)
    base = np.array(matplotlib.colors.to_rgb(color))
    ax.add_collection3d(Poly3DCollection(tri, facecolors=np.clip(base[None] * shade[:, None], 0, 1), edgecolor='none'))


fig = plt.figure(figsize=(17, 9))
for i, deg in enumerate([0, -C8.OPEN_DEG]):
    ax = fig.add_subplot(2, 3, 1 + 3 * i, projection='3d')
    for s, c in [(frame, 'frame'), (fp, 'pla'), (socks[(1, 3)], 'sockf'), (servo, 'servo'), (pin, 'pla'), (strap, 'pla'), (cap, 'pla'), (arm, 'arm')]:
        draw(ax, s, COL[c])
    draw(ax, C.open_finger(mp, deg), COL['pla']); draw(ax, C.open_finger(socks[(-1, 3)], deg), COL['sock'])
    ax.set_xlim(-12, 85); ax.set_ylim(-45, 20); ax.set_zlim(-10, 30); ax.set_box_aspect((97, 65, 40))
    ax.view_init(38, -60); ax.set_axis_off(); ax.set_title('closed' if not deg else f'open {C8.OPEN_DEG:.0f} deg')


def plan(side, walls, deg=0):
    pla = C.mirror(C8.finger_2d().intersection(C._half(0, C.U_SOCK0)), side).union(C.mirror(C.spine_d(), side))
    if side < 0:
        pla = pla.union(Point(C.PX, -C.PY).buffer(6.0))
    sk = C.sock_2d(side, walls)
    if side < 0:
        pla, sk = (affinity.rotate(g, deg, origin=(C.PX, -C.PY)) for g in (pla, sk))
    return pla, sk


def fill(ax, g, c):
    for gg in getattr(g, 'geoms', [g]):
        ax.fill(*gg.exterior.xy, color=c)
        for h in gg.interiors:
            ax.fill(*h.xy, color='white')


for i, deg in enumerate([0, -C8.OPEN_DEG]):
    ax = fig.add_subplot(2, 3, 2 + 3 * i)
    for side in (1, -1):
        pla, sk = plan(side, 3, deg)
        fill(ax, pla, COL['frame'] if side > 0 else COL['pla']); fill(ax, sk, COL['sockf'] if side > 0 else COL['sock'])
    u, d = C.pin_d()
    for side in (1, -1):
        pt = affinity.rotate(Point(u, side * d), deg if side < 0 else 0, origin=(C.PX, -C.PY))
        ax.add_patch(plt.Circle((pt.x, pt.y), 1.05, color='k'))
    if deg:
        ax.add_patch(plt.Circle((64, -7), 4.0, color='#f2e6c9', ec='#a08050'))
    ax.set_aspect('equal'); ax.grid(alpha=0.3); ax.set_xlim(22, 86)
    ax.set_title(('closed' if not deg else 'open, 8 mm butt') + ': PLA (yellow) + TPU sock (orange), pin (black)')

ax = fig.add_subplot(1, 3, 3)
for side, walls in ((1, 3), (-1, 4)):
    pla, sk = plan(side, walls)
    fill(ax, pla, COL['frame'] if side > 0 else COL['pla']); fill(ax, sk, COL['sockf'] if side > 0 else COL['sock'])
ax.set_xlim(58, 84); ax.set_ylim(-11, 11); ax.set_aspect('equal'); ax.grid(alpha=0.3)
ax.set_title('tip: fixed finger 3-wall sock (top), moving 4-wall (bottom)')
plt.tight_layout()
plt.savefig(OUT / 'claw9_views.png', dpi=105)
print('views ok')
