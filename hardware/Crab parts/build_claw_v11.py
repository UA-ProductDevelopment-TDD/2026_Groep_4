"""Build claw v11: STEP + STL of every part in its print orientation, and the views (claw11_views.png)."""
import sys
from pathlib import Path

import cadquery as cq
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np
from mpl_toolkits.mplot3d.art3d import Poly3DCollection

import claw_v8 as C8
import claw_v11 as C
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


frame, mp = C.frame(), C.moving_finger_pla()
pin, strap, cap = C.servo_pinion(), C.servo_strap(), C.cap()
socks = {(side, w): C.sock(side, w) for side in (-1, 1) for w in (3, 4)}
parts = {
    'claw11_frame_with_fixed_finger_pla': (frame, None),
    'claw11_moving_finger_pla': (mp, 'flip'),
    'claw11_servo_pinion_pla': (pin, 'axis_up'),
    'claw11_servo_strap_pla': (strap, None),
    'claw11_pivot_cap_pla': (cap, None),
}
for w in (3, 4):
    parts[f'claw11_moving_sock_tpu_{w}walls'] = (socks[(-1, w)], None)
    parts[f'claw11_fixed_sock_tpu_{w}walls'] = (socks[(1, w)], None)
for name, (shape, how) in parts.items():
    p = flat(shape, how)
    cq.exporters.export(p, str(OUT / f'{name}.step'))
    m = to_mesh(p)
    m.export(OUT / f'{name}.stl')
    bb = p.val().BoundingBox()
    print(name, f'{bb.xlen:.1f} x {bb.ylen:.1f} x {bb.zlen:.1f}', 'solids', len(p.solids().vals()), 'watertight', m.is_watertight)

servo = C.pincer_servo()
COL = dict(frame='#d9a400', pla='#e8c040', sock='#e05a2a', sockf='#c8481e', servo='#333333', arm='#eeeeee')


def draw(ax, shape, color, alpha=1.0):
    m = to_mesh(shape, tol=0.06)
    tri = m.vertices[m.faces]
    light = np.array([0.35, -0.45, 0.8]); light /= np.linalg.norm(light)
    shade = 0.45 + 0.55 * np.clip(m.face_normals @ light, 0, 1)
    base = np.array(matplotlib.colors.to_rgb(color))
    ax.add_collection3d(Poly3DCollection(tri, facecolors=np.clip(base[None] * shade[:, None], 0, 1), edgecolor='none', alpha=alpha))


fig = plt.figure(figsize=(17, 10))
for i, deg in enumerate([0, -C8.OPEN_DEG]):
    ax = fig.add_subplot(2, 3, 1 + 3 * i, projection='3d')
    for s, c in [(frame, 'frame'), (socks[(1, 3)], 'sockf'), (servo, 'servo'), (C.rotate_pinion(pin, deg), 'pla'), (strap, 'pla'), (cap, 'pla')]:
        draw(ax, s, COL[c])
    draw(ax, C.open_finger(mp, deg), COL['pla']); draw(ax, C.open_finger(socks[(-1, 3)], deg), COL['sock'])
    ax.set_xlim(0, 85); ax.set_ylim(-45, 20); ax.set_zlim(-10, 30); ax.set_box_aspect((97, 65, 40))
    ax.view_init(38, -60); ax.set_axis_off(); ax.set_title('closed' if not deg else f'open {C8.OPEN_DEG:.0f} deg')


def section(ax, shapes, plane, normal, axes, title, lims):
    for shape, c in shapes:
        m = to_mesh(shape, tol=0.03)
        sec = m.section(plane_origin=plane, plane_normal=normal)
        if sec is None:
            continue
        from functools import reduce
        from shapely.geometry import Polygon as SP
        loops = [SP(poly[:, axes]).buffer(0) for poly in sec.discrete if len(poly) > 3]
        if not loops:
            continue
        g = reduce(lambda a, b: a.symmetric_difference(b), loops)       # even-odd: holes stay holes
        for gg in getattr(g, 'geoms', [g]):
            if gg.geom_type != 'Polygon':
                continue
            ax.fill(*gg.exterior.xy, color=c, lw=0.5, ec='k')
            for h in gg.interiors:
                ax.fill(*h.xy, color='white', lw=0.5, ec='k')
    ax.set_aspect('equal'); ax.grid(alpha=0.3); ax.set_title(title, fontsize=10)
    ax.set_xlim(*lims[0]); ax.set_ylim(*lims[1])


shapes = [(socks[(-1, 3)], COL['sock']), (socks[(1, 3)], COL['sockf']), (mp, COL['pla']), (frame, COL['frame']), (servo, COL['servo']), (pin, COL['pla'])]
section(fig.add_subplot(2, 3, 2), shapes, (0, 0, (C.W0 + C.W1) / 2), (0, 0, 1), [0, 1],
        'closed, cut at mid height: PLA spine in its cavity, inner wall, air cushion, wavy skin', ((0, 86), (-23, 18)))
section(fig.add_subplot(2, 3, 3), shapes, (62, 0, 0), (1, 0, 0), [1, 2],
        'cross-section across both fingers (closed sleeve)', ((-16, 16), (2, 20)))
shapes4 = [(servo, COL['servo']), (frame, COL['frame']), (pin, COL['pla']), (mp, COL['pla'])]
section(fig.add_subplot(2, 3, 6), shapes4, (0, -C.PY, 0), (0, 1, 0), [0, 2],
        'side cut along the pinion axis: servo spline in the pinion, M2 screw counterbore', ((0, 50), (-1, 20)))
import claw_v10 as C10; u, d = C10.pin_d(); vu, vd = C10.vent_d()
section(fig.add_subplot(2, 3, 5), [(socks[(1, 3)], COL['sockf']), (frame, COL['frame'])], (0, d, 0), (0, 1, 0), [0, 2],
        f'fixed finger, side cut through the pin: open root end, pin at u {u:.0f}, vent at u {vu:.0f}', ((0, 86), (-1, 20)))
plt.tight_layout()
plt.savefig(OUT / 'claw11_views.png', dpi=100)
print('views ok')
