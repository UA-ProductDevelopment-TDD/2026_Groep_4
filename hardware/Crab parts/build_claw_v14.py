"""Build claw v14: STEP + STL of every part in its print orientation, a PLA plate and a TPU plate (.3mf)."""
import sys
from pathlib import Path

import cadquery as cq
import trimesh

import claw_v14 as C
from mesh_util import to_mesh

OUT = Path(sys.argv[1] if len(sys.argv) > 1 else 'pincer only/v8')
PLA = OUT / 'PLA parts'
PLA.mkdir(parents=True, exist_ok=True)


def flat(shape, how):
    s = shape.val() if hasattr(shape, 'val') else shape
    if how == 'flip':
        s = s.rotate((0, 0, 0), (1, 0, 0), 180)
    elif how == 'axis_up':
        s = s.rotate((0, 0, 0), (0, 1, 0), -90)
    lo, hi = to_mesh(s, tol=0.02).bounds          # exact extents (a B-spline's own box is loose)
    c = (lo + hi) / 2
    return cq.Workplane().add(s.translate(cq.Vector(-c[0], -c[1], -lo[2])))


parts = {
    (PLA, 'claw14_frame_with_fixed_finger_pla'): (C.frame(), None),
    (PLA, 'claw14_moving_finger_pla'): (C.moving_finger_pla(), 'flip'),
    (PLA, 'claw14_servo_pinion_pla'): (C.servo_pinion(), 'axis_up'),
    (PLA, 'claw14_servo_pinion_pla_tighter'): (C.servo_pinion(0.0), 'axis_up'),
    (PLA, 'claw14_servo_pinion_pla_looser'): (C.servo_pinion(0.1), 'axis_up'),
    (PLA, 'claw14_servo_strap_pla'): (C.servo_strap(), None),
    (PLA, 'claw14_pivot_cap_pla'): (C.cap(), None),
    (OUT, 'claw14_moving_sock_tpu_2walls'): (C.sock(-1, 2), None),
    (OUT, 'claw14_fixed_sock_tpu_2walls'): (C.sock(1, 2), None),
}
plates = {'pla': [], 'tpu': []}
for (d, name), (shape, how) in parts.items():
    p = flat(shape, how)
    cq.exporters.export(p, str(d / f'{name}.step'))
    m = to_mesh(p)
    m.export(d / f'{name}.stl')
    ext = m.bounds[1] - m.bounds[0]
    print(name, f'{ext[0]:.1f} x {ext[1]:.1f} x {ext[2]:.1f}', 'z0 %.3f' % m.bounds[0][2], 'solids', len(p.solids().vals()), 'watertight', m.is_watertight)
    if 'tighter' not in name and 'looser' not in name:
        plates['tpu' if 'tpu' in name else 'pla'].append((name, m))


def plate(items, path, gap=6.0):
    """Lay the parts out in a row on a 256 mm bed, as separate objects."""
    sc, x, y, row = trimesh.Scene(), 0.0, 0.0, 0.0
    for name, m in items:
        m = m.copy(); lo, hi = m.bounds
        if x + (hi[0] - lo[0]) > 220:
            x, y, row = 0.0, y + row + gap, 0.0
        m.apply_translation((x - lo[0] + 18, y - lo[1] + 18, -lo[2]))
        sc.add_geometry(m, node_name=name, geom_name=name)
        x += hi[0] - lo[0] + gap; row = max(row, hi[1] - lo[1])
    sc.export(path)


plate(plates['pla'], PLA / 'claw14_pla_plate.3mf')
plate(plates['tpu'], OUT / 'claw14_tpu_socks_plate.3mf')
