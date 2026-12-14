"""Build claw v4 (bevel gears, compact): print files (STL + STEP) and the Crab Studio simulator meshes / model.

    python build_claw_v3.py <Crab parts folder> [<crab folder (Crab Studio)>]

Print files go to <Crab parts>/print/claw4_*.  With the Crab Studio folder, its claw model is updated too
(robot-models/bittle/crab/claw4_*.stl, bittle_claw.urdf and crab_preview_claw.urdf).
"""
import re
import sys
from pathlib import Path

import cadquery as cq
import numpy as np
import trimesh

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import crab_parts as P   # noqa: E402
import claw_v4 as C      # noqa: E402

PLA, TPU = 1.24, 1.21    # g/cm3


def to_mesh(shape, tol=0.03):
    shape = shape.val() if hasattr(shape, 'val') else shape
    v, f = shape.tessellate(tol, 0.2)
    m = trimesh.Trimesh(np.array([x.toTuple() for x in v]), np.array(f), process=True)
    m.merge_vertices(digits_vertex=4)
    m.update_faces(m.nondegenerate_faces(height=1e-6))
    m.remove_unreferenced_vertices()
    trimesh.repair.fill_holes(m)
    trimesh.repair.fix_normals(m)
    return m


def flat(shape):
    """Lay a part on its inner face (w = lowest) for printing, centred on the bed."""
    s = shape.val() if hasattr(shape, 'val') else shape
    bb = s.BoundingBox()
    return s.moved(cq.Location(cq.Vector(-(bb.xmin + bb.xmax) / 2, -(bb.ymin + bb.ymax) / 2, -bb.zmin)))


def export(shape, out, name):
    s = flat(shape)
    m = to_mesh(s)
    m.export(out / f'{name}.stl')
    cq.exporters.export(cq.Workplane().add(s), str(out / f'{name}.step'))
    print(f'  {name}: {np.round(m.extents, 1)} mm, {s.Volume() / 1000:.1f} cm3, watertight {m.is_watertight}')
    return m


def head_from_body(p):
    d = np.asarray(p, float) - P.NECK
    return np.stack([d[:, 1], -d[:, 0], d[:, 2]], 1) if d.ndim == 2 else np.array([d[1], -d[0], d[2]])


def to_body(shape):
    return P.place(shape.val() if hasattr(shape, 'val') else shape, P.ELBOW, (0, -1, 0), P.ELBOW_AXIS)


def inertial(mass_g, com_m, size_m):
    m = mass_g / 1000
    ix = m * (size_m[1] ** 2 + size_m[2] ** 2) / 12
    iy = m * (size_m[0] ** 2 + size_m[2] ** 2) / 12
    iz = m * (size_m[0] ** 2 + size_m[1] ** 2) / 12
    c = ' '.join(f'{v:.5f}' for v in com_m)
    return (f'<inertial><origin xyz="{c}" rpy="0 0 0"/><mass value="{m:.4f}"/>'
            f'<inertia ixx="{ix:.3e}" iyy="{iy:.3e}" izz="{iz:.3e}" ixy="0" iyz="0" ixz="0"/></inertial>')


def build_yoke(out, sim):
    """Neck yoke (head and elbow servo, now with ear screws and zip-tie slots): print file and simulator mesh."""
    yoke = P.neck_yoke()
    s = yoke.val()
    bb = s.BoundingBox()
    flat_ = s.moved(cq.Location(cq.Vector(-(bb.xmin + bb.xmax) / 2, -(bb.ymin + bb.ymax) / 2, -bb.zmin)))
    m = to_mesh(flat_, 0.02)
    m.export(out / 'neck_yoke.stl')
    cq.exporters.export(cq.Workplane().add(flat_), str(out / 'neck_yoke.step'))
    print(f'  neck_yoke: {np.round(m.extents, 1)} mm, {s.Volume() / 1000:.1f} cm3, watertight {m.is_watertight}')
    if sim is not None:
        ms = to_mesh(s, 0.05)
        ms.vertices = head_from_body(ms.vertices) / 1000.0
        ms.export(sim / 'neck_yoke.stl')


def main(parts_dir, studio_dir=None):
    out = Path(parts_dir) / 'print'
    out.mkdir(parents=True, exist_ok=True)
    print('Building claw v4 ...')
    frame, hub, gear = C.frame(), C.finger_gear_hub(), C.servo_pinion()
    fixed, moving = C.finger_tpu(+1), C.finger_tpu(-1)
    export(frame, out, 'claw4_frame')
    export(hub, out, 'claw4_finger_hub')
    export(gear.val().rotate((0, 0, 0), (0, 1, 0), -90), out, 'claw4_servo_pinion')   # standing on its servo-arm face
    export(C.servo_strap(), out, 'claw4_servo_strap')
    export(moving, out, 'claw4_finger_tpu')        # print 2: the two fingers are mirror images = the same part turned over
    build_yoke(out, Path(studio_dir) / 'robot-models' / 'bittle' / 'crab' if studio_dir else None)
    if not studio_dir:
        return
    studio = Path(studio_dir)
    sim = studio / 'robot-models' / 'bittle' / 'crab'
    elbow_h = head_from_body(P.ELBOW)
    pivot_body = np.array(P.ELBOW) + np.array([0.0, -C.PX, -C.PY])      # u -> -y, v -> +z
    pivot_h = head_from_body(pivot_body)

    def save(shape, name, origin_h):
        m = to_mesh(to_body(shape))
        com = m.center_mass if m.is_volume else m.centroid
        m.vertices = (head_from_body(m.vertices) - origin_h) / 1000.0
        m.export(sim / f'{name}.stl')
        return (head_from_body(com) - origin_h) / 1000.0, m.extents
    fa_com, fa_size = save(frame, 'claw4_frame', elbow_h)
    save(C.servo_body(), 'claw4_servo', elbow_h)
    save(gear, 'claw4_servo_pinion', elbow_h)
    save(C.servo_strap(), 'claw4_servo_strap', elbow_h)
    save(fixed, 'claw4_finger_fixed', elbow_h)
    pc_com, pc_size = save(hub, 'claw4_hub', pivot_h)
    save(moving, 'claw4_finger_moving', pivot_h)
    hand_g = frame.val().Volume() / 1000 * PLA * .5 + 14.0 + (fixed.val().Volume() / 1000 * TPU * .8) + 0.5   # + servo
    pincer_g = hub.val().Volume() / 1000 * PLA * .6 + moving.val().Volume() / 1000 * TPU * .8
    pv = (pivot_h - elbow_h) / 1000
    yellow = '<material name="crab-yellow"><color rgba="0.96 0.72 0.05 1"/></material>'
    tpu_c = '<material name="crab-tpu"><color rgba="0.85 0.28 0.12 1"/></material>'
    servo_c = '<material name="servo-grey"><color rgba="0.2 0.2 0.22 1"/></material>'

    def mesh(name, mat):
        return f'<visual><origin xyz="0 0 0" rpy="0 0 0"/><geometry><mesh filename="crab/{name}.stl" scale="1 1 1"/></geometry>{mat}</visual>'
    for urdf in ('bittle_claw.urdf', 'crab_preview_claw.urdf'):
        path = studio / 'robot-models' / 'bittle' / urdf
        xml = path.read_text(encoding='utf-8')
        sp = ' />' if 'rpy="0 0 0" />' in xml else '/>'
        fa = (f'<link name="claw-forearm-link">\n      <!-- claw v4 (Crab parts/claw_v4.py): compact PLA frame, pincer servo lying in the forearm driving the '
              f'finger through bevel gears (finger = 0.8 x servo 2), TPU Fin Ray fingers -->\n      {inertial(hand_g, fa_com, fa_size)}\n'
              f'      {mesh("claw4_frame", yellow)}\n      {mesh("claw4_servo", servo_c)}\n      {mesh("claw4_servo_pinion", yellow)}\n      {mesh("claw4_servo_strap", yellow)}\n'
              f'      {mesh("claw4_finger_fixed", tpu_c)}\n'
              f'      <collision><origin xyz="{fa_com[0]:.5f} {fa_com[1]:.5f} {fa_com[2]:.5f}" rpy="0 0 0"/><geometry>'
              f'<box size="{fa_size[0] * .8:.3f} {fa_size[1] * .8:.3f} {fa_size[2] * .8:.3f}"/></geometry></collision>\n    </link>')
        pc = (f'<link name="claw-pincer-link">\n      {inertial(pincer_g, pc_com, pc_size)}\n      {mesh("claw4_hub", yellow)}\n'
              f'      {mesh("claw4_finger_moving", tpu_c)}\n    </link>')
        if sp == ' />':
            fa, pc = fa.replace('"/>', '" />'), pc.replace('"/>', '" />')
        xml = re.sub(r'<link name="claw-forearm-link">.*?</link>', lambda m: fa, xml, count=1, flags=re.S)
        xml = re.sub(r'<link name="claw-pincer-link">.*?</link>', lambda m: pc, xml, count=1, flags=re.S)
        joint = re.search(r'<joint name="claw-pincer-joint".*?</joint>', xml, re.S).group(0)
        new = re.sub(r'<origin xyz="[^"]*"', f'<origin xyz="{pv[0]:.5f} {pv[1]:.5f} {pv[2]:.5f}"', joint, count=1)
        new = re.sub(r'lower="[^"]*" upper="0"', f'lower="{-np.radians(C.OPEN_DEG):.5f}" upper="0"', new)
        new = new.replace('effort="0.2" velocity="3.0"', 'effort="0.35" velocity="10.0"')
        xml = xml.replace(joint, new)
        xml = xml.replace('claw-pincer-joint is the moving jaw: 0 closed, negative opens (no servo yet).',
                          'claw-pincer-joint is servo 2 (moving finger): 0 closed, negative opens.')
        path.write_text(xml, encoding='utf-8')
        print('  updated', path.name)


if __name__ == '__main__':
    main(*sys.argv[1:])
