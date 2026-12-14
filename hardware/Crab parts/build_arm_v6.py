"""Build the crab arm v6 (neck yoke + claw v5): print files and the Crab Studio simulator model.

    python build_arm_v6.py <Crab parts folder> [<crab folder (Crab Studio)>]

Print files go to <Crab parts>/print/arm6_*. With the Crab Studio folder, its claw model is updated too
(robot-models/bittle/crab/arm6_*.stl, bittle_claw.urdf and crab_preview_claw.urdf).
"""
import math
import re
import sys
from pathlib import Path

import cadquery as cq
import numpy as np
import trimesh

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import arm_v6 as A        # noqa: E402
import claw_v5 as C       # noqa: E402
import p1s as S           # noqa: E402
from mesh_util import to_mesh   # noqa: E402

PLA, TPU = 1.24, 1.21


def flat(shape, rot=None):
    s = shape.val() if hasattr(shape, 'val') else shape
    if rot is not None:
        s = s.rotate((0, 0, 0), rot[0], rot[1])
    bb = s.BoundingBox()
    return s.moved(cq.Location(cq.Vector(-(bb.xmin + bb.xmax) / 2, -(bb.ymin + bb.ymax) / 2, -bb.zmin)))


def export(shape, out, name, rot=None):
    s = flat(shape, rot)
    m = to_mesh(s, 0.02)
    m.export(out / f'{name}.stl')
    cq.exporters.export(cq.Workplane().add(s), str(out / f'{name}.step'))
    print(f'  {name}: {np.round(m.extents, 1)} mm, {s.Volume() / 1000:.1f} cm3, watertight {m.is_watertight}')


def head_from_body(p):
    d = np.asarray(p, float) - A.NECK
    return np.stack([d[:, 1], -d[:, 0], d[:, 2]], 1) if d.ndim == 2 else np.array([d[1], -d[0], d[2]])


def head_dir(v):
    v = np.asarray(v, float)
    return np.array([v[1], -v[0], v[2]])


def inertial(mass_g, com_m, size_m):
    m = mass_g / 1000
    ix = m * (size_m[1] ** 2 + size_m[2] ** 2) / 12
    iy = m * (size_m[0] ** 2 + size_m[2] ** 2) / 12
    iz = m * (size_m[0] ** 2 + size_m[1] ** 2) / 12
    c = ' '.join(f'{v:.5f}' for v in com_m)
    return (f'<inertial><origin xyz="{c}" rpy="0 0 0"/><mass value="{m:.4f}"/>'
            f'<inertia ixx="{ix:.3e}" iyy="{iy:.3e}" izz="{iz:.3e}" ixy="0" iyz="0" ixz="0"/></inertial>')


def main(parts_dir, studio_dir=None):
    out = Path(parts_dir) / 'print'
    out.mkdir(parents=True, exist_ok=True)
    print('Building crab arm v6 ...')
    C.set_layout(A.FOREARM_F, A.FOREARM_KAP)
    frame, hub, pinion, strap = C.frame(), C.finger_gear_hub(), C.servo_pinion(), C.servo_strap()
    fixed, moving = C.finger_tpu(+1), C.finger_tpu(-1)
    yoke = A.yoke()
    export(frame, out, 'arm6_claw_frame')                 # flat on its inner face (w = 0)
    export(hub, out, 'arm6_finger_hub')
    (px, py, pz), (dx, dy, dz) = C.pinion_axis()          # pinion: stand it on its servo-arm face
    ang = math.degrees(math.atan2(dy, dx))
    pin_s = pinion.val().rotate((0, 0, 0), (0, 0, 1), -ang).rotate((0, 0, 0), (0, 1, 0), -90)
    export(pin_s, out, 'arm6_servo_pinion')
    export(strap, out, 'arm6_servo_strap')
    export(moving, out, 'arm6_finger_tpu')                # print 2
    export(yoke, out, 'arm6_yoke')
    if not studio_dir:
        return
    studio = Path(studio_dir)
    sim = studio / 'robot-models' / 'bittle' / 'crab'
    elbow_h = head_from_body(A.ELBOW)

    def body_mesh(shape):
        return to_mesh(shape, 0.05)

    def save(mesh_body, name, origin_h):
        m = mesh_body.copy()
        com = m.center_mass if m.is_volume else m.centroid
        m.vertices = (head_from_body(m.vertices) - origin_h) / 1000.0
        m.export(sim / f'{name}.stl')
        return (head_from_body(com) - origin_h) / 1000.0, m.extents
    # head link (turns with servo 0): yoke, both servos, the elbow's servo arm
    yc, ys = save(body_mesh(yoke), 'arm6_yoke', np.zeros(3))
    save(body_mesh(A.pan_servo()), 'arm6_pan_servo', np.zeros(3))
    save(body_mesh(A.elbow_servo()), 'arm6_elbow_servo', np.zeros(3))
    # forearm link (servo 3 = 0): claw frame, pincer servo, pinion, strap, fixed finger
    fb = lambda s: body_mesh(A.forearm_to_body(s, 0.0))
    fa_com, fa_size = save(fb(frame), 'arm6_claw_frame', elbow_h)
    save(fb(C.pincer_servo()), 'arm6_pincer_servo', elbow_h)
    save(fb(pinion), 'arm6_servo_pinion', elbow_h)
    save(fb(strap), 'arm6_servo_strap', elbow_h)
    save(fb(fixed), 'arm6_finger_fixed', elbow_h)
    # pincer link: finger hub + moving finger, origin on the finger pivot
    u, v, w = A.forearm_axes(0.0)
    pivot_body = A.ELBOW + C.PIVOT[0] * u + C.PIVOT[1] * v
    pivot_h = head_from_body(pivot_body)
    pc_com, pc_size = save(fb(hub), 'arm6_finger_hub', pivot_h)
    save(fb(moving), 'arm6_finger_moving', pivot_h)
    v_ = lambda s: (s.val() if hasattr(s, 'val') else s).Volume() / 1000
    hand_g = v_(frame) * PLA * .5 + 9.0 + v_(fixed) * TPU * .8 + v_(pinion) * PLA + v_(strap) * PLA
    pincer_g = v_(hub) * PLA * .6 + v_(moving) * TPU * .8
    yoke_g = v_(yoke) * PLA * .5 + 2 * 9.0
    pv = (pivot_h - elbow_h) / 1000
    el = elbow_h / 1000
    el_axis = head_dir(-A.ELBOW_SIGN * A.ELBOW_W)         # positive servo 3 = forearm goes up and over toward the back
    pin_axis = head_dir(A.ELBOW_W)                          # finger turns about w: negative opens
    yellow = '<material name="crab-yellow"><color rgba="0.96 0.72 0.05 1"/></material>'
    tpu_c = '<material name="crab-tpu"><color rgba="0.85 0.28 0.12 1"/></material>'
    servo_c = '<material name="servo-grey"><color rgba="0.2 0.2 0.22 1"/></material>'

    def mesh(name, mat):
        return f'<visual><origin xyz="0 0 0" rpy="0 0 0"/><geometry><mesh filename="crab/{name}.stl" scale="1 1 1"/></geometry>{mat}</visual>'

    def box_collision(com, size, k=.75):
        return (f'<collision><origin xyz="{com[0]:.5f} {com[1]:.5f} {com[2]:.5f}" rpy="0 0 0"/><geometry>'
                f'<box size="{size[0] * k:.4f} {size[1] * k:.4f} {size[2] * k:.4f}"/></geometry></collision>')
    for urdf in ('bittle_claw.urdf', 'crab_preview_claw.urdf'):
        path = studio / 'robot-models' / 'bittle' / urdf
        if not path.is_file():
            continue
        xml = path.read_text(encoding='utf-8')
        head = re.search(r'<link name="head-link">.*?</link>', xml, re.S).group(0)
        inert = re.search(r'<inertial>.*?</inertial>', head, re.S).group(0)
        new_head = (f'<link name="head-link">\n      <!-- crab arm v6 (Crab parts/arm_v6.py): arm swing servo 0 in Bittle\'s neck, '
                    f'elbow servo (slot 3) in the yoke -->\n      {inertial(yoke_g, yc, ys)}\n'
                    f'      {mesh("arm6_yoke", yellow)}\n      {mesh("arm6_pan_servo", servo_c)}\n      {mesh("arm6_elbow_servo", servo_c)}\n'
                    f'      {box_collision(yc, ys, .6)}\n    </link>')
        xml = xml.replace(head, new_head)
        fa = (f'<link name="claw-forearm-link">\n      <!-- claw v5 (Crab parts/claw_v5.py): forearm + claw, pincer servo turning the '
              f'moving finger through bevel gears (finger = 0.8 x servo 2), TPU Fin Ray fingers -->\n'
              f'      {inertial(hand_g, fa_com, fa_size)}\n'
              f'      {mesh("arm6_claw_frame", yellow)}\n      {mesh("arm6_pincer_servo", servo_c)}\n      {mesh("arm6_servo_pinion", yellow)}\n'
              f'      {mesh("arm6_servo_strap", yellow)}\n      {mesh("arm6_finger_fixed", tpu_c)}\n'
              f'      {box_collision(fa_com, fa_size, .7)}\n    </link>')
        pc = (f'<link name="claw-pincer-link">\n      {inertial(pincer_g, pc_com, pc_size)}\n      {mesh("arm6_finger_hub", yellow)}\n'
              f'      {mesh("arm6_finger_moving", tpu_c)}\n    </link>')
        xml = re.sub(r'<link name="claw-forearm-link">.*?</link>', lambda m: fa, xml, count=1, flags=re.S)
        xml = re.sub(r'<link name="claw-pincer-link">.*?</link>', lambda m: pc, xml, count=1, flags=re.S)

        def set_joint(name, origin, axis, lower, upper):
            nonlocal xml
            j = re.search(rf'<joint name="{name}".*?</joint>', xml, re.S).group(0)
            n = re.sub(r'<origin xyz="[^"]*" rpy="[^"]*"\s*/>', f'<origin xyz="{origin[0]:.5f} {origin[1]:.5f} {origin[2]:.5f}" rpy="0 0 0"/>', j, count=1)
            n = re.sub(r'<axis xyz="[^"]*"\s*/>', f'<axis xyz="{axis[0]:.6f} {axis[1]:.6f} {axis[2]:.6f}"/>', n, count=1)
            n = re.sub(r'lower="[^"]*" upper="[^"]*"', f'lower="{lower:.5f}" upper="{upper:.5f}"', n, count=1)
            xml = xml.replace(j, n)
        set_joint('claw-elbow-joint', el, el_axis, -math.radians(120), math.radians(120))
        set_joint('claw-pincer-joint', pv, pin_axis, -math.radians(C.OPEN_DEG), 0.0)
        path.write_text(xml, encoding='utf-8')
        print('  updated', path.name)


if __name__ == '__main__':
    main(*sys.argv[1:])
