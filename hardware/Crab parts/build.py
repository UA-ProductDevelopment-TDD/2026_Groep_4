"""Build all crab parts: STL + STEP for printing, meshes + URDF for Bittle Studio.

    python build.py          (needs: pip install cadquery shapely trimesh)

Writes:
  print/*.stl, print/*.step                              parts in print orientation
  ../Bittle_Studio-master/robot-models/bittle/crab/*.stl  meshes for the simulator (metres, link frames)
  ../Bittle_Studio-master/robot-models/bittle/bittle.urdf Bittle Studio model with the crab arm and shell,
                                                          made from bittle_dog.urdf (the original model)
"""
import math
import re
from pathlib import Path

import cadquery as cq
import numpy as np
import trimesh

import crab_parts as P

HERE = Path(__file__).resolve().parent
PRINT = HERE / 'print'
MODEL = HERE.parent / 'Bittle_Studio-master' / 'robot-models' / 'bittle'
SIM = MODEL / 'crab'
URDF_IN = MODEL / 'bittle_dog.urdf'
URDF_OUT = MODEL / 'bittle.urdf'


# ------------------------------------------------------------------ frames (body frame, mm)
def head_from_body(p):
    """Body coords -> head-link coords (neck-joint frame: rpy 0 0 90 at NECK)."""
    d = np.asarray(p, float) - P.NECK
    return np.array([d[1], -d[0], d[2]]) if d.ndim == 1 else np.stack([d[:, 1], -d[:, 0], d[:, 2]], 1)


def forearm_to_body(shape):
    """Forearm/pincer local coords (u along the arm, v up, w outward; origin = elbow servo top face)."""
    return P.place(shape.val() if hasattr(shape, 'val') else shape, P.ELBOW, (0, -1, 0), P.ELBOW_AXIS)


def to_mesh(shape, tol=0.05):
    shape = shape.val() if hasattr(shape, 'val') else shape
    v, f = shape.tessellate(tol, 0.15)
    m = trimesh.Trimesh(np.array([x.toTuple() for x in v]), np.array(f), process=True)
    m.merge_vertices(digits_vertex=4)
    m.update_faces(m.nondegenerate_faces(height=1e-6))
    m.remove_unreferenced_vertices()
    m.merge_vertices(digits_vertex=4)
    trimesh.repair.fill_holes(m)
    trimesh.repair.fix_normals(m)
    return m


def servo_dummy():
    """Simple Petoi servo body for the simulator (shaft on origin, top face z=0, body below)."""
    body = P.box(-P.SHAFT_FROM_END, P.SERVO_L - P.SHAFT_FROM_END, -P.SERVO_W / 2, P.SERVO_W / 2, -P.SERVO_H, 0)
    body = body.edges('|Z').fillet(1.0)
    return body.union(P.cyl(0, 0, 4.0, 0, P.BOSS_H)).union(P.cyl(0, 0, 2.0, 0, P.BOSS_H + 1.5))


def main():
    PRINT.mkdir(parents=True, exist_ok=True)
    SIM.mkdir(parents=True, exist_ok=True)

    yoke = P.neck_yoke()                       # body frame
    forearm = P.forearm_claw_local()            # forearm frame
    pincer = P.pincer_local()                   # forearm frame
    shell = P.crab_shell()                      # body frame
    eye = P.crab_eye()                          # eye frame, peg down
    fit = P.fit_test()
    servo = servo_dummy()

    # ---------------- print files (flat side on the bed)
    def export(shape, name, loc=None):
        s = shape.val() if hasattr(shape, 'val') else shape
        if loc is not None:
            s = s.moved(loc)
        bb = s.BoundingBox()
        s = s.moved(cq.Location(cq.Vector(-(bb.xmin + bb.xmax) / 2, -(bb.ymin + bb.ymax) / 2, -bb.zmin)))
        m = to_mesh(s, 0.02)
        if not m.is_watertight:
            print('warning:', name, 'STL is not watertight; the slicer will usually repair it')
        m.export(PRINT / f'{name}.stl')
        cq.exporters.export(cq.Workplane().add(s), str(PRINT / f'{name}.step'))
        return s

    export(forearm, 'forearm_claw')             # inner (servo-arm) face flat on the bed
    export(pincer, 'pincer')                    # inner face flat on the bed
    export(yoke, 'neck_yoke')                   # as on the robot, with tree supports
    export(shell, 'crab_shell')
    export(eye, 'crab_eye')
    export(fit, 'fit_test')

    # ---------------- simulator meshes (metres, link frames)
    def save_sim(mesh_mm, name, to_link):
        m = mesh_mm.copy()
        m.vertices = to_link(m.vertices) / 1000.0
        m.export(SIM / f'{name}.stl')
        return m

    yoke_m = to_mesh(yoke)
    save_sim(yoke_m, 'neck_yoke', head_from_body)
    elbow_servo = P.place(servo.val(), P.ELBOW, (0, 1, 0), P.ELBOW_AXIS)
    save_sim(to_mesh(elbow_servo), 'elbow_servo', head_from_body)
    # forearm + pincer: link frames at the elbow / pivot with the head-link orientation
    elbow_h = head_from_body(P.ELBOW)
    fa_body = to_mesh(forearm_to_body(forearm))
    save_sim(fa_body, 'forearm_claw', lambda v: head_from_body(v) - elbow_h)
    pivot_body = np.array(P.ELBOW) + np.array([-0.0, -P.PIVOT[0], P.PIVOT[1]])   # u -> -y, v -> +z
    pivot_h = head_from_body(pivot_body)
    pc_body = to_mesh(forearm_to_body(pincer))
    save_sim(pc_body, 'pincer', lambda v: head_from_body(v) - pivot_h)
    save_sim(to_mesh(shell), 'crab_shell', lambda v: v - np.array([0.14, 0, P.COVER_Z]))
    # eyes on the stalk tops (body frame), save in the cover-link frame
    eye_ms = []
    for dy in (-P.EYE_DY, P.EYE_DY):
        x, y = P.EYE_X, P.SHELL_C[1] + dy
        z0 = P.SHELL_BOTTOM_Z + P.shell_height(x, y) - 3 + 11
        eye_ms.append(to_mesh(eye.val().moved(cq.Location(cq.Vector(x, y, z0)))))
    save_sim(trimesh.util.concatenate(eye_ms), 'crab_eyes', lambda v: v - np.array([0.14, 0, P.COVER_Z]))

    # masses (PLA 1.24 g/cm3, typical print: walls + ~20 % infill -> about 45 % solid)
    def grams(shape, fill=0.45):
        return (shape.val() if hasattr(shape, 'val') else shape).Volume() / 1000 * 1.24 * fill
    masses = {'yoke': grams(yoke), 'forearm': grams(forearm, .6), 'pincer': grams(pincer, .8),
              'shell': grams(shell, .3), 'eyes': 2 * grams(eye, .8), 'servo': 14.0}
    print('estimated masses (g):', {k: round(v, 1) for k, v in masses.items()})

    # ---------------- URDF
    write_urdf(masses, elbow_h, pivot_h, fa_body, pc_body)


def inertial(mass_g, com_m, size_m):
    m = mass_g / 1000
    ix = m * (size_m[1] ** 2 + size_m[2] ** 2) / 12
    iy = m * (size_m[0] ** 2 + size_m[2] ** 2) / 12
    iz = m * (size_m[0] ** 2 + size_m[1] ** 2) / 12
    c = ' '.join(f'{v:.5f}' for v in com_m)
    return (f'<inertial><origin xyz="{c}" rpy="0 0 0"/><mass value="{m:.4f}"/>'
            f'<inertia ixx="{ix:.3e}" iyy="{iy:.3e}" izz="{iz:.3e}" ixy="0" iyz="0" ixz="0"/></inertial>')


def collision_box(lo_body, hi_body):
    """Axis-aligned body-frame box -> URDF collision in the head-link frame."""
    c = head_from_body((np.array(lo_body) + np.array(hi_body)) / 2) / 1000
    s = np.abs(np.array(hi_body) - np.array(lo_body))
    s = np.array([s[1], s[0], s[2]]) / 1000           # body x/y swap in the head frame
    return (f'<collision><origin xyz="{c[0]:.5f} {c[1]:.5f} {c[2]:.5f}" rpy="0 0 0"/>'
            f'<geometry><box size="{s[0]:.4f} {s[1]:.4f} {s[2]:.4f}"/></geometry></collision>')


def write_urdf(masses, elbow_h, pivot_h, fa_body, pc_body):
    xml = URDF_IN.read_text()
    # knee limits widened to the firmware's (crab front knees bend past 125 deg)
    xml = xml.replace('<limit lower="-1.39626" upper="2.18166"', '<limit lower="-1.39626" upper="3.49066"')
    xml = xml.replace('<limit lower="-2.18166" upper="1.39626"', '<limit lower="-3.49066" upper="1.39626"')
    # head-link: drop the dog head and jaw, keep the head servo body, add the yoke
    head_start = xml.index('<link name="head-link">')
    head_end = xml.index('</link>', head_start) + len('</link>')
    head = xml[head_start:head_end]
    head = re.sub(r'\s*<visual>\s*<origin[^>]*/>\s*<geometry><mesh filename="head/(head__1|jaw_1)\.stl"[^>]*/></geometry>\s*</visual>', '', head)
    head = re.sub(r'\s*<collision>.*?</collision>', '', head, flags=re.S)
    yellow = '<material name="crab-yellow"><color rgba="0.96 0.72 0.05 1"/></material>'
    black = '<material name="crab-black"><color rgba="0.12 0.12 0.13 1"/></material>'
    yoke_c = head_from_body([-40, 62, 8]) / 1000
    add = (f'\n      <visual><origin xyz="0 0 0" rpy="0 0 0"/><geometry><mesh filename="crab/neck_yoke.stl" scale="1 1 1"/></geometry>{yellow}</visual>'
           f'\n      <visual><origin xyz="0 0 0" rpy="0 0 0"/><geometry><mesh filename="crab/elbow_servo.stl" scale="1 1 1"/></geometry>{black}</visual>'
           '\n      ' + collision_box([-8, 52, 14], [8, 70, 36]) +        # head servo cradle
           '\n      ' + collision_box([-62, 66, 10], [-8, 79, 22]) +    # bar
           '\n      ' + collision_box([P.ELBOW[0] - 1, P.ELBOW[1] - 12.9, -10.6], [P.ELBOW[0] + 24.5, P.ELBOW[1] + 28.4, 6.6]) + '\n    ')
    head = re.sub(r'<inertial>.*?</inertial>', inertial(masses['yoke'] + 2 * masses['servo'],   # head + elbow servo
                                                        yoke_c, [0.05, 0.05, 0.03]), head, flags=re.S)
    head = head.replace('</link>', add + '</link>')
    xml = xml[:head_start] + head + xml[head_end:]
    xml = xml.replace('rpy="0.326408 -0.099777 0.588807"/>\n        <geometry><mesh filename="head/servo_neck__1.stl"',
                      'rpy="0.326408 -0.099777 0.588807"/>\n        <geometry><mesh filename="head/servo_neck__1.stl"')

    e = elbow_h / 1000
    pv = (pivot_h - elbow_h) / 1000
    fa_com = (fa_body.center_mass - P.ELBOW) if fa_body.is_volume else np.array([0, -30, 0])
    fa_com_h = np.array([fa_com[1], -fa_com[0], fa_com[2]]) / 1000
    pc_com = np.array([0, 0, 0])
    links = f'''
    <!-- Crab claw arm. neck-joint (servo 0) now swings the arm; claw-elbow-joint is OpenCat servo 1 (head tilt channel).
         Positive elbow raises the claw. claw-pincer-joint is the moving jaw: 0 closed, negative opens (no servo yet). -->
    <link name="claw-forearm-link">
      {inertial(masses['forearm'], fa_com_h, [0.08, 0.012, 0.02])}
      <visual><origin xyz="0 0 0" rpy="0 0 0"/><geometry><mesh filename="crab/forearm_claw.stl" scale="1 1 1"/></geometry>{yellow}</visual>
      <collision><origin xyz="{fa_com_h[0]:.5f} {fa_com_h[1]:.5f} {fa_com_h[2]:.5f}" rpy="0 0 0"/><geometry><box size="0.085 0.010 0.024"/></geometry></collision>
    </link>
    <joint name="claw-elbow-joint" type="revolute">
      <origin xyz="{e[0]:.5f} {e[1]:.5f} {e[2]:.5f}" rpy="0 0 0"/>
      <parent link="head-link"/>
      <child link="claw-forearm-link"/>
      <axis xyz="0 1 0"/>
      <limit lower="-2.35619" upper="2.35619" effort="1.0" velocity="1.5708"/>
    </joint>
    <link name="claw-pincer-link">
      {inertial(masses['pincer'], [0.008, 0.0, -0.008], [0.03, 0.004, 0.02])}
      <visual><origin xyz="0 0 0" rpy="0 0 0"/><geometry><mesh filename="crab/pincer.stl" scale="1 1 1"/></geometry>{yellow}</visual>
    </link>
    <joint name="claw-pincer-joint" type="revolute">
      <origin xyz="{pv[0]:.5f} {pv[1]:.5f} {pv[2]:.5f}" rpy="0 0 0"/>
      <parent link="claw-forearm-link"/>
      <child link="claw-pincer-link"/>
      <axis xyz="0 1 0"/>
      <limit lower="-{math.radians(P.OPEN_DEG):.5f}" upper="0" effort="0.2" velocity="3.0"/>
    </joint>
    <!-- Crab shell: slips over the black back cover. -->
    <link name="crab-shell-link">
      {inertial(masses['shell'] + masses['eyes'], [0, -0.012, 0.012], [0.088, 0.1, 0.02])}
      <visual><origin xyz="0 0 0" rpy="0 0 0"/><geometry><mesh filename="crab/crab_shell.stl" scale="1 1 1"/></geometry>{yellow}</visual>
      <visual><origin xyz="0 0 0" rpy="0 0 0"/><geometry><mesh filename="crab/crab_eyes.stl" scale="1 1 1"/></geometry>{black}</visual>
    </link>
    <joint name="crab-shell-joint" type="fixed">
      <origin xyz="0 0 0" rpy="0 0 0"/>
      <parent link="cover-link"/>
      <child link="crab-shell-link"/>
    </joint>
'''
    xml = xml.replace('\n  </robot>', links + '\n  </robot>')
    URDF_OUT.write_text(xml)


if __name__ == '__main__':
    main()
