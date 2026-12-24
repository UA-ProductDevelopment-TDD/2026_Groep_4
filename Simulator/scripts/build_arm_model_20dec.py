"""Milan 20 Dec: the crab arm as WEIGHT in the simulator (servos unpowered, taped in the rest pose), from the arm CAD.

Measured (Milan, 20 Dec): shoulder servo + printed mount 22 g, plates A+B with the elbow servo 27 g, claw with its
servo 28 g (77 g in all). Positions: the arm CAD in rest pose (hardware/Crab parts/ARM/blender_v4/parts: the Fusion
exports with their world matrices; Fusion body frame mm = the simulator body frame measured from the middle of the
four leg shoulder axes: x toward the dog's right, y toward the head, z up). Inside each group the mass is spread over
its parts: servos at 1.7 g/cm3, the printed parts share the rest by volume.

Writes NEW model files only (the models in use are not touched):
  robot-models/bittle/bittle_noclaw_shoulder22_feet3d4.urdf   shoulder servo + mount 22 g (the robot as tested today)
  robot-models/bittle/bittle_noclaw_arm77_feet3d4.urdf        the whole arm, 77 g, drawn with the CAD meshes
  robot-models/bittle/crab_preview_noclaw_*_feet3d4.urdf       the same for the 3D preview crabs
  robot-models/bittle/arm77/*.stl                              the arm meshes
Run:  $env:PYTHONPATH="$env:TEMP\\crabstub"; .venv\\Scripts\\python.exe scripts\\build_arm_model_20dec.py
"""
import json
import math
import re
import shutil
import struct
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'app'))
CAD = ROOT.parent / 'hardware' / 'Crab parts' / 'ARM' / 'blender_v4' / 'parts'
MODELS = ROOT / 'robot-models' / 'bittle'
MESH_DIR = MODELS / 'arm77'

SHOULDER_G, PLATES_G, CLAW_G = 22.0, 27.0, 28.0
SERVO_DENSITY = 1.7            # g/cm3
OLD_HEAD_G = 10.0              # what the no-arm model has at the head end (Bittle's neck servo)


def tris(path):
    b = path.read_bytes()
    n = struct.unpack('<I', b[80:84])[0]
    a = np.frombuffer(b[84:84 + 50 * n], dtype=np.dtype([('n', '<3f4'), ('v', '<9f4'), ('a', '<u2')]))
    return a['v'].reshape(-1, 3, 3).astype(float)


def part_data():
    info = json.loads((CAD / 'parts.json').read_text())
    parts = {}
    for name, grp in info['parts'].items():
        if grp == 'body':
            continue
        M = np.array(info['world_mm'][name])
        w = tris(CAD / (name + '.stl')) @ M[:3, :3].T + M[:3, 3]
        v0, v1, v2 = w[:, 0], w[:, 1], w[:, 2]
        vol = np.einsum('ij,ij->i', v0, np.cross(v1, v2)) / 6
        V = vol.sum()
        cen = ((v0 + v1 + v2) / 4 * vol[:, None]).sum(0) / V
        pts = w.reshape(-1, 3)
        parts[name] = {'group': 'plates' if grp == 'arm' else 'claw', 'servo': 'Open_CASCADE' in name,
                       'vol_cm3': abs(V) / 1000, 'com_mm': cen, 'size_mm': pts.max(0) - pts.min(0), 'M': M}
    for grp, total in (('plates', PLATES_G), ('claw', CLAW_G)):
        ps = [q for q in parts.values() if q['group'] == grp]
        servo_g = sum(SERVO_DENSITY * q['vol_cm3'] for q in ps if q['servo'])
        printed = sum(q['vol_cm3'] for q in ps if not q['servo'])
        for q in ps:
            q['g'] = SERVO_DENSITY * q['vol_cm3'] if q['servo'] else (total - servo_g) * q['vol_cm3'] / printed
    return parts


def group_inertial(parts, grp):
    ps = [q for q in parts.values() if q['group'] == grp]
    m = sum(q['g'] for q in ps) / 1000
    com = sum(q['g'] * q['com_mm'] for q in ps) / sum(q['g'] for q in ps) / 1000
    I = np.zeros((3, 3))
    for q in ps:
        mq, r, s = q['g'] / 1000, q['com_mm'] / 1000 - com, q['size_mm'] / 1000
        I += mq * (r @ r * np.eye(3) - np.outer(r, r))
        I += np.diag([mq / 12 * (s[1] ** 2 + s[2] ** 2), mq / 12 * (s[0] ** 2 + s[2] ** 2), mq / 12 * (s[0] ** 2 + s[1] ** 2)])
    return m, com, I


def rpy(R):
    U, _, Vt = np.linalg.svd(R)           # clean up rounding in the CAD matrices
    R = U @ Vt
    return math.atan2(R[2, 1], R[2, 2]), math.asin(max(-1, min(1, -R[2, 0]))), math.atan2(R[1, 0], R[0, 0])


def body_offset():
    """Middle of the four leg shoulder axes in the base link frame (m): CAD point / 1000 + this = base frame."""
    import pybullet as p
    c = p.connect(p.DIRECT)
    rob = p.loadURDF(str(MODELS / 'bittle_noclaw_feet3d4.urdf'), physicsClientId=c)
    bp, bo = p.getBasePositionAndOrientation(rob, physicsClientId=c)
    R = np.array(p.getMatrixFromQuaternion(bo)).reshape(3, 3)
    pts = [np.array(p.getLinkState(rob, j, physicsClientId=c)[4]) for j in range(p.getNumJoints(rob, physicsClientId=c))
           if p.getJointInfo(rob, j, physicsClientId=c)[12].decode().endswith('shoulder-link')]
    li = np.array(p.getDynamicsInfo(rob, -1, physicsClientId=c)[3])
    p.disconnect(c)
    return R.T @ (np.mean(pts, 0) - np.array(bp)) + li


def fmt(v):
    return ' '.join(f'{x:.5f}' for x in v)


def arm_xml(parts, off):
    out = ['\n    <!-- Crab arm as weight (Milan 20 Dec): servos unpowered, taped in the rest pose. Fixed to the body.\n'
           '         Masses measured; positions from the arm CAD (scripts/build_arm_model_20dec.py). -->']
    for grp, title in (('plates', 'plates A+B with the elbow servo, 27 g'), ('claw', 'claw with its servo, 28 g')):
        m, com, I = group_inertial(parts, grp)
        vis = []
        for name, q in parts.items():
            if q['group'] != grp:
                continue
            xyz = q['M'][:3, 3] / 1000 + off
            vis.append(f'      <visual><origin xyz="{fmt(xyz)}" rpy="{fmt(rpy(q["M"][:3, :3]))}"/>'
                       f'<geometry><mesh filename="arm77/{name}.stl" scale="0.001 0.001 0.001"/></geometry>'
                       f'<material name="arm-grey"><color rgba="0.55 0.6 0.65 1"/></material></visual>')
        out.append(f'    <link name="arm-{grp}-link">\n    <!-- {title} -->\n'
                   f'      <inertial><origin xyz="{fmt(com + off)}" rpy="0 0 0"/><mass value="{m:.4f}"/>'
                   f'<inertia ixx="{I[0,0]:.3e}" ixy="{I[0,1]:.3e}" ixz="{I[0,2]:.3e}" iyy="{I[1,1]:.3e}" '
                   f'iyz="{I[1,2]:.3e}" izz="{I[2,2]:.3e}"/></inertial>\n' + '\n'.join(vis) + '\n    </link>\n'
                   f'    <joint name="arm-{grp}-joint" type="fixed"><origin xyz="0 0 0" rpy="0 0 0"/>'
                   f'<parent link="base-frame-link"/><child link="arm-{grp}-link"/></joint>')
    return '\n'.join(out) + '\n'


def head_mass(xml, grams):
    head = re.search(r'<link name="head-link">.*?</link>', xml, re.S)
    block = re.sub(r'<mass value="[0-9.]+"\s*/>',f'<mass value="{grams / 1000:.4f}"/>', head.group(0), count=1)
    block = block.replace('<link name="head-link">', '<link name="head-link">\n    <!-- shoulder servo (the old head servo) + '
                          f'printed shoulder mount: {grams:g} g, measured by Milan 20 Dec -->', 1)
    return xml[:head.start()] + block + xml[head.end():]


def main():
    parts = part_data()
    off = body_offset()
    MESH_DIR.mkdir(exist_ok=True)
    for name in parts:
        shutil.copyfile(CAD / (name + '.stl'), MESH_DIR / (name + '.stl'))
    for prefix in ('bittle_', 'crab_preview_'):
        src = (MODELS / f'{prefix}noclaw_feet3d4.urdf').read_text(encoding='utf-8')
        assert re.search(r'<mass value="0.010"\s*/>', re.search(r'<link name="head-link">.*?</link>', src, re.S).group(0))
        s22 = head_mass(src, SHOULDER_G)
        (MODELS / f'{prefix}noclaw_shoulder22_feet3d4.urdf').write_text(s22, encoding='utf-8')
        a77 = s22.replace('</robot>', arm_xml(parts, off) + '</robot>')
        (MODELS / f'{prefix}noclaw_arm77_feet3d4.urdf').write_text(a77, encoding='utf-8')
    # report
    for grp in ('plates', 'claw'):
        m, com, _ = group_inertial(parts, grp)
        print(f'{grp:6s} {1000*m:5.1f} g at CAD/body mm {np.round(1000*com, 1)} (x+ = dog right, y+ = head, z+ = up)')
        for name, q in parts.items():
            if q['group'] == grp:
                print(f'    {name:46s} {q["g"]:5.1f} g at {np.round(q["com_mm"], 1)}')
    print('body offset (shoulder-axes middle in base frame, mm)', np.round(1000 * off, 1))


if __name__ == '__main__':
    main()
