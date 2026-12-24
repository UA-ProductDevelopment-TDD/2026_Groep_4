"""Milan 21 Dec: the crab arm MOVING in the simulator, like on the robot (firmware CRAB_ARM, src/crabArm.h).

Same parts, masses and CAD positions as build_arm_model_20dec.py (the 77 g arm taped in its rest pose), but with three
real joints at the CAD axes (hardware/Crab parts/ARM/blender_v4/parts/parts.json, the CAD is in rest pose: shoulder 0,
elbow 0 = claw level pointing to the dog's tail, claw closed):
  arm-shoulder-joint  servo 0  shoulder axis (along the dog's y), + = arm up (over the crab)       firmware ys
  arm-elbow-joint     servo 1  elbow axis, -90 = claw pointing straight down (grab)               firmware ye
  arm-finger-joint    servo 2  moving finger about its pivot, + = open (0 = closed)                 firmware yc
Joint angles are the firmware's arm angles (Uno convention), so a y command moves the robot and the simulator alike.
The finger opens 0.8 deg per claw servo degree (pinion 12 : finger 15) and stops at 55 deg open (CAD).
Bittle's neck-joint is fixed here (the old head servo is the shoulder servo, its weight stays in head-link, 22 g).

Writes NEW model files only:
  robot-models/bittle/bittle_noclaw_arm_feet3d4.urdf, crab_preview_noclaw_arm_feet3d4.urdf
Run (no pybullet needed):  python scripts/build_arm_model_21dec.py
"""
import re
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import build_arm_model_20dec as b20   # noqa: E402

MODELS = b20.MODELS
SHOULDER_LIMIT = (-90, 80)     # firmware ARM_MIN / ARM_MAX (deg)
ELBOW_LIMIT = (-120, 120)
FINGER_OPEN_MAX = 55           # CAD finger pivot limit (deg)
MOVING = ('claw__moving_finger', 'claw__sock_moving')


def offset_from_arm77():
    """CAD mm / 1000 + this = base link frame (m): read back from the 20 Dec arm77 model (same numbers it was built with)."""
    xml = (MODELS / 'bittle_noclaw_arm77_feet3d4.urdf').read_text(encoding='utf-8')
    m = re.search(r'<visual><origin xyz="([^"]+)"[^>]*/><geometry><mesh filename="arm77/arm__Plate_A.stl"', xml)
    info = b20.json.loads((b20.CAD / 'parts.json').read_text())
    return np.array([float(v) for v in m.group(1).split()]) - np.array(info['world_mm']['arm__Plate_A'])[:3, 3] / 1000


def inertial(ps, origin):
    m = sum(q['g'] for q in ps) / 1000
    com = sum(q['g'] * q['com_mm'] for q in ps) / sum(q['g'] for q in ps) / 1000
    I = np.zeros((3, 3))
    for q in ps:
        mq, r, s = q['g'] / 1000, q['com_mm'] / 1000 - com, q['size_mm'] / 1000
        I += mq * (r @ r * np.eye(3) - np.outer(r, r))
        I += np.diag([mq / 12 * (s[1] ** 2 + s[2] ** 2), mq / 12 * (s[0] ** 2 + s[2] ** 2), mq / 12 * (s[0] ** 2 + s[1] ** 2)])
    return (f'<inertial><origin xyz="{b20.fmt(com - origin)}" rpy="0 0 0"/><mass value="{m:.4f}"/>'
            f'<inertia ixx="{I[0,0]:.3e}" ixy="{I[0,1]:.3e}" ixz="{I[0,2]:.3e}" iyy="{I[1,1]:.3e}" iyz="{I[1,2]:.3e}" izz="{I[2,2]:.3e}"/></inertial>')


def visuals(ps, off, origin, color):
    return '\n'.join(f'      <visual><origin xyz="{b20.fmt(q["M"][:3, 3] / 1000 + off - origin)}" rpy="{b20.fmt(b20.rpy(q["M"][:3, :3]))}"/>'
                     f'<geometry><mesh filename="arm77/{n}.stl" scale="0.001 0.001 0.001"/></geometry>'
                     f'<material name="{color[0]}"><color rgba="{color[1]}"/></material></visual>' for n, q in ps)


def arm_xml(parts, off, elbow_shift=(0., 0., 0.)):
    axes = b20.json.loads((b20.CAD / 'parts.json').read_text())['axes_mm']
    s0, s1 = (np.array(v) for v in axes['shoulder'])
    e0, e1 = (np.array(v) + np.array(elbow_shift) for v in axes['elbow'])   # elbow_shift (mm): long plate A moves the elbow
    us, ue = (s1 - s0) / np.linalg.norm(s1 - s0), (e1 - e0) / np.linalg.norm(e1 - e0)
    # Firmware signs, checked on the CAD: arm points to -x, so + about us lifts it; claw points to -y, so -90 about ue
    # turns it straight down. The moving finger closes toward the fixed one turning + about ue, so it opens about -ue.
    assert np.cross(us, [-1, 0, 0])[2] > .9 and np.cross(ue, [0, -1, 0])[2] > .9
    P_s = s0 / 1000 + off
    P_e = e0 / 1000 + off
    cap = parts['claw__pivot_cap']
    pivot_cad = cap['com_mm']   # the finger pivot runs through the pivot cap's centre, parallel to the elbow axis
    P_f = pivot_cad / 1000 + off
    plates = [(n, q) for n, q in parts.items() if q['group'] == 'plates']
    claw = [(n, q) for n, q in parts.items() if q['group'] == 'claw' and n not in MOVING]
    finger = [(n, q) for n, q in parts.items() if n in MOVING]
    grey, dark = ('arm-grey', '0.55 0.6 0.65 1'), ('claw-dark', '0.35 0.38 0.42 1')
    rad = np.radians
    return f'''
    <!-- Crab claw arm, MOVING (Milan 21 Dec, scripts/build_arm_model_21dec.py): the arm CAD on three joints, angles as in
         the firmware (CRAB_ARM, y commands). Masses as measured 20 Dec (plates+elbow servo 27 g, claw 28 g). -->
    <link name="arm-plates-link">
    <!-- upper arm: plates A+B with the elbow servo -->
      {inertial([q for _, q in plates], P_s)}
{visuals(plates, off, P_s, grey)}
    </link>
    <joint name="arm-shoulder-joint" type="revolute">
      <origin xyz="{b20.fmt(P_s)}" rpy="0 0 0"/><parent link="base-frame-link"/><child link="arm-plates-link"/>
      <axis xyz="{b20.fmt(us)}"/><limit lower="{rad(SHOULDER_LIMIT[0]):.5f}" upper="{rad(SHOULDER_LIMIT[1]):.5f}" effort="0.6" velocity="6.0"/>
    </joint>
    <link name="arm-claw-link">
    <!-- claw frame, claw servo, pinion, fixed finger -->
      {inertial([q for _, q in claw], P_e)}
{visuals(claw, off, P_e, grey)}
    </link>
    <joint name="arm-elbow-joint" type="revolute">
      <origin xyz="{b20.fmt(P_e - P_s)}" rpy="0 0 0"/><parent link="arm-plates-link"/><child link="arm-claw-link"/>
      <axis xyz="{b20.fmt(ue)}"/><limit lower="{rad(ELBOW_LIMIT[0]):.5f}" upper="{rad(ELBOW_LIMIT[1]):.5f}" effort="0.4" velocity="6.0"/>
    </joint>
    <link name="arm-finger-link">
    <!-- moving finger with its sock -->
      {inertial([q for _, q in finger], P_f)}
{visuals(finger, off, P_f, dark)}
    </link>
    <joint name="arm-finger-joint" type="revolute">
      <origin xyz="{b20.fmt(P_f - P_e)}" rpy="0 0 0"/><parent link="arm-claw-link"/><child link="arm-finger-link"/>
      <axis xyz="{b20.fmt(-ue)}"/><limit lower="0" upper="{rad(FINGER_OPEN_MAX):.5f}" effort="0.2" velocity="6.0"/>
    </joint>
'''


def main():
    parts = b20.part_data()
    off = offset_from_arm77()
    for prefix in ('bittle_', 'crab_preview_'):
        src = (MODELS / f'{prefix}noclaw_shoulder22_feet3d4.urdf').read_text(encoding='utf-8')
        # Bittle's neck joint is not a joint any more: the old head servo is the arm's shoulder servo
        src, n = re.subn(r'<joint name="neck-joint" type="revolute">', '<joint name="neck-joint" type="fixed">', src)
        assert n == 1
        # the massless placeholder elbow/pincer of the old claw model go: the real joints replace them
        src, n = re.subn(r'\s*<link name="claw-forearm-link">.*?</joint>\s*<link name="claw-pincer-link">.*?</joint>', '\n', src, flags=re.S)
        assert n == 1, 'placeholder claw joints not found'
        src = re.sub(r'\s*<!-- Crab claw arm\. neck-joint.*?-->', '', src, count=1, flags=re.S)
        out = src.replace('</robot>', arm_xml(parts, off) + '</robot>')
        (MODELS / f'{prefix}noclaw_arm_feet3d4.urdf').write_text(out, encoding='utf-8')
    print('offset (m)', np.round(off, 5))


if __name__ == '__main__':
    main()
