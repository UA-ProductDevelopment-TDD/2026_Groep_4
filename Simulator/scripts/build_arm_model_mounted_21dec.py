"""Milan 21 Dec: the arm as mounted on the robot: LONG plate A (V3, 70 mm from the pivot) + CRANKED plate B (latest design).
Plate B, the elbow servo and the claw move outward with the end of plate A. Masses as measured (27 + 28 g, shoulder 22 g).
Writes NEW files only: robot-models/bittle/{bittle_,crab_preview_}noclaw_arm77longA_feet3d4.urdf
"""
import sys
from pathlib import Path
import numpy as np
sys.path.insert(0, str(Path(__file__).resolve().parent))
import build_arm_model_20dec as b        # noqa: E402
import build_arm_model_long_21dec as v3  # noqa: E402


def end_x(path):
    return b.tris(path).reshape(-1, 3)[:, 0].min()


def parts_mounted():
    parts, long = b.part_data(), v3.long_parts()
    shift = np.array([end_x(v3.V3 / 'arm_plate_A.stl') - end_x(b.CAD / 'arm__Plate_A.stl'), 0., 0.])
    print('plate A end, so plate B + elbow + claw shift (mm)', np.round(shift, 2))
    for name, q in parts.items():
        if name != 'arm__Plate_A':
            M = q['M'].copy(); M[:3, 3] += shift
            q.update(M=M, com_mm=q['com_mm'] + shift)
    del parts['arm__Plate_A']
    parts['V3_plate_A'] = long['V3_plate_A']
    ps = [q for q in parts.values() if q['group'] == 'plates']
    servo = sum(q['g'] for q in ps if q['servo']); vol = sum(q['vol_cm3'] for q in ps if not q['servo'])
    for q in ps:
        if not q['servo']:
            q['g'] = (b.PLATES_G - servo) * q['vol_cm3'] / vol
    return parts, shift


def main():
    new, shift = parts_mounted()
    off = b.body_offset()
    for prefix in ('bittle_', 'crab_preview_'):
        s22 = (b.MODELS / f'{prefix}noclaw_shoulder22_feet3d4.urdf').read_text(encoding='utf-8')
        (b.MODELS / f'{prefix}noclaw_arm77longA_feet3d4.urdf').write_text(s22.replace('</robot>', b.arm_xml(new, off) + '</robot>'), encoding='utf-8')
    e = np.array([-60.29, 6.39]) + shift[[0, 2]]
    print('shaft to shaft (mm)', round(float(np.hypot(e[0], e[1] - 22.93)), 1))
    for label, parts in (('latest design', b.part_data()), ('MOUNTED', new), ('both V3', v3.long_parts())):
        c = [b.group_inertial(parts, g)[:2] for g in ('plates', 'claw')]
        both = sum(m * r for m, r in c) / sum(m for m, _ in c) * 1000
        print(f'{label:14s} 55 g at {np.round(both, 1)} mm, whole robot {np.round(both * 55 / 351.5, 1)}, sideways pull {55 * abs(both[0]) / 1000:.2f} g*m')


if __name__ == '__main__':
    main()