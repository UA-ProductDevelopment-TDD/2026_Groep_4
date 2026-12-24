"""Milan 21 Dec: the arm as weight (77 g, taped in rest pose) with the OLD V3 plates: plate A 10 mm longer, plate B straight.
Milan measured about 70 mm from the shoulder pivot to the end of the mounted plate A: V3 (hardware/Crab parts/ARM/V3) ends
65.5 - 73 mm out (slanted), the latest design in the simulator 55.6 - 63 mm. Same measured masses as build_arm_model_20dec.py.
The elbow servo and the claw move with plate B's servo pad. Writes NEW files only:
  robot-models/bittle/{bittle_,crab_preview_}noclaw_arm77long_feet3d4.urdf, arm77/V3_plate_A.stl, arm77/V3_plate_B.stl
"""
import shutil
import sys
from pathlib import Path
import numpy as np
sys.path.insert(0, str(Path(__file__).resolve().parent))
import build_arm_model_20dec as b   # noqa: E402

V3 = b.CAD.parents[1] / 'V3'


def pad(path):
    """Corners of plate B's servo cut-out end (lowest y): where the elbow servo sits."""
    w = b.tris(path).reshape(-1, 3)
    e = w[w[:, 1] < w[:, 1].min() + .3]
    return e.min(0), e.max(0)


def long_parts():
    parts = b.part_data()
    (lo0, hi0), (lo1, hi1) = pad(b.CAD / 'arm__Plate_B.stl'), pad(V3 / 'arm_plate_B.stl')
    shift = ((lo1 + hi1) - (lo0 + hi0)) / 2
    print('servo pad size sim / V3', np.round(hi0 - lo0, 2), np.round(hi1 - lo1, 2), '-> elbow + claw shift (mm)', np.round(shift, 2))
    assert np.abs((hi0 - lo0) - (hi1 - lo1)).max() < .5, 'the servo pads differ: shift not reliable'
    for name, q in list(parts.items()):
        if name in ('arm__Plate_A', 'arm__Plate_B'):
            new = 'V3_plate_' + name[-1]
            w = b.tris(V3 / f'arm_plate_{name[-1]}.stl') @ q['M'][:3, :3].T + q['M'][:3, 3]
            v = np.einsum('ij,ij->i', w[:, 0], np.cross(w[:, 1], w[:, 2])) / 6
            q.update(vol_cm3=abs(v.sum()) / 1000, com_mm=(w.mean(1) * 3 / 4 * v[:, None]).sum(0) / v.sum(),
                     size_mm=w.reshape(-1, 3).max(0) - w.reshape(-1, 3).min(0))
            parts[new] = parts.pop(name)
        else:
            M = q['M'].copy(); M[:3, 3] += shift
            q.update(M=M, com_mm=q['com_mm'] + shift)
    ps = [q for q in parts.values() if q['group'] == 'plates']       # printed parts share 27 g minus the servo by volume
    servo = sum(q['g'] for q in ps if q['servo']); vol = sum(q['vol_cm3'] for q in ps if not q['servo'])
    for q in ps:
        if not q['servo']:
            q['g'] = (b.PLATES_G - servo) * q['vol_cm3'] / vol
    return parts


def main():
    old, new, off = b.part_data(), long_parts(), b.body_offset()
    for x in 'AB':
        shutil.copyfile(V3 / f'arm_plate_{x}.stl', b.MESH_DIR / f'V3_plate_{x}.stl')
    for prefix in ('bittle_', 'crab_preview_'):
        s22 = (b.MODELS / f'{prefix}noclaw_shoulder22_feet3d4.urdf').read_text(encoding='utf-8')
        out = b.MODELS / f'{prefix}noclaw_arm77long_feet3d4.urdf'
        out.write_text(s22.replace('</robot>', b.arm_xml(new, off) + '</robot>'), encoding='utf-8')
    for label, parts in (('sim until now', old), ('V3 long plates', new)):
        c = {g: b.group_inertial(parts, g)[:2] for g in ('plates', 'claw')}
        both = sum(m * r for m, r in c.values()) / sum(m for m, _ in c.values()) * 1000
        print(f'{label:15s} plates {np.round(c["plates"][1]*1000,1)}  claw {np.round(c["claw"][1]*1000,1)}  55 g together {np.round(both,1)}'
              f'  pull on the whole robot {np.round(both*55/351.5,1)} mm  sideways torque {55*abs(both[0])/1000:.2f} g*m')


if __name__ == '__main__':
    main()