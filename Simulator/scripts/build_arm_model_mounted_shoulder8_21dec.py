"""Milan 21 Dec: the arm as mounted (arm77longA) with the upper arm 8 degrees up, for the long training's shoulder setting.
The two arm links turn about the shoulder axis; masses and shapes stay. Writes NEW files only:
  robot-models/bittle/{bittle_,crab_preview_}noclaw_arm77longA8_feet3d4.urdf"""
import math
import re
import sys
from pathlib import Path
import numpy as np
sys.path.insert(0, str(Path(__file__).resolve().parent))
import build_arm_model_20dec as b   # noqa: E402

ANGLE = 8.


def main():
    P = np.array(b.json.loads((b.CAD / 'parts.json').read_text())['axes_mm']['shoulder'][0]) / 1000 + b.body_offset()
    a = math.radians(ANGLE)
    R = np.array([[math.cos(a), 0, math.sin(a)], [0, 1, 0], [-math.sin(a), 0, math.cos(a)]])   # -x (the arm) goes up
    xyz = P - R @ P
    for prefix in ('bittle_', 'crab_preview_'):
        t = (b.MODELS / f'{prefix}noclaw_arm77longA_feet3d4.urdf').read_text(encoding='utf-8')
        for grp in ('plates', 'claw'):
            t, n = re.subn(rf'(<joint name="arm-{grp}-joint" type="fixed"><origin )xyz="0 0 0" rpy="0 0 0"/>',
                           rf'\g<1>xyz="{b.fmt(xyz)}" rpy="0 {a:.6f} 0"/>', t)
            assert n == 1, grp
        (b.MODELS / f'{prefix}noclaw_arm77longA8_feet3d4.urdf').write_text(t, encoding='utf-8')
    print('written, shoulder', ANGLE, 'deg; pivot', np.round(1000 * P, 1))


if __name__ == '__main__':
    main()
