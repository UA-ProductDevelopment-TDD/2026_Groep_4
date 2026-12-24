"""Milan 21 Dec 12:14: Crab Studio's MOVING arm (arm_model 'arm') as mounted on his robot: LONG plate A (V3, measured
79 mm overall) + CRANKED plate B. Same geometry and masses as the walk training's 'arm77longA'
(scripts/build_arm_model_mounted_21dec.py): plate B, the elbow servo and the claw move out with the end of plate A,
and here the elbow and finger joints move with them. Overwrites robot-models/bittle/{bittle_,crab_preview_}noclaw_arm_feet3d4.urdf
(the short-plate version is kept as *_noclaw_arm_shortA_feet3d4.urdf.bak).
"""
import re
import shutil
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import build_arm_model_21dec as m21          # noqa: E402
import build_arm_model_mounted_21dec as mnt  # noqa: E402

MODELS = m21.MODELS


def main():
    parts, shift = mnt.parts_mounted()
    off = m21.offset_from_arm77()
    for prefix in ('bittle_', 'crab_preview_'):
        dst = MODELS / f'{prefix}noclaw_arm_feet3d4.urdf'
        bak = MODELS / f'{prefix}noclaw_arm_shortA_feet3d4.urdf.bak'
        if dst.exists() and not bak.exists():
            shutil.copy2(dst, bak)
        src = (MODELS / f'{prefix}noclaw_shoulder22_feet3d4.urdf').read_text(encoding='utf-8')
        src, n = re.subn(r'<joint name="neck-joint" type="revolute">', '<joint name="neck-joint" type="fixed">', src)
        assert n == 1
        src, n = re.subn(r'\s*<link name="claw-forearm-link">.*?</joint>\s*<link name="claw-pincer-link">.*?</joint>', '\n', src, flags=re.S)
        assert n == 1, 'placeholder claw joints not found'
        src = re.sub(r'\s*<!-- Crab claw arm\. neck-joint.*?-->', '', src, count=1, flags=re.S)
        xml = m21.arm_xml(parts, off, elbow_shift=shift).replace('<mesh filename="arm77/arm__Plate_A.stl"', '<mesh filename="arm77/arm__Plate_A.stl"')
        dst.write_text(src.replace('</robot>', xml + '</robot>'), encoding='utf-8')
    print('elbow + claw shifted (mm)', np.round(shift, 2))


if __name__ == '__main__':
    main()
