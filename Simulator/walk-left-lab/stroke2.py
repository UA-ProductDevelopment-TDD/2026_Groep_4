import os
import sys, json
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import stroke as S
import numpy as np
S.SGN = 1
tr = json.load(open(r'stroke_traces.json'))
for nm, t in tr.items():
    a = S.analyse(S.walks[nm], t)
    n = a['n']
    print(f"== {nm}  order {a['order']}")
    for leg in S.LEGS:
        g = a['legs'][leg]; cv = g['curve']
        fy = np.array([c[2] for c in cv]); fz = np.array([c[3] for c in cv])
        td, lo = g['touchdown'], g['liftoff']
        air = [(lo + i) % n for i in range((td - lo) % n)]
        ov = fy[air].max() - fy[td]
        land = fy[td] - fy[air[-4]]
        landz = fz[td] - fz[air[-4]]
        st5 = fy[(td + 5) % n] - fy[td]
        print(f"  {leg}: foot {g['foot_ahead_hip_td']:+.1f} -> {g['foot_ahead_hip_lo']:+.1f} cm ahead of hip (stroke {g['stroke_cm']:+.1f}), "
              f"rake {g['rake_td']:+.0f}/{g['rake_mid']:+.0f}/{g['rake_lo']:+.0f}, shoulder share {g['stance_from_shoulder']:.2f} | "
              f"air: top {g['air_height']:.1f}, out past landing {ov:+.1f}, last 4 air fr {land:+.1f} along {landz:+.1f} up/down, "
              f"first 5 ground fr {st5:+.1f}, fwd while low {g['fwd_while_below_2_5']:.1f}, world foot {g['foot_world_min']:+.2f}..{g['foot_world_max']:+.2f}")
