import os
"""Per leg, from the frames sent to the robot: knee fold, how high the foot comes up, how close under the hip it comes
in the air, how far out it reaches; and the lift order."""
import sys
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import numpy as np
import lb_cycles as L
import order as O

C = L.C


def report(name, rows):
    n = len(rows)
    print(f'== {name}: order {O.seq(rows)[0]}  ({O.seq(rows)[1]})')
    for li, leg in enumerate(C.LEGS):
        P = np.array([L.fk(f[li], f[4 + li]) for f in rows]) * 100
        z = P[:, 1]; y = P[:, 0]
        st, ln = L.air_window(rows, li)
        air = [(st + i) % n for i in range(ln)]
        ground = [t for t in range(n) if t not in air]
        kn = np.array([abs(f[4 + li]) for f in rows])
        print(f'  {leg}: knee fold up to {kn.max():.0f} deg (on the ground {kn[ground].min():.0f}-{kn[ground].max():.0f}), foot up {z.max() - np.percentile(z[ground], 50):.1f} cm, '
              f'in the air closest to the hip {np.abs(y[air]).min():.1f} cm, furthest {np.abs(y[air]).max():.1f} cm; on the ground {np.abs(y[ground]).min():.1f}-{np.abs(y[ground]).max():.1f} cm from the hip')


if __name__ == '__main__':
    r = C.load_results()
    rd = lambda e: [[int(v) for v in (f.split() if isinstance(f, str) else f)] for f in e['frames']]
    report('walk right (wkF)', rd(r['gaits']['wkF']))
    report('walk left v2 (now)', rd(r['gaits']['bk']))
    report('mirror walk', rd(r['walks']['try: walk left = exact mirror of walk right']['bk']))
