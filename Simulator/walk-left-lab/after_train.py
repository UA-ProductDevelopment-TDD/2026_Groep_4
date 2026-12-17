import os
import sys
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
sys.argv += ['--level', '--flat']
import numpy as np
import balance_walk as BW
import lb_cycles as L
C = BW.C
res = C.load_results()
rd = lambda e: [[int(v) for v in (f.split() if isinstance(f, str) else f)] for f in e['frames']]
bk = res['gaits']['bk']
print('active bk:', bk.get('learned', '')[:120], '| rules', bk.get('rules', '')[-60:])
print('kept walks with "balance training" or earlier bk:', [w for w in res['walks'] if 'bk' in res['walks'][w]][-5:])
for nm, rows in (('trained (balance x4, +30 g)', rd(bk)), ('true mirror', rd(res['walks']['try: walk left, true mirror']['bk']))):
    for cond in ('flat loose', ):
        m, per, p10, r0, r1, p0, p1 = BW.measure(rows)
        print(f'{nm}: {100*m["v_fwd"]:+.1f} cm/s | margin per lift (mm, worst 10%): ' + ', '.join(f'{l} {v:+.0f}' for l, v in per.items())
              + f' | overall {p10:+.0f} | roll {r0:+.0f}..{r1:+.0f}, pitch {p0:+.0f}..{p1:+.0f} | out/drag {L.legs_line(m)} | limits {len(L.check_limits(rows))}')
a = np.array(rd(bk), float)
for li, leg in enumerate(C.LEGS):
    yz = np.array([L.fk(a[t, li], a[t, 4 + li]) for t in range(len(a))]) * 100
    print(f'  {leg}: shoulder {a[:, li].min():+.0f}..{a[:, li].max():+.0f}, knee (Studio) {-a[:, 4+li].max():+.0f}..{-a[:, 4+li].min():+.0f}, foot up {yz[:,1].max()-yz[:,1].min():.1f} cm, out {np.abs(yz[:,0]).min():.1f}..{np.abs(yz[:,0]).max():.1f} cm')
