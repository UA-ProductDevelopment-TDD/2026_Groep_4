import os
import json, sys
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import numpy as np
import lb_cycles as L
C = L.C
b = json.load(open(r'balance.json'))
for k, v in b.items():
    if 'walk right' in k or 'v2' in k:
        print(k, '| v', round(v['v'], 1), '| margin per leg up', {l: round(x) for l, x in v['per'].items()}, '| overall', round(v['p10']))
res = C.load_results()
rd = lambda e: [[int(x) for x in (f.split() if isinstance(f, str) else f)] for f in e['frames']]
for nm, rows in (('walk right', rd(res['gaits']['wkF'])), ('walk left v2', rd(res['walks']['try: walk left, swing and stamp v2']['bk']))):
    a = np.array(rows, float)
    print(f'\n{nm}: Studio angles (knee sign flipped), mean on the ground / at rest-stance median')
    for li, leg in enumerate(C.LEGS):
        st, ln = L.air_window(rows, li)
        gnd = [t for t in range(len(rows)) if (t - st) % len(rows) >= ln]
        sh, kn = a[gnd, li], -a[gnd, 4 + li]
        y, z = zip(*[L.fk(a[t, li], a[t, 4 + li]) for t in gnd])
        print(f'  {leg}: shoulder {sh.mean():+.0f} ({sh.min():+.0f}..{sh.max():+.0f}), knee {kn.mean():+.0f} ({kn.min():+.0f}..{kn.max():+.0f}),'
              f' foot height under hip {-100*np.mean(z):.1f} cm, foot out {100*np.mean(np.abs(y)):.1f} cm')
