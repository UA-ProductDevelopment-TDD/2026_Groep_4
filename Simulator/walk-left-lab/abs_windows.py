import os
﻿import sys
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import numpy as np, lb_cycles as L
C = L.C; r = C.load_results()
rd = lambda e: [[int(v) for v in (f.split() if isinstance(f, str) else f)] for f in e['frames']]
for nm, rows in (('wkF', rd(r['gaits']['wkF'])), ('rules (tested)', rd(r['walks']['try: walk left, walk right rules']['bk'])), ('v2 (now)', rd(r['gaits']['bk'])), ('v3 pause', rd(r['walks']['try: walk left, walk right rules v3 (pause)']['bk']))):
    for th in (.5, 1.0):
        up = {}
        txt = []
        for li, leg in enumerate(C.LEGS):
            z = np.array([L.fk(f[li], f[4 + li])[1] * 100 for f in rows])
            u = z > np.percentile(z, 10) + th
            up[leg] = u
            idx = np.where(u)[0]
            txt.append(f'{leg} {len(idx)} fr')
        cnt = np.sum([up[l] for l in C.LEGS], axis=0)
        print(f'{nm:15s} >{th} cm: ' + ', '.join(txt) + f' | 2 up together {int((cnt >= 2).sum())} (LF+RB {int((up["LF"] & up["RB"]).sum())}, RF+LB {int((up["RF"] & up["LB"]).sum())}) | all down {int((cnt == 0).sum())}')

