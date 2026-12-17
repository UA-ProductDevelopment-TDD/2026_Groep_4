import os
﻿"""While each leg is in the air: how much the other (standing) legs are shortened or lengthened (foot height relative
to the hip vs that leg's average standing height, cm; + = foot pulled up = that corner sinks / leg unloads)."""
import sys
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import numpy as np
import lb_cycles as L

C = L.C
r = C.load_results()
rd = lambda e: [[int(v) for v in (f.split() if isinstance(f, str) else f)] for f in e['frames']]
for nm, rows in (('walk right (wkF)', rd(r['gaits']['wkF'])), ('v2 (bk now)', rd(r['gaits']['bk'])), ('v3 pause', rd(r['walks']['try: walk left, walk right rules v3 (pause)']['bk'])),
                 ('mirror walk', rd(r['walks']['try: walk left = exact mirror of walk right']['bk']))):
    n = len(rows)
    Z = {leg: np.array([L.fk(f[li], f[4 + li])[1] * 100 for f in rows]) for li, leg in enumerate(C.LEGS)}
    Y = {leg: np.array([L.fk(f[li], f[4 + li])[0] * 100 for f in rows]) for li, leg in enumerate(C.LEGS)}
    air = {}
    for li, leg in enumerate(C.LEGS):
        st, ln = L.air_window(rows, li)
        air[leg] = [(st + i) % n for i in range(ln)]
    print(f'== {nm}')
    for leg in C.LEGS:
        cells = []
        for o in C.LEGS:
            if o == leg:
                continue
            ground = [t for t in range(n) if not any(t in air[x] for x in (o,))]
            base = Z[o][ground].mean()
            during = Z[o][air[leg]].mean() - base
            cells.append(f'{o} {during:+.2f}')
        print(f'  {leg} in the air ({air[leg][0]}-{air[leg][-1]}): standing legs foot height vs usual: ' + ', '.join(cells))

