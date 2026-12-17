import os
"""Every learned gait (and the kept walk-left tries) against the firmware limits once the Studio adds the zeros."""
import sys
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..') + r'\app')
import crab_lab as C
import numpy as np

z = C.servo_zero()
print('zeros added per servo (servo angle, before the knee flip):', {k: round(v) for k, v in sorted(z.items())})
print('leg limits (true angles):', {l: C.leg_limits(l) for l in C.LEGS})
res = C.load_results()
rd = lambda e: [[int(v) for v in (f.split() if isinstance(f, str) else f)] for f in e['frames']]
named = {f'active {k}': v for k, v in res['gaits'].items() if v.get('frames')}
for w, e in res.get('walks', {}).items():
    if 'bk' in e and ('balance' in w or 'swing' in w):
        named[w] = e['bk']
for nm, e in named.items():
    rows = np.array(rd(e), float)
    if rows.shape[1] != 8:
        print(nm, 'skipped (', rows.shape[1], 'values per frame)'); continue
    bad = []
    for i, leg in enumerate(C.LEGS):
        (lo, hi), (klo, khi) = C.leg_limits(leg)
        s, k = rows[:, i], rows[:, 4 + i]
        for f in np.where((s < lo) | (s > hi))[0]:
            bad.append(f'{leg} shoulder frame {f}: {s[f]:+.0f} (allowed {lo:+.0f}..{hi:+.0f})')
        for f in np.where((k < klo) | (k > khi))[0]:
            bad.append(f'{leg} knee frame {f}: {k[f]:+.0f} (allowed {klo:+.0f}..{khi:+.0f})')
    sent = rows + np.array([z.get(8 + i, 0) for i in range(4)] + [z.get(12 + i, 0) for i in range(4)])
    print(f'{nm}: {len(rows)} frames | over a firmware limit: {len(bad)}' + ('' if not bad else ' -> ' + '; '.join(bad[:6]))
          + f' | sent range {sent.min():+.0f}..{sent.max():+.0f}')
