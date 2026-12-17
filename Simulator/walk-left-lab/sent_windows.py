import os
"""Lift windows per leg, from the frames Studio actually sends (robot-skills), firmware joint order 8..15."""
import json, sys, urllib.request
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import numpy as np
import lb_cycles as L

C = L.C
s = json.load(urllib.request.urlopen('http://127.0.0.1:8775/api/crab/robot-skills'))
print({k: (type(v).__name__, list(v)[:8] if isinstance(v, dict) else None) for k, v in list(s.items())[:3]})
r = C.load_results()


def windows(rows, name):
    rows = [list(map(float, x)) for x in rows]
    n = len(rows)
    out = {}
    zs = {}
    for li, leg in enumerate(C.LEGS):
        z = np.array([L.fk(f[li], f[4 + li])[1] for f in rows])
        up = z > z.min() + .25 * (z.max() - z.min())
        zs[leg] = up
        st, ln = L.air_window(rows, li)
        out[leg] = (st, (st + ln - 1) % n, ln)
    both = {f'{a}+{b}': int(sum(zs[a] & zs[b])) for a, b in (('LF', 'RB'), ('RF', 'LB'), ('LF', 'LB'), ('RF', 'RB'), ('LF', 'RF'), ('RB', 'LB'))}
    up_count = np.sum([zs[l] for l in C.LEGS], axis=0)
    print(f'{name}: ' + ', '.join(f'{l} air {a}-{b} ({c} fr)' for l, (a, b, c) in out.items()),
          '| frames with 2 feet up together:', both, '| most feet up at once', int(up_count.max()), '| frames', n)


for task in ('wkF', 'bk'):
    e = s[task]
    sk = e['skill'] if isinstance(e, dict) else e
    print(task, 'header', sk[:7] if isinstance(sk, list) else type(sk))
    # skill: [-frames or frames, 0, 0, ratio, ...] then 8 per frame? find the layout from the stored frames
    stored = [[int(v) for v in (f.split() if isinstance(f, str) else f)] for f in r['gaits'][task]['frames']]
    flat = list(sk)
    first = stored[0]
    pos = next(i for i in range(len(flat) - 8) if [abs(x) for x in flat[i:i + 8]] == [abs(x) for x in first])
    width = next(w for w in (8, 12, 16) if [abs(x) for x in flat[pos + w:pos + w + 8]] == [abs(x) for x in stored[1]])
    sent = [flat[pos + k * width: pos + k * width + 8] for k in range(len(stored))]
    print(f'  data starts at {pos}, {width} values per frame, sent == stored: {sent == stored}')
    windows(sent, f'  {task} as sent')

for nm in ('try: walk left, walk right step order', 'try: walk left, walk right rules'):
    rows = [[int(v) for v in (f.split() if isinstance(f, str) else f)] for f in r['walks'][nm]['bk']['frames']]
    windows(rows, '  ' + nm)
