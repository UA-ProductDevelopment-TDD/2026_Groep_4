import os
﻿"""Walk left with walk right's rules: the trainer's own walk-left builder with walk right's settings (diagonal order,
'kick' swing for the leading legs, walk right's weight shift), and the leading (back) legs' knee fold held at the mirror
of the 99 degree front-knee limit that keeps walk right's leading feet out. Rules checked on the simulated (lagged)
servo angles. --keep NAME_PART saves the matching variant as 'try: walk left, walk right rules'."""
import copy, json, sys
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import numpy as np
import lb_cycles as L
import stroke as S

S.SGN = 1
C = L.C
res = C.load_results()
wk = res['gaits']['wkF']
rules = L.parse_rules(wk['rules']); rules.pop('uneven_cm', None)
C.set_training(feet_kind='v3d4', uneven_cm=0., **rules)
assert C._config().get('knee_limit') == 120 and C.KNEE_BEND == 120
print('swing', C.TRAIN.get('swing'), 'mirror', C.mirrored(), 'kick', wk['params'].get('kick'))
g = dict(C.params_of('bk'), **wk['params'])
g.update({k: wk['params'][k] for k in ('phase_rf', 'phase_rb', 'phase_lb')})   # walk right's order: LF RB RF LB
_orig_fp = C._foot_points
LEAD_MIN = [None]


def _fp(gg, direction):
    plan = _orig_fp(gg, direction)
    if LEAD_MIN[0] is None:
        return plan
    y = LEAD_MIN[0]
    out = []
    for row in plan:                                     # back legs (leading walking left): the foot never closer
        r = list(row)                                    # than y to its hip on the walk side (toward the tail = -y)
        for i in (2, 3):
            (ys, zs), (yk, zk) = r[i]
            r[i] = ((min(ys, -y), zs), (min(yk, -y), zk))
        out.append(r)
    return out


C._foot_points = _fp


def variant(y, kick=None, duty=None, lean=None):
    LEAD_MIN[0] = y
    rows, cl = C.task_rows('bk', dict(g, **({'kick': kick} if kick else {}), **({'duty': duty} if duty else {}), **({'lean': lean} if lean is not None else {})))
    return rows


print('phases', {k: round(g[k], 2) for k in ('phase_rf', 'phase_rb', 'phase_lb')})

variants = {'walk right (wkF), for reference': L_wk if (L_wk := [list(map(int, (f.split() if isinstance(f, str) else f))) for f in wk['frames']]) else None,
            'walk right order (tested)': S.walks['walk right order']}
variants['walk right rules (tested 21:28)'] = [[int(v) for v in (f.split() if isinstance(f, str) else f)] for f in res['walks']['try: walk left, walk right rules']['bk']['frames']]
for duty, lean in ((None, 0.), (.78, 0.), (None, .002)):
    rows = variant(.035, .025, duty, lean)
    if L.check_limits(rows):
        print('limits!', duty, L.check_limits(rows)[:3]); continue
    variants[f'walk right rules v2, feet down {duty or g["duty"]:.2f}, lean {100*lean:.1f}'] = rows
names = list(variants)
pool = L.Pool(4, rules, None)
old = L.CONDS[:]
try:
    rr = pool.run([{'rows': variants[n], 'clamps': 0, 'lag': 0., 'record': True} for n in names])
finally:
    pool.close()


def check(a, lead, trail):
    n = a['n']; out = {}
    for leg in S.LEGS:
        gl = a['legs'][leg]; cv = gl['curve']
        fy = np.array([c[2] for c in cv]); fz = np.array([c[3] for c in cv])
        td, lo = gl['touchdown'], gl['liftoff']
        air = [(lo + i) % n for i in range((td - lo) % n)]
        out[leg] = dict(role='lead' if leg in lead else 'trail', land=gl['foot_ahead_hip_td'], end=gl['foot_ahead_hip_lo'],
                        stroke=gl['stroke_cm'], rake=(gl['rake_td'], gl['rake_mid'], gl['rake_lo']),
                        past=round(float(fy[air].max() - fy[td]), 1), inward=round(float(fy[td] - fy[air[-4]]), 1),
                        down=gl['stance'], up2=gl['frames_to_2cm'], top=gl['air_height'])
    return out


report = {}
for n_, r in zip(names, rr):
    a = S.analyse(variants[n_], r[0]['trace'])
    m, u = r[0]['m'], r[1]['m']
    walk_right = n_.startswith('walk right (wkF)')
    lead, trail = (('LF', 'RF'), ('RB', 'LB')) if walk_right else (('RB', 'LB'), ('LF', 'RF'))
    ck = check(a, lead, trail)
    tr = np.array(r[0]['trace'], float); nfr = len(variants[n_])
    upl = {}
    for leg in S.LEGS:
        si, ki, sg = S.W.TJ[leg]
        z = np.array([L.fk(sg * a, sg * b)[1] for a, b in zip(tr[-2 * nfr:, 7 + si], tr[-2 * nfr:, 7 + ki])])
        upl[leg] = z > z.min() + .25 * (z.max() - z.min())
    cnt = np.sum([upl[l] for l in S.LEGS], axis=0)
    print(f'   simulated servos: frames with 2+ feet up {int((cnt >= 2).sum())} of {2 * nfr}; diagonal LF+RB {int((upl["LF"] & upl["RB"]).sum())}, RF+LB {int((upl["RF"] & upl["LB"]).sum())}; all feet down {int((cnt == 0).sum())}')
    report[n_] = dict(order=a['order'], speed=a['speed_cm_s'], score=L.judge(r), legs=ck, flat=L.legs_line(m), uneven=L.legs_line(u))
    print(f'\n== {n_}: order {a["order"]}, {a["speed_cm_s"]:.1f} cm/s, score {L.judge(r):.0f} (scored as walk left)')
    print(f'   sim flat out/drag {L.legs_line(m)} | uneven {L.legs_line(u)}')
    for leg in S.LEGS:
        c = ck[leg]
        print(f'   {leg} {c["role"]:5s}: lands {c["land"]:+.1f}, ends {c["end"]:+.1f} cm ahead of hip, stroke {c["stroke"]:+.1f}, '
              f'lower leg {c["rake"][0]:+.0f}/{c["rake"][1]:+.0f}/{c["rake"][2]:+.0f} deg, swings {c["past"]:+.1f} past landing, '
              f'last air move {c["inward"]:+.1f}, down {c["down"]}/60, 2 cm after {c["up2"]} fr, top {c["top"]:.1f}')
json.dump(report, open(r'rules_report.json', 'w'), default=float)

if '--keep' in sys.argv:
    part = sys.argv[sys.argv.index('--keep') + 1]
    pick = next(n_ for n_ in names if part in n_)
    rows = variants[pick]
    assert not L.check_limits(rows)
    st = res['walks']['try: walk left, walk right step order']['bk']
    e = copy.deepcopy(st)
    e['frames'] = [' '.join(str(x) for x in f) for f in rows] if isinstance(st['frames'][0], str) else rows
    e['learned'] = f'try 2026-12-17 walk left with walk right rules v2 (pause between steps): {pick}'
    e['rules'] = wk['rules'] + ' walk_right_rules'
    e['params'] = {k: v for k, v in g.items() if isinstance(v, (int, float))}
    r = rr[names.index(pick)]
    e['metrics'] = {k: v for k, v in r[0]['m'].items() if k != 'trace'}
    e['score'] = L.judge(r)
    rs = C.load_results()
    import os
    KN = os.environ.get('KEEP_NAME', 'try: walk left, walk right rules v2')
    rs['walks'][KN] = {'bk': e}
    C.save_results(rs)
    print('kept as', KN, ':', pick)






