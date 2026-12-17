import os
"""Walk left = walk right's logic, leg for leg: the trainer's exact front<->back mirror of walk right (trailing front legs
fold and pull the foot up under the body; leading back legs lift straight up, kick out, stamp and pull a little), order
per side trailing first. The leading feet are kept 3.5 cm out (walk right gets that from its 99 degree front-knee
limit), and the diagonal lean is reduced (lean 0.2 cm) or off, so no partner leg lifts. --keep PART saves one."""
import copy, sys
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import numpy as np
import lb_cycles as L
import stroke as S
import fold as F
import order as O

S.SGN = 1
C = L.C
res = C.load_results()
wk = res['gaits']['wkF']
rules = L.parse_rules(wk['rules']); rules.pop('uneven_cm', None)
C.set_training(feet_kind='v3d4', uneven_cm=0., **rules)
assert C._config().get('knee_limit') == 120 and C.KNEE_BEND == 120
g = dict(C.params_of('wkF'), **wk['params'])
_orig = C._foot_points
KEEP = [None]


def _fp(gg, direction):
    plan = _orig(gg, direction)
    if KEEP[0] is None:
        return plan
    out = []
    for row in plan:                                    # walk right's plan: front legs lead (toward +y)
        r = list(row)
        for i in (0, 1):
            (ys, zs), (yk, zk) = r[i]
            r[i] = ((max(ys, KEEP[0]), zs), (max(yk, KEEP[0]), zk))
        out.append(r)
    return out


C._foot_points = _fp
direction = C.TASKS['bk']['direction']


def build(keep, lean, kick=None):
    KEEP[0] = keep
    gg = dict(g, mirrored=True, lean=lean, **({'kick': kick} if kick else {}))
    rows, cl = C.gait_rows(gg, direction, mirror=True)
    return rows


rd = lambda e: [[int(v) for v in (f.split() if isinstance(f, str) else f)] for f in e['frames']]
variants = {'mirror walk (tested 17:40)': rd(res['walks']['try: walk left = exact mirror of walk right']['bk'])}
for keep, lean, kick in ((None, g['lean'], None), (.035, .002, .025), (.035, 0., .025), (.035, .002, None)):
    rows = build(keep, lean, kick)
    lim = L.check_limits(rows)
    nm = f'walk right logic, leading feet {"free" if keep is None else f"{100*keep:.1f} cm out"}, lean {100*lean:.1f}, kick {100*(kick or g["kick"]):.1f}'
    if lim:
        print('limits!', nm, lim[:3]); continue
    variants[nm] = rows
for nm, rows in variants.items():
    F.report(nm, rows)

pool = L.Pool(4, rules, None)
names = list(variants)
try:
    rr = pool.run([{'rows': variants[n], 'clamps': 0, 'lag': 0., 'record': True} for n in names])
finally:
    pool.close()
for n_, r in zip(names, rr):
    tr = np.array(r[0]['trace'], float); nfr = len(variants[n_])
    upl = {}
    for leg in S.LEGS:
        si, ki, sg = S.W.TJ[leg]
        z = np.array([L.fk(sg * a, sg * b)[1] for a, b in zip(tr[-2 * nfr:, 7 + si], tr[-2 * nfr:, 7 + ki])])
        upl[leg] = z > z.min() + .25 * (z.max() - z.min())
    cnt = np.sum([upl[l] for l in S.LEGS], axis=0)
    a = S.analyse(variants[n_], r[0]['trace'])
    m = r[0]['m']
    print(f'\n== {n_}: {a["speed_cm_s"]:.1f} cm/s | lag sim: 2+ feet up {int((cnt >= 2).sum())}/{2 * nfr} frames, all down {int((cnt == 0).sum())} | out/drag {L.legs_line(m)}')
    for leg in S.LEGS:
        gl = a['legs'][leg]
        print(f'   {leg}: lands {gl["foot_ahead_hip_td"]:+.1f} -> {gl["foot_ahead_hip_lo"]:+.1f}, stroke {gl["stroke_cm"]:+.1f}, lower leg {gl["rake_td"]:+.0f}/{gl["rake_mid"]:+.0f}/{gl["rake_lo"]:+.0f}, top {gl["air_height"]:.1f}')

if '--keep' in sys.argv:
    part = sys.argv[sys.argv.index('--keep') + 1]
    pick = next(n_ for n_ in names if part in n_)
    rows = variants[pick]
    assert not L.check_limits(rows)
    st = res['walks']['try: walk left, walk right rules v2']['bk']
    e = copy.deepcopy(st)
    e['frames'] = [' '.join(str(x) for x in f) for f in rows] if isinstance(st['frames'][0], str) else rows
    e['learned'] = f'try 2026-12-17 walk left with walk right logic (mirror, trailing first per side): {pick}'
    e['rules'] = wk['rules'] + ' walk_right_logic'
    r = rr[names.index(pick)]
    e['metrics'] = {k: v for k, v in r[0]['m'].items() if k != 'trace'}
    e['score'] = L.judge(r)
    rs = C.load_results()
    rs['walks']['try: walk left, walk right logic'] = {'bk': e}
    C.save_results(rs)
    print('kept as "try: walk left, walk right logic":', pick)
