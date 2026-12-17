import os
﻿"""Walk left, 'swing and stamp' (Noam's idea): a taller stance with the lower legs near vertical (shoulders carry), and per
leg a circular step: the leading (back) legs lift, the knee kicks the foot far out, the shoulder stamps it down moving
in toward the body, then a short slow pull; the trailing (front) legs fold up close under the body and stamp down, then
push. Order per side trailing first (RF, RB, LF, LB), one foot in the air at a time, 60 frames like walk right.
Foot paths are planned in the hip frame (y toward the head, z up) and turned into angles by the trainer's own IK."""
import copy, math, sys
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import numpy as np
import lb_cycles as L
import stroke as S
import order as O

S.SGN = 1
C = L.C
res = C.load_results()
wk = res['gaits']['wkF']
rules = L.parse_rules(wk['rules']); rules.pop('uneven_cm', None)
C.set_training(feet_kind='v3d4', uneven_cm=0., **rules)
assert C._config().get('knee_limit') == 120 and C.KNEE_BEND == 120
g = dict(C.params_of('wkF'), **wk['params'])
N = 60
AIR = 14
START = {'RF': 59, 'RB': 14, 'LF': 29, 'LB': 44}       # air starts: RF, RB, LF, LB (per side, trailing front first)
rd = lambda e: [[int(v) for v in (f.split() if isinstance(f, str) else f)] for f in e['frames']]
wk_rows = rd(wk)
H0 = -np.median([L.fk(f[0], f[4])[1] for f in wk_rows])  # walk right's standing height (hip to foot), m
print(f'walk right standing height {100*H0:.1f} cm, legs L1 {100*C.L1:.1f} L2 {100*C.L2:.2f} cm')


def bez(p, u):
    p = np.array(p, float)
    return ((1 - u) ** 3) * p[0] + 3 * ((1 - u) ** 2) * u * p[1] + 3 * (1 - u) * u * u * p[2] + u ** 3 * p[3]


def plan(P):
    """P: H (stance height), lead_land, lead_end, kick, trail_land, trail_end, lift, tuck (cm from hip, + = away from
    the hip on that leg's end), returns per frame per leg (y, z)."""
    H = P['H']
    rows = [[None] * 4 for _ in range(N)]
    for li, leg in enumerate(C.LEGS):
        front = C.FRONT[leg]
        sgn = 1. if front else -1.                        # + y toward the head: front feet at +y, back feet at -y
        if not front:                                     # leading (back) legs walking left
            y_land, y_end = P['lead_land'], P['lead_end']
            ctrl = [(y_end, -H), (y_end - .2 * P['kick'] + .4 * (P['kick'] - y_end), -H + 1.3 * P['lift']),
                    (P['kick'] + .9, -H + .9 * P['lift']), (y_land, -H)]
        else:                                             # trailing (front) legs: fold up close under the body
            y_land, y_end = P['trail_land'], P['trail_end']
            ctrl = ([(y_end, -H), (y_end - .2, -H + 1.33 * P['lift']), (y_land, -H + 1.33 * P['lift']), (y_land, -H)] if P.get('vert')
                    else [(y_end, -H), (y_end - .3, -H + 1.3 * P['lift']), (P['tuck'], -H + 1.2 * P['lift']), (y_land, -H)])
        a = START[leg]
        G = N - AIR
        for k in range(G):                                # on the ground: from landing to the end point, evenly
            t = (a + AIR + k) % N
            y = y_land + (y_end - y_land) * k / (G - 1)
            rows[t][li] = (sgn * y, -H)
        for k in range(AIR):                              # in the air
            u = (k + 1) / (AIR + 1)
            y, z = bez([(c[0], c[1]) for c in ctrl], u)
            rows[(a + k) % N][li] = (sgn * y, z)
    # to metres
    return [[((y / 100), (z / 100)) for (y, z) in r] for r in rows]


def to_rows(P):
    pl = plan(P)
    orig = C._foot_points
    C._foot_points = lambda gg, d: [[(pt, pt) for pt in r] for r in pl]
    try:
        rows, cl = C.gait_rows(dict(g, frames=N), C.TASKS['bk']['direction'])
    finally:
        C._foot_points = orig
    return rows, cl


base = dict(H=100 * H0, lead_land=4.8, lead_end=3.3, kick=6.0, trail_land=1.8, trail_end=4.3, lift=3.5, tuck=1.5)
variants = {}
for tl, te, lift in ((3.0, 5.2, 3.0), (3.5, 5.5, 3.0), (2.5, 5.0, 3.0), (3.0, 5.2, 2.5)):
    P = dict(base, lead_land=5.0, lead_end=2.0, trail_land=tl, trail_end=te, vert=True, lift_front=lift)
    rows, cl = to_rows(P)
    lim = L.check_limits(rows)
    nm = f'swing and stamp v2, front feet land {tl:.1f} cm out, push to {te:.1f}, lift {lift:.1f}'
    print(nm, '| clamps', cl, '| limit problems', len(lim), '| order', O.seq(rows)[0])
    if not lim:
        variants[nm] = (rows, P)

def studio(rows, li):
    a = np.array(rows, float)
    return (int(a[:, li].min()), int(a[:, li].max())), (int(-a[:, 4 + li].max()), int(-a[:, 4 + li].min()))


names = list(variants)
pool = L.Pool(4, rules, None)
try:
    rr = pool.run([{'rows': variants[n][0], 'clamps': 0, 'lag': 0., 'record': True} for n in names])
finally:
    pool.close()
for n_, r in zip(names, rr):
    rows = variants[n_][0]
    tr = np.array(r[0]['trace'], float)
    upl = {}
    for leg in S.LEGS:
        si, ki, sg = S.W.TJ[leg]
        z = np.array([L.fk(sg * a, sg * b)[1] for a, b in zip(tr[-2 * N:, 7 + si], tr[-2 * N:, 7 + ki])])
        upl[leg] = z > z.min() + .25 * (z.max() - z.min())
    cnt = np.sum([upl[l] for l in S.LEGS], axis=0)
    a = S.analyse(rows, r[0]['trace'])
    m, u = r[0]['m'], r[1]['m']
    print(f'\n== {n_}: {100*m["v_fwd"]:+.1f} cm/s (- = left), score {L.judge(r):.0f} | lag sim 2+ feet up {int((cnt >= 2).sum())}/{2*N}, all down {int((cnt == 0).sum())}'
          f' | flat out/drag {L.legs_line(m)} | uneven {L.legs_line(u)}')
    for li, leg in enumerate(C.LEGS):
        gl = a['legs'][leg]
        sh, kn = studio(rows, li)
        cv = gl['curve']
        fz = np.array([c[3] for c in cv]); td = gl['touchdown']
        stamp = fz[(td - 1) % N] - fz[td]
        print(f'   {leg}: Studio shoulder {sh}, knee {kn} | lands {gl["foot_ahead_hip_td"]:+.1f} -> {gl["foot_ahead_hip_lo"]:+.1f} cm, pull {gl["stroke_cm"]:+.1f}, '
              f'lower leg {gl["rake_td"]:+.0f}/{gl["rake_mid"]:+.0f}/{gl["rake_lo"]:+.0f}, top {gl["air_height"]:.1f}, stamp (last frame down) {stamp:.1f} cm')

if '--keep' in sys.argv:
    part = sys.argv[sys.argv.index('--keep') + 1]
    pick = next(n_ for n_ in names if part in n_)
    rows = variants[pick][0]
    assert not L.check_limits(rows)
    st = res['walks']['try: walk left, walk right rules v2']['bk']
    e = copy.deepcopy(st)
    e['frames'] = [' '.join(str(x) for x in f) for f in rows] if isinstance(st['frames'][0], str) else rows
    e['learned'] = f'try 2026-12-17 walk left, swing and stamp: {pick}'
    e['rules'] = wk['rules'] + ' swing_and_stamp'
    r = rr[names.index(pick)]
    e['metrics'] = {k: v for k, v in r[0]['m'].items() if k != 'trace'}
    e['score'] = L.judge(r)
    rs = C.load_results()
    rs['walks']['try: walk left, swing and stamp v2'] = {'bk': e}
    C.save_results(rs)
    print('kept as "try: walk left, swing and stamp v2":', pick)


