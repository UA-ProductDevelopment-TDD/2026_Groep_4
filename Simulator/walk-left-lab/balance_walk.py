"""Walk left 'balance stamp': swing-and-stamp v2's strokes (leading back legs kick and stamp, trailing front legs stay
vertical and push out) plus a deliberate weight shift before every lift: the body moves away (fore-aft) from the end of
the lifting leg and leans toward its diagonal partner's opposite corner, held until the foot is down again. Several step
orders are compared on the balance margin (centre of mass inside the triangle of the standing feet, from the simulator
on flat loose sand). One process, no pool (low memory). --keep PART saves one as 'try: walk left, balance stamp'."""
import copy, json, math, os, sys
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import numpy as np
import lb_cycles as L
import order as O

C = L.C
res = C.load_results()
wk = res['gaits']['wkF']
rules = L.parse_rules(wk['rules']); rules.pop('uneven_cm', None)
C.set_training(feet_kind='v3d4', uneven_cm=0., **rules)
assert C._config().get('knee_limit') == 120 and C.KNEE_BEND == 120
g = dict(C.params_of('wkF'), **wk['params'])
print('walk right body trim: roll', g.get('roll'), 'pitch', g.get('pitch'), 'trim', g.get('trim'))
if '--level' in sys.argv:
    g['roll'] = 0.
if '--flat' in sys.argv:
    g['pitch'] = 0.; g['trim'] = 0.
N, AIR = 60, 13
rd = lambda e: [[int(v) for v in (f.split() if isinstance(f, str) else f)] for f in e['frames']]
H = -np.median([L.fk(f[0], f[4])[1] for f in rd(wk)]) * 100      # walk right's standing height, cm
LEGS = C.LEGS


def bez(p, u):
    p = np.array(p, float)
    return ((1 - u) ** 3) * p[0] + 3 * ((1 - u) ** 2) * u * p[1] + 3 * (1 - u) * u * u * p[2] + u ** 3 * p[3]


def smooth(x):
    x = min(max(x, 0.), 1.)
    return x * x * (3 - 2 * x)


def plan(order, shift_y, lean_z, lead=(5.0, 2.0, 6.0, 3.5), trail=(3.0, 5.2, 3.0), ramp=6):
    """order: legs in stepping order; air windows evenly spaced (15 frames apart, AIR frames each)."""
    start = {leg: (i * 15 - AIR // 2) % N for i, leg in enumerate(order)}
    rows = [[None] * 4 for _ in range(N)]
    for li, leg in enumerate(LEGS):
        front = C.FRONT[leg]
        sgn = 1. if front else -1.
        a = start[leg]
        if not front:
            y_land, y_end, kick, lift = lead
            ctrl = [(y_end, -H), (y_end + .4 * (kick - y_end), -H + 1.3 * lift), (kick + .9, -H + .9 * lift), (y_land, -H)]
        else:
            y_land, y_end, lift = trail
            ctrl = [(y_end, -H), (y_end - .2, -H + 1.33 * lift), (y_land, -H + 1.33 * lift), (y_land, -H)]
        G = N - AIR
        for k in range(G):
            t = (a + AIR + k) % N
            rows[t][li] = [sgn * (y_land + (y_end - y_land) * k / (G - 1)), -H]
        for k in range(AIR):
            y, z = bez(ctrl, (k + 1) / (AIR + 1))
            rows[(a + k) % N][li] = [sgn * y, z]
    # weight shift: before and while leg X is up, the standing feet move toward X's end (body away from it), the
    # corner diagonal to X is lowered (its foot comes up toward the hip) and X's same-end partner is lengthened
    diag = {'LF': 'RB', 'RB': 'LF', 'RF': 'LB', 'LB': 'RF'}
    same_end = {'LF': 'RF', 'RF': 'LF', 'LB': 'RB', 'RB': 'LB'}
    for t in range(N):
        w = {}
        for leg in LEGS:                                  # how much leg's shift applies at frame t (0..1)
            a = start[leg]
            d = (t - a) % N                               # frames since the lift started
            if d < AIR:
                w[leg] = 1.
            elif d >= N - ramp:                           # ramping in before the lift
                w[leg] = smooth((d - (N - ramp)) / ramp)
            elif d < AIR + ramp:                          # ramping out after the landing
                w[leg] = smooth(1 - (d - AIR) / ramp)
            else:
                w[leg] = 0.
        for leg, wt in w.items():
            if not wt:
                continue
            sy = (1. if C.FRONT[leg] else -1.) * shift_y * wt   # feet toward the lifting leg's end = body away
            for li, o in enumerate(LEGS):
                if o == leg:
                    continue
                rows[t][li][0] += sy
                if o == diag[leg]:
                    rows[t][li][1] += lean_z * wt         # foot up toward the hip: that corner lowers
                elif o == same_end[leg]:
                    rows[t][li][1] -= lean_z * .5 * wt
    return [[(y / 100, z / 100) for y, z in r] for r in rows]


def to_rows(pl):
    orig = C._foot_points
    C._foot_points = lambda gg, d: [[(pt, pt) for pt in r] for r in pl]
    try:
        rows, cl = C.gait_rows(dict(g, frames=N), C.TASKS['bk']['direction'])
    finally:
        C._foot_points = orig
    return rows, cl


# per-frame balance from the simulator
LOG = []
_orig_sm = C.Lab.support_margin


def _sm(self):
    m = _orig_sm(self)
    LOG.append(m)
    return m


C.Lab.support_margin = _sm
lab = C.Lab()
lab.find_feet()
COND = C.CONDITIONS[L.cond_index('flat loose')]


def measure(rows):
    LOG.clear()
    m = lab.run(rows, 1, COND, seconds=7., record=True)
    tr = m.pop('trace')
    warm = len(tr) - len(LOG)
    n = len(rows)
    air = {}
    for li, leg in enumerate(LEGS):
        st, ln = L.air_window(rows, li)
        air[leg] = (st, ln)
    per = {}
    for leg, (st, ln) in air.items():
        vals = [LOG[k - warm] for k in range(warm, len(tr)) if (k % n - st) % n < ln]
        per[leg] = 1000 * float(np.percentile(vals, 10)) if vals else float('nan')
    q = np.array([r[3:7] for r in tr[warm:]])
    import pybullet as p
    eul = np.degrees(np.array([p.getEulerFromQuaternion(x) for x in q]))
    return m, per, float(1000 * np.percentile(LOG, 10)), eul[:, 0].min(), eul[:, 0].max(), eul[:, 1].min(), eul[:, 1].max()


def studio(rows, li):
    a = np.array(rows, float)
    return (int(a[:, li].min()), int(a[:, li].max())), (int(-a[:, 4 + li].max()), int(-a[:, 4 + li].min()))


if __name__ == '__main__':
    cands = {} if '--level' in sys.argv else {'swing and stamp v2 (tested 21:13)': rd(res['walks']['try: walk left, swing and stamp v2']['bk']),
             'walk right (wkF), for reference': rd(wk)}
    sets = [(('RF', 'RB', 'LF', 'LB'), 1.0, .3), (('RF', 'RB', 'LF', 'LB'), 1.5, .3), (('RF', 'RB', 'LF', 'LB'), 1.5, .5), (('RF', 'RB', 'LF', 'LB'), 2.0, .3)]
    sets = [x for x in sets if os.environ.get('ONLY', '') in f'{"-".join(x[0])} {x[1]:.1f} {x[2]:.1f}']
    for order, sy, lz in sets:
        if True:
            rows, cl = to_rows(plan(order, sy, lz))
            lim = L.check_limits(rows)
            nm = f'balance stamp, order {"-".join(order)}, shift {sy:.1f} cm, lean {lz:.1f} cm'
            if lim or cl:
                print('skip', nm, 'limits', len(lim), 'clamps', cl); continue
            cands[nm] = rows
    out = {}
    for nm, rows in cands.items():
        m, per, p10, r0, r1, p0, p1 = measure(rows)
        out[nm] = dict(per=per, p10=p10, v=100 * m['v_fwd'], m={k: v for k, v in m.items() if isinstance(v, (int, float))})
        print(f'{nm}: {100*m["v_fwd"]:+.1f} cm/s (- = left) | balance margin while each leg is up (mm, worst 10%): '
              + ', '.join(f'{l} {v:+.0f}' for l, v in per.items()) + f' | overall {p10:+.0f} | roll {r0:+.0f}..{r1:+.0f}, pitch {p0:+.0f}..{p1:+.0f} deg'
              + f' | out/drag {L.legs_line(m)} | order {O.seq(rows)[0]}', flush=True)
    json.dump(out, open(r'balance.json', 'w'), default=float)
    if '--keep' in sys.argv:
        part = sys.argv[sys.argv.index('--keep') + 1]
        pick = next(n for n in cands if part in n)
        rows = cands[pick]
        assert not L.check_limits(rows)
        st = res['walks']['try: walk left, swing and stamp v2']['bk']
        e = copy.deepcopy(st)
        e['frames'] = [' '.join(str(x) for x in f) for f in rows] if isinstance(st['frames'][0], str) else rows
        e['learned'] = f'try 2026-12-17 walk left, balance stamp: {pick}'
        e['rules'] = wk['rules'] + ' balance_stamp'
        rs = C.load_results()
        import os; nm_ = os.environ.get('KEEP_NAME', 'try: walk left, balance stamp')
        rs['walks'][nm_] = {'bk': e}
        C.save_results(rs)
        print('kept as', nm_, ':', pick)



