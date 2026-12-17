"""1) Walk right, the spins and the curves in true angles (old frames minus the zeros): the robot gets the same bytes
as before. 2) True walk right analysed. 3) Walk left = exact mirror of the true walk right, plus a level/balance-shift
variant; balance margins in the simulator. --save writes results (backup first)."""
import copy, json, math, os, shutil, sys
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
sys.argv += ['--level', '--flat']                      # balance_walk: body trim off for the foot-space rebuild
import numpy as np
import balance_walk as BW
import lb_cycles as L
import order as O

C = BW.C
SAVE = '--write' in sys.argv
Z = C.servo_zero()
ZV = np.array([Z.get(8 + i, 0) for i in range(4)] + [Z.get(12 + i, 0) for i in range(4)], float)
print('zeros (servo angle, before the knee flip) LF RF RB LB shoulders | knees:', ZV.astype(int).tolist())
res = C.load_results()
rd = lambda e: [[int(v) for v in (f.split() if isinstance(f, str) else f)] for f in e['frames']]
fmt = lambda e, rows: [' '.join(str(int(x)) for x in f) for f in rows] if isinstance(e['frames'][0], str) else [[int(x) for x in f] for f in rows]

# ---- 1. true angles for the walks that worked on the robot
WORKED = ['wkF', 'vtL', 'vtR', 'wkL', 'wkR', 'bkL', 'bkR']
true = {}
for gname in WORKED:
    e = res['gaits'][gname]
    if e.get('true_angles'):
        raise SystemExit(f'{gname} is already in true angles: not converting twice')
    old = np.array(rd(e), float)
    true[gname] = old - ZV
true_wk = true['wkF']


def fold_line(name, rows):
    a = np.array(rows, float)
    n = len(a)
    print(f'\n{name} (true angles; Studio: knee sign flipped)  order {O.seq(a.astype(int).tolist())[0]}')
    zs = {}
    for li, leg in enumerate(C.LEGS):
        st, ln = L.air_window(a.astype(int).tolist(), li)
        yz = np.array([L.fk(a[t, li], a[t, 4 + li]) for t in range(n)]) * 100
        air = [(t % n) for t in range(st, st + ln)]
        gnd = [t for t in range(n) if (t - st) % n >= ln]
        y = yz[:, 0] * (1 if C.FRONT[leg] else -1)      # + = out from the hip toward its own end
        z = yz[:, 1]
        zs[leg] = -z[gnd].mean()
        kn = np.abs(a[:, 4 + li])
        print(f'  {leg}: shoulder {a[:, li].min():+.0f}..{a[:, li].max():+.0f}, knee (Studio) {-a[:, 4+li].max():+.0f}..{-a[:, 4+li].min():+.0f}, '
              f'most fold {kn.max():.0f} | ground: out {y[gnd].min():.1f}..{y[gnd].max():.1f} cm, height {-z[gnd].mean():.1f} cm | '
              f'air: up {z[air].max() - z[gnd].mean():.1f} cm, out {y[air].min():.1f}..{y[air].max():.1f} cm | air {st}-{(st+ln-1)%n}')
    print(f'  level: left legs {np.mean([zs["LF"], zs["LB"]]):.2f} vs right {np.mean([zs["RF"], zs["RB"]]):.2f} cm, '
          f'front(dog) {np.mean([zs["LF"], zs["RF"]]):.2f} vs back {np.mean([zs["LB"], zs["RB"]]):.2f} cm')
    return zs


old_wk = np.array(rd(res['gaits']['wkF']), float)
fold_line('walk right AS SENT before (uncorrected numbers used all day)', old_wk)
fold_line('walk right TRUE (what the real robot actually did)', true_wk)

# ---- 3. exact mirror (front <-> back), in true angles
M = C.MIRROR
mir = np.zeros_like(true_wk)
for i in range(4):
    mir[:, i] = -true_wk[:, M[i]]
    mir[:, 4 + i] = -true_wk[:, 4 + M[i]]


def check(rows):
    bad = []
    for i, leg in enumerate(C.LEGS):
        (lo, hi), (klo, khi) = C.leg_limits(leg)
        s, k = rows[:, i], rows[:, 4 + i]
        bad += [f'{leg} sh {v:+.0f}' for v in s if v < lo or v > hi] + [f'{leg} kn {v:+.0f}' for v in k if v < klo or v > khi]
    step = np.abs(np.diff(np.vstack([rows, rows[:1]]), axis=0)).max()
    return bad, step


fold_line('walk left, true mirror', mir)
print('  limits (firmware minus zero):', check(mir))

# ---- level + balance shift variant, in foot space
n = len(mir)
feet = [[list(L.fk(mir[t, i], mir[t, 4 + i])) for i in range(4)] for t in range(n)]
for i, leg in enumerate(C.LEGS):                       # round trip check of fk/ik
    s, k, _ = C.ik(*feet[0][i], C.FRONT[leg])
    assert abs(s - mir[0, i]) < 1 and abs(k - mir[0, 4 + i]) < 1, (leg, s, k, mir[0, i], mir[0, 4 + i])
starts = {leg: L.air_window(mir.astype(int).tolist(), i)[0] for i, leg in enumerate(C.LEGS)}
lens = {leg: L.air_window(mir.astype(int).tolist(), i)[1] for i, leg in enumerate(C.LEGS)}
gz = {}
for i, leg in enumerate(C.LEGS):
    gnd = [t for t in range(n) if (t - starts[leg]) % n >= lens[leg]]
    gz[leg] = np.mean([feet[t][i][1] for t in gnd])
zmean = np.mean(list(gz.values()))
diag = {'LF': 'RB', 'RB': 'LF', 'RF': 'LB', 'LB': 'RF'}
same_end = {'LF': 'RF', 'RF': 'LF', 'LB': 'RB', 'RB': 'LB'}


def variant(level, shift_cm, lean_cm, ramp=6):
    f2 = copy.deepcopy(feet)
    for t in range(n):
        for i, leg in enumerate(C.LEGS):
            if level:
                f2[t][i][1] += zmean - gz[leg]
        for leg in C.LEGS:
            d = (t - starts[leg]) % n
            ln = lens[leg]
            w = 1. if d < ln else BW.smooth((d - (n - ramp)) / ramp) if d >= n - ramp else BW.smooth(1 - (d - ln) / ramp) if d < ln + ramp else 0.
            if not w:
                continue
            sy = (1. if C.FRONT[leg] else -1.) * shift_cm / 100 * w
            for j, o in enumerate(C.LEGS):
                if o == leg:
                    continue
                f2[t][j][0] += sy
                if o == diag[leg]:
                    f2[t][j][1] += lean_cm / 100 * w
                elif o == same_end[leg]:
                    f2[t][j][1] -= lean_cm / 200 * w
    rows, cl = BW.to_rows([[tuple(p) for p in r] for r in f2])
    return np.array(rows, float), cl


cands = {'walk right TRUE (for comparison)': true_wk, 'walk left, true mirror': mir}
for lv, sy, lz in ((True, 0., 0.),):
    rows, cl = variant(lv, sy, lz)
    nm = f'walk left, true mirror, level' + (f' + balance shift {sy:.1f} cm / lean {lz:.1f}' if sy else '')
    bad, step = check(rows)
    print(f'{nm}: clamps {cl}, over limits {len(bad)}, biggest step {step:.0f}, order {O.seq(rows.astype(int).tolist())[0]}')
    if not bad:
        cands[nm] = rows

out = {}
for nm, rows in cands.items():
    if SAVE: continue
    m, per, p10, r0, r1, p0, p1 = BW.measure(rows.astype(int).tolist())
    out[nm] = dict(v=100 * m['v_fwd'], per=per, p10=p10)
    print(f'{nm}: {100*m["v_fwd"]:+.1f} cm/s (- = left) | margin per lift (mm, worst 10%): '
          + ', '.join(f'{l} {v:+.0f}' for l, v in per.items()) + f' | overall {p10:+.0f} | roll {r0:+.0f}..{r1:+.0f}, pitch {p0:+.0f}..{p1:+.0f}'
          + f' | out/drag {L.legs_line(m)}', flush=True)
if not SAVE: json.dump({k: v for k, v in out.items()}, open(os.path.join(os.path.dirname(__file__), 'true_mirror.json'), 'w'), default=float)
for nm in ([] if SAVE else list(cands)[2:]):
    fold_line(nm, cands[nm])

if SAVE:
    pick = os.environ['PICK_LEFT']
    rs = C.load_results()
    stamp = '17 Dec 21:45'
    for gname in WORKED:
        e = rs['gaits'][gname]
        rs.setdefault('walks', {})[f'{gname} with zeros added ({stamp})'] = {gname: copy.deepcopy(e)}
        e['frames'] = fmt(e, true[gname])
        e['true_angles'] = True
        e['learned'] = (e.get('learned') or '') + f' | true angles {stamp}: old frames minus servo zero (robot gets the same bytes)'
    for nm in ['walk left, true mirror', 'walk left, true mirror, level']:
        st = copy.deepcopy(rs['walks']['try: walk left, balance stamp']['bk'])
        st['frames'] = fmt(st, cands[nm])
        st['learned'] = f'try 2026-12-17 {nm} (true angles)'
        st['true_angles'] = True
        rs['walks']['try: ' + nm] = {'bk': st}
    C.save_results(rs)
    print('saved; pick for walk left:', pick)



