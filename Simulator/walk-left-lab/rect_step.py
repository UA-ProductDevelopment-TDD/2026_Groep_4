"""Walk left: back legs RECTANGLE step (Noam's idea).

On the ground the back foot only pushes backward (it never moves forward while it is down) and ends with the leg
stretched out behind. Then it goes straight up to a safe height, moves forward quickly high in the air, and comes
straight down at its forward landing point. It never moves forward while it is low (that is when it digs up sand).
The front legs keep their frames exactly (cycle 2). Timing is checked against the servo speed (6 degrees per 24 ms
frame), and the foot path is measured from the simulated servo angles, not just the plan.

Variants (ground time, step height, how far back the push ends, back end raised, extra height for the back right) are
tried on flat loose and uneven loose sand; the 3D view replays them. Kept: 'try: walk left, back legs rectangle step'.
The walk in use is NOT changed here.
"""
import copy, json, math, os, sys
from pathlib import Path

RUN_LIMIT = 7200
SCR = Path(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, str(SCR))
import lb_cycles as L          # noqa: E402
import straightup as S         # noqa: E402
import straight_up_walk as W   # noqa: E402
import numpy as np             # noqa: E402

C = L.C
MIRROR = 'try: walk left = exact mirror of walk right'
FRONT_FROM = 'try: mirror walk left, cycle 2'
PREV = 'try: walk left, back feet straight up first + back end raised'
NAME = 'try: walk left, back legs rectangle step'
SAFE = .025                    # m: no forward foot travel below this height above the ground


def body_speed(mirror):
    vs = []
    for li in (0, 1):
        n = len(mirror)
        a, Lw = L.air_window(mirror, li)
        s0 = (a + Lw) % n
        ys = np.array([S.fk(mirror[(s0 + t) % n][li], mirror[(s0 + t) % n][4 + li])[0] for t in range(n - Lw)])
        vs.append(abs(np.polyfit(np.arange(len(ys)), ys, 1)[0]))
    return float(np.mean(vs))


def hind_cycle(mirror, li, D, H, back, dz):
    """60 frames (shoulder, knee) for back leg li: D frames on the ground pushing backward, the rest in the air."""
    n = len(mirror)
    a, Lw = L.air_window(mirror, li)
    s0 = (a + Lw) % n
    S0 = n - Lw
    P = [S.fk(mirror[(s0 + t) % n][li], mirror[(s0 + t) % n][4 + li]) for t in range(S0)]
    ys, zs = np.array([p[0] for p in P]), np.array([p[1] for p in P])
    # backward speed on the ground (m per frame, > 0): the body's speed, measured on the front legs' stance (the
    # mirror walk's back feet themselves swing forward again before they lift, which is the problem)
    v = body_speed(mirror)
    mid = s0 + (S0 - 1) / 2
    start = int(round(mid - (D - 1) / 2))
    tpk = int(np.argmax(ys))                             # the mirror's push: from landing to its furthest-back point
    ymid = (ys[0] + ys[tpk]) / 2 + back
    out = [None] * n
    g = (mirror[s0][li], mirror[s0][4 + li])
    zi = np.interp(np.linspace(0, S0 - 1, D), np.arange(S0), zs) - dz
    for t in range(D):
        y = ymid + v * (t - (D - 1) / 2)
        s, k, err = S.ik(y, zi[t], g)
        g = (s, k)
        out[(start + t) % n] = (s, k)
    # air: from the end of the push to the start of the next push
    A = n - D
    p0 = (ymid + v * (D - 1) / 2, zi[-1])
    p1 = (ymid - v * (D - 1) / 2, zi[0])
    pts = S.path_points(p0, p1, H, .003)
    js, g = [], out[(start + D - 1) % n]
    for y, z in pts:
        s, k, _ = S.ik(y, z, g)
        js.append((s, k)); g = (s, k)
    js = np.array(js)
    step = np.abs(np.diff(js, axis=0)).max(1)
    cum = np.concatenate([[0], np.cumsum(step)])
    Dj = cum[-1]
    for j in range(1, A + 1):
        t = Dj * j / (A + 1)
        i = min(max(int(np.searchsorted(cum, t)), 1), len(cum) - 1)
        f = (t - cum[i - 1]) / max(cum[i] - cum[i - 1], 1e-9)
        out[(start + D - 1 + j) % n] = tuple(js[i - 1] + f * (js[i] - js[i - 1]))
    end_err = float(np.abs(js[-1] - np.array(out[start % n])).max())
    return out, dict(stride=100 * v * (D - 1), need=Dj / 6 - 1, air=A, end_err=end_err, start=start % n)


def hind_cycle2(mirror, li, end_shift, land_shift, H, back, dz):
    """Like hind_cycle, but on the ground exactly while the mirror walk's back foot carries weight: from its landing
    to its furthest-back point (after that the mirror foot slides forward low, unloaded: that is the digging). The
    push keeps its timing (the weight shift before each lift stays right); the air time is the rest of the cycle."""
    n = len(mirror)
    a, Lw = L.air_window(mirror, li)
    s0 = (a + Lw) % n
    S0 = n - Lw
    P = [S.fk(mirror[(s0 + t) % n][li], mirror[(s0 + t) % n][4 + li]) for t in range(S0)]
    ys, zs = np.array([p[0] for p in P]), np.array([p[1] for p in P])
    tpk = int(np.argmax(ys))
    start = s0 + land_shift
    D = tpk + 1 + end_shift - land_shift
    v = (ys[tpk] - ys[0]) / tpk
    y_first = ys[0] + v * land_shift + back
    zi = np.interp(np.arange(land_shift, land_shift + D), np.arange(S0), zs) - dz
    out = [None] * n
    g = (mirror[s0][li], mirror[s0][4 + li])
    for t in range(D):
        s, k, _ = S.ik(y_first + v * t, zi[t], g)
        g = (s, k)
        out[(start + t) % n] = (s, k)
    A = n - D
    p0 = (y_first + v * (D - 1), zi[-1])
    p1 = (y_first - v, zi[0])                            # one frame before the first push frame
    p1 = (y_first, zi[0])
    pts = S.path_points(p0, p1, H, .003)
    js, g = [], out[(start + D - 1) % n]
    for y, z in pts:
        s, k, _ = S.ik(y, z, g)
        js.append((s, k)); g = (s, k)
    js = np.array(js)
    cum = np.concatenate([[0], np.cumsum(np.abs(np.diff(js, axis=0)).max(1))])
    Dj = cum[-1]
    for j in range(1, A + 1):
        tt = Dj * j / (A + 1)
        i = min(max(int(np.searchsorted(cum, tt)), 1), len(cum) - 1)
        f = (tt - cum[i - 1]) / max(cum[i] - cum[i - 1], 1e-9)
        out[(start + D - 1 + j) % n] = tuple(js[i - 1] + f * (js[i] - js[i - 1]))
    end_err = float(np.abs(js[-1] - np.array(out[start % n])).max())
    return out, dict(stride=100 * v * (D - 1), need=Dj / 6 - 1, air=A, end_err=end_err, start=start % n, ground=D)


def build2(front, mirror, end_shift, land_shift, H, back, dz, rb_extra):
    rows = [list(r) for r in front]
    info = {}
    for li in L.HIND:
        cyc, inf = hind_cycle2(mirror, li, end_shift, land_shift, H + (rb_extra if li == 2 else 0.), back, dz)
        for t, (s, k) in enumerate(cyc):
            rows[t][li], rows[t][4 + li] = int(round(s)), int(round(k))
        info[L.LEGS[li]] = inf
    rows, clamps, lag = W.finish(rows)
    return rows, clamps, lag, info


def build(front, mirror, D, H, back, dz, rb_extra):
    rows = [list(r) for r in front]
    info = {}
    for li in L.HIND:
        cyc, inf = hind_cycle(mirror, li, D, H + (rb_extra if li == 2 else 0.), back, dz)
        for t, (s, k) in enumerate(cyc):
            rows[t][li], rows[t][4 + li] = int(round(s)), int(round(k))
        info[L.LEGS[li]] = inf
    rows, clamps, lag = W.finish(rows)
    return rows, clamps, lag, info


def foot_paths(trace):
    """from the simulated servo angles: per back leg, (y, z) of the foot relative to its hip, every frame."""
    tr = np.array(trace, float)
    out = {}
    for leg in ('LB', 'RB'):
        si, ki, sg = W.TJ[leg]
        out[leg] = np.array([S.fk(a, b) for a, b in zip(sg * tr[:, 7 + si], sg * tr[:, 7 + ki])])
    return out


def low_forward(P, safe=SAFE):
    """forward (walk direction = toward -y) foot travel while the foot is less than `safe` above its ground level:
    worst single low stretch (cm), and the step height reached (cm)."""
    z = P[:, 1]
    ground = np.percentile(z, 20)
    low = z < ground + safe
    worst, back_most = 0., None
    for t in range(len(P)):
        if low[t]:                                       # how far forward of the furthest-back point of this low stretch
            back_most = P[t, 0] if back_most is None else max(back_most, P[t, 0])
            worst = max(worst, back_most - P[t, 0])
        else:
            back_most = None
    return 100 * worst, 100 * (z.max() - ground)


def planned_paths(rows):
    return {L.LEGS[li]: np.array([S.fk(r[li], r[4 + li]) for r in rows * 3]) for li in L.HIND}


def main():
    if C.KNEE_BEND != 120:
        raise SystemExit(f'knee_limit is {C.KNEE_BEND:g}, not 120')
    res = C.load_results()
    rd = lambda e: [[int(v) for v in (f.split() if isinstance(f, str) else f)] for f in e['frames']]
    st = res['walks'][FRONT_FROM]['bk']
    mirror, front, prev = rd(res['walks'][MIRROR]['bk']), rd(st), rd(res['walks'][PREV]['bk'])
    is_str = isinstance(st['frames'][0], str)
    rules = L.parse_rules(st['rules']); rules.pop('uneven_cm', None); rules['hind_weight'] = 2.0
    for k in ('lb_cycle', 'mirror_of_wkF'):
        rules.pop(k, None)
    C.set_training(feet_kind='v3d4', uneven_cm=0., **rules)
    if C._config().get('knee_limit') != 120:
        raise SystemExit('crab-config.json lost knee_limit 120')

    variants = [('previous (straight up + raised)', None, prev, 0, 0., {})]
    skipped = 0
    for es in (-2, 0):
        for ls in (0, 1):
            for H in (.025, .030, .035):
                for back in (0., .005):
                    for rbx in (0., .005):
                        rows, clamps, lag, info = build2(front, mirror, es, ls, H, back, 0., rbx)
                        ok = all(i['need'] <= i['air'] and i['end_err'] < 3 for i in info.values()) and lag <= 2 \
                            and not L.check_limits(rows) and not clamps
                        if not ok:
                            skipped += 1
                            continue
                        g = info['LB']['ground']
                        variants.append((f'ground {g}/60 (lift {-es} earlier, land {ls} later), up {100*H:.1f}, back +{100*back:.1f}, RB +{100*rbx:.1f}',
                                         dict(es=es, ls=ls, H=H, back=back, rbx=rbx), rows, clamps, lag, dict(info=info, ok=ok)))
    print(f'{skipped} variants skipped (too fast for the servos or outside the limits)', flush=True)
    jobs =[{'rows': v[2], 'clamps': v[3], 'lag': v[4], 'record': True} for v in variants]
    preview = L.Preview(12)
    pool = L.Pool(4, rules, preview.step)
    print(f'Walk left, back legs rectangle step: {len(variants) - 1} variants + the previous walk, flat loose + uneven sand.')
    print('No forward = how far the back foot moves forward while it is less than 2.5 cm above the ground (from the '
          'simulated servo angles; should be ~0).')
    print('3D view: the crabs next to the robot replay the tries; the robot in the middle the best so far.\n', flush=True)
    out, best = [], None
    try:
        for i in range(0, len(jobs), 12):
            rr = pool.run(jobs[i:i + 12])
            for j, r in enumerate(rr):
                name, v, rows, clamps, lag, extra = variants[i + j]
                fp = foot_paths(r[0]['trace'])
                lf = {leg: low_forward(fp[leg]) for leg in fp}
                pp = planned_paths(rows)
                plan_fwd = max(low_forward(pp[leg])[0] for leg in pp)
                sc = L.judge(r)
                m, u = r[0]['m'], r[1]['m']
                ok = extra.get('ok', True) and not L.check_limits(rows)
                o = dict(name=name, v=v, rows=rows, score=sc, lf=lf, plan_fwd=plan_fwd, flat=m, uneven=u, ok=ok,
                         info=extra.get('info'), trace=None)
                out.append(o)
                print(f'{name:58s} score {sc:5.0f} | {100*abs(m["v_fwd"]):.1f} cm/s | forward while low: LB {lf["LB"][0]:.2f}, '
                      f'RB {lf["RB"][0]:.2f} cm (plan {plan_fwd:.2f}) | step height LB {lf["LB"][1]:.1f}, RB {lf["RB"][1]:.1f} | '
                      f'out/drag {L.legs_line(m)}{"" if ok else " | not feasible"}', flush=True)
            cand = [o for o in out if o['v'] and o['ok'] and max(o['lf']['LB'][0], o['lf']['RB'][0]) <= .3]
            if cand:
                best = max(cand, key=lambda o: o['score'])
                pass
    finally:
        pool.close()
    (SCR / 'rect_table.json').write_text(json.dumps([{k: v for k, v in o.items() if k not in ('rows', 'trace')} for o in out],
                                                     default=float), encoding='utf-8')
    if not best:
        print('\nNo variant kept the foot from moving forward while low. Nothing kept.')
        return
    e = copy.deepcopy(st)
    e['frames'] = [' '.join(str(x) for x in f) for f in best['rows']] if is_str else best['rows']
    e['learned'] = f'try 2026-12-17 back legs rectangle step: {best["name"]}'
    e['rules'] = st['rules'] + ' back_rectangle=' + ','.join(f'{k}={v}' for k, v in best['v'].items())
    e['metrics'] = {k: v for k, v in best['flat'].items() if k != 'trace'}
    e['score'] = best['score']
    rs = C.load_results()
    rs.setdefault('walks', {})[NAME] = {'bk': e}
    C.save_results(rs)
    print(f'\nkept as "{NAME}": {best["name"]}')
    print('Done. The walk in use is not changed.')


if __name__ == '__main__':
    main()




