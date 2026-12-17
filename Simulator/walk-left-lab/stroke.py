import os
﻿"""Stroke analysis of walk right (wkF) vs the walk-left versions, per leg, from the simulated servo angles on flat
loose sand (servo lag included). Headless, 4 workers. Prints a table per walk and writes stroke.json."""
import json, math, sys
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import numpy as np
import lb_cycles as L
import straight_up_walk as W

C = L.C
res = C.load_results()
rd = lambda e: [[int(v) for v in (f.split() if isinstance(f, str) else f)] for f in e['frames']]
W_ = res['walks']
walks = {
    'walk right (wkF)': rd(res['gaits']['wkF']),
    'mirror walk': rd(W_['try: walk left = exact mirror of walk right']['bk']),
    'straight up + raised': rd(W_['try: walk left, back feet straight up first + back end raised']['bk']),
    'rectangle step': rd(W_['try: walk left, back legs rectangle step']['bk']),
    'walk right order': rd(W_['try: walk left, walk right step order']['bk']),
    'trained (tested 21:10)': rd(W_['trained walk left 17 Dec 21:07 (score -584)']['bk']),
}
LEGS = ['LF', 'RF', 'RB', 'LB']
FRONT = {'LF', 'RF'}


def knee_pt(s):
    th = math.radians(s)
    return -C.L1 * math.sin(th), -C.L1 * math.cos(th)


def analyse(rows, trace):
    tr = np.array(trace, float)
    n = len(rows)
    T = len(tr)
    ax = int(np.argmax([abs(tr[-1, i] - tr[-1 - 2 * n, i]) for i in (0, 1)]))
    x = tr[:, ax]
    out = {'frames_in_trace': T, 'n': n, 'axis': 'xy'[ax]}
    # last 2 whole cycles
    t1 = T - 1
    t0 = t1 - 2 * n
    vx = np.gradient(x)                                    # body m per frame (world x)
    travel = np.sign(x[t1] - x[t0])
    out['speed_cm_s'] = 100 * abs(x[t1] - x[t0]) / (2 * n * .024)
    legs = {}
    for leg in LEGS:
        si, ki, sg = W.TJ[leg]
        S_, K_ = sg * tr[:, 7 + si], sg * tr[:, 7 + ki]
        P = np.array([L.fk(a, b) for a, b in zip(S_, K_)])
        Kp = np.array([knee_pt(a) for a in S_])
        dy = np.gradient(P[:, 0])
        # sign between hip-frame y and world x: the one that makes the low (stance) foot stand still
        z = P[:, 1]
        seg = slice(t0, t1)
        ground = np.percentile(z[seg], 20)
        low = z < z[seg].min() + .25 * (z[seg].max() - z[seg].min())
        best = None
        for sgn in ((1, -1) if 'SGN' not in globals() else (SGN,)):
            r = np.abs(vx + sgn * dy)[seg][low[seg]].mean()
            if best is None or r < best[0]:
                best = (r, sgn)
        sgn = best[1]
        wv = (vx + sgn * dy) * travel * 100                # foot world speed along travel, cm/frame (+ = with body)
        fy = sgn * travel * P[:, 0] * 100                  # foot position along travel, relative to hip, cm
        ky = sgn * travel * Kp[:, 0] * 100
        fz, kz = P[:, 1] * 100, Kp[:, 1] * 100
        rake = np.degrees(np.arctan2(fy - ky, -(fz - kz)))  # lower leg from vertical; + = foot ahead of knee (travel)
        # one cycle, touchdown = first low frame after a high stretch
        idx = list(range(t1 - n, t1))
        lowc = [bool(low[t]) for t in idx]
        td = next(i for i in range(n) if lowc[i] and not lowc[i - 1])
        lo = next(i for i in range(td, td + n) if not lowc[i % n])
        st = [idx[(td + i) % n] for i in range(lo - td)]
        air = [idx[(lo + i) % n] for i in range(n - (lo - td))]
        hold = 0
        for t in st:
            if abs(sgn * dy[t] * 100) < .03:               # foot not moving relative to the hip yet
                hold += 1
            else:
                break
        ds = np.gradient(S_); dk = np.gradient(K_)
        # how much of the stance foot motion (along travel) comes from the shoulder vs the knee
        sh_part = kn_part = 0.
        for t in st:
            a, b = S_[t], K_[t]
            y0 = L.fk(a, b)[0]
            sh_part += abs((L.fk(a + ds[t], b)[0] - y0))
            kn_part += abs((L.fk(a, b + dk[t])[0] - y0))
        push = fy[st[-1]] - fy[st[0]]                      # foot moves backward relative to hip = pushes body forward
        slipw = wv[st]
        # air: height and forward travel while low
        hz = fz[air] - fz[st].mean()
        up2 = next((i for i, h in enumerate(hz) if h > 2.), None)
        fwd_low = 0.
        prev = fy[st[-1]]
        for i, t in enumerate(air):
            if hz[i] < 2.5:
                fwd_low = max(fwd_low, fy[t] - fy[st[-1]])
        legs[leg] = dict(
            sgn=sgn, touchdown=td, liftoff=lo % n, stance=len(st), hold=hold,
            stroke_cm=round(-push, 2),
            foot_ahead_hip_td=round(fy[st[0]], 1), foot_ahead_hip_lo=round(fy[st[-1]], 1),
            rake_td=round(rake[st[0]], 0), rake_mid=round(rake[st[len(st) // 2]], 0), rake_lo=round(rake[st[-1]], 0),
            stance_from_shoulder=round(sh_part / max(sh_part + kn_part, 1e-9), 2),
            foot_world_mean=round(float(np.mean(slipw)), 3), foot_world_min=round(float(np.min(slipw)), 3),
            foot_world_max=round(float(np.max(slipw)), 3),
            sink_cm=round(float(fz[st].min() - fz[st][0]), 2),
            air_height=round(float(hz.max()), 1), frames_to_2cm=up2,
            fwd_while_below_2_5=round(float(fwd_low), 2),
            land_vs_lift=round(fy[st[0]] - fy[st[-1]], 1),
            sh_range=(round(float(S_[idx].min())), round(float(S_[idx].max()))),
            kn_range=(round(float(K_[idx].min())), round(float(K_[idx].max()))),
            curve=[(round(float(S_[t])), round(float(K_[t])), round(float(fy[t]), 1), round(float(fz[t]), 1),
                    int(low[t])) for t in idx],
        )
    out['legs'] = legs
    out['order'] = ' -> '.join(sorted(LEGS, key=lambda l: (legs[l]['liftoff'] - legs['LF']['liftoff']) % n))
    return out


if __name__ == '__main__':
    st = res['gaits']['wkF']
    rules = L.parse_rules(st['rules']); rules.pop('uneven_cm', None)
    C.set_training(feet_kind='v3d4', uneven_cm=0., **rules)
    assert C._config().get('knee_limit') == 120 and C.KNEE_BEND == 120
    old = L.CONDS[:]
    L.CONDS[:] = [L.cond_index('flat loose')]
    pool = L.Pool(4, rules, None)
    names = list(walks)
    try:
        rr = pool.run([{'rows': walks[nm], 'clamps': 0, 'lag': 0., 'record': True} for nm in names])
    finally:
        pool.close()
    json.dump({nm: r[0]['trace'] for nm, r in zip(names, rr)}, open(r'stroke_traces.json', 'w'))
    allout = {}
    for nm, r in zip(names, rr):
        a = analyse(walks[nm], r[0]['trace'])
        m = r[0]['m']
        a['metrics'] = {k: m[k] for k in m if isinstance(m[k], (int, float))}
        allout[nm] = a
        print(f'\n== {nm}: {a["speed_cm_s"]:.1f} cm/s, step order (lift-off) {a["order"]}, trace {a["frames_in_trace"]} frames')
        for leg in LEGS:
            g = a['legs'][leg]
            print(f'  {leg}[{g["sgn"]:+d}]: down {g["touchdown"]:2d}-{g["liftoff"]:2d} ({g["stance"]} fr), hold {g["hold"]}, stroke {g["stroke_cm"]:+.1f} cm '
                  f'(foot {g["foot_ahead_hip_td"]:+.1f} -> {g["foot_ahead_hip_lo"]:+.1f} cm ahead of hip), lower leg rake '
                  f'{g["rake_td"]:+.0f}/{g["rake_mid"]:+.0f}/{g["rake_lo"]:+.0f} deg, shoulder share {g["stance_from_shoulder"]:.2f}, '
                  f'foot world {g["foot_world_min"]:+.2f}..{g["foot_world_max"]:+.2f} cm/fr, sinks {g["sink_cm"]:+.1f}, air '
                  f'{g["air_height"]:.1f} cm (2 cm after {g["frames_to_2cm"]} fr), fwd low {g["fwd_while_below_2_5"]:.1f}, '
                  f'sh {g["sh_range"]} kn {g["kn_range"]}', flush=True)
        print('  sim: ' + L.legs_line(m))
    json.dump({nm: r[0]['trace'] for nm, r in zip(names, rr)}, open(r'stroke_traces.json', 'w'))
    json.dump(allout, open(r'stroke.json', 'w'), default=float)



