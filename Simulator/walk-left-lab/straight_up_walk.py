"""Walk left: back feet STRAIGHT UP first, then across, then straight down; and the back end raised.

Starts from 'try: mirror walk left, cycle 2'. The front legs keep their frames exactly. The two back legs (leading when
walking left) get a new air phase: the foot rises straight up (no sideways travel), swings across to its landing point
and comes straight down, timed so no joint has to move more than 6 degrees per 24 ms frame (the servos can follow it).
Their standing pose can also be lowered / pulled in, which raises the back end of the body (on the robot the back end
sits low and those legs stand splayed out).

A grid of variants (lift height, frames taken for the swing, back end raised, feet pulled in) is tried on flat loose and
uneven loose sand. Each is measured from the simulated servo angles: how far the back foot moves sideways in its first
2 cm up, how level the body is, lift and drag of every foot. The 3D view replays the tries (crabs next to the robot) and
the best so far (the robot in the middle). Kept: 'try: walk left, back feet straight up first' (best) and
'try: walk left, back end raised only' (best with the old swing). The walk in use is NOT changed here.
"""
import copy, json, math, os, sys, time
from pathlib import Path

RUN_LIMIT = 7200
SCR = Path(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, str(SCR))
import lb_cycles as L          # noqa: E402
import straightup as S         # noqa: E402
import numpy as np             # noqa: E402

C = L.C
START = 'try: mirror walk left, cycle 2'
NAME = 'try: walk left, back feet straight up first'
NAME_PITCH = 'try: walk left, back end raised only'
UPS = (.020, .025, .030)
EXTS = (2, 3, 4)
DZS = (0., .005, .010)        # m: back feet this much lower under the hip = back end this much higher
DYS = (0., .005)              # m: back feet pulled in toward the hip (less splayed)


def shift_stance(rows, dz, dy):
    rows = [list(r) for r in rows]
    if not dz and not dy:
        return rows
    for li in L.HIND:
        g = (rows[0][li], rows[0][4 + li])
        for r in rows:
            y, z = S.fk(r[li], r[4 + li])
            y = y + dy if y < 0 else y - dy           # toward the hip
            s, k, _ = S.ik(y, z - dz, (r[li], r[4 + li]))
            r[li], r[4 + li] = int(round(s)), int(round(k))
    return rows


def finish(rows):
    """clip to the firmware limits, then the 6 deg/frame servo limit; returns rows, clamps, lag."""
    a = np.array(rows, float)
    clamps = 0
    for li, leg in enumerate(L.LEGS):
        sh = L.LIM['sh_front'] if C.FRONT[leg] else L.LIM['sh_hind']
        kn = L.LIM['kn_front'] if C.FRONT[leg] else L.LIM['kn_hind']
        for col, (lo, hi) in ((li, sh), (4 + li, kn)):
            clamps += int(((a[:, col] < lo) | (a[:, col] > hi)).sum())
            a[:, col] = np.clip(a[:, col], lo, hi)
    out = a.copy()
    for _ in range(4):
        for t in range(len(out)):
            out[t] = out[t - 1] + np.clip(a[t] - out[t - 1], -6, 6)
    out = np.round(out).astype(int)
    return out.tolist(), clamps, float(np.abs(out - a).max())


# trace: x y z, quaternion (4), then joint degrees in this order (sim joint signs)
TJ = {'LB': (0, 1, 1), 'LF': (2, 3, 1), 'RB': (4, 5, -1), 'RF': (6, 7, -1)}


def analyse(trace):
    """from the simulated servo angles: per back leg, sideways travel during the first 2 cm of each lift (cm, worst
    step), and the body's mean tilt (deg) along the walk."""
    import pybullet as p
    out = {}
    tr = np.array(trace, float)
    eul = np.array([p.getEulerFromQuaternion(q) for q in tr[:, 3:7]])
    out['roll'] = float(np.degrees(eul[:, 0]).mean())
    out['pitch'] = float(np.degrees(eul[:, 1]).mean())
    for leg in ('LB', 'RB'):
        si, ki, sg = TJ[leg]
        sh, kn = sg * tr[:, 7 + si], sg * tr[:, 7 + ki]
        P = np.array([S.fk(a, b) for a, b in zip(sh, kn)])
        z = P[:, 1]
        base = np.percentile(z, 10)
        worst, n = 0., len(z)
        t = 1
        while t < n:
            if z[t - 1] < base + .003 <= z[t]:          # foot starts to rise
                t0 = t - 1
                while t < n and z[t] < z[t0] + .02:
                    t += 1
                if t < n:
                    worst = max(worst, float(np.abs(P[t0:t + 1, 0] - P[t0, 0]).max()))
            t += 1
        out[leg + '_side_cm'] = 100 * worst
    return out


def main():
    if C.KNEE_BEND != 120:
        raise SystemExit(f'knee_limit is {C.KNEE_BEND:g}, not 120')
    res = C.load_results()
    st = res['walks'][START]['bk']
    rules = L.parse_rules(st['rules']); rules.pop('uneven_cm', None); rules['hind_weight'] = 2.0
    for k in ('lb_cycle', 'mirror_of_wkF'):
        rules.pop(k, None)
    C.set_training(feet_kind='v3d4', uneven_cm=0., **rules)
    if C._config().get('knee_limit') != 120:
        raise SystemExit('crab-config.json lost knee_limit 120')
    is_str = isinstance(st['frames'][0], str)
    base = [[int(v) for v in (f.split() if is_str else f)] for f in st['frames']]
    wk = [[int(v) for v in (f.split() if isinstance(f, str) else f)] for f in res['gaits']['wkF']['frames']]

    variants = [('cycle 2 (in use)', dict(up=None, ext=None, dz=0., dy=0.))]
    for dz in DZS[1:]:
        for dy in DYS:
            variants.append((f'raised {100*dz:.1f} cm, in {100*dy:.1f} cm, old swing', dict(up=None, ext=None, dz=dz, dy=dy)))
    for up in UPS:
        for ext in EXTS:
            for dz in DZS:
                for dy in DYS:
                    variants.append((f'up {100*up:.1f} cm, swing +{2*ext} frames, raised {100*dz:.1f}, in {100*dy:.1f}',
                                     dict(up=up, ext=ext, dz=dz, dy=dy)))
    jobs, built = [], []
    for name, v in variants:
        rows = shift_stance(base, v['dz'], v['dy'])
        ok = True
        if v['up'] is not None:
            for li in L.HIND:
                rows, info = S.reshape(rows, li, up=v['up'], top_extra=.005, e1=v['ext'], e2=v['ext'])
                ok = ok and info['need'] <= info['frames'] and info['end_err'] < 3
        rows, clamps, lag = finish(rows)
        built.append((name, v, rows, clamps, lag, ok))
        jobs.append({'rows': rows, 'clamps': clamps, 'lag': lag, 'record': True})
    jobs.append({'rows': wk, 'clamps': 0, 'lag': 0., 'record': True})     # walk right, for the body tilt reference

    preview = L.Preview(12)
    pool = L.Pool(max(1, min(12, (os.cpu_count() or 2) - 2)), rules, preview.step)
    print(f'Walk left, back feet straight up first: {len(variants)} variants from "{START}" on flat loose + uneven sand.')
    print('3D view: the crabs next to the robot replay the tries; the robot in the middle the best so far.\n', flush=True)
    try:
        out, best = [], None
        for i in range(0, len(jobs), 12):
            chunk = jobs[i:i + 12]
            rr = pool.run(chunk)
            for j, r in enumerate(rr):
                k = i + j
                a = analyse(r[0]['trace'])
                if k == len(variants):
                    wk_tilt = a
                    print(f'walk right (reference): body tilt roll {a["roll"]:+.1f} / pitch {a["pitch"]:+.1f} deg', flush=True)
                    continue
                name, v, rows, clamps, lag, ok = built[k]
                sc = L.judge(r)
                side = max(a['LB_side_cm'], a['RB_side_cm'])
                out.append(dict(name=name, v=v, rows=rows, score=sc, side=side, tilt=a, flat=r[0]['m'], uneven=r[1]['m'],
                                ok=ok, lag=lag, clamps=clamps, trace=r[0]['trace']))
                m = r[0]['m']
                print(f'{name:48s} score {sc:5.0f} | {100*abs(m["v_fwd"]):.1f} cm/s | back feet sideways in first 2 cm: '
                      f'LB {a["LB_side_cm"]:.1f}, RB {a["RB_side_cm"]:.1f} cm | tilt {a["roll"]:+.1f}/{a["pitch"]:+.1f} | '
                      f'out/drag {L.legs_line(m)}{"" if ok else " | too fast, skipped"}', flush=True)
            cand = [o for o in out if o['ok'] and o['v']['up'] is not None]
            if cand:
                best = max(cand, key=lambda o: o['score'] - 100 * max(0., o['side'] - .3))
                preview.offer([r[0]['trace'] for r in rr], best['trace'])
    finally:
        pool.close()

    def keep(o, name):
        bad = L.check_limits(o['rows'])
        if bad:
            print(f'NOT kept {name}: limit problems {bad[:3]}')
            return
        e = copy.deepcopy(st)
        e['frames'] = [' '.join(str(x) for x in f) for f in o['rows']] if is_str else o['rows']
        e['learned'] = f'try 2026-12-17 {name[5:]}: {o["name"]}'
        e['rules'] = st['rules'] + f' back_feet_up={o["v"]["up"]} back_raised_cm={100*o["v"]["dz"]:.1f} back_in_cm={100*o["v"]["dy"]:.1f}'
        e['metrics'] = {k: v for k, v in o['flat'].items() if k != 'trace'}
        e['score'] = o['score']
        rs = C.load_results()
        rs.setdefault('walks', {})[name] = {'bk': e}
        C.save_results(rs)
        print(f'kept as "{name}": {o["name"]}')

    pitch_only = [o for o in out if o['v']['up'] is None and o['v']['dz'] > 0]
    print()
    keep(best, NAME)
    if pitch_only:
        keep(max(pitch_only, key=lambda o: o['score']), NAME_PITCH)
    (SCR / 'straight_up_table.json').write_text(json.dumps(
        [{k: v for k, v in o.items() if k not in ('rows', 'trace')} for o in out] + [{'name': 'walk right', 'tilt': wk_tilt}],
        default=float), encoding='utf-8')
    print('\nDone. The walk in use is not changed.')


if __name__ == '__main__':
    main()


