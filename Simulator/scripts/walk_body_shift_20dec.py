"""Milan 20 Dec: the arm hangs out to the dog's left (crab front) and pulls the crab over; a weight on the crab's
back-left foot (dog right-back) fixed it on the robot. This does the same with the body: the walks that worked before the
arm, with the body shifted over its feet toward the dog's RIGHT and the TAIL by the arm's centre-of-mass offset
(77 g arm: 9.3 mm toward dog-left, 4.3 mm toward the head) x PCT.

How: every frame, every leg: joint angles -> foot (forward kinematics), the foot moved, angles back (inverse
kinematics); timing, lift and stride stay. The legs only swing in the body's front-back plane (no sideways joint), so the
sideways part is done by leaning the body: the dog's left legs a little longer, the right legs shorter (the leg planes
tilt and the feet move toward the arm side under the body). The head-tail part: feet toward the head = body toward the
tail. Walk right keeps its front-knee cap of 95.

    .venv\\Scripts\\python.exe scripts\\walk_body_shift_20dec.py            (sim check only)
    .venv\\Scripts\\python.exe scripts\\walk_body_shift_20dec.py save       (+ keep the shifted walks by name)
"""
import math
import os
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / 'app'))
import crab_lab as C

SHIFT_X_MM, SHIFT_Y_MM = 9.3, 4.3          # arm 77 g: centre of mass moved toward dog-left / head
COM_HEIGHT_MM = 80.                         # centre of mass above the feet (hip height ~90 mm, COM ~11 mm under the hips)
TRACK_MM = 94.                              # left feet to right feet
SOURCES = {'wkF': ('walk right as before remount (front knees capped 95)', 95),
           'bk': ('walk left = true mirror of walk right (20 Dec)', None)}
NAMES = {'wkF': 'walk right capped 95, body shift {p}% (20 Dec)', 'bk': 'walk left mirror, body shift {p}% (20 Dec)'}
LEGS_TXT = ['LF', 'RF', 'RB', 'LB']
PCTS = (0, 50, 75, 100, 150) if 'save' not in sys.argv else (50, 75, 100, 150)


def fk(s, k):
    thigh = math.radians(s)
    shin = math.radians(k - 90 - C.KNEE_SHIFT) + thigh
    ky, kz = -C.L1 * math.sin(thigh), -C.L1 * math.cos(thigh)
    return ky - C.L2 * math.sin(shin), kz - C.L2 * math.cos(shin)


def shifted(rows, pct, knee_cap):
    roll = (TRACK_MM / 2) * math.tan(math.atan(SHIFT_X_MM * pct / 100 / COM_HEIGHT_MM)) / 1000   # m per side
    dy = SHIFT_Y_MM * pct / 100 / 1000
    out, worst = [], 0.
    for row in rows:
        new = list(row)
        for i, leg in enumerate(C.LEGS):
            y, z = fk(row[i], row[4 + i])
            dz = roll if C.LEFT[leg] else -roll           # left legs longer
            s, k, _ = C.ik(y + dy, z - dz, C.FRONT[leg])
            (lo, hi), (zlo, zhi) = C.leg_limits(leg)
            klo, khi = max(C.KNEE_LIMIT[0], zlo), min(C.KNEE_LIMIT[1], zhi)
            if knee_cap and C.FRONT[leg]:
                khi = min(khi, knee_cap)
            new[i], new[4 + i] = round(min(hi, max(lo, s))), round(min(khi, max(klo, k)))
        out.append(new)
    if pct:
        out = [list(map(int, x)) for x in C.limit_servo_speed(out)]   # no frame step above the servo speed
    d = np.abs(np.diff(np.vstack([out, out[:1]]), axis=0)).max()
    return out, roll, dy, float(d)


def run(task, entry, rows, arm):
    os.environ['CRAB_ARM'] = arm
    real = C.task_rows
    C.task_rows = lambda t, g, limit=True: (rows, 0) if t == task else real(t, g, limit)
    try:
        g = dict(C.params_of(task), **(entry.get('params') or {}))
        g['frames'] = len(rows)
        res = C._evaluate_one(C.Lab(), task, g, (0,))
    finally:
        C.task_rows = real
    return res


def line(m):
    return (f'{100 * abs(m["v_fwd"]):.2f} cm/s, turn {m["yaw_rate"]:+.2f} deg/s, tilt {m["tilt_mean"]:.1f} '
            f'(head up {m["tilt_head_up"]:+.1f}, right down {m["tilt_right_down"]:+.1f}), rock {m["rock"]:.1f}, clear '
            + ' '.join(f'{l} {float(v):.2f}' for l, v in zip(LEGS_TXT, m['clear_legs'])) + ' | drag '
            + ' '.join(f'{l} {float(v):.2f}' for l, v in zip(LEGS_TXT, m['drag_legs'])) + f' | slip {m["slip"]:.2f}'
            + (' FELL' if m['fell'] else ''))


def main():
    save = 'save' in sys.argv
    C.TRAIN.update(loose_only=True, mass_shift_g=0.)
    C._make_conditions()
    r = C.load_results()
    z = C.servo_zero()
    report = {}
    for task, (src, cap) in SOURCES.items():
        # walk right: the one in use (the capped 95 walk); walk left: the true mirror, kept by name
        entry = r['gaits']['wkF'] if task == 'wkF' else r['walks'][src][task]
        base = [list(x) for x in entry['frames']]
        # round trip check: fk -> ik of the unchanged frames
        rt, _, _, _ = shifted(base, 0, cap)
        err = max(abs(a - b) for ra, rb in zip(rt, base) for a, b in zip(ra, rb))
        print(f'\n=== {task} from "{src}" ({len(base)} frames, round-trip error {err} deg)')
        for pct in PCTS:
            rows = base if pct == 0 else shifted(base, pct, cap)[0]
            _, roll, dy, dmax = shifted(base, pct, cap)
            d12, d13 = max(x[4] for x in rows), max(x[5] for x in rows)
            m12 = round(130 - d12 - z[12])            # same end-stop sums as before (+- the robot's old calibration)
            m13 = round(130 - d13 - z[13])
            res = {arm: run(task, entry, rows, arm) for arm in ('arm77', '')}
            print(f'  {pct:3d}%: roll {1000 * roll:.1f} mm/side, body {1000 * dy:.1f} mm toward tail; front knees max '
                  f'12: {d12} (end-stop margin ~{m12}), 13: {d13} (~{m13}); biggest frame step {dmax:.0f} deg')
            for arm, res_ in res.items():
                print(f'     {"arm 77 g" if arm else "no arm  "}: {line(res_["metrics"])}  score {res_["score"]:.0f}')
            report[(task, pct)] = (rows, res, roll, dy)
            if save and pct:
                name = NAMES[task].format(p=pct)
                params = dict(entry.get('params') or {})
                params['roll'] = params.get('roll', 0.) + roll
                params['trim'] = params.get('trim', 0.) + dy
                kept = dict(entry, frames=rows, params=params, metrics=res['arm77']['metrics'], score=res['arm77']['score'],
                            learned=f'20 Dec: {name}',
                            note=f'from "{src}": body shifted {pct}% of the 77 g arm offset (roll {1000 * roll:.1f} mm/side, '
                                 f'{1000 * dy:.1f} mm toward the tail), same timing/lift/stride')
                kept.pop('check', None)
                fresh = C.load_results()
                if name in fresh.get('walks', {}):
                    name += ' (2)'
                fresh.setdefault('walks', {})[name] = {task: kept}
                C.save_results(fresh)
                print(f'     kept as "{name}"')


if __name__ == '__main__':
    main()
