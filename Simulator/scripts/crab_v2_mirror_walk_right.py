"""Crab walk v2 C (Milan, 18 Dec): walk left made from walk RIGHT, which works on the robot.

Walk right's trailing legs (dog back legs RB, LB) move: lower leg in while in the air, down there, then during the
stance the lower leg turns out to almost vertical (the push), lift, repeat. Walk left uses the same movement on its
trailing legs (dog front legs): every joint path of the walk right in use (wkF) mirrored front <-> back
(LB -> LF, RB -> RF, LF -> LB, RF -> RB; shoulder and knee angles change sign), same timing (24 ms a frame, the
frames as walk right has them). The leading legs come from walk right's leading legs the same way, so the order of
the steps (one foot up at a time) stays exactly as in walk right.
Knees are kept inside the Studio's joint limits (front knee at most 109).
    .venv\\Scripts\\python.exe scripts\\crab_v2_mirror_walk_right.py [save] [use]
"""
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / 'app'))
import crab_lab as C

NAME = 'v2: walk left C (walk-right trailing path)'
FRONT_KNEE_MAX = 140                                       # front knees remounted 18 Dec: room to ~138
MIRROR = {0: 3, 1: 2, 2: 1, 3: 0}                          # LF <- LB, RF <- RB, RB <- RF, LB <- LF


def mirrored(frames):
    out = []
    for r in frames:
        row = [0] * 8
        for i, j in MIRROR.items():
            row[i] = -r[j]
            row[4 + i] = -r[4 + j]
        for i in (0, 1):                                    # front knees: inside the Studio's limits
            row[4 + i] = max(-FRONT_KNEE_MAX, min(FRONT_KNEE_MAX, row[4 + i]))
        out.append(row)
    return out


def main():
    save, use = 'save' in sys.argv, 'use' in sys.argv
    r = C.load_results()
    wk = r['gaits']['wkF']
    rows = mirrored(wk['frames'])
    print(f'walk right in use: {wk.get("learned")}, {len(wk["frames"])} frames, ratio {wk["ratio"]}')
    print('\nwalk right trailing LB  ->  walk left C trailing LF  (shoulder, knee)')
    for k in range(len(rows)):
        a, b = wk['frames'][k], rows[k]
        print(f'{k:2d} | wkF LB {a[3]:5d} {a[7]:5d} | C LF {b[0]:5d} {b[4]:5d}')

    C.TRAIN.update(loose_only=True, mass_shift_g=0.)
    C._make_conditions()
    stored = {'bk': rows, 'wkF': wk['frames']}
    real = C.task_rows
    C.task_rows = lambda task, g, limit=True: (stored[task], 0) if task in stored else real(task, g, limit)
    g = dict(C.params_of('bk'), **wk['params']) if wk.get('params') else C.params_of('bk')
    g['frames'] = len(rows)
    lab = C.Lab()
    best = C.evaluate(lab, 'bk', g, (0,))
    final = C.evaluate(lab, 'bk', g, tuple(range(len(C.CONDITIONS))))
    print()
    for c, m in zip(C.CONDITIONS, final['all']):
        print(f'  {c["name"][:32]:32s} v {100 * abs(m["v_fwd"]):.1f} cm/s clear {m["clear_legs"]} drag '
              f'{[round(float(x), 2) for x in m["drag_legs"]]} margin_min {m["margin_min_mm"]:.0f} '
              f'rock {m.get("rock", 0):.1f} fell {m["fell"]}')
    print('score (loose sand)', round(best['score']))
    if save:
        best['check'] = final['all']
        best.pop('trace', None)
        best.pop('all', None)
        best['rows'], best['ratio'] = rows, wk['ratio']
        best['params'] = {k: g[k] for k in C.NAMES if k in g}
        entry = C.result_entry('bk', best)
        entry['learned'] += ' v2 C mirrored walk right'
        r = C.load_results()
        r['walks'][NAME] = {'bk': entry}
        if use:
            r['gaits']['bk'] = entry
            r.setdefault('feet_gaits', {}).setdefault(C.feet(), {})['bk'] = entry
        C.save_results(r)
        if use:
            C.write_skill_table(r)
            print('reload:', C.notify_studio())
        chk = C.load_results()
        print('kept:', NAME in chk['walks'], '| in use:', chk['gaits']['bk'].get('learned'))


if __name__ == '__main__':
    main()
