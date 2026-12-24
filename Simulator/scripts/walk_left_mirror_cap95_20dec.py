"""20 Dec (Milan's videos IMG_9254/9255): walk left = the true mirror, but the head-end knees (12, 13, the remounted
ones) capped at 95, exactly as walk right in use caps them. In the true mirror those knees fold to 119 in the swing and
then have to open fast to ~65 before touchdown; on the robot they arrive late (lower leg still slanted in under the body),
while the tail-end knees do the same fine in walk right. Kept by name; the uncapped mirror stays kept too.
    .venv\\Scripts\\python.exe scripts\\walk_left_mirror_cap95_20dec.py [save] [use]
"""
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / 'app'))
import crab_lab as C

NAME = 'walk left = mirror, head-end knees capped 95 (20 Dec)'
SOURCE = 'walk left = true mirror of walk right (20 Dec)'
CAP = 95


def main():
    save, use = 'save' in sys.argv, 'use' in sys.argv
    r = C.load_results()
    mir = r['walks'][SOURCE]['bk']
    rows = [list(row) for row in mir['frames']]
    n = 0
    for row in rows:
        for k in (4, 5):                                    # LF, RF knees = servos 12, 13 (head end)
            if row[k] > CAP:
                row[k] = CAP
                n += 1
    print(f'capped {n} of {2 * len(rows)} head-end knee values at {CAP}')
    C.TRAIN.update(loose_only=True, mass_shift_g=0.)
    C._make_conditions()
    stored = {'bk': rows}
    real = C.task_rows
    C.task_rows = lambda task, g, limit=True: (stored[task], 0) if task in stored else real(task, g, limit)
    g = dict(C.params_of('bk'), **(mir.get('params') or {}))
    g['frames'] = len(rows)
    lab = C.Lab()
    best = C.evaluate(lab, 'bk', g, (0,))
    final = C.evaluate(lab, 'bk', g, tuple(range(len(C.CONDITIONS))))
    m = best.get('metrics', best)
    print('sim:', {k: (round(float(m[k]), 3) if not isinstance(m[k], list) else m[k]) for k in
                   ('v_fwd', 'yaw_rate', 'rock', 'slip', 'clear_legs', 'lift_legs', 'drag_legs') if k in m}, 'score', round(best['score']))
    if save:
        best['check'] = final['all']
        best.pop('trace', None)
        best.pop('all', None)
        best['rows'], best['ratio'] = rows, mir['ratio']
        best['params'] = {k: g[k] for k in C.NAMES if k in g}
        entry = C.result_entry('bk', best)
        entry['learned'] = '20 Dec: true mirror of walk right, head-end knees capped 95'
        entry['label'] = NAME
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
        print('kept:', NAME in chk['walks'], SOURCE in chk['walks'], '| in use:', chk['gaits']['bk'].get('learned'),
              '| frames equal:', chk['gaits']['bk']['frames'] == rows)


if __name__ == '__main__':
    main()
