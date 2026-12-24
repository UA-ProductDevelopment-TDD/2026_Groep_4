"""20 Dec (Milan): walk left = true mirror walks, but dips toward the crab's back-right foot (dog front right: shoulder 9,
knee 13). Test: the true mirror with that one leg made a little taller while its foot is on the ground: shoulder 5
degrees less out and knee 5 degrees less bent (lower leg keeps its angle, upper leg stands steeper: that corner of the
body ~3-4 mm higher). Ramped in/out over 2 frames at touchdown and lift-off; swing frames unchanged.
    .venv\\Scripts\\python.exe scripts\\walk_left_mirror_rb_taller_20dec.py [save] [use]
"""
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / 'app'))
sys.path.insert(0, str(Path(__file__).resolve().parent))
import crab_lab as C
import walk_left_true_mirror_20dec as M

NAME = 'walk left = mirror, back-right leg 5 deg taller in stance (20 Dec)'
SOURCE = 'walk left = true mirror of walk right (20 Dec)'
LEG, DELTA = 1, 5                                          # RF (dog front right) = crab back right: servos 9 and 13


def main():
    save, use = 'save' in sys.argv, 'use' in sys.argv
    r = C.load_results()
    mir = r['walks'][SOURCE]['bk']
    rows = [list(x) for x in mir['frames']]
    lab = C.Lab(); lab.find_feet(); lab.sim.running = False
    feet, _, _ = M.kinematics(lab, rows)
    z = feet[:, LEG, 2]
    stance = z <= z.min() + 0.005
    n = len(rows)
    w = np.where(stance, 1.0, 0.0)
    for k in range(n):                                      # 2-frame ramps either side of the stance
        if not stance[k] and (stance[(k - 1) % n] or stance[(k + 1) % n]):
            w[k] = max(w[k], 0.5)
    for k in range(n):
        d = round(DELTA * w[k])
        rows[k][LEG] += d                                   # RF shoulder is negative when out: +d = less out
        rows[k][4 + LEG] -= d                               # RF knee positive when bent: -d = less bent
    print(f'stance frames {int(stance.sum())}/{n}, changed frames {int((w > 0).sum())}')
    C.TRAIN.update(loose_only=True, mass_shift_g=0.)
    C._make_conditions()
    stored = {'bk': rows}
    real = C.task_rows
    C.task_rows = lambda task, g, limit=True: (stored[task], 0) if task in stored else real(task, g, limit)
    g = dict(C.params_of('bk'), **(mir.get('params') or {}))
    g['frames'] = n
    best = C.evaluate(C.Lab(), 'bk', g, (0,))
    final = C.evaluate(C.Lab(), 'bk', g, tuple(range(len(C.CONDITIONS))))
    m = best.get('metrics', best)
    print('sim taller:', {k: (round(float(m[k]), 3) if not isinstance(m[k], list) else m[k]) for k in
                          ('v_fwd', 'rock', 'slip', 'clear_legs', 'drag_legs', 'tilt_mean') if k in m}, 'score', round(best['score']))
    mm = mir.get('metrics', {})
    print('sim mirror:', {k: mm.get(k) for k in ('v_fwd', 'rock', 'slip', 'clear_legs', 'drag_legs', 'tilt_mean')})
    if save:
        best['check'] = final['all']
        best.pop('trace', None)
        best.pop('all', None)
        best['rows'], best['ratio'] = rows, mir['ratio']
        best['params'] = {k: g[k] for k in C.NAMES if k in g}
        entry = C.result_entry('bk', best)
        entry['learned'] = '20 Dec: true mirror, back-right leg 5 deg taller in stance'
        entry['label'] = NAME
        r = C.load_results()
        before = sorted(r['walks'])
        r['walks'][NAME] = {'bk': entry}
        if use:
            r['gaits']['bk'] = entry
            r.setdefault('feet_gaits', {}).setdefault(C.feet(), {})['bk'] = entry
        C.save_results(r)
        if use:
            C.write_skill_table(r)
            print('reload:', C.notify_studio())
        chk = C.load_results()
        print('kept:', NAME in chk['walks'], '| others kept:', all(b in chk['walks'] for b in before),
              '| in use:', chk['gaits']['bk'].get('learned'), '| wkF:', chk['gaits']['wkF'].get('learned'))


if __name__ == '__main__':
    main()
