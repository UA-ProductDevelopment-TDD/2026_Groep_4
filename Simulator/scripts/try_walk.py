"""Try a walk quickly (a minute or two): change a few numbers or rules, see at once what it does in the simulator, leg by
leg, in both directions. Optionally let it learn for a few minutes with those rules. Use it to see whether an idea goes
the right way before a long training.

▶ Run file. It prints, per kind of floor and both directions: speed, slip, and for every leg how far its point gets out
of the sand on its worst step and how far it drags on with its point still in the sand. The result is kept as a walk
("try: ..."): pick it with pick_walk.py to watch it in the 3D view or send it to the robot.
"""
import os
import sys
import time
from pathlib import Path

# -------------------------------------------------------------------------------------------- settings
START = ''              # '' = the walk in use; or a kept walk (name as pick_walk.py lists it)
CHANGE = dict(          # numbers of the walk to set (leave out what stays): m, or a share of the step cycle
    height=.090,        # hip above the floor (taller: the trailing legs can lift higher near their hip)
    reach=.035,         # feet out from their hips (further: the trailing feet don't pass under the hip)
    # lift=.025,        # planned step height
    # stride=.03,       # step length
    # frames=48,        # frames per step cycle (24 ms each)
)
RULES = dict(           # training rules (as in train_crab.py); they also decide the swing shape
    feet_kind='v3d4',   # v3 legs with the 30 mm disc v4
    swing='box',        # 'box': straight up out of the sand, forward, straight down | 'elegant' | 'high'
    lift_cm=1.0, drag=1.0, slip=1.0, glide_mm=0., tilt_mm=6., lean_cm=0., hold=True, min_duty=.75,
    pattern='wave', robust=False, uneven_cm=0., check_uneven_cm=1.0, min_cm_s=2.0, steady=1.0,
)
FLOORS = ('flat loose', 'uneven', 'hard')   # which of: 'flat loose', 'flat packed', 'uneven', 'hard'
LEARN_ROUNDS = 0        # > 0: then let it learn this many rounds (8 walks each, on flat loose and packed sand): ~5 min
NAME = 'taller, feet further out, box step'  # kept as "try: <NAME>"
# --------------------------------------------------------------------------------------------------------------

here = Path.cwd().resolve()
app = next((d / 'app' for d in [here, *here.parents] if (d / 'app' / 'crab_lab.py').is_file()), None)
if app is None:
    raise SystemExit('crab_lab.py not found: run this from Crab Studio')
sys.path.insert(0, str(app))
import crab_lab as C          # noqa: E402

CRAB = {'LF': 'front right', 'RF': 'back right', 'RB': 'back left', 'LB': 'front left'}


def floor_index(name):
    for i, c in enumerate(C.CONDITIONS):
        n = c['name']
        if name == 'hard' and n.startswith('hard'):
            return i
        if name == 'uneven' and n.startswith('uneven loose'):
            return i
        if name == 'flat loose' and n.startswith('flat loose'):
            return i
        if name == 'flat packed' and n.startswith('flat packed'):
            return i
    raise SystemExit(f'No floor "{name}"')


def show(params, title):
    lab = C.Lab()
    lab.find_feet()
    print(f'\n{title}')
    for name in FLOORS:
        ci = floor_index(name)
        res = C.evaluate(lab, 'wkF', dict(C.params_of('wkF'), **params), (ci,))
        for task, r in (('wkF', res), ('bk', res.get('pair'))):
            if not r:
                continue
            m = r['metrics']
            legs = ', '.join(f'{CRAB[l]} {o:+.1f}/{d:.1f}' for l, o, d in zip(C.LEGS, m.get('clear_legs') or [0] * 4,
                                                                         m.get('drag_legs') or [0] * 4))
            print(f'  {name:11s} {C.TASKS[task]["label"]:16s} {100 * abs(m["v_fwd"]):4.1f} cm/s, slips {100 * m.get("slip", 0):3.0f}%,'
                  f' rocks {m["rock"]:.1f} deg{"  FELL" if m["fell"] else ""} | out of the sand / drags (cm): {legs}')
        print(f'  {"":11s} score {res["score"]:.0f}')


def main():
    t0 = time.perf_counter()
    rules = dict(RULES)
    feet, uneven = rules.pop('feet_kind'), rules.pop('uneven_cm')
    C.set_training(feet_kind=feet, uneven_cm=uneven, **rules)
    results = C.load_results()
    src = results['gaits'] if not START else results.get('walks', {}).get(START)
    if not src or 'wkF' not in src:
        raise SystemExit(f'No walk "{START}" (pick_walk.py lists them)')
    before = dict(src['wkF']['params'])
    tried = C.params_of('wkF', C.to_unit({**C.params_of('wkF'), **before, **CHANGE}))
    show(before, f'Walk as it is ({START or "in use"}), with these rules:')
    show(tried, 'With the changes: ' + ', '.join(f'{k} = {v}' for k, v in CHANGE.items()))
    best = None
    if LEARN_ROUNDS:
        workers = max(1, min(8, (os.cpu_count() or 2) - 1))
        print(f'\nLearning {LEARN_ROUNDS} rounds x 8 walks on flat loose and packed sand ({workers} crabs)...')
        pool = C.CrabPool(workers)
        try:
            best = C.learn(pool.evaluate_many, 'wkF', generations=LEARN_ROUNDS, popsize=8, start=tried)
        finally:
            pool.close()
        tried = best['params']
        show(tried, 'After learning:')
    if best is None:
        best = C.evaluate(C.Lab(), 'wkF', dict(C.params_of('wkF'), **tried), (0, 1))
        best['params'] = tried
    best.pop('trace', None)
    walk = {'wkF': C.result_entry('wkF', best)}
    if best.get('pair'):
        walk['bk'] = C.result_entry('bk', dict(best['pair'], params=best['params']))
    results = C.load_results()
    results.setdefault('walks', {})[f'try: {NAME}'] = walk
    C.save_results(results)
    print(f'\nKept as "try: {NAME}" ({(time.perf_counter() - t0) / 60:.1f} min). Pick it with pick_walk.py to watch it or '
          'send it to the robot.')


if __name__ == '__main__':
    main()
