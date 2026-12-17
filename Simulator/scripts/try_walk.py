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
    lift=.030,          # planned step height (the foot sinks about 1 cm, so 3 cm planned = about 2 cm out)
    trail=.008,         # trailing feet this much further out along the walk (no knee folded under the body)
    # kick=.015,        # swing='kick' only: how far (m) the lower leg swings out past the landing point (0-.025)
    # tuck=.5,          # swing='reach' only: how far the foot is pulled in toward the hip mid-swing (0-0.8)
    # stride=.03,       # step length
    # frames=48,        # frames per step cycle (24 ms each)
)
RULES = dict(           # training rules (as in train_crab.py); they also decide the swing shape
    feet_kind='v3d4',   # v3 legs with the 30 mm disc v4
    swing='step',       # 'step': up, forward, down, the foot still over the sand going up and down | 'reach': up,
                        # lower leg folds in, swing folded, reach out, plant (set tuck in CHANGE) | 'box' | 'elegant'
    lift_cm=2.0, drag=3.0, slip=3.0, glide_mm=8., tilt_mm=6., lean_cm=0., hold=True, min_duty=.75,
    pattern='wave', robust=False, uneven_cm=0., check_uneven_cm=1.0, min_cm_s=2.0, steady=1.0,
    step_up=.4,         # 'step': share of the swing going straight up (and down): time for the knee to lift
    trail_cm=.5,        # cm: the trailing legs must come this much higher out of the sand than lift_cm
    blend=0., smooth=0., shift_time=0.,   # smoothness (see train_crab.py: BLEND, SMOOTH, SHIFT_TIME)
    overlap=0., min_stride_cm=0., min_tuck=0., min_reach_cm=0., min_kick_cm=0., kick_trailing=False, spin_style='trot', spin_deg_s=20., spin_order='with',   # overlapping steps, minimum step length and tuck (see train_crab.py)
    mirror=True,        # True: walk left = walk right in a mirror (quick). False: walk right and walk left are tried
                        # and learned each on their own (CHANGE is set on both; learning takes twice as long)
)
FLOORS = ('flat loose', 'uneven', 'hard')   # which of: 'flat loose', 'flat packed', 'uneven', 'hard'
LEARN_ROUNDS = 12       # > 0: then let it learn this many rounds (8 walks each, on flat loose and packed sand): ~5 min
NAME = 'lift 2 cm, planted step'  # kept as "try: <NAME>"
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
    """params: per walk ('wkF', and 'bk' when it is learned on its own) the numbers to try."""
    lab = C.Lab()
    lab.find_feet()
    print(f'\n{title}')
    for name in FLOORS:
        ci = floor_index(name)
        scores = []
        for walk in params:
            res = C.evaluate(lab, walk, dict(C.params_of(walk), **params[walk]), (ci,))
            scores.append(f'{res["score"]:.0f}')
            for task, r in ((walk, res), ('bk', res.get('pair'))):
                if not r:
                    continue
                m = r['metrics']
                legs = ', '.join(f'{CRAB[l]} {o:+.1f}/{d:.1f}' for l, o, d in zip(C.LEGS, m.get('clear_legs') or [0] * 4,
                                                                             m.get('drag_legs') or [0] * 4))
                print(f'  {name:11s} {C.TASKS[task]["label"]:16s} {100 * abs(m["v_fwd"]):4.1f} cm/s, slips {100 * m.get("slip", 0):3.0f}%,'
                      f' rocks {m["rock"]:.1f} deg{"  FELL" if m["fell"] else ""} | out of the sand / drags (cm): {legs}')
        print(f'  {"":11s} score {" / ".join(scores)}')


def main():
    t0 = time.perf_counter()
    rules = dict(RULES)
    feet, uneven = rules.pop('feet_kind'), rules.pop('uneven_cm')
    C.set_training(feet_kind=feet, uneven_cm=uneven, **rules)
    walks = ['wkF'] if C.mirrored() else ['wkF', 'bk']
    results = C.load_results()
    src = results['gaits'] if not START else results.get('walks', {}).get(START)
    if not src or 'wkF' not in src:
        raise SystemExit(f'No walk "{START}" (pick_walk.py lists them)')
    before = {w: dict((src.get(w) or src['wkF'])['params']) for w in walks}
    tried = {w: C.params_of(w, C.to_unit({**C.params_of(w), **before[w], **CHANGE})) for w in walks}
    how = 'mirrored' if C.mirrored() else 'walk right and left each on their own'
    show(before, f'Walk as it is ({START or "in use"}), with these rules ({how}):')
    show(tried, 'With the changes: ' + ', '.join(f'{k} = {v}' for k, v in CHANGE.items()))
    best = {}
    if LEARN_ROUNDS:
        workers = max(1, min(8, (os.cpu_count() or 2) - 1))
        pool = C.CrabPool(workers)
        try:
            for w in walks:
                print(f'\nLearning {C.TASKS[w]["label"]}: {LEARN_ROUNDS} rounds x 8 walks on flat loose and packed sand '
                      f'({workers} crabs)...')
                best[w] = C.learn(pool.evaluate_many, w, generations=LEARN_ROUNDS, popsize=8, start=tried[w])
        finally:
            pool.close()
        tried = {w: best[w]['params'] for w in walks}
        show(tried, 'After learning:')
    lab = None
    walk = {}
    for w in walks:
        if w not in best:
            lab = lab or C.Lab()
            best[w] = C.evaluate(lab, w, dict(C.params_of(w), **tried[w]), (0, 1))
            best[w]['params'] = tried[w]
        best[w].pop('trace', None)
        walk[w] = C.result_entry(w, best[w])
        if best[w].get('pair'):
            walk['bk'] = C.result_entry('bk', dict(best[w]['pair'], params=best[w]['params']))
    results = C.load_results()
    results.setdefault('walks', {})[f'try: {NAME}'] = walk
    C.save_results(results)
    print(f'\nKept as "try: {NAME}" ({(time.perf_counter() - t0) / 60:.1f} min). Pick it with pick_walk.py to watch it or '
          'send it to the robot.')


if __name__ == '__main__':
    main()
