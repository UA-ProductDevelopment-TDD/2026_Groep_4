"""Milan 20 Dec (anti-tip): train walk right AND walk left (each on its own, no mirror) WITH THE ARM AS WEIGHT (77 g, taped in the
rest pose: Robot control → Move → Arm weight → Whole arm 77 g must be selected), on flat loose dry sand only.

Same recipe as the walk right that works (scripts/train_both_like_walk_right.py: kick swing, every foot 3 cm up, at
least 2 cm/s, one leg at a time, 40 rounds of 16), each starting from the walk in use now.
The results are only KEPT, by name: 'walk right with arm 77 g (20 Dec)' and 'walk left with arm 77 g (20 Dec)'.
The walks in use do not change; no Arduino file is written; the training settings are put back at the end.
3D view: the crabs next to the robot replay the tries of each round (with the arm), the robot the best so far.
"""
import os
import sys
import time
from pathlib import Path

GENERATIONS = 40
POPULATION = 16
PREVIEW = True
NAMES = {'wkF': 'walk right trained with arm, anti-tip (20 Dec)', 'bk': 'walk left trained with arm, anti-tip (20 Dec)'}
START = {'wkF': 'walk right capped 95, body shift 50% (20 Dec)', 'bk': 'walk left mirror, body shift 75% (20 Dec)'}
# the 17 Dec walk-right recipe (as in train_both_like_walk_right.py), loose dry sand only
RECIPE = dict(min_cm_s=2., lift_cm=3., swing='kick', pattern='wave', uneven_cm=0., check_uneven_cm=1.,
              robust=False, slip=3., drag=3., hold=True, min_duty=.75, glide_mm=8., tilt_mm=6., mirror=False, step_up=.4,
              trail_cm=.5, trail_weight=1., hind_weight=1., trail_lift=1., blend=0., smooth=0., shift_time=0.,
              overlap=.08, min_stride_cm=3., min_tuck=0., min_reach_cm=2.5, spin_style='steps', spin_deg_s=4.,
              spin_order='with', min_kick_cm=1.5, kick_trailing=False, lean_cm=0., loose_only=True,
              mass_shift_g=0., elegance=1., walk_cm_s=5., fast_cm_s=15.,
              steady=2.5, balance_weight=3., yaw_weight=3., learn_lean=True)   # anti-tip: rocking/tilt/balance and turning count more

here = Path.cwd().resolve()
app = next((d / 'app' for d in [here, *here.parents] if (d / 'app' / 'crab_lab.py').is_file()), None)
if app is None:
    app = Path(__file__).resolve().parents[1] / 'app'
sys.path.insert(0, str(app))
import crab_lab as C          # noqa: E402

try:
    from bittle_sim import ctx    # noqa: E402  (only inside Crab Studio: the 3D preview)
except ImportError:
    ctx = None
clock = time.perf_counter


class Preview:
    HOLD = 20

    def __init__(self, count):
        cols, rows = 4, (count + 3) // 4
        self.spots = [(.5 + .4 * (k % cols), (k // cols - (rows - 1) / 2) * .5) for k in range(count)]
        ctx.crowd_setup([list(s) for s in self.spots])
        self.rate = ctx.rate(50)
        self.tries, self.best, self.waiting, self.k = [], None, None, 0

    def offer(self, results, best):
        self.waiting = ([r.get('trace') for r in results] if len(results) > 1 else None, best.get('trace'))

    def step(self):
        length = max([len(t) for t in self.tries if t] + [len(self.best or [])] + [0])
        if self.waiting and (self.k >= length + self.HOLD or not length):
            tries, best = self.waiting
            self.tries, self.waiting, self.k = (tries or self.tries), None, 0
            self.best = best or self.best
            length = max([len(t) for t in self.tries if t] + [len(self.best or [])] + [0])
        poses = {}
        if self.best:
            poses['main'] = self.best[min(self.k, len(self.best) - 1)]
        for n, trace in enumerate(self.tries[:len(self.spots)], 1):
            if trace:
                f = trace[min(self.k, len(trace) - 1)]
                x, y = self.spots[n - 1]
                poses[f'try-{n}'] = [f[0] + x, f[1] + y] + f[2:]
        if poses:
            ctx.crowd(poses)
        self.k += 1
        if length and self.k > length + self.HOLD and not self.waiting:
            self.k = 0
        self.rate.sleep()

    def close(self):
        ctx.crowd_clear()


def metrics_line(m):
    legs = ['LF', 'RF', 'RB', 'LB']
    return (f'{100 * abs(m["v_fwd"]):.2f} cm/s, tilt {m.get("tilt_mean", 0):.1f} deg, clear ' +
            ' '.join(f'{l} {float(v):.1f}' for l, v in zip(legs, m.get('clear_legs', []))) + ' cm, drag ' +
            ' '.join(f'{l} {float(v):.1f}' for l, v in zip(legs, m.get('drag_legs', []))) + f' cm, slip {m.get("slip", 0):.2f}')


def main():
    if C.CLAW or C.arm_model() != 'arm77':
        raise SystemExit('Select Robot control → Move → Claw: Not fitted and Arm weight: Whole arm 77 g first.')
    cfg0 = C._config()
    saved = {k: cfg0[k] for k in ('training', 'sweep') if k in cfg0}
    C.set_training(**RECIPE)
    workers = max(1, min(POPULATION, (os.cpu_count() or 2) - 1))
    print(f'Training with the arm as weight ({C.ARM_MODELS[C.arm_model()]}), model {C.model_path(False).name}, '
          f'on {C.CONDITIONS[0]["name"]}; {GENERATIONS} rounds x {POPULATION} tries, {workers} crabs. Started {time.strftime("%H:%M")}.')
    preview = Preview(POPULATION) if (PREVIEW and ctx is not None) else None
    pool = C.CrabPool(workers, idle=preview.step if preview else None)
    t0 = clock()
    try:
        for task in ('wkF', 'bk'):
            results = C.load_results()
            start = dict(C.params_of(task), **results['walks'][START[task]][task]['params'])
            print(f'\n[{task}] {NAMES[task]}: starting from "{START[task]}"')
            best = C.learn(pool.evaluate_many, task, generations=GENERATIONS, popsize=POPULATION, start=start,
                           record=bool(preview), on_round=(lambda t, g, rs, b: preview.offer(rs, b)) if preview else None)
            best.pop('trace', None)
            entry = C.result_entry(task, best)
            entry['learned'] = f'{time.strftime("%Y-%m-%d %H:%M")} {NAMES[task]}'
            entry['note'] = ('anti-tip training with the arm as weight, 77 g (steady 2.5, balance 3, yaw 3, learned lean), '
                             'model ' + C.model_path(False).name + ', loose dry sand only, from ' + START[task])
            results = C.load_results()                 # fresh: only add the kept walk, nothing in use changes
            results.setdefault('walks', {})[NAMES[task]] = {task: entry}
            C.save_results(results)
            print(f'  kept as "{NAMES[task]}": {metrics_line(best["metrics"])}  score {best["score"]:.0f}')
    finally:
        pool.close()
        if preview:
            preview.close()
        C._save_config(**saved)                        # training settings back as they were
        C._apply_training()
    print(f'\nDone in {clock() - t0:.0f} s. The walks in use did not change.')


if __name__ == '__main__':
    main()
