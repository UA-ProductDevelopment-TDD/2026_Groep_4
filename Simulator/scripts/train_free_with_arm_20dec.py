"""Milan 20 Dec: FREE training with the arm (77 g as weight), walk right and walk left each on its own.

No style rules: only four plain goals (app/crab_lab.py score_free): sideways and straight at a useful speed; not tipping
(centre of mass well inside the feet, still body); every foot out of the loose sand (the WORST leg counts) without
dragging; inside the hardware (front knees >= 20 deg off their end stops, servo speed, three feet down).
Free: every leg has its own stance (reach, height), lift and stride; lean, body shift, stride per leg learned; leg order: one at a time (as walk right).
Robust: every try counts by the worst of three robots (arm x1.3 as the robot feels it - calibrated so the simulator
buries the foot like the robot did -, heavier x1.7, and very loose sand); lighter arm, servos at 80 % speed and bumpy
sand are checked afterwards. Two starts per direction: the walk in use (30 rounds of 20), a fresh neutral stance (15).
Results are only KEPT by name ('walk right FREE with arm (20 Dec)', 'walk left FREE with arm (20 Dec)'); the walks in
use do not change; no Arduino file is written; the training settings are put back at the end.
"""
import os
import sys
import time
from pathlib import Path

GENERATIONS = {'the walk in use': 30, 'fresh': 15}   # rounds per start (one round takes about a minute)
POPULATION = 20
PREVIEW = True
BEST = {'wkF': 'walk right FREE with arm (20 Dec)', 'bk': 'walk left FREE with arm (20 Dec)'}
OTHER = {'wkF': 'walk right FREE with arm, other start (20 Dec)', 'bk': 'walk left FREE with arm, other start (20 Dec)'}
START_WALK = {'wkF': None, 'bk': 'walk left mirror, body shift 100% (20 Dec)'}     # None: the walk in use
FRESH = dict(height=.092, reach=.026, stride=.030, lift=.030, frames=48, duty=.80, pitch=0., roll=0., trim=0., lean=0.,
             shift=0., trail=0.)
FRESH_PHASES = {'wkF': {}, 'bk': {}}
# the walk-right recipe's foot path and leg order (kick swing, one leg at a time with a short overlap: it works on the
# robot) with the style minimums taken off; free=True switches to the four plain goals and the per-leg freedom
RECIPE = dict(free=True, arm_scale=1.3, pattern='wave', swing='kick', lift_cm=3., min_cm_s=1.5, min_duty=.75,
              min_stride_cm=1.5, min_reach_cm=1.2, min_kick_cm=0., min_tuck=0., overlap=.08, glide_mm=10., tilt_mm=8.,
              learn_lean=True, lean_cm=0., trail_cap_cm=2., mirror=False, loose_only=False, robust=False, uneven_cm=0.,
              check_uneven_cm=1., smooth=0., mass_shift_g=0., hold=True, step_up=.4, trail_cm=.5, trail_weight=1.,
              hind_weight=1., trail_lift=1., blend=0., shift_time=0., kick_trailing=False, elegance=1., walk_cm_s=5.,
              fast_cm_s=15., steady=1., balance_weight=1., yaw_weight=1., slip=3., drag=3., spin_style='steps',
              spin_deg_s=4., spin_order='with')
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
    print(f'FREE training with the arm ({C.ARM_MODELS[C.arm_model()]}), model {C.model_path(False).name}; every try '
          f'counts by the worst of: ' + '; '.join(c['name'] for c in C.CONDITIONS[:C.N_TRAIN]) +
          f'. {GENERATIONS} rounds x {POPULATION} tries, {workers} crabs. Started {time.strftime("%H:%M")}.')
    preview = Preview(min(POPULATION, 16)) if (PREVIEW and ctx is not None) else None
    pool = C.CrabPool(workers, idle=preview.step if preview else None)
    t0 = clock()
    try:
        for task in ('wkF', 'bk'):
            results = C.load_results()
            walk = results['walks'][START_WALK[task]][task] if START_WALK[task] else results['gaits'][task]
            starts = [('the walk in use' if not START_WALK[task] else START_WALK[task],
                       dict(C.params_of(task), **walk['params'])),
                      ('a fresh neutral stance', dict(C.params_of(task), **FRESH, **FRESH_PHASES[task]))]
            found = []
            for label, start in starts:
                print(f'\n[{task}] {BEST[task]}: starting from {label}')
                best = C.learn(pool.evaluate_many, task, generations=GENERATIONS['fresh' if 'fresh' in label else 'the walk in use'], popsize=POPULATION, start=start,
                               record=bool(preview), on_round=(lambda t, g, rs, b: preview.offer(rs, b)) if preview else None)
                best.pop('trace', None)
                found.append((best['score'], label, best))
                print(f'  from {label}: {metrics_line(best["metrics"])}  score {best["score"]:.0f} (worst robot)')
                # saved after every start, so a stopped run (empty battery) never loses a finished one
                found.sort(key=lambda f: -f[0])
                results = C.load_results()                 # fresh: only add kept walks, nothing in use changes
                for name, (sc, label, best) in zip((BEST[task], OTHER[task]), found):
                    entry = C.result_entry(task, best)
                    entry['learned'] = f'{time.strftime("%Y-%m-%d %H:%M")} {name}'
                    entry['note'] = ('FREE training with the arm (4 plain goals, every leg its own stance/lift/stride, worst of 3 '
                                     'robots: arm x1.3/1.7, very loose sand), from ' + label)
                    results.setdefault('walks', {})[name] = {task: entry}
                    print(f'  kept as "{name}" (from {label}, score {sc:.0f})')
                C.save_results(results)
    finally:
        pool.close()
        if preview:
            preview.close()
        C._save_config(**saved)                        # training settings back as they were
        C._apply_training()
    print(f'\nDone in {clock() - t0:.0f} s. The walks in use did not change.')


if __name__ == '__main__':
    main()