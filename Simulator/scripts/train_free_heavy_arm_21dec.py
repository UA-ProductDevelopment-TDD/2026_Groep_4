"""Milan 21 Dec: the FREE training with the arm, harder: the robot still needs a counterweight opposite the arm, so the real
arm pulls more than the simulator had. The model now has the arm as mounted (long plate A, cranked plate B: elbow 10 mm
further out), arm x1.2; every try counts by the worst of SIX sand tests: arm x1.2, x1.56, x1.02, very loose sand, servos at 80 % speed, bumpy sand. Every foot should lift 2 cm (was 1.5). No counterweight.
Waits for the charger before it starts, and pauses while the laptop runs on battery.
Walk left, then walk right, each from its FREE+ walk, 2 x 50 rounds, saved after every 50.
Only KEPT by name ('walk left / right FREE++ with arm (21 Dec)'); the walks in use do not change.
"""
import ctypes
import os
import sys
import time
from pathlib import Path

GENERATIONS = 50          # rounds per stage
STAGES = 2
POPULATION = 20
PREVIEW = True
BEST = {'bk': 'walk left FREE++ with arm (21 Dec)', 'wkF': 'walk right FREE++ with arm (21 Dec)'}
START = {'bk': 'walk left FREE+ with arm (21 Dec)', 'wkF': 'walk right FREE+ with arm (21 Dec)'}
# the walk-right recipe's foot path and leg order (kick swing, one leg at a time with a short overlap: it works on the
# robot) with the style minimums taken off; free=True switches to the four plain goals and the per-leg freedom
RECIPE = dict(free=True, free_robots=6, arm_scale=1.2, free_clear_cm=2., pattern='wave', swing='kick', lift_cm=3., min_cm_s=1.5, min_duty=.75,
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
os.environ['CRAB_ARM'] = 'arm77longA'     # this training only (and its crabs): the arm as weight; the Studio setting stays as it is
import crab_lab as C          # noqa: E402

try:
    from bittle_sim import ctx    # noqa: E402  (only inside Crab Studio: the 3D preview)
except ImportError:
    ctx = None
clock = time.perf_counter

LOG = app.parent / 'user-data' / 'free_training.log'


def say(text):
    print(text, flush=True)
    with open(LOG, 'a', encoding='utf-8') as f:
        f.write(time.strftime('%Y-%m-%d %H:%M:%S ') + text.strip() + '\n')


def on_charger():
    class Status(ctypes.Structure):
        _fields_ = [('ac', ctypes.c_ubyte), ('flag', ctypes.c_ubyte), ('percent', ctypes.c_ubyte), ('saver', ctypes.c_ubyte),
                    ('left', ctypes.c_ulong), ('full', ctypes.c_ulong)]
    s = Status()
    return not ctypes.windll.kernel32.GetSystemPowerStatus(ctypes.byref(s)) or s.ac != 0     # unknown (255): go on


def wait_for_charger(preview=None):
    if on_charger():
        return
    say('PAUSED: the laptop runs on battery. Plug in the charger: the training goes on by itself.')
    while not on_charger():
        if preview:
            preview.step()
        else:
            time.sleep(2)
    say('Charger connected: training.')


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
    if C.CLAW or C.arm_model() != 'arm77longA':
        raise SystemExit('Select Robot control → Move → Claw: Not fitted and Arm weight: Whole arm 77 g first.')
    wait_for_charger()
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

    def on_round(task, gen, results, best):
        if preview:
            preview.offer(results, best)
        wait_for_charger(preview)

    try:
        for task in ('bk', 'wkF'):
            name = BEST[task]
            start = dict(C.params_of(task), **C.load_results()['walks'][START[task]][task]['params'])
            for stage in range(1, STAGES + 1):
                print(f'\n[{task}] {name}: part {stage} of {STAGES}, starting from {START[task] if stage == 1 else "part " + str(stage - 1)}')
                best = C.learn(pool.evaluate_many, task, generations=GENERATIONS, popsize=POPULATION, start=start,
                               record=bool(preview), on_round=on_round)
                best.pop('trace', None)
                start = best['params']
                entry = C.result_entry(task, best)
                entry['learned'] = f'{time.strftime("%Y-%m-%d %H:%M")} {name}'
                entry['note'] = (f'FREE training, mounted arm (long A, cranked B) x1.2, worst of 6 sand tests (arm x1.02/1.2/1.56, very loose, slow servos, bumpy), '
                                 f'{stage * GENERATIONS} rounds from {START[task]}')
                results = C.load_results()             # fresh: only this kept walk is written
                results.setdefault('walks', {})[name] = {task: entry}
                C.save_results(results)
                say(f'  kept as "{name}": {metrics_line(best["metrics"])}  score {best["score"]:.0f} (worst test)')
    finally:
        pool.close()
        if preview:
            preview.close()
        C._save_config(**saved)                        # training settings back as they were
        C._apply_training()
    say(f'\nDone in {clock() - t0:.0f} s. The walks in use did not change.')


if __name__ == '__main__':
    main()