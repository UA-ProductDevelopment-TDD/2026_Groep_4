"""Overnight training: many crab walks learned one after the other, each with other rules, on six kinds of sand,
and the tank turns (spin left / right on the spot).

Press ▶ Run file before you go to bed (leave Crab Studio open; the PC is kept awake while it runs). It trains every
recipe below in turn, then (if there is time left) trains each again, starting from what it learned the first time.
Every result is kept in the results as its own walk ("night ..."); the walk in use is not changed.

In the morning: results/overnight_report.md (also printed here) ranks the walks on the same test: speed, how much the
feet slip, how far every foot gets out of the sand, how much the body moves, on every kind of sand. Pick one with
pick_walk.py and try it on the real sand.

The six kinds of sand (the real sand differs from spot to spot, so every walk is tried on all of them and the worst one
counts): flat loose, flat packed, very loose (a soft spot it can bury itself in), slippery, and two stretches of
uneven sand (bumps up to +- CHECK_UNEVEN cm). On the two flat ones two servos are calibrated 2 degrees off, as on a
real robot: a straight walk that then turns away loses points, so the walks that stay straight win. Checked at the
end also on a hard floor and on uneven sand it never saw. The report shows how far each walk turns per 50 cm.
"""
import os
import sys
import time
from pathlib import Path

# -------------------------------------------------------------------------------------------- settings
HOURS = 8.0             # stop starting new trainings after this long (a training that runs is finished first)
RUN_LIMIT = 43200       # s: Crab Studio stops a script after this long (12 h; the Limit box in the panel is for short ones)
ROUNDS = 2              # how many times each recipe is trained (round 2 starts from what round 1 learned)
GENERATIONS = 40        # rounds of learning per training
POPULATION = 12         # walks tried per round
CRABS = 'auto'          # training crabs at the same time; 'auto' = one per processor core, minus one
KEEP_AWAKE = True       # keep Windows from going to sleep while this runs
SPINS = True            # also train the tank turns (vtL / vtR: spin on the spot), after the first round of walks
SPIN_GENERATIONS = 40   # rounds of learning per spin
WALK_IN_USE = 'the walk in use'   # name for "start from the walk in use now" in RECIPES

# What every training uses (the settings of train_crab.py; see the README table)
BASE = dict(feet_kind='v3d4', lift_cm=1.0, min_cm_s=2.0, slip=1.0, drag=1.0, robust=True, pattern='wave', swing='box',
            steady=1.0, glide_mm=0., tilt_mm=6., hold=True, min_duty=.75, uneven_cm=0., check_uneven_cm=1.0)

# The recipes: a name, what is different from BASE, and the walk to start from (a name from pick_walk.py, or
# WALK_IN_USE). Add, remove or change them; they run in this order.
RECIPES = [
    ('still body', {}, WALK_IN_USE),
    ('weight shift, pause before each step', dict(glide_mm=8., min_duty=.84),
     '13 Dec evening, weight shift that stays (glide 8, tilt 6, pause)'),
    ('big weight shift, pause', dict(glide_mm=14., min_duty=.84),
     '13 Dec evening, weight shift that stays (glide 8, tilt 6, pause)'),
    ('feet straight up and down', dict(swing='high', glide_mm=8., min_duty=.82), WALK_IN_USE),
    ('quick low steps from the morning walk', dict(lift_cm=.5, min_cm_s=3., glide_mm=6.),
     '12 Dec 19:11, the walk that worked this morning'),
    ('slip counts double', dict(slip=2., glide_mm=8., min_duty=.80), WALK_IN_USE),
    ('front pair then rear pair', dict(pattern='pairs', glide_mm=12., tilt_mm=0.),
     '13 Dec 12:53, front pair then rear pair, body glides'),
    ('still body, feet straight up', dict(swing='high'), WALK_IN_USE),
]
# --------------------------------------------------------------------------------------------------------------

here = Path.cwd().resolve()
app = next((d / 'app' for d in [here, *here.parents] if (d / 'app' / 'crab_lab.py').is_file()), None)
if app is None:
    raise SystemExit('crab_lab.py not found: run this from Crab Studio')
sys.path.insert(0, str(app))
import crab_lab as C          # noqa: E402

clock = time.perf_counter     # real time
SAND = ('sand',)              # floors whose name says sand count for "feet out of the sand"


def keep_awake(on):
    if not KEEP_AWAKE or sys.platform != 'win32':
        return
    import ctypes
    ES_CONTINUOUS, ES_SYSTEM_REQUIRED = 0x80000000, 0x00000001
    ctypes.windll.kernel32.SetThreadExecutionState(ES_CONTINUOUS | (ES_SYSTEM_REQUIRED if on else 0))


def summary(check, conditions):
    """One walk's test results in a few numbers (over the sand floors)."""
    rows = [(c, m) for c, m in zip(conditions, check or []) if any(w in c['name'] for w in SAND)]
    if not rows:
        return None
    speed = [100 * abs(m['v_fwd']) for _, m in rows]
    slip = [100 * m.get('slip', 0.) for _, m in rows]
    out = [min(m.get('clear_legs') or [0.]) for _, m in rows]
    fell = any(m['fell'] for _, m in rows)
    turn = [abs(m.get('yaw_rate', 0.)) / max(abs(m['v_fwd']), .005) * .5 for _, m in rows]   # degrees per 50 cm
    return {'turn_worst': max(turn), 'turn_mean': sum(turn) / len(turn),
            'speed_min': min(speed), 'speed_mean': sum(speed) / len(speed), 'slip_mean': sum(slip) / len(slip),
            'feet_out_worst': min(out), 'surge_mm': max(m.get('surge_mm', 0.) for _, m in rows),
            'rock_deg': max(m.get('rock', 0.) for _, m in rows), 'fell': fell,
            'floors': [(c['name'], 100 * abs(m['v_fwd']), 100 * m.get('slip', 0.), min(m.get('clear_legs') or [0.]),
                        abs(m.get('yaw_rate', 0.)) / max(abs(m['v_fwd']), .005) * .5) for c, m in rows]}


def spin_summary(task, check, conditions):
    rows = [(c, m) for c, m in zip(conditions, check or []) if any(w in c['name'] for w in SAND)]
    if not rows:
        return None
    sign = 1 if C.TASKS[task]['yaw'] > 0 else -1
    rate = [sign * m.get('yaw_rate', 0.) for _, m in rows]
    return {'rate_min': min(rate), 'rate_mean': sum(rate) / len(rate),
            'drift': max(100 * m.get('v', 0.) for _, m in rows),
            'feet_out_worst': min(min(m.get('clear_legs') or [0.]) for _, m in rows),
            'fell': any(m['fell'] for _, m in rows)}


def write_report(done, path, spins=()):
    """Rank: first the walks that get every foot out of the sand on every kind of sand, then by how far they really
    get in a straight line (speed on the worst sand, less what slips, less for turning away: 30 degrees per 50 cm = 0)."""
    ranked = sorted(done, key=lambda d: (not d['sum']['fell'], d['sum']['feet_out_worst'] >= 0.,
                                         d['sum']['speed_min'] * (1 - d['sum']['slip_mean'] / 100)
                                         * max(0., 1 - d['sum']['turn_mean'] / 30)), reverse=True)
    lines = [f'# Overnight crab training, {time.strftime("%Y-%m-%d %H:%M")}', '',
             'Best first. Put the walk name in PICK in pick_walk.py to use it.', '',
             '| # | Walk | Slowest sand cm/s | Average cm/s | Slips | Worst foot out of the sand | Turns per 50 cm (worst) | Body surge mm | Rocks deg |',
             '|---|---|---|---|---|---|---|---|---|']
    for k, d in enumerate(ranked, 1):
        s = d['sum']
        lines.append(f'| {k} | {d["name"]} | {s["speed_min"]:.1f} | {s["speed_mean"]:.1f} | {s["slip_mean"]:.0f}% | '
                     f'{s["feet_out_worst"]:+.1f} cm | {s["turn_mean"]:.0f} deg ({s["turn_worst"]:.0f}) | {s["surge_mm"]:.1f} | '
                     f'{s["rock_deg"]:.1f} |' + (' FELL' if s['fell'] else ''))
    if spins:
        lines += ['', '## Tank turns', '', '| Turn | Slowest sand deg/s | Average deg/s | Wanders cm/s | Worst foot out of the sand |',
                  '|---|---|---|---|---|']
        for d in spins:
            s = d['sum']
            lines.append(f'| {d["name"]} | {s["rate_min"]:.0f} | {s["rate_mean"]:.0f} | {s["drift"]:.1f} | '
                         f'{s["feet_out_worst"]:+.1f} cm |' + (' FELL' if s['fell'] else ''))
    lines += ['', 'Walks per kind of sand (speed cm/s, slip, worst foot out of the sand, turns per 50 cm):', '']
    for d in ranked:
        lines.append(f'- **{d["name"]}** ({d["minutes"]:.0f} min): '
                     + '; '.join(f'{n}: {v:.1f}, {sl:.0f}%, {o:+.1f} cm, {t:.0f} deg' for n, v, sl, o, t in d['sum']['floors']))
    path.write_text('\n'.join(lines) + '\n', encoding='utf-8')
    return '\n'.join(lines)


def spin_job(workers, stamp, spun, done, report_path):
    """The tank turns: spin left and right on the spot (diagonal legs together), every foot out of the sand."""
    settings = dict(BASE)
    feet = settings.pop('feet_kind')
    uneven = settings.pop('uneven_cm')
    settings['lean_cm'] = 1.
    C.set_training(feet_kind=feet, uneven_cm=uneven, **settings)
    walk = {}
    for task in ('vtL', 'vtR'):
        results = C.load_results()
        start = dict(C.params_of(task), **results['gaits'][task]['params']) if task in results['gaits'] else None
        print(f'\n[{time.strftime("%H:%M")}] tank turn: {C.TASKS[task]["label"]}')
        t1 = clock()
        pool = C.CrabPool(workers)
        try:
            best = C.learn(pool.evaluate_many, task, generations=SPIN_GENERATIONS, popsize=POPULATION, start=start)
        finally:
            pool.close()
        best.pop('trace', None)
        walk[task] = C.result_entry(task, best)
        s = spin_summary(task, best.get('check'), C.CONDITIONS)
        if s:
            spun.append({'name': f'night {stamp}: {C.TASKS[task]["label"]}', 'sum': s})
            print(f'  {s["rate_mean"]:.0f} deg/s (slowest sand {s["rate_min"]:.0f}), wanders {s["drift"]:.1f} cm/s, worst '
                  f'foot out of the sand {s["feet_out_worst"]:+.1f} cm ({(clock() - t1) / 60:.0f} min)')
    results = C.load_results()
    results.setdefault('walks', {})[f'night {stamp}: tank turns'] = walk
    C.save_results(results)
    write_report(done, report_path, spun)


def main():
    t0 = clock()
    workers = max(1, (os.cpu_count() or 2) - 1) if CRABS == 'auto' else int(CRABS)
    workers = min(workers, POPULATION)
    stamp = time.strftime('%d %b')
    report_path = C.RESULTS.parent / 'overnight_report.md' if hasattr(C, 'RESULTS') else C.CRAB / 'results' / 'overnight_report.md'
    jobs = [(1, name, over, start) for name, over, start in RECIPES]
    if SPINS:
        jobs += [(1, 'tank turns', {}, 'SPIN')]
    jobs += [(rnd, name, over, start) for rnd in range(2, ROUNDS + 1) for name, over, start in RECIPES]
    learned, done, spun = {}, [], []
    print(f'Overnight training started {time.strftime("%H:%M")}: {len(RECIPES)} recipes x {ROUNDS} rounds, '
          f'{GENERATIONS} x {POPULATION} walks each, {workers} crabs at the same time, at most {HOURS:g} h.')
    keep_awake(True)
    took = []
    try:
        for rnd, name, over, start_name in jobs:
            elapsed = (clock() - t0) / 3600
            guess = (sum(took) / len(took)) / 3600 if took else 0.
            if elapsed + guess > HOURS:
                print(f'\nTime is up ({elapsed:.1f} h): no more trainings.')
                break
            if start_name == 'SPIN':
                spin_job(workers, stamp, spun, done, report_path)
                took.append(took[-1] if took else 0.)
                continue
            settings = dict(BASE, **over)
            feet = settings.pop('feet_kind')
            uneven = settings.pop('uneven_cm')
            settings['lean_cm'] = 0. if settings.get('tilt_mm') else 1.
            C.set_training(feet_kind=feet, uneven_cm=uneven, **settings)   # the training crabs read these when they start
            results = C.load_results()
            if rnd > 1 and name in learned:
                start = dict(C.params_of('wkF'), **learned[name])
                where = f'its round {rnd - 1} result'
            elif start_name != WALK_IN_USE and start_name in results.get('walks', {}):
                start = dict(C.params_of('wkF'), **results['walks'][start_name]['wkF']['params'])
                where = f'"{start_name}"'
            else:
                start = dict(C.params_of('wkF'), **results['gaits']['wkF']['params'])
                where = 'the walk in use'
            print(f'\n[{time.strftime("%H:%M")}] {name} (round {rnd}), from {where}: '
                  + ', '.join(f'{k}={v}' for k, v in over.items()))
            t1 = clock()
            pool = C.CrabPool(workers)
            try:
                best = C.learn(pool.evaluate_many, 'wkF', generations=GENERATIONS, popsize=POPULATION, start=start)
            finally:
                pool.close()
            took.append(clock() - t1)
            best.pop('trace', None)
            learned[name] = best['params']
            walk = {'wkF': C.result_entry('wkF', best)}
            if best.get('pair'):
                walk['bk'] = C.result_entry('bk', dict(best['pair'], params=best['params']))
            title = f'night {stamp}: {name}' + (f' (round {rnd})' if ROUNDS > 1 else '')
            results = C.load_results()                     # fresh: keep anything saved meanwhile
            results.setdefault('walks', {})[title] = walk
            C.save_results(results)
            s = summary(best.get('check'), C.CONDITIONS)
            if s:
                done.append({'name': title, 'sum': s, 'minutes': took[-1] / 60})
                print(f'  kept as "{title}": slowest sand {s["speed_min"]:.1f} cm/s, slips {s["slip_mean"]:.0f}%, '
                      f'worst foot out of the sand {s["feet_out_worst"]:+.1f} cm ({took[-1] / 60:.0f} min)')
                write_report(done, report_path, spun)      # after every training, in case it is stopped
    finally:
        keep_awake(False)
    if done or spun:
        print('\n' + write_report(done, report_path, spun))
        print(f'\nReport: {report_path}')
    print(f'Finished {time.strftime("%H:%M")} after {(clock() - t0) / 3600:.1f} h. The walk in use is unchanged: '
          'pick one with pick_walk.py.')


if __name__ == '__main__':
    main()
