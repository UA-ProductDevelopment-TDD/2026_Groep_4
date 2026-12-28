"""Milan 28 Dec: walk right and walk left WITH THE SHELL (hermit shell v4 + cover v2, Noamluyckx 27 Dec), no nuts or
washers. Shell and cover not weighed yet: every test gets another weight, from 30 % lighter than the estimate (48 g each)
to solid PLA (58 g, 105 g). Walk right from UPRIGHT with its rules, walk left a short tune from LONG (small steps); no
more leaning toward the crab's back (the shell balances the arm). Kept as 'walk right / left with shell (28 Dec)'.
Made from:

Milan 22 Dec: walk right UPRIGHT (lower legs more vertical, knees and body higher, no squat, slower and steadier;
starts from walk right LONG). Made from the LONG training of 21 Dec:

Milan 21 Dec: the LONG training of walk left and walk right with the arm (long plate A, bent plate B, claw level).

What counts, in this order: every foot clear of the sand (2 cm, hardly any dragging) - no drops of the body - the arm never
near the sand and never pulling the crab over - straight sideways at a useful speed. The score, the six test robots and the
measurements are in app/crab_long.py.

How it searches: four different starting walks per direction get a first try, the best two go on, the best one gets the long
finish. Left and right take turns, so both always have a result. Every 25 rounds the best walks are tested again side by side
and the winner is saved.
  * Only KEPT by name: 'walk left / right LONG with arm (21 Dec)'. The walks in use do not change.
  * Stopped, crashed or laptop asleep? Just run it again: it goes on where it was. (NEW_START = True begins again.)
  * Waits for the charger, pauses on battery, and keeps the laptop awake while it trains (leave the lid open).
"""
import ctypes
import os
import sys
import time
from pathlib import Path

PLAN = os.environ.get('LONG_PLAN', 'shell')      # 'shell' (about 2 h) or 'test'
SHOULDER = 0                                     # the upper arm on the robot: 0 = level, 8 = 8 degrees up
NEW_START = False
RUN_LIMIT = 172800                               # Studio may let it run 48 hours
#          rounds after which each group stops: 4 starts, best 2, best 1; crabs per round
PLANS = {'shell': dict(rounds={'wkF': (8, 25, 60), 'bk': (6, 15, 30)}, crabs=48),
         'shelltest': dict(rounds={'wkF': (1, 2, 3), 'bk': (1, 2, 3)}, crabs=10),
         'upright': dict(rounds=(30, 90, 220), crabs=48),
         'evening': dict(rounds=(20, 60, 170), crabs=38),
         'night': dict(rounds=(40, 110, 310), crabs=48),
         'day': dict(rounds=(60, 180, 540), crabs=57),
         'test': dict(rounds=(1, 2, 3), crabs=10)}     # a few minutes, to check the script; keeps nothing in the walks
RETEST_EVERY = 10
FLAT_RETESTS = 2                                 # a start stops after this many re-tests in a row without a better walk
KEEP = {'wkF': 'walk right with shell (28 Dec)', 'bk': 'walk left with shell (28 Dec)'}
TASKS = ('wkF', 'bk')
SIGMA = {'wkF': .12, 'bk': .06}                  # walk left: small changes only

here = Path.cwd().resolve()
app = next((d / 'app' for d in [here, *here.parents] if (d / 'app' / 'crab_long.py').is_file()), None)
if app is None:
    app = Path(__file__).resolve().parents[1] / 'app'
sys.path.insert(0, str(app))
os.environ['CRAB_SHOULDER'] = str(SHOULDER)
os.environ['CRAB_SCORE'] = 'upright'
os.environ['CRAB_MODEL'] = 'arm77longAshell48cover48'   # arm + shell v4 + cover v2 (crab_long)
os.environ['CRAB_SHELL'] = '1'                   # shell and cover weights vary per test; no lean toward the back
import json                  # noqa: E402
import numpy as np           # noqa: E402
import crab_long as L        # noqa: E402
C = L.C

try:
    from bittle_sim import ctx    # noqa: E402  (only inside Crab Studio: the 3D preview)
except ImportError:
    ctx = None
now = time.time               # the real clock (inside Studio the other clocks follow the simulation)

plan = PLANS['shelltest' if PLAN == 'test' else PLAN]
FOLDER = app.parent / 'user-data' / 'long_training'
STATE = FOLDER / f'state-shell-{PLAN}.json'
LOG = FOLDER / f'log-shell-{PLAN}.txt'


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


def stay_awake(on):
    ctypes.windll.kernel32.SetThreadExecutionState(0x80000003 if on else 0x80000000)   # system and screen stay on (22 Dec: crash at screen-off)


def wait_for_charger(preview=None):
    if on_charger():
        return
    stay_awake(False)
    say('PAUSED: the laptop runs on battery. Plug in the charger: the training goes on by itself.')
    while not on_charger():
        if preview:
            preview.step()
        else:
            time.sleep(2)
    stay_awake(True)
    say('Charger connected: training.')


class Preview:
    """The first 16 crabs of a round and the best walk so far, replayed in the 3D view."""
    HOLD = 20

    def __init__(self, count):
        cols, rows = 4, (count + 3) // 4
        self.spots = [(.5 + .4 * (k % cols), (k // cols - (rows - 1) / 2) * .5) for k in range(count)]
        ctx.crowd_setup([list(s) for s in self.spots])
        self.rate = ctx.rate(50)
        self.tries, self.main, self.waiting, self.k = [], None, None, 0

    def offer(self, traces, main):
        self.waiting = (traces, main)

    def step(self):
        length = max([len(t) for t in [*self.tries, self.main or []]] + [0])
        if self.waiting and (self.k >= length + self.HOLD or not length):
            (self.tries, main), self.waiting, self.k = self.waiting, None, 0
            self.main = main or self.main
            length = max([len(t) for t in [*self.tries, self.main or []]] + [0])
        poses = {'main': self.main[min(self.k, len(self.main) - 1)]} if self.main else {}
        for n, (trace, (x, y)) in enumerate(zip(self.tries, self.spots), 1):
            f = trace[min(self.k, len(trace) - 1)]
            poses[f'try-{n}'] = [f[0] + x, f[1] + y] + f[2:]
        if poses:
            ctx.crowd(poses)
        self.k += 1
        if length and self.k > length + self.HOLD and not self.waiting:
            self.k = 0
        self.rate.sleep()

    def close(self):
        ctx.crowd_clear()


# ------------------------------------------------------------------------------------------------ state: what is saved
MASK = {t: C.free_mask(t) for t in ('bk', 'wkF')}
CMA = ('mean', 'pc', 'ps', 'C')


def new_run(task, name, g):
    return {'name': name, 'start': g, 'gen': 0, 'best': g, 'best_score': None, 'es': None}


def full_params(task, run, x):
    u = C.to_unit(run['start'])
    u[MASK[task]] = x
    return C.params_of(task, u)


def load_es(task, run):
    x0 = np.clip(C.to_unit(run['start'])[MASK[task]], 0, 1)
    es = C.CMAES(x0, sigma=SIGMA[task], popsize=plan['crabs'])
    if run['es']:
        for k in CMA:
            setattr(es, k, np.array(run['es'][k], float))
        es.sigma, es.gen = run['es']['sigma'], run['es']['gen']
    return es


def save_state(state):
    tmp = STATE.with_suffix('.tmp')
    tmp.write_text(json.dumps(state, default=L._plain), encoding='utf-8')
    for _ in range(20):
        try:
            tmp.replace(STATE)
            return
        except PermissionError:                              # a virus scanner or viewer has it open for a moment
            time.sleep(.2)
    say('Note: could not save the progress this round (file in use); trying again next round.')


def shell_starts(task, results):
    """The walk in use (right: UPRIGHT, left: LONG), and the same with the crab's back legs (dog RF, RB) 4 mm taller."""
    use = {n: float(v) for n, v in dict(C.params_of(task), **results['gaits'][task]['params']).items() if n in C.NAMES}
    taller = dict(use, height_rf=use['height_rf'] + .004, height_rb=use['height_rb'] + .004)
    name = 'UPRIGHT' if task == 'wkF' else 'LONG'
    out = {f'{name} (in use)': use, f'{name}, crab-back legs 4 mm taller': taller}
    return {k: C.params_of(task, C.to_unit(dict(C.params_of(task), **g))) for k, g in out.items()}


def upright_starts(results):
    W = results['walks']

    def of(entry):
        g = dict(C.params_of('wkF'), **entry['params'])
        return {n: float(g[n]) for n in C.NAMES}
    long = of(W['walk right LONG with arm (21 Dec)']['wkF'])
    tall = dict(long, height=long['height'] + .008, height_rb=long['height_rb'] + .004, height_lb=long['height_lb'] + .004,
                reach_rb=long['reach_rb'] - .004, reach_lb=long['reach_lb'] - .004)
    out = {'LONG right': long, 'LONG right, taller': tall, 'FREE+ right': of(W['walk right FREE+ with arm (21 Dec)']['wkF']),
           'right before LONG': of(W['walk right in use before LONG (22 Dec)']['wkF'])}
    return {k: C.params_of('wkF', C.to_unit(dict(C.params_of('wkF'), **g))) for k, g in out.items()}


def fresh_state():
    results = C.load_results()
    return {'plan': plan, 'names': C.NAMES, 'low': C.LOW.tolist(), 'high': C.HIGH.tolist(), 'weights': L.WEIGHTS, 'seconds': 0.,
            'runs': {t: [new_run(t, n, g) for n, g in shell_starts(t, results).items()] for t in TASKS},
            'groups': {}, 'kept': {}, 'done': False, 'upright': L.UPRIGHT}


def read_state():
    if NEW_START or not STATE.is_file():
        return fresh_state()
    state = json.loads(STATE.read_text(encoding='utf-8'))
    same = (state['plan'] == json.loads(json.dumps(plan)) and state['names'] == C.NAMES and np.allclose(state['low'], C.LOW)
            and np.allclose(state['high'], C.HIGH) and state['weights'] == L.WEIGHTS and state.get('upright') == L.UPRIGHT)
    if state['done'] or not same:
        STATE.replace(STATE.with_name(STATE.stem + time.strftime('-old-%d%b-%H%M%S.json')))
        say('The saved progress was ' + ('finished' if state['done'] else 'made with other settings') + ': starting again (old progress kept).')
        return fresh_state()
    say(f'Going on where it stopped ({state["seconds"] / 3600:.1f} h trained so far).')
    return state


def line(r):
    t = r['tests']
    return (f'shin {max(max(m["shin_mean"]) for m in t):.0f} deg (top {max(max(m["shin_max"]) for m in t):.0f}), knees {min(min(m["knee_mm"]) for m in t):.0f} mm and body {min(m["body_mm"] for m in t):.0f} mm above the sand, '
            f'knee servo max {max(max(m["knee_sent"]) for m in t)}, ' f'{r["score"]:.0f} points | worst of {len(t)} tests: lift {min(min(m["clear_legs"]) for m in t):.1f} cm, drag {max(max(m["drag_legs"]) for m in t):.1f} cm, '
            f'drop {max(m["drop_mm"] for m in t):.0f} mm, balance {min(m["margin_mm"] for m in t):.0f} mm, arm {min(m["arm_gap_mm"] for m in t):.0f} mm above the sand, '
            f'{min(abs(100 * m["v_fwd"]) for m in t):.1f} cm/s')


def keep(task, run, r, state, final=False):
    """Save as a kept walk, by name; never in use. The run with the best re-test wins."""
    old = state['kept'].get(task)
    if not final and old and old['score'] >= r['score']:              # only a better re-test replaces it
        return
    worst = int(np.argmin(r['scores']))
    entry = C.result_entry(task, {'params': run['best'], 'rows': r['rows'], 'ratio': r['ratio'], 'score': r['score'],
                                  'metrics': r['tests'][worst], 'check': r['tests']})
    entry['learned'] = f'{time.strftime("%Y-%m-%d %H:%M")} {KEEP[task]}'
    entry['note'] = (f'SHELL training ({PLAN}), arm + hermit shell v4 + cover v2 (weights varied per test), round {run["gen"]}, started from: {run["name"]}; arm as mounted, shoulder {SHOULDER} deg, '
                     f'UPRIGHT score on {len(r["tests"])} tests{" (final test)" if final else ""}')
    entry = json.loads(json.dumps(entry, default=L._plain))
    if PLAN == 'test':
        (FOLDER / f'test-shell-walk-{task}.json').write_text(json.dumps(entry), encoding='utf-8')
    else:
        results = C.load_results()                           # fresh: only this kept walk is written
        results.setdefault('walks', {})[KEEP[task]] = {task: entry}
        C.save_results(results)
    state['kept'][task] = {'run': run['name'], 'score': r['score'], 'round': run['gen']}
    say(f'  SAVED "{KEEP[task]}" (from: {run["name"]}, round {run["gen"]}): {line(r)}')


def train(task, run, until, pool, preview, state):
    es, recent, main = load_es(task, run), run.get('recent', []), None
    while run['gen'] < until:
        wait_for_charger(preview)
        t0, gen = now(), run['gen'] + 1
        xs = es.ask()
        walks = [{'params': full_params(task, run, x)} for x in xs]
        rs = pool.race(task, walks, L.tests(gen), record=16 if preview and not preview.waiting else 0)
        es.tell(xs, [r['score'] for r in rs])
        order = np.argsort([-r['score'] for r in rs])
        if preview and rs[0]['trace']:
            traces = [r['trace'] for r in rs[:16] if r['trace']]
            preview.offer(traces, next((rs[k]['trace'] for k in order if rs[k]['trace']), None))
        recent = sorted(recent + [[rs[k]['score'], walks[k]['params']] for k in order[:2]], key=lambda a: -a[0])[:5]
        run.update(gen=gen, recent=recent, es={**{k: getattr(es, k).tolist() for k in CMA}, 'sigma': es.sigma, 'gen': es.gen})
        if gen % RETEST_EVERY == 0 or gen == until:          # the lucky ones drop out here
            group = [run['best'], full_params(task, run, np.clip(es.mean, 0, 1))] + [g for _, g in recent]
            again = pool.score(task, [{'params': g} for g in group], L.retests(10000 + gen))
            k = int(np.argmax([r['score'] for r in again]))
            run.update(best=group[k], best_score=again[k]['score'], recent=[])
            recent = []
            say(f'  re-test {run["name"]}, round {gen}: {line(again[k])}' + ('' if k else ' (the earlier best stays)'))
            run['flat'] = 0 if k else run.get('flat', 0) + 1
            if run['flat'] >= FLAT_RETESTS and gen < until:
                say(f'  DONE EARLY {run["name"]} at round {gen}: {FLAT_RETESTS} re-tests in a row found nothing better')
                run.update(gen=until, stopped=True)
            keep(task, run, again[k], state)
        state['seconds'] += now() - t0
        save_state(state)
        print(f'  [{"left" if task == "bk" else "right"}, from {run["name"]}] round {gen}/{until}: best {rs[order[0]]["score"]:.0f}, middle {rs[order[len(order) // 2]]["score"]:.0f} '
              f'(spread {es.sigma:.2f}, {now() - t0:.0f} s)', flush=True)


def main():
    FOLDER.mkdir(parents=True, exist_ok=True)
    if C.CLAW:
        raise SystemExit('Select Robot control → Move → Claw: Not fitted first.')
    wait_for_charger()
    stay_awake(True)
    state = read_state()
    workers = 12                                     # leave room for Milan's browser
    say(f'SHELL training "{PLAN}": model {C.model_path(False).name}, {plan["crabs"]} walks a round x {len(L.tests(1))} tests, {workers} at the same time.')
    preview = Preview(16) if ctx is not None else None
    pool = None
    try:
        pool = L.Pool(workers, idle=preview.step if preview else None, log=FOLDER / 'crabs.log')
        for stage, count in enumerate((4, 2, 1)):
            for task in TASKS:
                until = plan['rounds'][task][stage]
                key = f'{task}-{stage}'
                if key not in state['groups']:               # who goes on: the best re-tested ones, all on the same tests
                    runs = state['runs'][task]
                    if stage:
                        rs = pool.score(task, [{'params': r['best']} for r in runs], L.retests(20000 + stage))
                        ranked = [runs[k]['name'] for k in np.argsort([-r['score'] for r in rs])]
                        say(f'[{"left" if task == "bk" else "right"}] ranking: ' + ', '.join(f'{r["name"]} {q["score"]:.0f}' for r, q in zip(runs, rs)))
                    else:
                        ranked = [r['name'] for r in runs]
                    state['groups'][key] = ranked[:count]
                for run in state['runs'][task]:
                    if run['name'] in state['groups'][key] and run['gen'] < until:
                        say(f'[{"left" if task == "bk" else "right"}] from {run["name"]}: rounds {run["gen"] + 1}-{until}')
                        train(task, run, until, pool, preview, state)
        for task in TASKS:                                   # the end: every finalist and every start on 24 tests
            runs = state['runs'][task]
            starts = shell_starts(task, C.load_results())
            conds = L.final_tests()
            rs = pool.score(task, [{'params': r['best']} for r in runs] + [{'params': g} for g in starts.values()], conds)
            k = int(np.argmax([r['score'] for r in rs[:len(runs)]]))
            for n, r in zip([r['name'] + ' (trained)' for r in runs] + [n + ' (before)' for n in starts], rs):
                say(f'  final test, {"left" if task == "bk" else "right"}, {n}: {line(r)}')
            keep(task, runs[k], rs[k], state, final=True)
        state['done'] = True
        save_state(state)
    finally:
        stay_awake(False)
        if pool:
            pool.close()
        if preview:
            preview.close()
    say(f'DONE after {state["seconds"] / 3600:.1f} hours of training. The walks in use did not change.')


if __name__ == '__main__':
    main()
