"""Milan 24 Dec, FINE-TUNE of the 16 Dec tank turns for the arm. On the robot they turn fine (the 23 Dec and v2 turns did
not), the simulated sand says the opposite. So: start from them, small changes only (every number within a narrow band
around its 16 Dec value, the stride never shorter, same rhythm and leg order), no reward for simulated turn speed; better
balance with the arm, feet clearer, fewer drops, knees and arm out of the sand. Made from:

Milan 24 Dec, TANK TURNS v2: turn right stepped twice as fast as turn left (30 frames, 0.7 s a cycle) and barely
turned on the robot; turn left worked but the crab's right knees went deep. v2: every turn steps at least as slowly as
turn left (56-62 frames, a hard limit), turn right starts again from slow turns, turn left starts from itself with
its right legs straighter. Made from:

Milan 23 Dec: the TANK TURNS with the arm (turn left vtL and turn right vtR on the spot, each trained on its own,
never mirrored): a steady 4.5 deg/s, little wandering off the spot, feet out of the sand, upright legs as in walk right
UPRIGHT, the arm off the sand. Saved only as kept walks 'tank turn left / right with arm (23 Dec)'. Made from:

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
import math
import os
os.environ['CRAB_TURN_FINE'] = '1'               # before crab_long is loaded: no score for simulated turn speed
import sys
import time
from pathlib import Path

PLAN = os.environ.get('LONG_PLAN', 'fine')       # 'fine' (about 1 h) or 'test'
SHOULDER = 0                                     # the upper arm on the robot: 0 = level, 8 = 8 degrees up
NEW_START = False
RUN_LIMIT = 172800                               # Studio may let it run 48 hours
#          rounds after which each group stops: 4 starts, best 2, best 1; crabs per round
PLANS = {'fine': dict(rounds=(8, 20, 40), crabs=48),
         'evening': dict(rounds=(20, 60, 170), crabs=38),
         'night': dict(rounds=(40, 110, 310), crabs=48),
         'day': dict(rounds=(60, 180, 540), crabs=57),
         'test': dict(rounds=(1, 2, 3), crabs=10)}     # a few minutes, to check the script; keeps nothing in the walks
RETEST_EVERY = 10
KEEP = {'vtL': 'tank turn left 16 Dec tuned for arm (24 Dec)', 'vtR': 'tank turn right 16 Dec tuned for arm (24 Dec)'}
TASKS = ('vtL', 'vtR')
SIDE = {'vtL': 'turn left', 'vtR': 'turn right'}
# 24 Dec, Milan: shorter. Turn left v2 is good after its first 10+10 rounds: it stays as saved, all time to turn right
DONE_EARLY = ()
# average turn of the short trial's starts after training (deg/s, from its final test, 23 Dec 16:25)
TRIAL_TURN = {('vtL', 'in use, legs the other way round'): 3.1, ('vtL', 'fresh'): .5, ('vtL', 'in use'): .4, ('vtL', 'in use, upright stance'): .4,
              ('vtR', 'fresh'): 1.0, ('vtR', 'in use, upright stance'): .9, ('vtR', 'in use'): .2, ('vtR', 'in use, legs the other way round'): .2}
SLOW_DEG_S, SLOW_ROUNDS = 1.5, 8
FLAT_RETESTS = 2                                 # a start stops after this many re-tests in a row without a better walk                # a start whose best turns slower than this for this many rounds stops

here = Path.cwd().resolve()
app = next((d / 'app' for d in [here, *here.parents] if (d / 'app' / 'crab_long.py').is_file()), None)
if app is None:
    app = Path(__file__).resolve().parents[1] / 'app'
sys.path.insert(0, str(app))
os.environ['CRAB_SHOULDER'] = str(SHOULDER)
os.environ['CRAB_SCORE'] = 'upright'
import json                  # noqa: E402
import numpy as np           # noqa: E402
import crab_long as L        # noqa: E402
if L.SPIN.get('gate'):    # Studio may still hold the module with the v2 rules   # Studio may still hold the module from before the tank turn rules
    import importlib
    L = importlib.reload(L)
C = L.C

try:
    from bittle_sim import ctx    # noqa: E402  (only inside Crab Studio: the 3D preview)
except ImportError:
    ctx = None
now = time.time               # the real clock (inside Studio the other clocks follow the simulation)

plan = PLANS[PLAN]
FOLDER = app.parent / 'user-data' / 'long_training'
STATE = FOLDER / f'state-turnsfine-{PLAN}-shoulder{SHOULDER}.json'
LOG = FOLDER / f'log-turnsfine-{PLAN}.txt'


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
# turns: longer steps allowed (the turn in use already steps 4.8 of 5.2 cm and turns too slowly with the arm)
i_ = C.NAMES.index('stride'); C.PARAMS[i_] = ('stride', C.PARAMS[i_][1], .065)
# v2: a slow, calm rhythm for every turn, never quicker than turn left (62 frames = 1.5 s a cycle): hard limit
C.PARAMS[C.NAMES.index('frames')] = ('frames', 56, 62)
C.LOW = np.array([lo for _, lo, _ in C.PARAMS], float)
C.HIGH = np.array([h for _, _, h in C.PARAMS], float)
# turns: also every leg its own stance and lift (the turns' leg order stays fixed)
MASK = {t: C.free_mask(t) | np.isin(C.NAMES, C.PER_LEG) for t in ('vtL', 'vtR')}
CMA = ('mean', 'pc', 'ps', 'C')


def new_run(task, name, g, order='with'):
    return {'name': name, 'order': order, 'start': g, 'gen': 0, 'best': g, 'best_score': None, 'es': None}


def job(run, g):
    return {'params': g, 'order': run.get('order', 'with')}


def full_params(task, run, x):
    C.TRAIN['spin_order'] = run.get('order', 'with')     # the leg order sets the stepping times
    u = C.to_unit(run['start'])
    u[MASK[task]] = x
    return C.params_of(task, u)


def load_es(task, run):
    x0 = np.clip(C.to_unit(run['start'])[MASK[task]], 0, 1)
    es = C.CMAES(x0, sigma=.2 if run['name'] == 'from scratch' else .12, popsize=plan['crabs'])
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


def turn_starts(task, results):
    """{name: (leg order, numbers)}: the turn in use (16 Dec, made without the arm), the same standing like walk right
    UPRIGHT, the same with the legs stepping around the other way, and a fresh turn."""
    def numbers(order, g):
        C.TRAIN['spin_order'] = order
        return C.params_of(task, C.to_unit(dict(C.params_of(task), **g)))
    use = {n: float(v) for n, v in dict(C.params_of(task), **results['gaits'][task]['params']).items() if n in C.NAMES}
    up = results['walks']['walk right UPRIGHT with arm (22 Dec)']['wkF']['params']
    stand = dict(use, height=up['height'], **{n: up[n] for n in C.PER_LEG if n.startswith('height_')})
    out = {'in use': ('with', use), 'in use, upright stance': ('with', stand), 'in use, legs the other way round': ('against', use),
           'fresh': ('with', {})}
    # fine-tune, 24 Dec: only the 16 Dec turn
    C.LOW[:], C.HIGH[:] = WIDE                           # its own numbers, not clipped to another turn's band
    W = results['walks']
    o = W[OLD_TURN[task]][task]
    return {'16 Dec turn': ('with', numbers('with', {n: float(v) for n, v in dict(C.params_of(task), **o['params']).items() if n in C.NAMES}))}
    left = {n: float(v) for n, v in dict(C.params_of('vtL'), **W['tank turn left with arm (23 Dec)']['vtL']['params']).items() if n in C.NAMES}
    if task == 'vtL':                                    # it works on the robot: stay close, right legs (LF, RF) taller
        out = {'turn left 23 Dec': ('with', left),
               'turn left 23 Dec, right legs taller': ('with', dict(left, height_lf=left['height_lf'] + .008, height_rf=left['height_rf'] + .008))}
    else:                                                # the old slow turn right with the upright stance, its other leg
        old = {n: float(v) for n, v in dict(C.params_of(task), **W['tank turn right in use before 23 Dec training (16 Dec)']['vtR']['params']).items() if n in C.NAMES}
        old_up = dict(old, height=up['height'], **{n: up[n] for n in C.PER_LEG if n.startswith('height_')})
        rhythm = {n: left[n] for n in ('frames', 'duty', 'stride', 'lift')}
        out = {'16 Dec turn right, upright stance': ('with', old_up), '16 Dec turn right, other leg order': ('against', old_up),
               'fresh, turn left rhythm': ('with', rhythm)}
    return {k: (o, numbers(o, g)) for k, (o, g) in out.items()}


def fresh_state():
    results = C.load_results()
    return {'plan': plan, 'names': C.NAMES, 'low': C.LOW.tolist(), 'high': C.HIGH.tolist(), 'weights': L.WEIGHTS, 'seconds': 0.,
            'runs': {t: [new_run(t, n, g, o) for n, (o, g) in turn_starts(t, results).items()] for t in TASKS},
            'groups': {}, 'kept': {}, 'done': False, 'upright': L.UPRIGHT, 'spin': L.SPIN, 'right_legs': L.SPIN_RIGHT_LEGS, 'band': BAND}


def read_state():
    if NEW_START or not STATE.is_file():
        return fresh_state()
    state = json.loads(STATE.read_text(encoding='utf-8'))
    same = (state['plan'] == json.loads(json.dumps(plan)) and state['names'] == C.NAMES and np.allclose(state['low'], C.LOW)
            and np.allclose(state['high'], C.HIGH) and state['weights'] == L.WEIGHTS and state.get('upright') == L.UPRIGHT and state.get('spin') == L.SPIN and state.get('right_legs') == L.SPIN_RIGHT_LEGS and state.get('band') == BAND)
    if state['done'] or not same:
        STATE.replace(STATE.with_name(STATE.stem + time.strftime('-old-%d%b-%H%M%S.json')))
        say('The saved progress was ' + ('finished' if state['done'] else 'made with other settings') + ': starting again (old progress kept).')
        return fresh_state()
    say(f'Going on where it stopped ({state["seconds"] / 3600:.1f} h trained so far).')
    return state


def line(r):
    t = r['tests']
    return (f'turn {min(abs(m["yaw_rate"]) for m in t):.1f}-{np.mean([abs(m["yaw_rate"]) for m in t]):.1f} deg/s, wandering {max(100 * np.hypot(m["v_fwd"], m["v_side"]) for m in t):.2f} cm/s, '
            f'shin {max(max(m["shin_mean"]) for m in t):.0f} deg (top {max(max(m["shin_max"]) for m in t):.0f}), knees {min(min(m["knee_mm"]) for m in t):.0f} mm and body {min(m["body_mm"] for m in t):.0f} mm above the sand, '
            f'knee servo max {max(max(m["knee_sent"]) for m in t)}, ' f'{r["score"]:.0f} points | worst of {len(t)} tests: lift {min(min(m["clear_legs"]) for m in t):.1f} cm, drag {max(max(m["drag_legs"]) for m in t):.1f} cm, '
            f'drop {max(m["drop_mm"] for m in t):.0f} mm, balance {min(m["margin_mm"] for m in t):.0f} mm, arm {min(m["arm_gap_mm"] for m in t):.0f} mm above the sand, '
            '')


def keep(task, run, r, state, final=False):
    """Save as a kept walk, by name; never in use. The run with the best re-test wins."""
    old = state['kept'].get(task)
    if not final and old and old['score'] >= r['score']:              # only a better re-test replaces it
        return
    worst = int(np.argmin(r['scores']))
    entry = C.result_entry(task, {'params': run['best'], 'rows': r['rows'], 'ratio': r['ratio'], 'score': r['score'],
                                  'metrics': r['tests'][worst], 'check': r['tests']})
    entry['learned'] = f'{time.strftime("%Y-%m-%d %H:%M")} {KEEP[task]}'
    entry['note'] = (f'TANK TURN training ({PLAN}), legs step {run.get("order", "with")} the turn, round {run["gen"]}, started from: {run["name"]}; arm as mounted, shoulder {SHOULDER} deg, '
                     f'turn score (upright rules) on {len(r["tests"])} tests{" (final test)" if final else ""}')
    entry = json.loads(json.dumps(entry, default=L._plain))
    if PLAN == 'test':
        (FOLDER / f'test-turnfine-{task}.json').write_text(json.dumps(entry), encoding='utf-8')
    else:
        results = C.load_results()                           # fresh: only this kept walk is written
        results.setdefault('walks', {})[KEEP[task]] = {task: entry}
        C.save_results(results)
    state['kept'][task] = {'run': run['name'], 'score': r['score'], 'round': run['gen']}
    say(f'  SAVED "{KEEP[task]}" (from: {run["name"]}, round {run["gen"]}): {line(r)}')


# the narrow band around the 16 Dec numbers (m, or share of the cycle); anything else: 8 % of its range
OLD_TURN = {'vtL': 'tank turn left in use before 23 Dec training (16 Dec)', 'vtR': 'tank turn right in use before 23 Dec training (16 Dec)'}
BAND = {'height': .006, 'reach': .006, 'lift': .008, 'duty': .03, 'frames': 3, **{n: .006 for n in C.PER_LEG}}
WIDE = (C.LOW.copy(), C.HIGH.copy())


def narrow(task, start):
    """Bounds for this turn: a band around its 16 Dec numbers; the stride only longer (up to +8 mm); rhythm 56-62 frames."""
    lo, hi = WIDE[0].copy(), WIDE[1].copy()
    for i, n in enumerate(C.NAMES):
        v = float(start[n])
        b = BAND.get(n, .08 * (WIDE[1][i] - WIDE[0][i]))
        lo[i], hi[i] = max(WIDE[0][i], v - b), min(WIDE[1][i], v + b)
        if n == 'stride':
            lo[i], hi[i] = v, min(WIDE[1][i], v + .008)
        if hi[i] <= lo[i]:
            lo[i], hi[i] = WIDE[0][i], WIDE[1][i]
    C.LOW[:], C.HIGH[:] = lo, hi


def train(task, run, until, pool, preview, state):
    narrow(task, run['start'])
    es, recent, main = load_es(task, run), run.get('recent', []), None
    while run['gen'] < until:
        wait_for_charger(preview)
        t0, gen = now(), run['gen'] + 1
        xs = es.ask()
        walks = [job(run, full_params(task, run, x)) for x in xs]
        rs = pool.race(task, walks, L.tests(gen), record=16 if preview and not preview.waiting else 0)
        es.tell(xs, [r['score'] for r in rs])
        order = np.argsort([-r['score'] for r in rs])
        turn = float(np.mean([math.copysign(1, C.TASKS[task]['yaw']) * m['yaw_rate'] for m in rs[order[0]]['tests']]))
        run['slow'] = run.get('slow', 0) + 1 if turn < SLOW_DEG_S else 0
        if preview and rs[0]['trace']:
            traces = [r['trace'] for r in rs[:16] if r['trace']]
            preview.offer(traces, next((rs[k]['trace'] for k in order if rs[k]['trace']), None))
        recent = sorted(recent + [[rs[k]['score'], walks[k]['params']] for k in order[:2]], key=lambda a: -a[0])[:5]
        run.update(gen=gen, recent=recent, es={**{k: getattr(es, k).tolist() for k in CMA}, 'sigma': es.sigma, 'gen': es.gen})
        if gen % RETEST_EVERY == 0 or gen == until:          # the lucky ones drop out here
            group = [run['best'], full_params(task, run, np.clip(es.mean, 0, 1))] + [g for _, g in recent]
            again = pool.score(task, [job(run, g) for g in group], L.retests(10000 + gen))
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
        print(f'  [{SIDE[task]}, from {run["name"]}] round {gen}/{until}: best {rs[order[0]]["score"]:.0f} (turns {turn:.1f} deg/s), middle {rs[order[len(order) // 2]]["score"]:.0f} '
              f'(spread {es.sigma:.2f}, {now() - t0:.0f} s)', flush=True)
        if run['slow'] >= SLOW_ROUNDS and run['gen'] < until:
            say(f'  STOPPED {run["name"]} at round {gen}: its best turned slower than {SLOW_DEG_S} deg/s for {SLOW_ROUNDS} rounds')
            run.update(gen=until, stopped=True)
            save_state(state)


def main():
    FOLDER.mkdir(parents=True, exist_ok=True)
    if C.CLAW:
        raise SystemExit('Select Robot control → Move → Claw: Not fitted first.')
    wait_for_charger()
    stay_awake(True)
    state = read_state()
    workers = 12                                         # 24 Dec: leave room for Milan's browser (was cpu_count - 1 = 19)
    say(f'TANK TURN training "{PLAN}": model {C.model_path(False).name}, {plan["crabs"]} walks a round x {len(L.tests(1))} tests, {workers} at the same time.')
    preview = Preview(16) if ctx is not None else None
    pool = None
    try:
        pool = L.Pool(workers, idle=preview.step if preview else None, log=FOLDER / 'crabs.log')
        for stage, (count, until) in enumerate(zip((4, 1, 1), plan['rounds'])):   # 24 Dec: only the best start goes on
            for task in TASKS:
                if task in DONE_EARLY and stage:
                    continue
                key = f'{task}-{stage}'
                if key not in state['groups']:               # who goes on: the best re-tested ones, all on the same tests
                    runs = state['runs'][task]
                    if stage:
                        rs = pool.score(task, [job(r, r['best']) for r in runs], L.retests(20000 + stage))
                        ranked = [runs[k]['name'] for k in np.argsort([-r['score'] for r in rs])]
                        say(f'[{SIDE[task]}] ranking: ' + ', '.join(f'{r["name"]} {q["score"]:.0f}' for r, q in zip(runs, rs)))
                    else:
                        ranked = [r['name'] for r in runs]
                    state['groups'][key] = ranked[:count]
                for run in state['runs'][task]:
                    if run['name'] in state['groups'][key] and run['gen'] < until:
                        say(f'[{SIDE[task]}] from {run["name"]}: rounds {run["gen"] + 1}-{until}')
                        train(task, run, until, pool, preview, state)
        for task in TASKS:                                   # the end: every finalist and every start on 24 tests
            if task in DONE_EARLY:
                continue
            runs = state['runs'][task]
            starts = turn_starts(task, C.load_results())
            conds = L.final_tests()
            rs = pool.score(task, [job(r, r['best']) for r in runs] + [{'params': g, 'order': o} for o, g in starts.values()], conds)
            k = int(np.argmax([r['score'] for r in rs[:len(runs)]]))
            for n, r in zip([r['name'] + ' (trained)' for r in runs] + [n + ' (before)' for n in starts], rs):
                say(f'  final test, {SIDE[task]}, {n}: {line(r)}')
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
