"""Milan 30 Dec: WALK RIGHT v3, short. Walk left v3 B is fast on the robot (about one foot disc per step), walk right only a quarter.`nThe good walk right keeps its timing and leg order; its LEADING legs take over walk left B's leading-leg steps (1), or every`nleg goes halfway to B (2), or only B's knee timing on the leading legs (3). Not a mirror of B. Same short, safety-only tuning.`nKept walks only. Made from:`n`nMilan 28 Dec: WALK LEFT v3, short. Walk right (in use, 'walk right GOOD ON ROBOT with shell (28 Dec)') works on the
robot, the mirror walk left was terrible. Three walk-left shapes are built from 'walk left with shell (28 Dec)' (its own leg
order) and the example walk right (its role legs: leading / trailing): A = the example's swing timing, B = the example's
stance and push (mean and swing per joint), C = both; knees 12/13 at most 105 deg as sent. Each is tuned briefly with the
simulator ONLY AS A SAFETY CHECK (balance not worse than walk left with shell, no falling, feet not stuck, walking left,
arm clear of the sand, knee margin), never more than 8 deg per joint from its built shape; no score on speed or drag.
Crab as it is today: arm level, shell v4 + cover v2 (weights varied per test), no nuts. Kept walks only.
Made from:

Milan 24 Dec, TUNE THE 16 DEC TURNS' OWN FRAMES for the arm: the robot plays those frames and they turn well; their
numbers (params) no longer give the same frames (17 Dec servo-zero correction, up to 25 deg apart), so the frames
themselves are nudged: per joint a shift and a bigger or smaller swing, never more than 8 deg from the 16 Dec angle;
the shoulders never swing less (the turn stays). Same timing and leg order. Made from:

Milan 24 Dec, FINE-TUNE of the 16 Dec tank turns for the arm. On the robot they turn fine (the 23 Dec and v2 turns did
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
os.environ['CRAB_MODEL'] = 'arm77longAshell48cover48'   # arm + shell v4 + cover v2
os.environ['CRAB_SHELL'] = '1'                   # shell / cover weight varied per test
import sys
import time
from pathlib import Path

PLAN = os.environ.get('LONG_PLAN', 'tune')       # 'tune' (about 45 min) or 'test'
SHOULDER = 0                                     # the upper arm on the robot: 0 = level, 8 = 8 degrees up
NEW_START = False
RUN_LIMIT = 172800                               # Studio may let it run 48 hours
#          rounds after which each group stops: 4 starts, best 2, best 1; crabs per round
PLANS = {'tune': dict(rounds=(30,), crabs=48), 'fine': dict(rounds=(8, 20, 40), crabs=48),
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
STATE = FOLDER / f'state-rightv3-{PLAN}.json'
LOG = FOLDER / f'log-rightv3-{PLAN}.txt'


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



TUNE = {'test': dict(rounds=2, crabs=16), 'tune': dict(rounds=12, crabs=36)}[PLAN if PLAN in ('test', 'tune') else 'tune']
MAX_DEG = 8.
KEEP = {'1': 'walk right v3 1 - leading legs step like walk left B (30 Dec)', '2': 'walk right v3 2 - halfway to walk left B (30 Dec)',
        '3': 'walk right v3 3 - knee timing of walk left B (30 Dec)'}
VARIANTS = ('1', '2', '3')
SIDE = {v: f'walk right v3 {v}' for v in VARIANTS}
BUILT = json.loads((FOLDER / 'right_v3_built.json').read_text(encoding='utf-8'))
REF = 'walk right GOOD ON ROBOT with shell (28 Dec)'
OLD_TURN = {'vtL': 'tank turn left in use before 23 Dec training (16 Dec)', 'vtR': 'tank turn right in use before 23 Dec training (16 Dec)'}


def base(v, results):
    e = results['walks'][REF]['wkF']
    return np.array(BUILT[v], float), e


ZERO = {4: -15., 5: 10.}                         # robot zeros of knees 12 and 13 (user-data/crab-config.json, 28 Dec)
REF_BAL = None


def safety(r, A):
    """Lost points, safety only: balance not worse than walk left with shell, no falling, feet not stuck, walking left
    (not backward), arm clear of the sand, knee margin >= 15 deg to 140, knees 12/13 at most 105 as sent."""
    t = r['tests']
    bal = min(m['margin_mm'] for m in t); lift = min(min(m['clear_legs']) for m in t)
    v = min(100 * C.TASKS['wkF'].get('direction', 1) * m['v_fwd'] for m in t)
    arm = min(m['arm_gap_mm'] for m in t); knee = max(max(m['knee_sent']) for m in t)
    k1213 = max(A[:, 4].max() + ZERO[4], A[:, 5].max() + ZERO[5])
    lost = (300 * max(0., REF_BAL - bal) + 5000 * sum(bool(m['fell']) for m in t) + 800 * max(0., .3 - lift)
            + 800 * max(0., .5 - v) + 50 * max(0., 30 - arm) + 100 * max(0., knee - 125) + 100 * max(0., k1213 - 105.5))
    return -lost - 5 * max(0., bal - REF_BAL) * 0 + 20 * min(bal - REF_BAL, 5.)


def frames_of(B, x):
    """x in [0, 1]^16: per joint a shift (-8..+8 deg) and a swing factor (knees 0.85-1.15, shoulders 1.0-1.15)."""
    x = np.clip(np.asarray(x, float), 0, 1)
    mid = B.mean(0)
    shift = -MAX_DEG + 2 * MAX_DEG * x[:8]
    amp = np.where(np.arange(8) < 4, .95 + .15 * x[8:], .85 + .3 * x[8:])
    A = mid + amp * (B - mid) + shift
    A = np.clip(A, B - MAX_DEG, B + MAX_DEG)
    A[:, 4] = np.minimum(A[:, 4], 105. - ZERO[4]); A[:, 5] = np.minimum(A[:, 5], 105. - ZERO[5])
    rows, ratio = C.quantise([[float(v) for v in q] for q in A])
    return {'rows': rows, 'ratio': ratio}


X0 = np.r_[np.full(8, .5), np.full(4, 1 / 3), np.full(4, .5)]   # = the built shape


def line(r):
    t = r['tests']
    return (f'{r["score"]:.0f} safety points | worst of {len(t)}: speed {min(100 * m["v_fwd"] * C.TASKS["wkF"].get("direction", 1) for m in t):.1f} cm/s, fell {sum(bool(m["fell"]) for m in t)}, '
            f'lift {min(min(m["clear_legs"]) for m in t):.1f} cm, drag {max(max(m["drag_legs"]) for m in t):.1f} cm, drop {max(m["drop_mm"] for m in t):.0f} mm, '
            f'balance {min(m["margin_mm"] for m in t):.0f} mm, knees {min(min(m["knee_mm"]) for m in t):.0f} mm above the sand, arm {min(m["arm_gap_mm"] for m in t):.0f} mm, '
            f'knee servo max {max(max(m["knee_sent"]) for m in t)}')


def save_state(state):
    tmp = STATE.with_suffix('.tmp')
    tmp.write_text(json.dumps(state, default=L._plain), encoding='utf-8')
    tmp.replace(STATE)


def keep(task, x, r, state, final=False):
    old = state['kept'].get(task)
    if not final and old is not None and old >= r['score']:
        return
    results = C.load_results()
    B, e0 = base(task, results)
    f = frames_of(B, x)
    entry = json.loads(json.dumps(e0))
    worst = int(np.argmin(r['scores']))
    entry.update(frames=f['rows'], ratio=f['ratio'], score=r['score'], metrics=r['tests'][worst], check=r['tests'],
                 learned=f'{time.strftime("%Y-%m-%d %H:%M")} {KEEP[task]}',
                 note=f'walk right v3 {task}: the good walk right with walk left B per leg role (its own leg order), tuned for safety only, '
                      f'at most {MAX_DEG:g} deg per joint from the built shape (largest change {np.abs(np.array(f["rows"]) * f["ratio"] - B).max():.0f} deg); '
                      f'arm level + shell v4 + cover v2; {len(r["tests"])} tests{" (final test)" if final else ""}')
    entry = json.loads(json.dumps(entry, default=L._plain))
    if PLAN == 'test':
        (FOLDER / f'test-rightv3-{task}.json').write_text(json.dumps(entry), encoding='utf-8')
    else:
        results.setdefault('walks', {})[KEEP[task]] = {'wkF': entry}
        C.save_results(results)
    state['kept'][task] = r['score']
    say(f'  SAVED "{KEEP[task]}": {line(r)}')


def main():
    FOLDER.mkdir(parents=True, exist_ok=True)
    wait_for_charger()
    stay_awake(True)
    state = json.loads(STATE.read_text(encoding='utf-8')) if STATE.is_file() else {'runs': {}, 'kept': {}, 'done': False, 'seconds': 0.}
    if state.get('done'):
        STATE.replace(STATE.with_name(STATE.stem + time.strftime('-old-%d%b-%H%M%S.json')))
        state = {'runs': {}, 'kept': {}, 'done': False, 'seconds': 0.}
    workers = 12
    say(f'WALK RIGHT v3 ({PLAN}): 1, 2, 3, {TUNE["crabs"]} tries a round x {len(L.tests(1))} tests, {workers} at the same time, at most {MAX_DEG:g} deg per joint, safety only.')
    preview = Preview(16) if ctx is not None else None
    pool = None
    try:
        pool = L.Pool(workers, idle=preview.step if preview else None, log=FOLDER / 'crabs.log')
        global REF_BAL
        ref = C.load_results()['walks'][REF]['wkF']
        rr = pool.score('wkF', [dict(zip(('rows', 'ratio'), C.quantise([[v * (ref.get('ratio') or 1) for v in q] for q in ref['frames']])))], L.retests(10000))[0]
        REF_BAL = min(m['margin_mm'] for m in rr['tests'])
        say(f'  reference good walk right: balance {REF_BAL:.0f} mm (worst of 10)')
        for task in VARIANTS:
            B, _ = base(task, C.load_results())
            run = state['runs'].setdefault(task, {'gen': 0, 'es': None, 'best': X0.tolist(), 'flat': 0})
            es = C.CMAES(X0.copy(), sigma=.15, popsize=TUNE['crabs'])
            if run['es']:
                for k in CMA:
                    setattr(es, k, np.array(run['es'][k], float))
                es.sigma, es.gen = run['es']['sigma'], run['es']['gen']
            recent = run.get('recent', [])
            if run['gen'] < TUNE['rounds']:
                say(f'[{SIDE[task]}] rounds {run["gen"] + 1}-{TUNE["rounds"]}')
            while run['gen'] < TUNE['rounds']:
                wait_for_charger(preview)
                t0, gen = time.time(), run['gen'] + 1
                xs = es.ask()
                fs = [frames_of(B, x) for x in xs]
                rs = pool.score('wkF', fs, L.tests(gen), record=16 if preview and not preview.waiting else 0)
                for r_, f_ in zip(rs, fs):
                    r_['score'] = safety(r_, np.array(f_['rows'], float) * f_['ratio'])
                es.tell(xs, [r['score'] for r in rs])
                order = np.argsort([-r['score'] for r in rs])
                if preview and rs[0].get('trace'):
                    preview.offer([r['trace'] for r in rs[:16] if r.get('trace')], next((rs[k]['trace'] for k in order if rs[k].get('trace')), None))
                recent = sorted(recent + [[rs[k]['score'], np.clip(xs[k], 0, 1).tolist()] for k in order[:2]], key=lambda a: -a[0])[:4]
                run.update(gen=gen, recent=recent, es={**{k: getattr(es, k).tolist() for k in CMA}, 'sigma': es.sigma, 'gen': es.gen})
                if gen % 6 == 0 or gen == TUNE['rounds']:
                    group = [run['best'], np.clip(es.mean, 0, 1).tolist()] + [x for _, x in recent]
                    fs = [frames_of(B, x) for x in group]
                    again = pool.score('wkF', fs, L.retests(10000 + gen))
                    for r_, f_ in zip(again, fs):
                        r_['score'] = safety(r_, np.array(f_['rows'], float) * f_['ratio'])
                    k = int(np.argmax([r['score'] for r in again]))
                    run.update(best=group[k], recent=[]); recent = []
                    run['flat'] = 0 if k else run['flat'] + 1
                    say(f'  re-test, {SIDE[task]}, round {gen}: {line(again[k])}' + ('' if k else ' (the earlier best stays)'))
                    keep(task, group[k], again[k], state)
                    if run['flat'] >= 1:
                        say(f'  DONE EARLY {SIDE[task]} at round {gen}: 2 re-tests in a row found nothing better')
                        run['gen'] = TUNE['rounds']
                state['seconds'] += time.time() - t0
                save_state(state)
                print(f'  [{SIDE[task]}] round {gen}/{TUNE["rounds"]}: best {rs[order[0]]["score"]:.0f}, middle {rs[order[len(order) // 2]]["score"]:.0f} ({time.time() - t0:.0f} s)', flush=True)
        for task in VARIANTS:                                # the end: tuned against the built shape, on 24 tests
            B, e0 = base(task, C.load_results())
            x = state['runs'][task]['best']
            fs = [frames_of(B, x), frames_of(B, X0)]
            rs = pool.score('wkF', fs, L.final_tests())
            for r_, f_ in zip(rs, fs):
                r_['score'] = safety(r_, np.array(f_['rows'], float) * f_['ratio'])
            say(f'  final test, {SIDE[task]}, tuned: {line(rs[0])}')
            say(f'  final test, {SIDE[task]}, as built: {line(rs[1])}')
            k = 0 if rs[0]['score'] >= rs[1]['score'] else 1
            keep(task, x if k == 0 else X0.tolist(), rs[k], state, final=True)
        state['done'] = True
        save_state(state)
    finally:
        stay_awake(False)
        if pool:
            pool.close()
        if preview:
            preview.close()
    say(f'DONE after {state["seconds"] / 3600:.1f} hours. The walks in use did not change.')


if __name__ == '__main__':
    main()
