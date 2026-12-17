"""Walk left: fix the back-left leg dragging, trained in cycles (simulator only, the walk in use is NOT changed).

Starts from 'try: walk left = exact mirror of walk right'. The front legs keep exactly the mirror walk's frames (their
plant-then-push stays as it is); only the two hind legs (leading when walking left) are reshaped: extra knee fold while
the foot is in the air (lifts it higher), a shoulder bump during the swing, an earlier lift / later landing, and the hind
standing height. Each cycle: ROUNDS rounds x POPULATION tries on flat loose and uneven loose sand, the worse counts; the
back-left foot's drag and lift count extra. The next cycle starts from the best of the one before. Every cycle's best is
kept as "try: mirror walk left, cycle N". Joint limits = the robot's firmware now: front knees fold to 120, hind knees to
125 (one byte), shoulders as Petoi; at most 6 degrees per 24 ms frame (250 deg/s).
"""
import copy, json, math, os, subprocess, sys, threading, time
from pathlib import Path
from queue import SimpleQueue

CYCLES = 4
ROUNDS = 10
POPULATION = 12
RUN_LIMIT = 14400
START = 'try: walk left = exact mirror of walk right'
LB_W, RB_W = 1.0, 0.5            # extra weight on the back-left (and back-right) foot: drag and lift
EXTRA = dict(hind_weight=2.0)

SCR = Path(os.path.dirname(os.path.abspath(__file__)))
APP = Path(os.path.join(os.path.dirname(os.path.abspath(__file__)), '..') + r'\app')
sys.path.insert(0, str(APP))
import crab_lab as C          # noqa: E402
import numpy as np            # noqa: E402
try:
    from bittle_sim import ctx
except Exception:             # run outside Studio: no 3D view
    ctx = None

TAG = '@@LBW '
LEGS = C.LEGS
HIND = [2, 3]                 # RB, LB
NAMES = {2: 'RB', 3: 'LB'}
# sim angle limits matching the firmware (sim knee = -sent knee): front knee sent >= -120, hind sent >= -100 (fold
# direction of the hind knees is negative in the sim, up to -125 = one byte)
LIM = {'sh_front': (-200, 80), 'sh_hind': (-80, 200), 'kn_front': (-125, 120), 'kn_hind': (-125, 100)}


def parse_rules(s):
    out = {}
    for tok in s.split():
        if '=' not in tok or tok.startswith('frame='):
            continue
        k, v = tok.split('=', 1)
        if v in ('True', 'False'):
            out[k] = v == 'True'
        else:
            try:
                out[k] = float(v)
            except ValueError:
                out[k] = v
    return out


def cond_index(prefix):
    return next(i for i, c in enumerate(C.CONDITIONS) if c['name'].startswith(prefix))


CONDS = [cond_index('flat loose'), cond_index('uneven loose')]


def fk(s, k):
    th = math.radians(s)
    ky, kz = -C.L1 * math.sin(th), -C.L1 * math.cos(th)
    sh = math.radians(k - 90 - C.KNEE_SHIFT + s)
    return ky - C.L2 * math.sin(sh), kz - C.L2 * math.cos(sh)


def air_window(rows, li):
    z = np.array([fk(r[li], r[4 + li])[1] for r in rows])
    up = z > z.min() + .25 * (z.max() - z.min())
    n = len(rows)
    start = next(t for t in range(n) if up[t] and not up[t - 1])
    length = 0
    while up[(start + length) % n]:
        length += 1
    return start, length


def build(base, x, windows):
    """x in [0,1]^7 -> corrected rows (speed-limited, clipped), clamps, lag."""
    v = lambda u, lo, hi: lo + (hi - lo) * u
    rows = np.array(base, float)
    n = len(rows)
    planned = rows.copy()
    H = v(x[6], -10, 10)
    for j, li in enumerate(HIND):
        K, S, E = v(x[3 * j], -8, 28), v(x[3 * j + 1], -15, 15), v(x[3 * j + 2], 0, 4)
        a, L = windows[li]
        a0, L2 = a - E, L + 2 * E
        for tt in range(int(math.floor(a0)) - 1, int(math.ceil(a0 + L2)) + 2):
            ph = (tt - a0) / L2
            if 0 <= ph <= 1:
                b = math.sin(math.pi * ph) ** 2
                planned[tt % n, 4 + li] -= K * b        # hind knee: more fold = more negative
                planned[tt % n, li] += S * b
        planned[:, 4 + li] += H
    clamps = 0
    for li in range(4):
        sh = LIM['sh_front'] if C.FRONT[LEGS[li]] else LIM['sh_hind']
        kn = LIM['kn_front'] if C.FRONT[LEGS[li]] else LIM['kn_hind']
        for col, (lo, hi) in ((li, sh), (4 + li, kn)):
            clamps += int(((planned[:, col] < lo) | (planned[:, col] > hi)).sum())
            planned[:, col] = np.clip(planned[:, col], lo, hi)
    planned = np.round(planned)
    out = planned.copy()
    step = 6.
    for _ in range(4):                              # servo speed: at most 6 degrees per frame, around the cycle
        for t in range(n):
            out[t] = out[t - 1] + np.clip(planned[t] - out[t - 1], -step, step)
    out = np.round(out).astype(int)
    lag = float(np.abs(out - planned).max())
    return out.tolist(), clamps, lag


def check_limits(rows):
    bad = []
    for t, f in enumerate(rows):
        for li, leg in enumerate(LEGS):
            sh = LIM['sh_front'] if C.FRONT[leg] else LIM['sh_hind']
            if not sh[0] <= f[li] <= sh[1]:
                bad.append((t, leg, 'shoulder', f[li]))
            sent = -f[4 + li]
            lo = -120 if C.FRONT[leg] else -100
            if not (lo <= sent <= 200 and abs(sent) <= 125):
                bad.append((t, leg, 'knee sent', sent))
    for t in range(len(rows)):
        d = max(abs(a - b) for a, b in zip(rows[t], rows[t - 1]))
        if d > 6:
            bad.append((t, 'speed', d))
    return bad


class Pool:
    """Training crabs in their own processes. A crab that fails (on this PC one sometimes can't write its first line)
    is started again, and its job sent again."""

    def __init__(self, workers, rules, idle):
        self.idle, self.inbox, self.ev = idle, SimpleQueue(), threading.Event()
        self.rules, self.gen, self.restarts = rules, {}, 0
        self.procs = [None] * workers
        for i in range(workers):
            self._spawn(i)
        ready = set()
        while len(ready) < workers:
            i, m = self._next()
            if m is None:
                self._respawn(i)
            elif 'error' in m:
                raise RuntimeError(m['error'])
            else:
                ready.add(i)

    def _spawn(self, i):
        flags = getattr(subprocess, 'CREATE_NO_WINDOW', 0)
        p = subprocess.Popen([sys.executable, '-u', str(SCR / 'lbw_worker.py')], stdin=subprocess.PIPE,
                             stdout=subprocess.PIPE, stderr=open(SCR / f'lbw_worker_{os.getpid()}.log', 'a'), text=True,
                             encoding='utf-8', bufsize=1, creationflags=flags)
        self.procs[i] = p
        self.gen[i] = self.gen.get(i, 0) + 1
        threading.Thread(target=self._read, args=(i, p, self.gen[i]), daemon=True).start()
        p.stdin.write(json.dumps({'rules': self.rules, 'knee': C.KNEE_BEND}) + '\n'); p.stdin.flush()

    def _respawn(self, i):
        self.restarts += 1
        if self.restarts > 30:
            raise RuntimeError('training crabs keep stopping')
        try:
            self.procs[i].kill()
        except Exception:
            pass
        self._spawn(i)
        while True:                                     # wait for this one to be ready (others keep their messages)
            j, m = self._next(only=i)
            if m is None:
                self.restarts += 1
                if self.restarts > 30:
                    raise RuntimeError('training crabs keep stopping')
                self.procs[i].kill(); self._spawn(i)
                continue
            if 'error' in m:
                raise RuntimeError(m['error'])
            return

    def _read(self, i, p, gen):
        try:
            for line in p.stdout:
                if line.startswith(TAG):
                    self.inbox.put((i, gen, json.loads(line[len(TAG):]))); self.ev.set()
        except Exception:
            pass
        self.inbox.put((i, gen, None)); self.ev.set()

    def _next(self, only=None):
        held = []
        try:
            while True:
                if not self.inbox.empty():
                    i, gen, m = self.inbox.get()
                    if gen != self.gen.get(i):
                        continue                         # from a crab that was replaced
                    if only is not None and i != only:
                        held.append((i, gen, m)); continue
                    return i, m
                self.ev.clear()
                if self.inbox.empty():
                    if self.idle:
                        self.idle()
                    else:
                        self.ev.wait(.05)
        finally:
            for h in held:
                self.inbox.put(h)

    def run(self, jobs):
        res, todo, done = [None] * len(jobs), list(reversed(list(enumerate(jobs)))), 0
        busy = {}
        def send(i, item=None):
            k, j = item or todo.pop()
            busy[i] = (k, j)
            self.procs[i].stdin.write(json.dumps(dict(j, id=k, conds=CONDS)) + '\n'); self.procs[i].stdin.flush()
        for i in range(min(len(self.procs), len(todo))):
            send(i)
        while done < len(jobs):
            i, m = self._next()
            if m is None:                               # crab stopped: start it again, send its job again
                self._respawn(i)
                if i in busy:
                    send(i, busy[i])
                continue
            res[m['id']] = m['res']; done += 1
            busy.pop(i, None)
            if todo:
                send(i)
        return res

    def close(self):
        for p in self.procs:
            try:
                p.stdin.close(); p.kill()
            except Exception:
                pass

def judge(res):
    """flat loose sand counts fully, uneven sand 30 %: trainer score minus the back-left / back-right extra
    (on the robot the back-left foot drags on flat sand; the uneven sand is mostly the front feet's problem)."""
    lift = C.TRAIN['lift_cm']
    total = []
    for r in res:
        m = r['m']
        dr, cl = m.get('drag_legs') or [0] * 4, m.get('clear_legs') or [9] * 4
        extra = sum(w * (60 * dr[li] + 80 * max(0., lift - cl[li])) for li, w in ((3, LB_W), (2, RB_W)))
        total.append(r['score'] - extra - 1000 * bool(m.get('fell')))
    return total[0] + .3 * total[1]


class Preview:
    def __init__(self, count):
        self.on = ctx is not None
        if not self.on:
            return
        self.spots = [(.5 + .4 * (k % 3), (k // 3 - ((count + 2) // 3 - 1) / 2) * .5) for k in range(count)]
        ctx.crowd_setup([list(s) for s in self.spots])
        self.rate = ctx.rate(50)
        self.tries, self.best, self.waiting, self.k = [], None, None, 0

    def offer(self, tries, best):
        if self.on:
            self.waiting = (tries, best)

    def step(self):
        if not self.on:
            time.sleep(.02); return
        length = max([len(t) for t in self.tries if t] + [len(self.best or [])] + [0])
        if self.waiting and (self.k >= length + 20 or not length):
            self.tries, self.best = self.waiting[0] or self.tries, self.waiting[1] or self.best
            self.waiting, self.k = None, 0
        poses = {}
        if self.best:
            poses['main'] = self.best[min(self.k, len(self.best) - 1)]
        for n, tr in enumerate(self.tries[:len(self.spots)], 1):
            if tr:
                f = tr[min(self.k, len(tr) - 1)]
                x, y = self.spots[n - 1]
                poses[f'try-{n}'] = [f[0] + x, f[1] + y] + f[2:]
        if poses:
            ctx.crowd(poses)
        self.k += 1
        if length and self.k > length + 20 and not self.waiting:
            self.k = 0
        self.rate.sleep()


def legs_line(m):
    dr, cl = m.get('drag_legs') or [0] * 4, m.get('clear_legs') or [0] * 4
    return ', '.join(f'{l} {c:+.1f}/{d:.1f}' for l, c, d in zip(LEGS, cl, dr))


def main():
    if C.KNEE_BEND != 120:
        raise SystemExit(f'knee_limit is {C.KNEE_BEND:g}, not 120')
    results = C.load_results()
    start = results['walks'][START]['bk']
    rules = parse_rules(start['rules']); rules.pop('uneven_cm', None); rules.update(EXTRA)
    C.set_training(feet_kind='v3d4', uneven_cm=0., **rules)
    if C._config().get('knee_limit') != 120:
        raise SystemExit('crab-config.json lost knee_limit 120')
    is_str = isinstance(start['frames'][0], str)
    base = [[int(v) for v in (f.split() if is_str else f)] for f in start['frames']]
    preview = Preview(POPULATION)
    workers = max(1, min(POPULATION, (os.cpu_count() or 2) - 2))
    pool = Pool(workers, rules, preview.step)
    print(f'Walk left, back-left fix: {CYCLES} cycles x {ROUNDS} rounds x {POPULATION} tries, from "{START}".')
    print('Front legs keep the mirror frames; the hind legs are reshaped. Out/drag cm per leg = how far the foot point '
          'comes out of the sand / how far it drags through it (flat loose sand).')
    print('3D view: the crabs next to the robot replay each round\'s tries; the robot in the middle the best so far.\n')
    try:
        r0 = pool.run([{'rows': base, 'clamps': 0, 'lag': 0., 'record': True}])[0]
        best_score = judge(r0)
        print(f'cycle 0 (the mirror walk): score {best_score:.0f} | {100*abs(r0[0]["m"]["v_fwd"]):.1f} cm/s | '
              f'out/drag: {legs_line(r0[0]["m"])} | uneven: {legs_line(r0[1]["m"])}', flush=True)
        preview.offer(None, r0[0]['trace'])
        table = [('mirror', best_score, r0)]
        cur = base
        for cyc in range(1, CYCLES + 1):
            windows = {li: air_window(cur, li) for li in HIND}
            zero = np.array([8 / 36, .5, 0., 8 / 36, .5, 0., .5])
            es = C.CMAES(zero, sigma=.15, popsize=POPULATION)
            cyc_best = (judge(pool.run([{'rows': cur, 'clamps': 0, 'lag': 0., 'record': False}])[0]), cur, None, None)
            for rnd in range(ROUNDS):
                xs = es.ask()
                built = [build(cur, x, windows) for x in xs]
                res = pool.run([{'rows': b[0], 'clamps': b[1], 'lag': b[2], 'record': True} for b in built])
                fit = [judge(r) for r in res]
                es.tell(xs, fit)
                k = int(np.argmax(fit))
                if fit[k] > cyc_best[0]:
                    cyc_best = (fit[k], built[k][0], res[k], xs[k])
                preview.offer([r[0]['trace'] for r in res], cyc_best[2][0]['trace'] if cyc_best[2] else None)
                print(f'  cycle {cyc} round {rnd + 1}/{ROUNDS}: best try {fit[k]:.0f}, cycle best {cyc_best[0]:.0f}', flush=True)
            if cyc_best[2] is None or cyc_best[0] <= best_score + 1:
                print(f'cycle {cyc}: no better than before ({cyc_best[0]:.0f} vs {best_score:.0f}): stop.', flush=True)
                break
            best_score, cur, res = cyc_best[0], cyc_best[1], cyc_best[2]
            bad = check_limits(cur)
            m = res[0]['m']
            print(f'cycle {cyc}: score {best_score:.0f} | {100*abs(m["v_fwd"]):.1f} cm/s, slip {100*m.get("slip",0):.0f}% | '
                  f'out/drag: {legs_line(m)} | uneven: {legs_line(res[1]["m"])} | limit problems {len(bad)}', flush=True)
            table.append((f'cycle {cyc}', best_score, res))
            e = copy.deepcopy(start)
            e['frames'] = [' '.join(str(v) for v in f) for f in cur] if is_str else cur
            e['learned'] = f'try 2026-12-17 mirror walk left, back-left fix, cycle {cyc}'
            e['rules'] = start['rules'] + f' lb_cycle={cyc} hind_weight=2.0'
            e['metrics'] = {k: v for k, v in m.items() if k != 'trace'}
            e['score'] = best_score
            out = C.load_results()
            out.setdefault('walks', {})[f'try: mirror walk left, cycle {cyc}'] = {'bk': e}
            C.save_results(out)
            print(f'  kept as "try: mirror walk left, cycle {cyc}"', flush=True)
        (SCR / 'lb_cycles_table.json').write_text(json.dumps(
            [{'name': n, 'score': s, 'flat': r[0]['m'], 'uneven': r[1]['m']} for n, s, r in table], default=float), encoding='utf-8')
    finally:
        pool.close()
    print('\nDone. The walk in use is not changed.')


if __name__ == '__main__':
    main()


