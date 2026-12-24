"""Long training of walk left and walk right with the arm (Milan 21 Dec). New file: crab_lab.py is used, not changed.

Milan: "I want it to step clear of the sand and have as minimal drops as possible, I don't want the arm to dig in or to
imbalance the robot. More generations and more crabs at the same time."

What is different from the FREE training:
  * its own score (score_long): points LOST per goal, in Milan's order (see WEIGHTS)
  * new measurements: how far the worst corner of the body falls, how close the arm comes to the sand, lean to the arm side
  * every walk is tried on six different "robots" (TESTS); 70 % of the score is the worst one, 30 % the average. The sand
    bumps and the servo errors change every round, so a walk cannot learn one stretch of sand by heart
  * the same walk scores a bit differently every time (luck): the best walks are tested again side by side every
    RETEST_EVERY rounds, and only that counts
  * four different starting walks per direction; the best go on
  * wider limits where the FREE+ walks were stuck (body shift, lean, height, each leg's length)
Settings only live in this process and its crabs: user-data/crab-config.json is not touched, so stopping leaves nothing.
"""
import ctypes
import json
import math
import os
import subprocess
import sys
import threading
import time
from pathlib import Path
from queue import SimpleQueue

import numpy as np

SHOULDER = int(os.environ.get('CRAB_SHOULDER', '0'))         # upper arm while walking: 0 (level) or 8 (deg up)
MODEL = {0: 'arm77longA', 8: 'arm77longA8'}[SHOULDER]
os.environ['CRAB_ARM'] = MODEL
import crab_lab as C          # noqa: E402
import pybullet as p          # noqa: E402

C.ARM_MODELS.setdefault('arm77longA8', 'whole arm as weight, 77 g, as mounted, shoulder 8 deg up')

ARM = 1.2                     # the arm's pull as calibrated on what the robot does (21 Dec)
RECIPE = dict(free=True, free_robots=6, arm_scale=ARM, free_clear_cm=2., pattern='wave', swing='kick', lift_cm=3., min_cm_s=1.5,
              min_duty=.75, min_stride_cm=1.5, min_reach_cm=1.2, min_kick_cm=0., min_tuck=0., overlap=.08, glide_mm=16., tilt_mm=14.,
              learn_lean=True, lean_cm=0., trail_cap_cm=2., mirror=False, loose_only=False, robust=False, uneven_cm=0.,
              check_uneven_cm=1., smooth=0., mass_shift_g=0., hold=True, step_up=.4, trail_cm=.5, trail_weight=1., hind_weight=1.,
              trail_lift=1., blend=0., shift_time=0., kick_trailing=False, elegance=1., walk_cm_s=5., fast_cm_s=15., steady=1.,
              balance_weight=1., yaw_weight=1., slip=3., drag=3., spin_style='steps', spin_deg_s=4., spin_order='with')
WIDER = {'trim': (-.020, .020), 'roll': (-.014, .014), 'pitch': (-.012, .012),
         **{f'scale_{l}': (.3, 1.) for l in ('lf', 'rf', 'rb', 'lb')},
         **{f'height_{l}': (-.014, .014) for l in ('lf', 'rf', 'rb', 'lb')},
         **{f'reach_{l}': (-.016, .016) for l in ('lf', 'rf', 'rb', 'lb')}}


def apply_settings():
    base = C._config
    if not getattr(base, 'long', False):
        def config():
            cfg = base()
            return {**cfg, 'training': {**(cfg.get('training') or {}), **RECIPE}}
        config.long = True
        C._config = config
    C._apply_training()
    for i, (n, lo, hi) in enumerate(C.PARAMS):
        if n in WIDER:
            lo, hi = WIDER[n]
        elif n == 'height':
            lo -= .006                                       # a lower body tips less (the arm's gap to the sand is scored)
        C.PARAMS[i] = (n, lo, hi)
    C.LOW = np.array([lo for _, lo, _ in C.PARAMS], float)
    C.HIGH = np.array([hi for _, _, hi in C.PARAMS], float)


apply_settings()


# ------------------------------------------------------------------------------------------------ the tests
def _sand(name, arm=ARM, **more):
    return {'name': name, 'floor': 'sand', 'friction': .8, 'claw_mass': 1., 'arm_scale': arm, **more}


def bumpy(seed, arm=ARM):
    """Bumps of +-6 mm and every leg servo up to 1.5 deg off; both differ per seed."""
    off = np.random.default_rng(1000 + seed).uniform(-1.5, 1.5, 8)
    return _sand(f'bumpy sand {seed}, servos up to 1.5 deg off', arm, floor='sand-uneven', seed=int(seed), uneven=.006,
                 offsets={8 + i: round(float(v), 1) for i, v in enumerate(off)})


def tests(seed):
    """Six robots for one round (the first is also the one in the 3D preview)."""
    return [_sand('loose sand'), _sand('arm pulls 1.5x', 1.5), bumpy(seed), _sand('arm pulls 1.0x', 1.),
            _sand('very loose sand', floor='sand-soft'),
            _sand('battery low: servos 80 % speed, 85 % force', servo_scale=.8, effort=.85)]


def retests(seed):
    """Re-test for the few best walks: the six, and four more."""
    return tests(seed) + [bumpy(seed + 501), bumpy(seed + 502, 1.5), _sand('arm 1.5x on very loose sand', 1.5, floor='sand-soft'),
                          _sand('arm 1.5x, battery low', 1.5, servo_scale=.8, effort=.85)]


def final_tests():
    return retests(9001) + retests(9101) + [bumpy(9201 + k, a) for k, a in enumerate((1., ARM, 1.35, 1.5))]


# ------------------------------------------------------------------------------------------------ the simulated crab
class LongLab(C.Lab):
    """C.Lab with three more measurements, taken once per frame while the walk is measured."""

    def __init__(self):
        super().__init__()
        self.arm_points = self._arm_points()
        self.log = None

    def _arm_points(self):
        """Outermost points of the drawn arm (plates, elbow servo, claw), per link."""
        import struct
        k = np.arange(400) + .5
        phi, th = np.arccos(1 - 2 * k / 400), math.pi * (1 + 5 ** .5) * k
        dirs = np.stack([np.cos(th) * np.sin(phi), np.sin(th) * np.sin(phi), np.cos(phi)], 1)
        out = {}
        for v in self.sim.visuals:
            if v['link'] not in ('arm-plates-link', 'arm-claw-link') or v['type'] != 'mesh':
                continue
            raw = (C.MODELS / v['filename']).read_bytes()
            n = struct.unpack('<I', raw[80:84])[0]
            w = np.frombuffer(raw[84:84 + 50 * n], dtype=np.dtype([('n', '<3f4'), ('v', '<9f4'), ('a', '<u2')]))['v'].reshape(-1, 3)
            R = np.array(p.getMatrixFromQuaternion(v['quaternion'])).reshape(3, 3)
            w = (w * np.array(v['scale'])) @ R.T + np.array(v['position'])
            out.setdefault(v['link'], []).append(w)
        res = {}
        for link, ws in out.items():
            w = np.concatenate(ws)
            res[self.links[link]] = w[np.unique((w @ dirs.T).argmax(0))]
        assert len(res) == 2, 'the arm is not drawn in this model'
        return res

    def condition(self, cond):
        super().condition(cond)
        for j in self.sim.joints:
            if j['id'] in self.leg_ids:
                j['effort'] = C.LEG_EFFORT * cond.get('effort', 1.)

    def support_margin(self):                                # called once per measured frame by run()
        margin = super().support_margin()
        if self.log is not None:
            s, c = self.sim, self.c
            pos, q = p.getBasePositionAndOrientation(s.robot, physicsClientId=c)
            R = np.array(p.getMatrixFromQuaternion(q)).reshape(3, 3)
            corners = [pos[2] + R[2, 0] * x + R[2, 1] * y for x in (-.05, .05) for y in (-.05, .05)]
            gap = 9.
            for link, pts in self.arm_points.items():
                ls = p.getLinkState(s.robot, link, computeForwardKinematics=1, physicsClientId=c)
                w = pts @ np.array(p.getMatrixFromQuaternion(ls[5])).reshape(3, 3).T + np.array(ls[4])
                low = w[w[:, 2].argmin()]
                gap = min(gap, low[2] - (s.terrain.height(low[0], low[1]) if s.terrain else 0.))
            self.log.append((*corners, gap))
        return margin

    def walk(self, rows, ratio, cond, seconds=6., record=False):
        self.log = []
        m = self.run(rows, ratio, cond, seconds=seconds, record=record)
        a, self.log = np.array(self.log or [[0.] * 5]), None
        fast = 10                                            # frames: a fall within a quarter of a second
        z = 1000 * a[:, :4]
        fall = max((float((z[:-k] - z[k:]).max()) for k in range(1, fast + 1) if len(z) > k), default=0.)
        m['drop_mm'] = round(max(0., fall), 1)               # the worst corner's biggest quick fall
        m['dip_mm'] = round(float((np.median(z, 0) - z.min(0)).max()), 1)   # the worst corner's lowest point below its usual height
        m['arm_gap_mm'] = round(1000 * float(a[:, 4].min()), 1)
        m['step_cm'] = round(100 * abs(m['v_fwd']) * len(rows) * C.FRAME_S, 2)   # sideways per step cycle
        return m


# ------------------------------------------------------------------------------------------------ the score
# Points lost. Rule of thumb: 100 points = "this is clearly wrong and Milan would see it".
WEIGHTS = {
    # 1 every foot clear of the sand (the worst leg counts most, every leg counts)
    'clear_goal_cm': 2., 'clear_worst': 300., 'clear_each': 60., 'stuck_cm': 1., 'stuck': 500.,
    'drag': 100., 'drag_max_cm': 1., 'drag_over': 600., 'slip': 100.,
    # 2 no drops
    'drop_ok_mm': 3., 'drop': 15., 'dip_ok_mm': 4., 'dip': 15., 'rock': 25.,
    # 3 the arm: never in or near the sand, never pulling the crab over
    'gap_hard_mm': 15., 'gap_hard': 40., 'gap_ok_mm': 25., 'gap': 6., 'touch': 1000.,
    'lean_arm_ok': 1., 'lean_arm': 40., 'lean_ok': 4., 'lean': 8.,
    'margin_ok_mm': 10., 'margin': 25., 'margin_out': 60., 'fell': 2000.,
    # 4 sideways and straight, at a useful speed (enough, not the fastest) with real steps
    'speed_cm_s': 1.5, 'speed': 800., 'step_cm': 2., 'step': 400., 'turn': 25., 'drift': 40., 'faster': 20., 'fast_cm_s': 2.5,
}


def lost_points(task, m):
    w = WEIGHTS
    v = 100 * C.TASKS[task]['direction'] * m['v_fwd']
    clear, drag = m.get('clear_legs') or [0.] * 4, m.get('drag_legs') or [9.] * 4
    short = [max(0., w['clear_goal_cm'] - c) for c in clear]
    lean_arm = -m.get('tilt_right_down', 0.)                 # the arm hangs on the dog's left
    margin, gap = m.get('margin_mm', 0.), m['arm_gap_mm']
    feet = (w['clear_worst'] * max(short) + w['clear_each'] * sum(short) + w['stuck'] * sum(max(0., w['stuck_cm'] - c) for c in clear)
            + w['drag'] * max(drag) + w['drag_over'] * sum(max(0., d - w['drag_max_cm']) for d in drag) + w['slip'] * m.get('slip', 0.))
    drops = (w['drop'] * max(0., m['drop_mm'] - w['drop_ok_mm']) + w['dip'] * max(0., m['dip_mm'] - w['dip_ok_mm'])
             + w['rock'] * m.get('rock', 0.))
    arm = (w['gap_hard'] * max(0., w['gap_hard_mm'] - gap) + w['gap'] * max(0., w['gap_ok_mm'] - gap) + w['touch'] * (gap < 0)
           + w['lean_arm'] * max(0., lean_arm - w['lean_arm_ok']) + w['lean'] * max(0., m.get('tilt_mean', 0.) - w['lean_ok'])
           + w['margin'] * max(0., w['margin_ok_mm'] - margin) + w['margin_out'] * max(0., -margin) + w['fell'] * bool(m['fell']))
    walk = (w['speed'] * min(2., max(0., w['speed_cm_s'] - v) / w['speed_cm_s'])
            + w['step'] * max(0., w['step_cm'] - max(0., v) / 100 * 100 * m['cycle_s'])
            + w['turn'] * abs(m['yaw_rate']) + w['drift'] * min(5., abs(m['v_side']) * 100 / max(abs(v), .5))
            - w['faster'] * min(max(v, 0.), w['fast_cm_s']) / w['fast_cm_s'])
    hard = 2 * m.get('clamps', 0) + C.LOAD_W * m.get('load', 0.) + C.LOAD_PEAK_W * max(0., m.get('load_peak', 0.) - .8) + m.get('hardware', 0.)
    return {'feet': feet, 'drops': drops, 'arm': arm, 'walk': walk, 'servos': hard}


def score_long(task, m):
    return -sum(lost_points(task, m).values())


def total(scores):
    return float(.7 * min(scores) + .3 * np.mean(scores))


# ------------------------------------------------------------------------------------------------ crabs in parallel
TAG = '@@LONG@@'


def _plain(v):
    return v.item() if hasattr(v, 'item') else str(v)


def _job(lab, job):
    task = job['task']
    if job.get('rows'):
        rows, ratio, clamps, hw = job['rows'], job['ratio'], 0, 0.
    else:
        rows, clamps = C.task_rows(task, job['params'])
        rows, ratio = C.quantise(rows)
        hw = C.free_hardware_penalty(job['params'], rows, ratio)
    cond = dict(job['cond'])
    if cond.get('offsets'):
        cond['offsets'] = {int(k): v for k, v in cond['offsets'].items()}
    m = lab.walk(rows, ratio, cond, record=job.get('record', False))
    trace = m.pop('trace', None)
    m.update(clamps=clamps, hardware=hw, cycle_s=len(rows) * C.FRAME_S)
    return {'score': score_long(task, m), 'm': m, 'trace': trace, 'rows': rows, 'ratio': ratio}


def full_speed():
    """Windows slows down hidden background programs (efficiency mode): not this training's own processes."""
    try:
        class State(ctypes.Structure):
            _fields_ = [('Version', ctypes.c_ulong), ('ControlMask', ctypes.c_ulong), ('StateMask', ctypes.c_ulong)]
        k = ctypes.windll.kernel32
        k.GetCurrentProcess.restype = ctypes.c_void_p
        k.SetProcessInformation.argtypes = [ctypes.c_void_p, ctypes.c_int, ctypes.c_void_p, ctypes.c_ulong]
        return bool(k.SetProcessInformation(k.GetCurrentProcess(), 4, ctypes.byref(State(1, 1, 0)), 12))
    except (AttributeError, OSError):
        return False


def worker():
    if os.environ.get('CRAB_FULL_SPEED', '1') == '1':
        full_speed()
    lab = LongLab()
    out = sys.stdout
    out.write(TAG + '{"ready": true}\n'); out.flush()
    for line in sys.stdin:
        job = json.loads(line)
        if job.get('quit'):
            break
        try:
            r = _job(lab, job)
        except Exception as error:
            r = {'error': f'{type(error).__name__}: {error}'}
        r['id'] = job['id']
        out.write(TAG + json.dumps(r, default=_plain) + '\n'); out.flush()


class Pool:
    """Crabs in their own processes; every test of every walk is a job of its own, so no core waits for a slow one.
    A crab that dies is replaced and its test done again."""

    def __init__(self, workers, idle=None, log=None):
        self.idle, self.inbox, self.arrived = idle, SimpleQueue(), threading.Event()
        self.log = open(log or os.devnull, 'w', encoding='utf-8')
        self.procs, self.ready, self.deaths, self.closed = [None] * workers, set(), 0, False
        for i in range(workers):
            self._start(i)
        while len(self.ready) < workers:
            i, msg = self._next()
            if msg is None:
                self._replace(i)
            elif msg.get('ready'):
                self.ready.add(i)

    def _start(self, i):
        proc = subprocess.Popen([sys.executable, '-u', str(Path(__file__).resolve()), '--worker'], cwd=str(Path(__file__).parent),
                                stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=self.log, text=True, encoding='utf-8', bufsize=1,
                                creationflags=getattr(subprocess, 'CREATE_NO_WINDOW', 0) | getattr(subprocess, 'BELOW_NORMAL_PRIORITY_CLASS', 0), env={**os.environ, 'CRAB_SHOULDER': str(SHOULDER)})
        self.procs[i] = proc
        threading.Thread(target=self._read, args=(i, proc), daemon=True).start()

    def _read(self, i, proc):
        for line in proc.stdout:
            if line.startswith(TAG):
                self.inbox.put((i, json.loads(line[len(TAG):]))); self.arrived.set()
        if not self.closed and self.procs[i] is proc:
            self.inbox.put((i, None)); self.arrived.set()

    def _replace(self, i):
        self.deaths += 1
        if self.deaths > 60:
            raise RuntimeError('The training crabs keep stopping; see user-data/long_training/crabs.log')
        self.ready.discard(i)
        self._start(i)

    def _next(self):
        while self.inbox.empty():
            self.arrived.clear()
            if self.inbox.empty():
                if self.idle:
                    self.idle()
                else:
                    self.arrived.wait(.05)
        return self.inbox.get()

    def run(self, jobs):
        """jobs: list of dicts; returns their results in the same order."""
        results, todo, busy = [None] * len(jobs), list(range(len(jobs)))[::-1], {}

        def give(i):
            if todo:
                k = todo.pop(); busy[i] = k
                try:
                    self.procs[i].stdin.write(json.dumps({**jobs[k], 'id': k}, default=_plain) + '\n'); self.procs[i].stdin.flush()
                except OSError:
                    pass                                     # it died: _read reports it, the job goes back
        for i in list(self.ready):
            give(i)
        left = len(jobs)
        while left:
            i, r = self._next()
            if r is None:
                if i in busy:
                    todo.append(busy.pop(i))
                self._replace(i)
            elif r.get('ready'):
                self.ready.add(i); give(i)
            elif busy.get(i) == r.get('id'):
                k = busy.pop(i)
                if 'error' in r:
                    raise RuntimeError('Training crab error: ' + r['error'])
                results[k] = r; left -= 1
                give(i)
        return results

    def score(self, task, walks, conds, record=0):
        """Every walk ({'params'} or {'rows', 'ratio'}) on every test; returns per walk the total and the test results."""
        jobs = [{'task': task, 'cond': c, 'record': n == 0 and k < record, **w} for n, c in enumerate(conds) for k, w in enumerate(walks)]
        rs = self.run(jobs)
        out = []
        for k in range(len(walks)):
            mine = [rs[n * len(walks) + k] for n in range(len(conds))]
            out.append({'score': total([r['score'] for r in mine]), 'tests': [r['m'] for r in mine], 'scores': [r['score'] for r in mine],
                        'trace': mine[0]['trace'], 'rows': mine[0]['rows'], 'ratio': mine[0]['ratio']})
        return out

    def race(self, task, walks, conds, record=0, first=3, go_on=.6):
        """As score(), but only the best 60 % after the first three tests do the other three (a quarter less work). The
        search learns from the best half only, so the ones that drop out would not have counted; they rank last."""
        out = self.score(task, walks, conds[:first], record)
        order = np.argsort([-r['score'] for r in out])
        n = math.ceil(go_on * len(walks))
        for k, r in zip(order[:n], self.score(task, [walks[k] for k in order[:n]], conds[first:])):
            a = out[k]
            a['tests'] += r['tests']; a['scores'] += r['scores']; a['score'] = total(a['scores'])
        for k in order[n:]:
            out[k]['score'] -= 1e5
        return out

    def close(self):
        self.closed = True
        for proc in self.procs:
            try:
                proc.stdin.write('{"quit": true}\n'); proc.stdin.flush()
            except OSError:
                pass
        for proc in self.procs:
            try:
                proc.wait(3)
            except subprocess.TimeoutExpired:
                proc.kill()


# ------------------------------------------------------------------------------------------------ starting walks
def start_params(task, results):
    """Four different walks to start from: {name: numbers}. Milan 21 Dec: left and right are trained separately and never
    mirrored, so each direction starts only from walks that were trained for that direction itself."""
    side = 'left' if task == 'bk' else 'right'
    walks = results['walks']

    def of(name):
        g = dict(C.params_of(task), **walks[name][task]['params'])
        return {n: float(g[n]) for n in C.NAMES}
    out = {f'FREE+ {side}': of(f'walk {side} FREE+ with arm (21 Dec)'),
           f'FREE+ {side}, other': of(f'walk {side} FREE+ with arm, other start (21 Dec)'),
           f'FREE {side}': of(f'walk {side} FREE with arm (20 Dec)'),
           f'FREE {side}, other': of(f'walk {side} FREE with arm, other start (20 Dec)')}
    return {k: C.params_of(task, C.to_unit(dict(C.params_of(task), **g))) for k, g in out.items()}


if __name__ == '__main__' and '--worker' in sys.argv:
    worker()
