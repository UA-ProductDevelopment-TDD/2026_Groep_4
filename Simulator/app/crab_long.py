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
MODEL = os.environ.get('CRAB_MODEL') or {0: 'arm77longA', 8: 'arm77longA8'}[SHOULDER]   # CRAB_MODEL: e.g. the shell models (28 Dec)
os.environ['CRAB_ARM'] = MODEL
import crab_lab as C          # noqa: E402
import pybullet as p          # noqa: E402

C.ARM_MODELS.setdefault('arm77longA8', 'whole arm as weight, 77 g, as mounted, shoulder 8 deg up')
C.ARM_MODELS.setdefault('arm77longAshell48cover48', 'arm 77 g + hermit shell v4 48 g + crab cover v2 48 g (estimates)')
for _g in (34, 48, 58):                                     # 28 Dec: arm77longA + hermit crab shell v4 (estimated weights)
    C.ARM_MODELS.setdefault(f'arm77longAshell{_g}', f'whole arm 77 g as mounted + hermit shell v4, {_g} g')

ARM = 1.2                     # the arm's pull as calibrated on what the robot does (21 Dec)
RECIPE = dict(free=True, free_robots=6, arm_scale=ARM, free_clear_cm=2., pattern='wave', swing='kick', lift_cm=3., min_cm_s=1.5,
              min_duty=.75, min_stride_cm=1.5, min_reach_cm=1.2, min_kick_cm=0., min_tuck=0., overlap=.08, glide_mm=16., tilt_mm=14.,
              learn_lean=True, lean_cm=0., trail_cap_cm=2., mirror=False, loose_only=False, robust=False, uneven_cm=0.,
              check_uneven_cm=1., smooth=0., mass_shift_g=0., hold=True, step_up=.4, trail_cm=.5, trail_weight=1., hind_weight=1.,
              trail_lift=1., blend=0., shift_time=0., kick_trailing=False, elegance=1., walk_cm_s=5., fast_cm_s=15., steady=1.,
              balance_weight=1., yaw_weight=1., slip=3., drag=3., spin_style='steps', spin_deg_s=4., spin_order='with')
# (spins: one leg at a time around the body, 'with' the turn; a job may ask for 'against', see _job)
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


# 28 Dec, CRAB_SHELL: shell v4 and cover v2 not weighed yet: every test gets one of these (shell g, cover g), from 30 %
# lighter than the estimate (48 g each) to solid PLA (shell 58 g, cover 105 g), in turn
SHELL = bool(os.environ.get('CRAB_SHELL'))
SHELL_WEIGHTS = [(48, 48), (58, 105), (34, 32), (58, 70), (48, 48), (34, 105), (58, 32), (48, 70)]


def _shell(conds):
    if not SHELL:
        return conds
    out = []
    for k, c in enumerate(conds):
        s, cv = SHELL_WEIGHTS[k % len(SHELL_WEIGHTS)]
        out.append(dict(c, shell_g=s, cover_g=cv, name=f'{c["name"]}, shell {s} g, cover {cv} g'))
    return out


def tests(seed):
    """Six robots for one round (the first is also the one in the 3D preview)."""
    return _shell(_tests(seed))


def _tests(seed):
    return [_sand('loose sand'), _sand('arm pulls 1.5x', 1.5), bumpy(seed), _sand('arm pulls 1.0x', 1.),
            _sand('very loose sand', floor='sand-soft'),
            _sand('battery low: servos 80 % speed, 85 % force', servo_scale=.8, effort=.85)]


def retests(seed):
    """Re-test for the few best walks: the six, and four more."""
    return _shell(_tests(seed) + [bumpy(seed + 501), bumpy(seed + 502, 1.5), _sand('arm 1.5x on very loose sand', 1.5, floor='sand-soft'),
                          _sand('arm 1.5x, battery low', 1.5, servo_scale=.8, effort=.85)])


def final_tests():
    return retests(9001) + retests(9101) + _shell([bumpy(9201 + k, a) for k, a in enumerate((1., ARM, 1.35, 1.5))][::-1])[::-1]


# ------------------------------------------------------------------------------------------------ the simulated crab
class LongLab(C.Lab):
    """C.Lab with three more measurements, taken once per frame while the walk is measured."""

    def __init__(self):
        super().__init__()
        self.arm_points = self._arm_points()
        self.log = None

    def condition(self, cond):
        """28 Dec: the shell and cover v2 weigh what the test says (their weight is not measured yet)."""
        super().condition(cond)
        if not hasattr(self, 'shell_links'):
            names = {p.getJointInfo(self.sim.robot, j, physicsClientId=self.c)[12].decode(): j
                     for j in range(p.getNumJoints(self.sim.robot, physicsClientId=self.c))}
            self.shell_links = {k: names[n] for k, n in (('shell_g', 'hermit-shell-v4-link'), ('cover_g', 'crab-cover-v2-link')) if n in names}
        for k, j in self.shell_links.items():
            p.changeDynamics(self.sim.robot, j, mass=cond.get(k, 48.) / 1000, physicsClientId=self.c)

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
            legs = []
            for k, (link, local) in enumerate(zip(self.knee_links, self.feet_local or [])):
                ls = p.getLinkState(s.robot, link, computeForwardKinematics=1, physicsClientId=c)
                knee = np.array(ls[4])
                foot = np.array(p.multiplyTransforms(ls[4], ls[5], local, [0, 0, 0, 1])[0])
                v = foot - knee
                idx = next((j for j, (l, _) in enumerate(s.terrain.feet) if l == link), None) if s.terrain else None
                down = s.terrain.state[idx]['load'] > .05 if idx is not None else True
                legs += [knee[2] - (s.terrain.height(knee[0], knee[1]) if s.terrain else 0.),
                         math.degrees(math.atan2(math.hypot(v[0], v[1]), -v[2])) if down else float('nan')]
            self.log.append((*corners, gap, *legs, pos[2] - (s.terrain.height(pos[0], pos[1]) if s.terrain else 0.)))
        return margin

    def walk(self, rows, ratio, cond, seconds=6., record=False):
        self.log = []
        m = self.run(rows, ratio, cond, seconds=seconds, record=record)
        a, self.log = np.array(self.log or [[0.] * 14]), None
        fast = 10                                            # frames: a fall within a quarter of a second
        z = 1000 * a[:, :4]
        fall = max((float((z[:-k] - z[k:]).max()) for k in range(1, fast + 1) if len(z) > k), default=0.)
        m['drop_mm'] = round(max(0., fall), 1)               # the worst corner's biggest quick fall
        m['dip_mm'] = round(float((np.median(z, 0) - z.min(0)).max()), 1)   # the worst corner's lowest point below its usual height
        m['arm_gap_mm'] = round(1000 * float(a[:, 4].min()), 1)
        m['step_cm'] = round(100 * abs(m['v_fwd']) * len(rows) * C.FRAME_S, 2)   # sideways per step cycle
        # 22 Dec (Milan: walk right squats, lower legs slanted, knees nearly in the sand): per leg LF RF RB LB
        if a.shape[1] >= 14:
            shin = a[:, 6:14:2]
            with np.errstate(all='ignore'):
                m['shin_mean'] = [round(float(np.nanmean(shin[:, k])), 1) if np.isfinite(shin[:, k]).any() else 0. for k in range(4)]
                m['shin_max'] = [round(float(np.nanpercentile(shin[:, k], 95)), 1) if np.isfinite(shin[:, k]).any() else 0. for k in range(4)]
            m['knee_mm'] = [round(1000 * float(a[:, 5 + 2 * k].min()), 1) for k in range(4)]
            m['body_mm'] = round(1000 * float(a[:, 13].mean()), 1)
        m['knee_sent'] = knee_sent(rows, ratio)
        return m


def knee_sent(rows, ratio):
    """The largest angle each knee servo (12-15) is sent, servo zero included (the firmware's knee limit is 140)."""
    zero = C.servo_zero()
    return [round(max(abs(r[4 + k] * ratio + zero.get(12 + k, 0)) for r in rows)) for k in range(4)]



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
    spin = C.TASKS[task]['mode'] == 'spin'
    v = 100 * C.TASKS[task]['direction'] * m['v_fwd']
    clear, drag = m.get('clear_legs') or [0.] * 4, m.get('drag_legs') or [9.] * 4
    short = [max(0., w['clear_goal_cm'] - c) for c in clear]
    lean_arm = -m.get('tilt_right_down', 0.)                 # the arm hangs on the dog's left
    margin, gap = m.get('margin_mm', 0.), m['arm_gap_mm']
    feet = (w['clear_worst'] * max(short) + w['clear_each'] * sum(short) + w['stuck'] * sum(max(0., w['stuck_cm'] - c) for c in clear)
            + w['drag'] * max(drag) + w['drag_over'] * sum(max(0., d - (SPIN['drag_max_cm'] if spin else w['drag_max_cm'])) for d in drag)
            + (0. if spin else w['slip'] * m.get('slip', 0.)))
    drops = (w['drop'] * max(0., m['drop_mm'] - w['drop_ok_mm']) + w['dip'] * max(0., m['dip_mm'] - w['dip_ok_mm'])
             + w['rock'] * m.get('rock', 0.))
    arm = (w['gap_hard'] * max(0., w['gap_hard_mm'] - gap) + w['gap'] * max(0., w['gap_ok_mm'] - gap) + w['touch'] * (gap < 0)
           + w['lean_arm'] * max(0., lean_arm - w['lean_arm_ok']) + w['lean'] * max(0., m.get('tilt_mean', 0.) - w['lean_ok'])
           + w['margin'] * max(0., w['margin_ok_mm'] - margin) + w['margin_out'] * max(0., -margin) + w['fell'] * bool(m['fell']))
    walk = (w['speed'] * min(2., max(0., w['speed_cm_s'] - v) / w['speed_cm_s'])
            + w['step'] * max(0., w['step_cm'] - max(0., v) / 100 * 100 * m['cycle_s'])
            + w['turn'] * abs(m['yaw_rate']) + w['drift'] * min(5., abs(m['v_side']) * 100 / max(abs(v), .5))
            - w['faster'] * min(max(v, 0.), w['fast_cm_s']) / w['fast_cm_s'])
    if spin:                                             # 23 Dec, tank turn: a steady turn on the spot, no reward above it
        s = SPIN
        rate = math.copysign(1, C.TASKS[task]['yaw']) * m['yaw_rate']
        miss = max(0., s['deg_s'] - rate) + .5 * max(0., rate - s['too_fast'] * s['deg_s'])
        walk = (s['miss'] * min(1.5, miss / s['deg_s']) + s['drift'] * 100 * math.hypot(m['v_fwd'], m['v_side'])
                + s['wobble'] * m.get('yaw_wobble', 0.)
                # turning first (23 Dec): below gate_deg_s nothing else can make up for it (clean steps on the spot lost
                # nothing to a turn that scrapes and was winning)
                + s['gate'] * max(0., s['gate_deg_s'] - rate) / s['gate_deg_s'])
        if task == 'vtL' and SPIN_RIGHT_LEGS:            # 24 Dec v2: the crab's right legs (knees 12, 13) bend less, sit higher
            q = SPIN_RIGHT_LEGS
            walk += (q['bend'] * sum(max(0., k - q['bend_ok']) for k in m['knee_sent'][:2])
                     + q['knee'] * sum(max(0., q['knee_ok_mm'] - k) for k in m['knee_mm'][:2]))
    if SCORE == 'upright':
        u = UPRIGHT
        legs = (u['shin_mean'] * max(0., max(m['shin_mean']) - u['shin_mean_ok']) + u['shin_max'] * max(0., max(m['shin_max']) - u['shin_max_ok'])
                + u['knee'] * max(0., u['knee_ok_mm'] - min(m['knee_mm'])) + u['body'] * max(0., u['body_ok_mm'] - m['body_mm'])
                + u['level'] * max(0., abs(m.get('tilt_head_up', 0.)) - u['level_ok']) + u['knee_limit'] * sum(max(0., k - u['knee_limit_ok']) for k in m['knee_sent']))
        if SHELL:                                        # 28 Dec: the shell balances the arm: no more leaning toward the crab's back
            legs += u['level'] * max(0., m.get('tilt_right_down', 0.) - 3.)
        drops *= u['steady']
        if not spin:
            walk += w['faster'] * min(max(v, 0.), w['fast_cm_s']) / w['fast_cm_s']     # no reward for going faster
        hard = legs
    else:
        hard = 0.
    hard += 2 * m.get('clamps', 0) + C.LOAD_W * m.get('load', 0.) + C.LOAD_PEAK_W * max(0., m.get('load_peak', 0.) - .8) + m.get('hardware', 0.)
    return {'feet': feet, 'drops': drops, 'arm': arm, 'walk': walk, 'servos': hard}


# 22 Dec, CRAB_SCORE=upright (Milan: walk right squats): lower legs upright while standing, knees and body higher, body
# level, steadier, no reward for speed above 1.5 cm/s, every knee at least 10 deg off its limit (130)
SCORE = os.environ.get('CRAB_SCORE', 'long')
UPRIGHT = {'shin_mean_ok': 22., 'shin_mean': 30., 'shin_max_ok': 32., 'shin_max': 10., 'knee_ok_mm': 40., 'knee': 40.,
           'body_ok_mm': 72., 'body': 20., 'level_ok': 3., 'level': 40., 'steady': 2., 'knee_limit_ok': 130., 'knee_limit': 60.}


# 23 Dec, tank turns: 4.5 deg/s on the spot (Milan liked 4; the 10 deg/s turn pivoted on a stuck foot), every 1 cm/s of
# wandering off the spot 150 points. The legs can't swing sideways, so a turning foot always scrapes a little: up to
# drag_max_cm per foot is allowed before the heavy dragging penalty (walks: 1 cm)
SPIN = {'deg_s': 4.5, 'too_fast': 1.3, 'miss': 3000., 'drift': 150., 'wobble': 20., 'drag_max_cm': 1.5, 'gate_deg_s': 2.5, 'gate': 30000.}
# 24 Dec, fine-tuning the 16 Dec turns (they turn well on the robot, but the simulated sand says they hardly turn): the
# simulated turn speed is not trusted, so it scores nothing; the turning is kept by the bounds (stride, rhythm, order)
if os.environ.get('CRAB_TURN_FINE'):
    SPIN = dict(SPIN, miss=0., gate=0.)


# 24 Dec, turn left v2: the crab's right legs' knees at most 95 deg (the 16 Dec turn: 91-93, the 23 Dec one 106-107) and
# 3 cm above the sand. Only used when CRAB_TURN_V2 is set, so the 23 Dec scoring stays as it was
SPIN_RIGHT_LEGS = {'bend_ok': 95., 'bend': 60., 'knee_ok_mm': 30., 'knee': 40.} if os.environ.get('CRAB_TURN_V2') else None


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
    if C.TASKS[task]['mode'] == 'spin':                  # tank turn: which way the legs step around the body
        C.TRAIN['spin_order'] = job.get('order', 'with')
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
