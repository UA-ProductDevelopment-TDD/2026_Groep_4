"""Crab trainer: Bittle X learns to walk like a crab, in this Studio's physics.

Press ▶ Run file. Several training crabs, each in its own physics world (a separate process, no window), try the
gaits of a round at the same time; the trainer keeps the most efficient gait that does not wobble or fall.

3D preview: the 12 crabs next to the robot replay the 12 tries of the newest round, exactly as the training
crabs walked them (Stage list: Try 1-12). The robot in the middle replays the best gait so far.
Zoom out (scroll) to see them all. The preview is a replay, so physics in this window is paused while it runs.

When it is done it writes:
  - the new crab gaits into this Studio (Robot control → Move, and Functions → "Crab: ...")
  - results/learned_gaits.json in the crab folder (everything it learned, with the numbers)
  - firmware/InstinctBittleESP_crab.h in the crab folder, and into the OpenCat src folder for the Arduino upload
    (with the crab gaits and the kpickup claw move)

How it walks (settings below): the straight crab walk, right and left, slow and steady. The body glides level at an
even speed like it is on wheels; only the legs work (the leading legs pull, the trailing legs push). Scored on how
still the body is (rocks, up-down, sway, surge, yaw in the output), at least MIN_SPEED, every foot really lifted LIFT cm
(measured: "feet up"), straight, with little servo effort. Walking left is the exact mirror image of walking right.
Changing these starts the scores afresh.

Sandbox sweep (SWEEP): after the gaits it plays a whole sweep of the sandbox in physics: a lane walked right, a 45
degree spin, a short diagonal into the next lane, a 45 degree spin back, the next lane walked left, and at the other end
the same with the spins the other way round (both lane changes). It corrects the time of every move until each spin is
45 degrees and each lane lands on its line, shows the sweep on the robot in the 3D view, and saves it for the
"Sweep sandbox" button (Robot control → Skills).

Running it again continues from what it learned last time, so a second run can only make the gaits better.
Claw fitted or not (Robot control → Move → Claw): each setting has its own model and its own learned gaits; the
trainer learns the gaits for the setting that is selected when you press Run.
"""
import math
import os
import sys
import time
from pathlib import Path

# ---- settings -----------------------------------------------------------------------------------------------
GAITS = ['bk']  # which commands to learn: the straight crab walk only
MIRROR = False # True: crab walk left is crab walk right in a mirror: one walk is learned (quick, for trying
                      # things). False: crab walk right (wkF) and crab walk left (bk) are learned as two walks of their
                      # own, each with its own numbers (the claw makes the crab lopsided; about twice as long).
                      # With False, bk is learned right after wkF.
# wkF also gives bk (crab walk right / left): one gait, learned in both directions at once. Walking left is the exact
# mirror image of walking right (front and back legs swap roles), so the crab walks the same way both ways.
# The other commands (wkL / wkR / bkL / bkR curves, vtL / vtR spins) keep what they learned before; add them here to
# train them too (with the older rules: they lean and sway).
BALANCE_WEIGHT = 4.0  # x the balance penalty: the body must stay well inside the three standing feet
MASS_SHIFT = 0        # (Milan 18 Dec: 0, the robot has no such weight; was 30) g added to one corner while training (front-left on loose sand, back-right on packed):
                      # the walk must stay balanced when the weight shifts (servo mounts, the claw later)
GENERATIONS = int(os.environ.get('CRAB_GENERATIONS', 40)) # rounds of learning (quick balance training)
RUN_LIMIT = 21600     # s: Crab Studio stops a script after this long (6 h; ROBUST training can take over an hour)
POPULATION = 24       # gaits tried per round
CRABS = 8      # training crabs at the same time (low memory)
PREVIEW = False # no preview crabs (memory)
CONTINUE = True       # start from the last learned gaits (False: start again from the hand-made gaits)
START_FROM = 'try: walk left, Milan order' # a kept walk's name, or None: starts from the walk in use now
                      # them (e.g. 'morning 13 Dec'): training then starts from that walk
START_LEAN = 3.0      # mm: the lean training starts from (None: the start walk's own). Each step the leg about to lift
                      # straightens out of the lean it had for the step before: with a big lean that is a big push-off
WRITE_FIRMWARE = False
# how it walks: slow and steady. The body glides level at an even speed, only the legs work: one leg steps at a time
# (three feet down at least 3/4 of the time) in the order that keeps the crab balanced without moving its body.
MIN_SPEED = 1.5         # cm/s: balance first, speed second
LIFT = 3.5 # cm: on EVERY step, every foot's point comes out of the sand and this far above the sand surface
                      # right under it (measured in the simulator, servo speed included: the lowest of each leg's
                      # steps counts). Every cm short, on any leg, costs 100 points: more than anything else except
                      # falling over.
MIN_CLEAR = 1.0       # cm: hard rule on top of LIFT: every foot's point at least this far out of the sand, every step,
                      # every floor; each cm short on each leg costs 2000 points (0 = off)
LEARN_LEAN = True     # the trainer learns how far the body leans away from the stepping leg (up to TILT mm) before it
                      # lifts. False: the lean stays what the starting walk had (it was stuck at 3 mm)
FEET = 'v3d4'         # the crab's lower legs: 'v3d4' sand feet v3 with the 30 mm disc v4 (on the robot now: point
                      # 9 mm under the disc, 61.5 mm long), 'v3' v3 legs with their first 22 mm disc, 'v2' sand feet v2
                      # (point 5 mm under a 22 mm disc, 53.5 mm), 'bittle' Petoi's own legs and feet. Crab Studio uses
                      # the same feet (its 3D model and the simulator), after a restart.
ROBUST = False        # True: every walk is tried on six kinds of sand (soft spots, slippery, bumps...) and the worst
                      # counts: sturdier on real sand that differs from spot to spot, about 3x slower (see overnight.py)
UNEVEN = 0            # cm: 0 = the crab trains on flat loose and flat packed sand, and is checked at the end on a
                      # hard floor and on uneven loose sand (bumps up to +- CHECK_UNEVEN cm). More than 0: it trains on
                      # uneven sand with bumps up to +- this (then a foot stepping into a rise often cannot clear it,
                      # and the training gets stuck on that one step)
CHECK_UNEVEN = 1.0    # cm, bumps of the uneven sand it is checked on
SWING = 'kick' # walk right's logic: leading legs lift straight up, kick out, stamp; trailing legs fold in close
                      # and while it comes down (no dragging out, no skidding on landing) | 'reach' = straight up,
                      # the lower leg folds in toward the hip, the leg swings on folded, then reaches out and goes
                      # straight down (how far it tucks in is learned: 'tuck') | 'kick' = straight up, then the
                      # lower leg swings out away from the body, past the landing point, comes back over it and goes
                      # straight down (leading legs; how far is learned: 'kick', at least MIN_KICK) | 'box' = straight up out
                      # of the sand, then forward, then straight down (the foot moves with the body while going up) |
                      # 'elegant' = the shoulder starts lifting first and the knee follows smoothly (how much earlier
                      # is learned) | 'high' = foot straight up and down | 'arc'
STEP_UP = 0.45 # 'step' swing: share of the swing spent going straight up, and the same going straight down
                      # (0.3-0.45). More = the knee has time to lift the foot out before it swings on.
TRAIL_LIFT_X = 1.2    # SWING 'kick': the trailing legs lift this many times higher (1.4 = 40% higher; walk left needs it)
HIND_WEIGHT = 1.0 # how much the dog's hind legs' lift counts, both directions (1 = like the others; 2 = twice)
TRAIL_WEIGHT = 2.0    # how much the trailing legs' lift counts (1 = like the others; 2 = twice): on the robot the
                      # trailing legs drag first (walking left: the front legs)
TRAIL_LIFT = 1.0      # cm: the trailing legs (the side the crab walks away from) must come this much higher out of the
                      # sand than LIFT: on the robot they lift less than in the simulator (sand piles up in front of
                      # them). The trainer also learns how much further out the trailing feet stand ('trail').
BLEND = 0.0           # 'step' / 'reach': overlap of up, forward and down (0-0.5): one flowing curve instead of three
                      # blocks. In the simulator it helps smoothness only a little and can bring back some drag.
SMOOTH = 0.0          # how much smooth joints count (0 = ignore, 1 = noticeable): fewer sudden speed changes, less
                      # time at the servo speed limit; costs some speed. ("jerk" and "at_limit" in the results)
OVERLAP = 0.0 # never two feet up: the next foot lifts only when the previous one is down
                      # strictly one after another (0). Keeps the cycle slow (56-62 frames). 0.15 in the simulator:
                      # 28 % less jerk, less time at the servo speed limit; a little more drag and wobble.
MIN_STRIDE = 2.0 # cm: shorter steps allowed (balance first)
MIN_KICK = 0.0        # (was 1.0; LEAD_JOINT_SWING has no kick) cm: the leading lower leg swings at least this far out past its landing point
KICK_TRAILING = False # Milan 18 Dec: the trailing lower leg must not kick into the sand: up, back in to vertical, down
TRAIL_STEP_UP = 0.35  # trailing legs: share of the swing going straight up (and down); the move back in happens in
                      # between with the foot fully up. 0.45 left only 10 % of the swing (about 1 frame) for that move,
                      # too fast for the servos. 0 = the same as STEP_UP
TRAIL_CAP = 4.0       # cm: trailing feet may stand this far out, so TRAIL_VERTICAL's foot-under-the-knee is not cut off
TRAIL_JOINT_SWING = True  # Milan 18 Dec: trailing legs in the air joint by joint at servo speed: shoulder up (knee
                          # still), then knee to its landing angle, then shoulder down
LEAD_JOINT_SWING = True  # leading legs too: shoulder up (knee still), knee to its landing angle, shoulder down; no kick
LOOSE_ONLY = True     # train on flat loose dry sand only; checked on uneven loose sand and a hard floor
LEAN_SHORTEN = True   # lean by shortening the far legs only: the leg about to lift is never pushed into the sand
ALL_DRAG = 1.0       # extra cost for ANY foot sweeping through the sand: x 1000 per cm above 0.5 cm, per leg (0 = off)
TRAIL_DRAG = 2.0      # extra cost for a trailing foot sweeping through the sand: x 1000 per cm above 0.5 cm (0 = off)
TRAIL_VERTICAL = True  # Milan's rule: trailing lower legs land straight down (foot under the knee), then push out
MIN_FRAMES = 56        # slow cycle: a clear pause with all four feet down before every step
                      # always kick outward). In the simulator about as good, but the trailing feet lift a little less.
SPIN_STYLE = 'trot'   # spins on the spot (GAITS 'vtL', 'vtR'): 'trot' = diagonal pairs at once (the old quick spin) |
                      # 'steps' = controlled tank turn: one leg at a time around the body in the turning direction,
                      # weight shifted off it first, the same sand step as the walk, at an even rate. Train spins in
                      # their own run: GAITS = ['vtL', 'vtR'], OVERLAP 0, MIN_STRIDE 4, MIN_REACH 0, MIN_KICK 0.
SPIN_SPEED = 4.0      # deg/s, SPIN_STYLE 'steps': target turning speed (4 = 45 degrees in about 11 s)
SPIN_ORDER = 'with'   # SPIN_STYLE 'steps': legs step around the body 'with' the turn (best in the simulator) or 'against'
MIN_REACH = 2.5
                      # not angled in under the body (the trainer pulled them to 1.2 cm with OVERLAP).
MIN_TUCK = 0.0        # SWING 'reach': tuck at least this (0-0.8), so it keeps folding in and reaching far.
SHIFT_TIME = 0.12     # share of the step cycle the weight shift takes before each step (0 = short, as before;
                      # up to 0.24). Slower looks calmer but made the crab wobble more in the simulator.
LEGS_IN_SYNC = 'wave' # one leg at a time, the other three keep the balance
                       # 'pairs': both front feet, then both rear feet, the body gliding between them | 'trot' | 'free'
GLIDE = 15            # mm: how far the body may glide back and forth along the walk to keep its balance
                      # (0 = completely still, only the legs move)
HOLD = True
                      # keeps it there until the pause before the next step (it does not go back to the middle in
                      # between). False: it leans away for each step and comes back. Only with GLIDE or TILT above 0.
MAX_DUTY = 0.77       # (Milan 18 Dec, was 0.82) at most: each foot gets ~14-15 frames in the air, so the shoulder has
                      # time to lift the leg higher (~4 cm) before the knee moves and the shoulder puts it down
MIN_DUTY = 0.75       # (was 0.80) share of the time each foot is on the ground, at least (0.75-0.88). Above 0.75 there is a pause
                      # with all four feet down before every step: time to shift the weight (HOLD) and for the foot
                      # that just landed to settle before the body moves onto it; the walk gets slower.
TILT = 8               # mm: only a small lean away from each stepping leg (a big lean shortens the diagonal leg so much that on the robot it comes up too)
                      # 0 = stays level). Up to 6: with a level body the lifted leg tends to carry weight and drag.
STEADY = 1.0          # how much a still body counts: no rocking, bobbing, swaying, surging or yawing (0 = ignore)
DRAG = 3.0            # how much it counts when a foot moves on with its point still in the sand (0 = ignore;
                      # 1 = 50 points per cm, on the worst leg)
SLIP = 3.0            # how much it counts when the standing feet slide over the ground instead of pushing the crab on
                      # ("slips" in the log: cm slid per cm pushed). 1 = every 1 % costs 1 point (0 = ignore)
# The servo speed limit is SERVO_LIMIT in app/crab_lab.py (250 deg/s: 6 whole degrees per 24 ms frame)
# sandbox sweep
SWEEP = False
SANDBOX = 1.0         # m, the sandbox is SANDBOX x SANDBOX
LANE = 20             # cm between lanes (about one crab width)
SWEEP_TURN = 30       # degrees: turn before and after the short diagonal walk to the next lane
SWEEP_DIAGONAL = 20   # cm: the diagonal walk (about one body length); the lanes are SWEEP_DIAGONAL x sin(SWEEP_TURN)
                      # apart (10 cm at 30 degrees). 0 = use LANE and SANDBOX as before.
SWEEP_LENGTH = 60     # cm: the first lane; the lanes after it walk back to the same start line (a bit shorter)
SWEEP_LANES = 4       # lanes: right, left, right, left (3 lane changes). 0 = as many as fit in the SANDBOX
CRAB_FRONT = 'left'   # the side of the robot (eyes and claw face the dog's left) that is the crab's front: lanes move toward it ('right' or 'left')
# --------------------------------------------------------------------------------------------------------------

here = Path.cwd().resolve()
app = next((d / 'app' for d in [here, *here.parents] if (d / 'app' / 'crab_lab.py').is_file()), None)
if app is None:
    raise SystemExit('crab_lab.py not found: run this from Crab Studio')
sys.path.insert(0, str(app))
import crab_lab as C          # noqa: E402
from bittle_sim import ctx    # noqa: E402

clock = time.perf_counter     # real time (time.monotonic follows the simulation clock in Studio scripts)


class Preview:
    """Replays the tries of the newest round on the preview crabs, and the best gait so far on the main robot."""
    HOLD = 20                 # frames to wait at the end of a replay before the next one starts

    def __init__(self, count):
        cols, rows = 3, (count + 2) // 3
        self.spots = [(.5 + .4 * (k % cols), (k // cols - (rows - 1) / 2) * .5) for k in range(count)]
        ctx.crowd_setup([list(s) for s in self.spots])
        self.rate = ctx.rate(50)
        self.tries, self.best, self.waiting, self.k, self.shown = [], None, None, 0, -1

    def offer(self, results, best):
        tries = [r.get('trace') for r in results] if len(results) > 1 else None
        self.waiting = (tries, best.get('trace'))

    def step(self):
        length = max([len(t) for t in self.tries if t] + [len(self.best or [])] + [0])
        if self.waiting and (self.k >= length + self.HOLD or not length):
            tries, best = self.waiting
            self.tries, self.waiting, self.k = (tries or self.tries), None, 0
            self.best = best or self.best
            length = max([len(t) for t in self.tries if t] + [len(self.best or [])] + [0])
        poses = {}
        if self.best:
            f = self.best[min(self.k, len(self.best) - 1)]
            poses['main'] = f
        for n, trace in enumerate(self.tries[:len(self.spots)], 1):
            if trace:
                f = trace[min(self.k, len(trace) - 1)]
                x, y = self.spots[n - 1]
                poses[f'try-{n}'] = [f[0] + x, f[1] + y] + f[2:]
        if poses:
            ctx.crowd(poses)
        self.k += 1
        if length and self.k > length + self.HOLD and not self.waiting:
            self.k = 0                          # nothing new yet: play the same round again
        self.rate.sleep()

    def play(self, trace, corners=()):
        """Play one long replay on the main robot (the sandbox sweep), once. Four preview crabs mark the corners of
        the sandbox; the others are put out of sight."""
        self.tries, self.waiting = [], None
        marks = {f'try-{n}': ([x, y, trace[0][2]] + trace[0][3:] if n <= len(corners) else [0, 0, -5] + trace[0][3:])
                 for n, (x, y) in enumerate(list(corners) + [(0, 0)] * (len(self.spots) - len(corners)), 1)}
        ctx.crowd(marks)
        for f in trace:
            ctx.crowd({'main': f})
            self.rate.sleep()

    def close(self):
        ctx.crowd_clear()


def sweep_sandbox(pool, results, preview):
    print(f'\nSandbox sweep: {SWEEP_LANES or "all"} lanes, {SWEEP_LENGTH} cm, turns of {SWEEP_TURN} degrees, diagonals of '
          f'{SWEEP_DIAGONAL} cm. Playing it in physics and correcting every move...')
    sweep = pool.sweep(results)
    rep = sweep['report']
    print(f'  {rep["lanes"]} lanes, {rep["seconds"]:.0f} s at speed 1, ' + ('FELL' if rep['fell'] else 'did not fall') + '.')
    print('  lanes ended at ' + ', '.join(f'{v:.0f}' for v in rep['lane_positions_cm']) + ' cm across '
          f'(lines every {(SWEEP_DIAGONAL * math.sin(math.radians(SWEEP_TURN)) if SWEEP_DIAGONAL else LANE):.0f} cm), '
          f'heading at the end {rep["heading_error_deg"]:+.0f} deg.')
    sand = rep.get('sand')
    if sand:
        print(f'  same times on {sand["floor"]}: lanes at ' + ', '.join(f'{v:.0f}' for v in sand['lane_positions_cm'])
              + f' cm, heading {sand["heading_error_deg"]:+.0f} deg' + (' FELL' if sand['fell'] else '') + '.')
    for st in sweep['steps'][:5]:
        print(f'    {st["command"]:9s} {st["seconds"]:5.2f} s  {st["what"]}')
    print(f'    ... {len(sweep["steps"])} moves in all')
    trace = sweep.pop('trace', None)
    sweep.pop('marks', None)
    results['sweep'] = dict(sweep, made=time.strftime('%Y-%m-%d %H:%M'))
    C.save_results(results)
    if preview and trace:
        print('  3D view: the robot plays the calibrated sweep (zoom out to see the whole sandbox).')
        side = 1 if CRAB_FRONT == 'right' else -1
        half = .1                                    # crab half length along the lane
        x = [-.075 * side, (SANDBOX - .075) * side]
        y = [-half, SANDBOX - half]
        preview.play(trace, [(x[i], y[j]) for i in (0, 1) for j in (0, 1)])


def main():
    # settings first: the training crabs read them when they start
    C.set_training(min_cm_s=float(MIN_SPEED), lift_cm=float(LIFT), swing=SWING, pattern=LEGS_IN_SYNC, steady=float(STEADY),
                   feet_kind=FEET, uneven_cm=float(UNEVEN), check_uneven_cm=float(CHECK_UNEVEN), robust=bool(ROBUST), slip=float(SLIP), drag=float(DRAG), hold=bool(HOLD), min_duty=float(MIN_DUTY), glide_mm=float(GLIDE), tilt_mm=float(TILT), learn_lean=bool(LEARN_LEAN), trail_step_up=float(TRAIL_STEP_UP), trail_cap_cm=float(TRAIL_CAP), trail_drag_weight=float(TRAIL_DRAG), all_drag_weight=float(ALL_DRAG), trail_joint_swing=bool(TRAIL_JOINT_SWING), lean_shorten=bool(LEAN_SHORTEN), lead_joint_swing=bool(LEAD_JOINT_SWING), loose_only=bool(LOOSE_ONLY),min_clear_cm=float(MIN_CLEAR),mirror=bool(MIRROR), step_up=float(STEP_UP), trail_cm=float(TRAIL_LIFT), trail_weight=float(TRAIL_WEIGHT), hind_weight=float(HIND_WEIGHT), trail_lift=float(TRAIL_LIFT_X), blend=float(BLEND), smooth=float(SMOOTH), shift_time=float(SHIFT_TIME), overlap=float(OVERLAP), min_stride_cm=float(MIN_STRIDE), min_tuck=float(MIN_TUCK), min_reach_cm=float(MIN_REACH), spin_style=SPIN_STYLE, spin_deg_s=float(SPIN_SPEED), spin_order=SPIN_ORDER, min_kick_cm=float(MIN_KICK), kick_trailing=bool(KICK_TRAILING), trail_vertical=bool(TRAIL_VERTICAL), min_frames=int(MIN_FRAMES), max_duty=float(MAX_DUTY), balance_weight=float(BALANCE_WEIGHT), mass_shift_g=float(MASS_SHIFT), lean_cm=0. if TILT else 1., sweep={'size_m': float(SANDBOX), 'lane_cm': float(LANE), 'front': CRAB_FRONT, 'turn_deg': float(SWEEP_TURN), 'diagonal_cm': float(SWEEP_DIAGONAL), 'lane_length_cm': float(SWEEP_LENGTH), 'lanes': int(SWEEP_LANES)})
    C._make_conditions()   # floors with the weight shift
    gaits = list(GAITS)
    if not MIRROR and 'wkF' in gaits and 'bk' not in gaits:
        gaits.insert(gaits.index('wkF') + 1, 'bk')      # walk left learned on its own, right after walk right
    workers = max(1, (os.cpu_count() or 2) - 1) if CRABS == 'auto' else int(CRABS)
    workers = min(workers, POPULATION)
    print(f'Training the gaits for the crab with {C.claw_word(C.CLAW).upper()} '
          '(switch it in Robot control → Move → Claw before you start).')
    print(f'Crab trainer started {time.strftime("%H:%M")}: {len(gaits)} commands x {GENERATIONS} rounds x {POPULATION} gaits, '
          f'each tried on loose and on packed dry sand, by {workers} crabs at the same time.')
    print(f'Floors: ' + ', '.join(c['name'] for c in C.CONDITIONS[:C.N_TRAIN]) + '; checked at the end on: '
          + ', '.join(c['name'] for c in C.CONDITIONS[C.N_TRAIN:]) + f'. Feet: {FEET}; every foot {LIFT} cm out of the sand on '
          f'every step; body glide {GLIDE} mm, lean {TILT} mm; servos {C.SERVO_LIMIT:g} deg/s.')
    print(f'Straight crab walk, slow and steady (at least {MIN_SPEED} cm/s), '
          + ('walking left = walking right in a mirror, ' if MIRROR else 'walking right and left learned separately, ')
          + f'timed like the Petoi firmware ({C.FRAME_S * 1000:g} ms per frame); feet up {LIFT} cm ({SWING} steps), '
          f'legs: {LEGS_IN_SYNC}, still body {STEADY}; servos at most {C.SERVO_LIMIT:g} deg/s.')
    preview = Preview(POPULATION) if PREVIEW else None
    if preview:
        print('3D preview: the crabs next to the robot (Try 1-12) replay the tries of the newest round, the robot in the '
              'middle the best gait so far. Scroll to zoom out.')
    pool = C.CrabPool(workers, idle=preview.step if preview else None)
    # CONTINUE = False starts the commands in GAITS again from the hand-made gaits; the others keep what they learned
    results = C.load_results()
    if not results.get('gaits'):
        results = C.seed_results()
    t0 = clock()
    try:
        for n, task in enumerate(gaits, 1):
            if task not in C.TASKS:
                print('Unknown command', task, '- skipped')
                continue
            if MIRROR and C.TASKS[task].get('pair_of'):
                if C.TASKS[task]['pair_of'] not in gaits:
                    print(f'\n{task} is learned together with {C.TASKS[task]["pair_of"]}: put that in GAITS.')
                continue
            start = None
            if CONTINUE and task in results['gaits'] and results['gaits'][task].get('learned'):
                start = dict(C.params_of(task), **results['gaits'][task]['params'])
            pad_set = results.get('pad_gaits', {}).get(f'{C.FOOT_PADS:g}', {})
            if CONTINUE and C.FOOT_PADS and task in pad_set and f'pads{C.FOOT_PADS:g} ' not in results['gaits'].get(task, {}).get('rules', ''):
                start = dict(C.params_of(task), **pad_set[task]['params'])     # learned before for these foot pads
                print(f'  starting from the gait learned for {C.FOOT_PADS:g} mm foot pads')
            feet_set = results.get('feet_gaits', {}).get(C.feet(), {})
            if CONTINUE and task in feet_set and f'feet-{C.feet()} ' not in results['gaits'].get(task, {}).get('rules', ''):
                start = dict(C.params_of(task), **feet_set[task]['params'])    # learned before for these feet
                print(f'  starting from the walk learned for feet {C.feet()} on uneven sand')
            if START_FROM:
                kept_walk = results.get('walks', {}).get(START_FROM) or results.get(START_FROM)
                if (kept_walk and task not in kept_walk and 'wkF' in kept_walk and C.TASKS[task]['mode'] == 'spin'
                        and C.spin_steps()):              # spin from a walk: its step, with long strides close in
                    kept_walk = dict(kept_walk, **{task: {'params': dict(kept_walk['wkF']['params'], stride=.05,
                                                                         reach=.015, kick=0., frames=60)}})
                if not (kept_walk and task in kept_walk):
                    raise SystemExit(f'START_FROM: no walk "{START_FROM}" in the results (run pick_walk.py to list them)')
                start = dict(C.params_of(task), **kept_walk[task]['params'])
                if START_LEAN is not None:                  # start from a small lean: a small push-off, learned up
                    start['lean'] = START_LEAN / 1000.      # from there
                print(f'  starting from the kept walk "{START_FROM}"')
            print(f'\n[{n}/{len(gaits)}] learning {task}: {C.TASKS[task]["label"]}')
            best = C.learn(pool.evaluate_many, task, generations=GENERATIONS, popsize=POPULATION, start=start,
                           record=bool(preview), on_round=(lambda t, g, rs, b: preview.offer(rs, b)) if preview else None)
            previous = results['gaits'].get(task)
            if (previous and previous.get('learned') and previous.get('rules') == C.RULES
                    and previous.get('score', -1e9) > best['score']):
                print(f'  kept the gait from {previous["learned"]}: it still scores better ({previous["score"]:.1f})')
            else:
                best.pop('trace', None)
                pair = C.pair_of(task)
                if previous and previous.get('learned'):     # the walk it replaces stays in the results (pick_walk.py)
                    saved = results.setdefault('walks', {}).setdefault(f'learned {previous["learned"]}', {})
                    for t in (task, pair):
                        if t and t in results['gaits']:
                            saved.setdefault(t, results['gaits'][t])
                results['gaits'][task] = C.result_entry(task, best)
                if pair and best.get('pair'):            # the same gait played the other way
                    results['gaits'][pair] = C.result_entry(pair, dict(best['pair'], params=best['params']))
                    print(f'  {pair} ({C.TASKS[pair]["label"]}): {C.describe(pair, best["pair"])}')
                kept = results.setdefault('feet_gaits', {}).setdefault(C.feet(), {})   # also kept per feet
                for t in (task, pair):
                    if t and t in results['gaits']:
                        kept[t] = results['gaits'][t]
            checks = ', '.join(f'{c["name"]}: ' + ('FELL' if m['fell'] else f'{100 * C.TASKS[task]["direction"] * m["v_fwd"]:.1f} cm/s, '
                                                  f'{m["yaw_rate"]:.0f} deg/s')
                               for c, m in zip(C.CONDITIONS, best.get('check', [])))
            print(f'  done: {C.describe(task, best)}\n  on three floors: {checks}')
            results['up'] = C.stance_row(dict(C.params_of('wkF'), **results['gaits'].get('wkF', {}).get('params', {})))
            C.save_results(results)                      # keep what is learned so far, even if the run is stopped
        if SWEEP and all(results['gaits'].get(g, {}).get('metrics') for g in ('wkF', 'bk', 'vtL', 'vtR')):
            sweep_sandbox(pool, results, preview)
        elif SWEEP:
            print('\nSandbox sweep skipped: learn wkF, bk, vtL and vtR first.')
    finally:
        pool.close()
        if preview:
            preview.close()
    print(f'\nLearning finished: {pool.evaluations} simulated walks in {clock() - t0:.0f} s.')
    C.write_skill_table(results)
    reply = C.notify_studio()
    print('Studio updated: Robot control → Move uses the learned gaits; Functions has "Crab: ..." and "Crab: pick up trash".'
          if reply.get('ok') else f'Saved; restart Crab Studio to load them ({reply.get("error")}).')
    print('Results:', C.RESULTS)
    if WRITE_FIRMWARE:
        for path in C.write_firmware(results):
            print('Arduino instinct file:', path)
        print('Upload: open OpenCatEsp32.ino (with #define CRAB) in the Arduino IDE and upload as before.')


if __name__ == '__main__':
    main()
