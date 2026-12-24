"""Crab Lab: Bittle X learns crab gaits in Bittle Studio's own physics (PyBullet).

Every gait is made by a small model with a handful of numbers (body height, how far out the feet stand, stride, foot
lift, frames per step cycle, how long each foot stays on the ground, the timing of the four legs, body tilt and, for
turning, how far each side steps). The optimiser (CMA-ES) tries many of these, runs each one in a headless copy of the
Studio simulation, and keeps what moves the robot furthest for the least energy without wobbling or falling. Every
candidate is tried twice: on the normal floor and on a slippery floor with a 30 % heavier claw, and only its worse
result counts, so what it learns does not depend on luck.

Used by the code panel script train_crab.py; the Studio server uses it to load the results.
"""
import json
import math
import random
import sys
import time
from pathlib import Path

import numpy as np
import pybullet as p

APP = Path(__file__).resolve().parent
CRAB = APP.parent
FIRMWARE = CRAB / 'firmware'
SKILLS_JSON = APP / 'petoi_skills.json'
MODELS = CRAB / 'robot-models' / 'bittle'
CONFIG = CRAB / 'user-data' / 'crab-config.json'


# ============================================================================================ claw fitted or not
# Crab Studio keeps two of everything: a model, learned gaits and firmware gaits with the claw arm fitted, and without.
# The switch (Robot control → Move → Claw) is stored in user-data/crab-config.json.
ROBOT_CALIBRATION = CRAB / 'robot-calibration.json'   # in git: the real robot's servo zeros and knee limit, used
                                                       # when user-data/crab-config.json (not in git) does not set them


def _config():
    try:
        base = json.loads(ROBOT_CALIBRATION.read_text(encoding='utf-8'))
        base = {k: v for k, v in base.items() if not k.startswith('_')}
    except (OSError, ValueError):
        base = {}
    try:
        return {**base, **json.loads(CONFIG.read_text(encoding='utf-8'))}
    except (OSError, ValueError):
        return base


def _save_config(**changes):
    CONFIG.parent.mkdir(parents=True, exist_ok=True)
    CONFIG.write_text(json.dumps(dict(_config(), **changes)), encoding='utf-8')


def claw_fitted():
    return bool(_config().get('claw', False))


def set_claw_fitted(claw):
    _save_config(claw=bool(claw))


def knees_reversed():
    """The knee servos (12-15) are mounted flipped on the real robot, so they turn the other way: everything sent to
    the robot (Crab Studio's link, the Arduino crab file) has the knee angles negated. The simulator is unaffected."""
    return bool(_config().get('knees_reversed', True))


def set_knees_reversed(reversed_):
    _save_config(knees_reversed=bool(reversed_))


# Training settings (train_crab.py writes them here before it starts the training crabs, which read them at start).
TRAINING_DEFAULT = {
    'walk_cm_s': 5.,       # crab walk right / left (wkF / bk): 5 cm/s = 1 m in 20 s
    'lift_cm': 4.,         # every foot lifts at least this high (cm) on each step
    'swing': 'elegant',    # leg in the air: 'elegant' (joints: shoulder leads, knee follows smoothly), 'step', 'box', 'high', 'arc'
    'pattern': 'trot',     # legs in sync: 'trot' (diagonal pairs together), 'wave' (one leg at a time), 'free'
    'elegance': 1.,        # weight of smoothness: body bobbing up and down, rocking (0 = ignore)
    'lean_cm': 1.0,        # one-leg-at-a-time walks: the body leans at least this much away from each stepping leg
    'check_uneven_cm': 1.,  # training on flat sand (uneven_cm 0): checked at the end on sand this uneven
    'drag': 1.,            # how much it counts when a foot moves on with its point still in the sand (50 per cm)
    'slip': 1.,            # how much it counts when the feet slip: the body moves less than the legs push it (0 = ignore)
    'robust': False,       # train on six kinds of sand (soft, slippery, bumpy...), the worst counts (slower, sturdier)
    'hold': True,          # one-leg-at-a-time walks: the weight shift stays until the next step (False: back to the middle)
    'min_duty': .75,       # each foot on the ground at least this share of the time (.75 = no pause with all four down)
    'glide_mm': 0.,        # straight walk: how far the body may glide back and forth along the walk to keep balance
                           # (0 = completely still: only the legs move)
    'tilt_mm': 0.,         # straight walk: how far the body may lean away from each stepping leg (that corner up to
                           # this many mm higher; 0 = stays level)
    'learn_lean': False,   # straight walk: the trainer learns how far the body leans away from each stepping leg
                           # (up to tilt_mm). False: the lean stays what the starting walk had
    'trail_cap_cm': 2.,    # straight walk: the trailing feet stand at most this much further out (cm; 'trail'). With
                           # trail_vertical the foot-under-the-knee point can be further out than 2 cm: raise it
    'trail_drag_weight': 0.,  # straight walk: extra cost when a TRAILING foot moves on with its point still in the sand:
                              # this x 1000 per cm above 0.5 cm, per trailing leg (0 = off)
    'trail_step_up': 0.,   # 'kick' swing, trailing legs only: share of the swing going straight up (and the same down)
                           # before the leg moves in or out (0 = the same as step_up; .1-.45)
    'all_drag_weight': 0.,  # straight walk: extra cost when ANY foot moves on with its point still in the sand: this x
                            # 1000 per cm above 0.5 cm, per leg (0 = off)
    'trail_joint_swing': False,  # straight walk, trailing legs (Milan 18 Dec): the swing is planned in joint angles in
                                 # this order: shoulder lifts the leg (knee still), then the knee swings the lower leg
                                 # to its landing angle, then the shoulder puts it down; every part at servo speed, so
                                 # the speed limit never starts the knee early while the foot is still in the sand
    'trail_servo_deg': 0., # trail_joint_swing: plan the trailing legs for servos this slow (deg per frame; 0 = the
                           # servo limit). Milan 18 Dec: under load the real servos are slower, so the phases overlapped
    'trail_hold': 0,       # trail_joint_swing: frames each phase waits for the last to finish (push-off done -> hold ->
                           # shoulder up -> hold -> knee in -> hold -> shoulder down)
    'trail_pushoff_deg': 0.,  # trail_servo_deg/trail_hold: the trailing knee opens at most this far from its landing
                              # angle in the push-off (0 = no limit): less push, and less to swing back in the air
    'gait_v2': False,      # crab walk v2 (app/crab_v2.py) for gaits that carry v2_ numbers: joint angles, no limiter
    'no_prelift_press': False,  # hold: the leg about to lift is never made longer before it lifts (video 18 Dec)
    'trail_knee_push': 0., # trail_joint_swing: push-off with the knee only (shoulder still) just before the lift: the
                           # lower leg opens outward this many degrees, then the swing begins
    'trail_extra_air': 0,  # trail_joint_swing: trailing legs lift this many frames earlier and land this many later
                           # (taken from the pauses with all four feet down): more time to lift high
    'trail_lift_deg': 0.,  # trail_joint_swing: the trailing shoulder lifts at least this far if the time allows
    'lead_joint_swing': False,  # straight walk, leading legs: the same joint-by-joint swing at servo speed (shoulder
                                # up with the knee still, knee to its landing angle, shoulder down), no kick
    'loose_only': False,   # train on flat loose dry sand only (no extra weight); checked on uneven loose sand and hard
    'lean_shorten': False, # one-leg-at-a-time walks: lean by shortening the legs away from the stepping leg only (the
                           # stepping leg itself is never pushed longer into the sand just before it lifts)
    'min_clear_cm': 0.,    # straight walk: hard rule, every foot's point comes at least this far out of the sand on
                           # every step and every floor; each cm short, on each leg, costs 2000 points (0 = off)
    'steady': 1.,          # weight of a steady body: as little wobble (rocking) as possible (0 = ignore)
    'min_cm_s': 3.,        # crab walk right / left: at least this fast; otherwise as slow and steady as it gets
    'uneven_cm': 2.,       # the uneven sand: bumps and hollows up to +- this (cm)
    'step_up': .3,         # 'step' swing: share of the swing spent going straight up (the same going straight down);
                           # more = the knee has more time to lift the foot before it swings on
    'trail_cm': 0.,        # straight walk: the trailing legs (the side the crab walks away from) must come this much
                           # higher out of the sand than lift_cm (the simulator is too kind to them: sand piles up)
    'blend': 0.,           # 'step' / 'reach': how much the parts of the swing overlap (0 = up, then forward, then down;
                           # .5 = the foot already moves on in the second half of going up and starts down before the
                           # end of the swing: one flowing curve instead of three blocks)
    'smooth': 0.,          # how much smooth joints count: no sudden speed changes, not running at the speed limit
    'shift_time': 0.,      # one-leg-at-a-time walks with 'hold': share of the step cycle the body takes to shift its
                           # weight before each step (0 = as before: as short as the pause between steps allows)
    'min_stride_cm': 0.,   # step length at least this (cm; 0 = free): the trainer can't shorten the steps to buy smoothness
    'min_reach_cm': 0.,    # feet stand at least this far out from their hips (cm; 0 = free): lower legs more upright,
                           # not angled in under the body
    'min_tuck': 0.,        # 'reach' swing: tuck at least this (0-0.8): it keeps the fold-in and far reach
    'min_kick_cm': 0.,     # 'kick' swing: the lower leg swings out at least this far (cm)
    'kick_trailing': False,  # 'kick' swing: the trailing legs kick too (inward, toward the body; leading legs kick out)
    'trail_lift': 1.,      # 'kick' swing: the trailing legs lift this many times higher than the leading legs
    'trail_vertical': False,  # straight walks: the trailing legs land with the lower leg straight down (foot right under
                              # the knee), then push outward; the trainer can't move that landing point
    'max_duty': .90,       # one-leg-at-a-time walks: share of the time each foot is on the ground, at most (less = more
                           # time in the air for each step, so the servos can lift the foot higher)
    'min_frames': 0,       # one-leg-at-a-time walks: the step cycle is at least this many frames (0 = free)
    'hind_weight': 1.,     # straight walks: how much the dog's hind legs' lift counts (1 = like the others)
    'trail_weight': 1.,    # straight walks: how much the trailing legs' lift counts (1 = like the others; 3 = three times)
    'yaw_weight': 1.,      # 20 Dec: how much walking off straight (turning, sideways drift) counts (1 = as before)
    'balance_weight': 1.,  # how much the balance penalty counts (1 = as before; 4 = four times): body well inside the
                           # three standing feet comes first
    'mass_shift_g': 0.,    # grams added to one corner of the robot while training (0 = off): front-left on the first floor,
                           # back-right on the second, so the walk must keep its balance when the weight shifts (claw...)
    'overlap': 0.,         # one-leg-at-a-time walks: share of a step (0-0.4) the next leg is already lifting while the
                           # previous one comes down (0 = strictly one after another). Smoother, less balance.
    'spin_style': 'trot',  # spin on the spot (vtL / vtR): 'trot' = diagonal pairs at once (quick) | 'steps' = one leg at
                           # a time in a fixed order around the body, weight shifted off it first, the same sand step as
                           # the walk (lift, swing), turning at an even rate
    'spin_deg_s': 20.,     # spin target, deg/s ('steps': slower costs a lot, much faster costs too; 4 = 45 deg in ~11 s)
    'spin_order': 'with',  # 'steps': legs step around the body 'with' the turn or 'against' it, or 'diagonal': diagonal
                           # pairs with a pause, all four feet down, between them
    'mirror': True,        # crab walk left = crab walk right in a mirror (one walk learned: quick). False: walk right and
                           # walk left are learned as two walks of their own (the claw makes the crab lopsided)
}
PATTERNS = {'trot': {'phase_rf': .5, 'phase_rb': 0., 'phase_lb': .5},
            'wave': {'phase_rb': .25, 'phase_rf': .5, 'phase_lb': .75},
            # one leg at a time, both front legs one after the other, then both rear legs: the body glides toward the
            # rear while the front feet step and toward the front while the rear feet step, so it only moves twice per
            # step cycle, in the pauses with all four feet down (the phases follow the duty: params_of)
            'pairs': {'phase_rf': .23, 'phase_rb': .5, 'phase_lb': .73},
            # one leg at a time around the body (spin 'steps'): front left, back left, back right, front right
            # (counter-clockwise seen from above) or the other way round
            'around_ccw': {'phase_lb': .25, 'phase_rb': .5, 'phase_rf': .75},
            'around_cw': {'phase_rf': .25, 'phase_rb': .5, 'phase_lb': .75},
            'free': None}
SWEEP_DEFAULT = {
    'size_m': 1.,          # sandbox: size x size metres
    'lane_cm': 20.,        # lane change: about one crab width
    'crab_cm': 20.,        # crab length along the lane (the dog's length): the lane is the sandbox minus this
    'depth_cm': 15.,       # crab depth across the lane
    'front': 'left',       # which side of the dog is the crab's front (eyes, claw; the lanes move toward it)
    'turn_deg': 45.,       # lane change: turn this much, walk the diagonal, turn back
    'diagonal_cm': 0.,     # lane change: the diagonal walk (0 = lane_cm / sin(turn_deg)); set: lanes are this x sin(turn)
                           # apart and lane_cm is not used
    'lane_length_cm': 0.,  # first lane's length (0 = the sandbox minus the crab's length)
    'lanes': 0,            # how many lanes (0 = as many as fit in the sandbox)
}


def training():
    t = dict(TRAINING_DEFAULT, **_config().get('training', {}))
    if t['pattern'] not in PATTERNS:
        t['pattern'] = 'trot'
    return t


def mirrored():
    """Training setting 'mirror': True = crab walk left (bk) is crab walk right (wkF) in a mirror, learned together as
    one walk. False = each is learned on its own, with its own numbers and its own score."""
    return bool(TRAIN.get('mirror', True))


def pair_of(task):
    """The gait learned together with this one (wkF -> bk) when the walk is mirrored, else None."""
    return TASKS[task].get('pair') if mirrored() else None


def sweep_settings():
    return dict(SWEEP_DEFAULT, **_config().get('sweep', {}))


def set_training(sweep=None, foot_pads=None, feet_kind=None, uneven_cm=None, **settings):
    """Store the trainer's settings (read by the training crabs) and use them in this process too."""
    global FOOT_PADS
    if feet_kind is not None:                             # which lower legs (sets the disc size too)
        import terrain
        _save_config(feet=feet_kind)
        foot_pads = terrain.FEET[feet_kind]['pad']
        _apply_feet()
    if foot_pads is not None:                             # foot pad diameter (mm): the sand model and the rules use it
        FOOT_PADS = float(foot_pads)
        _save_config(foot_pads=FOOT_PADS)
    if uneven_cm is not None:                             # how uneven the uneven sand is (bumps up to +- this)
        settings['uneven_cm'] = float(uneven_cm)
    _save_config(training=dict(training(), **settings), **({'sweep': dict(sweep_settings(), **sweep)} if sweep else {}))
    _apply_training()


def claw_word(claw):
    return 'claw fitted' if claw else 'no claw'


def feet():
    """Which lower legs the crab has: 'bittle' (Petoi's own), 'v2' or 'v3' (sand feet, Crab parts/feet_v*.py)."""
    name = _config().get('feet', 'bittle')
    import terrain
    return name if name in terrain.FEET else 'bittle'


ARM_MODELS = {'': 'no arm (Bittle head servo 10 g)', 'shoulder22': 'shoulder servo + mount 22 g',
              'arm77': 'whole arm as weight, 77 g (taped in rest pose)', 'arm77long': 'whole arm as weight, 77 g, long V3 plates',
              'arm77longA': 'whole arm as weight, 77 g, as mounted: long plate A + cranked B',
              'arm': 'claw arm 77 g, moving like the robot (y commands, grab with squat)'}


def arm_model():
    """Milan 20 Dec: the arm as weight in the SIMULATOR only (Robot control → Move → Arm weight; user-data/crab-config.json
    'arm_model'). Only changes the physics model and the 3D view: the walks in use, the results file and the Arduino file
    stay as they are. The environment variable CRAB_ARM overrides it (for comparisons)."""
    import os
    value = os.environ.get('CRAB_ARM', _config().get('arm_model', ''))
    return value if value in ARM_MODELS else ''


def model_path(claw, preview=False):
    kind = 'claw' if claw else 'noclaw'
    if not claw and arm_model() and feet() != 'bittle':   # the no-claw model with the arm's weight (new files, 20 Dec)
        path = MODELS / (('crab_preview_' if preview else 'bittle_') + f'noclaw_{arm_model()}_feet{feet()[1:]}.urdf')
        if path.is_file():
            return path
    if feet() != 'bittle':                                # the model with the sand feet (their own collision shape;
        path = MODELS / (('crab_preview_' if preview else 'bittle_') + f'{kind}_feet{feet()[1:]}.urdf')
        if path.is_file():                               # the preview crabs: lighter meshes, the same legs)
            return path
    return MODELS / (('crab_preview_' if preview else 'bittle_') + kind + '.urdf')


def results_path(claw):
    return CRAB / 'results' / ('learned_gaits_claw.json' if claw else 'learned_gaits_noclaw.json')


def _migrate_results():
    """Older Crab Studio kept one learned_gaits.json, trained with the arm on: it becomes the claw set, and also the
    starting point (not the score to beat) for the no-claw set."""
    old = CRAB / 'results' / 'learned_gaits.json'
    claw_file, free_file = results_path(True), results_path(False)
    if old.is_file() and not claw_file.is_file():
        claw_file.write_text(old.read_text(encoding='utf-8'), encoding='utf-8')
    if claw_file.is_file() and not free_file.is_file():
        data = json.loads(claw_file.read_text(encoding='utf-8'))
        for entry in data.get('gaits', {}).values():
            if entry.get('learned'):
                entry['score'] = -1e9          # learned with the arm: start from it, but any new result replaces it
                entry['note'] = 'copied from the claw gaits; retrain without the claw'
        free_file.write_text(json.dumps(data, indent=1), encoding='utf-8')


try:
    _migrate_results()
except OSError:
    pass
CLAW = claw_fitted()                 # fixed for one training run (the trainer and its crabs read it once)
RESULTS = results_path(CLAW)

L1, L2 = 0.0492, 0.057            # Bittle X thigh and shin, m (shin: set by the feet, _apply_feet)
L2_BITTLE = L2
# The robot runs Petoi's own OpenCat firmware. It plays one gait frame per loop: delay(delayShort 3 + runDelay) plus the
# loop's own work. When it connects, the Studio turns gyro balancing off ('gb') and slows gaits down to the firmware's
# slowest setting (',' until runDelay = delayLong 20; the firmware caps it there): 3 + 20 + about 1 = 24 ms per frame.
# Calm servo moves (half the joint speed of the default 12 ms) and short skills to send. The simulator, the Studio and
# the training all use this, so the robot and the 3D view walk at the same speed. frame_ms in
# user-data/crab-config.json changes it: if 1 m takes T s on the robot where the Studio says S s, set it to 24 x T / S.
FRAME_MS_DEFAULT = 24.
FRAME_S = float(_config().get('frame_ms', FRAME_MS_DEFAULT)) / 1000
SERVO_SPEED = 10.0                # rad/s, leg servos (see Lab)
# Servo speed limit: no servo is ever asked to turn faster than this (every gait frame is limited to it, in training,
# in the Studio and on the robot). The walking speed is not limited directly: a gait is as fast as its servos may
# turn. Petoi's P1S turns about 600 deg/s without load, much slower carrying the robot on a tired battery: asked to go
# faster it stalls, draws a current spike, and the board can reset.
SERVO_LIMIT = 250.                # deg/s: whole degrees per 24 ms frame, so at most 6 degrees a frame (250 deg/s)
MAX_JOINT_SPEED = SERVO_LIMIT     # (older results compare against this)
# Leg servo strength in training: a P1S holds about 0.3 Nm at full battery, less as it runs down. Training with 0.25 Nm
# favours stances and steps that ask less of the servos: the legs stay stiffer and do not stall.
LEG_EFFORT = 0.25                 # Nm
FOOT_PADS = float(_config().get('foot_pads', 0.))   # mm, foot pad diameter (0 = Bittle's own rounded feet)
MARGIN_MM = 10.                   # balance margin the straight walk must keep (mm)
BLEND_S = 0.4                     # a new gait starts by easing into its first frame (Studio skills.POSTURE_S)
LEGS = ['LF', 'RF', 'RB', 'LB']   # OpenCat order: shoulders are servos 8-11, knees 12-15
FRONT = {'LF': True, 'RF': True, 'RB': False, 'LB': False}
LEFT = {'LF': True, 'RF': False, 'RB': False, 'LB': True}
# Knee servo 0 = lower leg straight down, in line with the upper leg (Crab Studio's straight-leg calibration: in kcalib
# all legs point straight down). Petoi's own calibration has the lower leg at 90 degrees instead: KNEE_SHIFT converts.
KNEE_SHIFT = -90
# Petoi's firmware clips every angle it gets to angleLimit (BITTLE): shoulders LF RF -200..80, RB LB -80..200, knees
# -80..200. The knee angles sent are negated (knee servos mounted flipped), so here: knee -200..80 when reversed.
# Everything made here stays inside, so the robot does exactly what the 3D view shows (nothing clipped on the robot).
SHOULDER_LIMIT = {True: (-200, 80), False: (-80, 200)}
# How far the knee may fold (degrees from a straight leg). Petoi's firmware: 80. The crab firmware (OpenCatEsp32 with
# #define CRAB) allows 100: set "knee_limit": 100 in user-data/crab-config.json once the robot runs it, else 80.
KNEE_BEND = float(_config().get('knee_limit', 80))
FIRMWARE_KNEE = (-KNEE_BEND, max(125., KNEE_BEND))  # knee range in the sent numbers (-KNEE_BEND = the firmware's limit; past 125 the skill is stored at angle ratio 2)


def knee_range():
    lo, hi = FIRMWARE_KNEE
    return (-hi, -lo) if knees_reversed() else (lo, hi)


# CRAB: the real robot's straight-down zero, per servo. "servo_zero" in user-data/crab-config.json holds, per servo
# number, the angle typed in Studio's Joints panel (simulation joint degrees, crab names: front right = 8/12, back right
# = 9/13, back left = 10/14, front left = 11/15) that puts that real leg straight down. The simulator and the trainer
# keep working in true angles; Studio adds each servo's zero to every angle it sends to the robot (bittle-link/link.js).
# "servo_zero_enabled": false switches it off. The Joints panel turns the dog's right legs (9, 10, 13, 14) the other way
# round from the servo angles (mapping sign -1), hence SERVO_SIGN.
SERVO_SIGN = {8: 1, 12: 1, 11: 1, 15: 1, 9: -1, 13: -1, 10: -1, 14: -1}


def servo_zero():
    """Degrees added to each servo angle the Studio sends (servo numbering, before the knee flip); {} when off."""
    c = _config()
    if not c.get('servo_zero_enabled', True):
        return {}
    out = {}
    for k, v in (c.get('servo_zero') or {}).items():
        try:
            s = int(k)
            if s in SERVO_SIGN and float(v):
                out[s] = SERVO_SIGN[s] * float(v)
        except (TypeError, ValueError):
            continue
    return out


# Milan 20 Dec: the front lower legs (knees 12, 13) were remounted 3 teeth. Studio's zero corrects that (servo_zero
# 12 -47, 13 44), but whatever the robot plays on its own (power-on stance, Petoi app, random behaviours) does not
# know it: there the front legs stand ~40 degrees too bent. robot_zero_move() moves that remount into the robot's own
# calibration (c12 / c13, saved with s) and sets Studio's zero for those knees back to the measured pre-remount value
# (robot-calibration.json), so every angle ends at the same place and nothing is corrected twice.
ROBOT_ZERO_MOVE_SERVOS = (12, 13)


def _servo_zero_of(typed, servo):
    return SERVO_SIGN[servo] * float(typed)


def robot_zero_move_plan():
    """What moving the knee remount into the robot's calibration does: per servo the degrees added on the robot
    (c<servo> 1000+add) and Studio's zero before / after (as typed in the Joints panel). done: already moved."""
    cfg = _config()
    moved = cfg.get('robot_zero_moved')
    try:
        base = json.loads(ROBOT_CALIBRATION.read_text(encoding='utf-8')).get('servo_zero', {})
    except (OSError, ValueError):
        base = {}
    typed_now = dict(cfg.get('servo_zero') or {})
    knee_sign = -1 if knees_reversed() else 1
    plan = []
    for s in ROBOT_ZERO_MOVE_SERVOS:
        now, after = float(typed_now.get(str(s), 0)), float(base.get(str(s), 0))
        # the robot gets knee_sign * (true + zero): keep that sum, move the difference into the robot's calibration
        add = round(knee_sign * (_servo_zero_of(now, s) - _servo_zero_of(after, s)))
        plan.append({'servo': s, 'add': add, 'typed_now': now, 'typed_after': after})
    return {'done': bool(moved), 'moved': moved, 'plan': plan,
            'enabled': bool(cfg.get('servo_zero_enabled', True))}


def robot_zero_move_commit(plan):
    """After the robot saved the calibration: Studio's zero for those knees goes to the pre-remount value."""
    cfg = _config()
    if cfg.get('robot_zero_moved'):
        raise ValueError('The knee zero was already moved into the robot.')
    zero = dict(cfg.get('servo_zero') or {})
    for p in plan:
        zero[str(p['servo'])] = p['typed_after']
    _save_config(servo_zero=zero, robot_zero_moved={'at': time.strftime('%Y-%m-%d %H:%M'), 'plan': plan})
    return robot_zero_move_plan()


def robot_zero_move_undo():
    """After the robot took the calibration off again: Studio's zero for those knees goes back."""
    cfg = _config()
    moved = cfg.get('robot_zero_moved')
    if not moved:
        raise ValueError('The knee zero is not in the robot.')
    zero = dict(cfg.get('servo_zero') or {})
    for p in moved['plan']:
        zero[str(p['servo'])] = p['typed_now']
    _save_config(servo_zero=zero, robot_zero_moved=None)
    return robot_zero_move_plan()


def leg_limits(leg):
    """True-angle limits of one leg: the firmware's limits apply to the angle the robot gets (true angle + zero), so
    the true angle may go as far as the limit minus that servo's zero. ((shoulder lo, hi), (knee lo, hi))"""
    i = LEGS.index(leg)
    z = servo_zero()
    lo, hi = SHOULDER_LIMIT[FRONT[leg]]
    klo, khi = knee_range()
    zs, zk = z.get(8 + i, 0.), z.get(12 + i, 0.)
    return (lo - zs, hi - zs), (klo - zk, khi - zk)


KNEE_LIMIT = knee_range()

# name, low, high: the numbers the optimiser may change
PARAMS = [
    ('height', .085, .102),    # hip to floor, m
    ('reach', .012, .048),     # foot outward of its hip (front feet toward the head, rear toward the tail), m
    ('stride', .012, .052),    # step length, m
    ('lift', .006, .020),      # foot lift, m (the low end is the training setting lift_cm)
    ('frames', 16, 62),        # frames per step cycle (x 24 ms: Petoi firmware, slowest gait setting; 62 = one Bluetooth write)
    ('duty', .45, .78),        # share of the cycle a foot is on the floor
    ('phase_rf', 0., 1.),      # when each leg steps, relative to the left front leg
    ('phase_rb', 0., 1.),
    ('phase_lb', 0., 1.),
    ('pitch', -.008, .008),    # front feet lower (+) or higher (-): leans the body
    ('roll', -.010, .010),     # left legs longer (+): leans the body away from the claw side
    ('scale_lf', -1., 1.),     # stride of each leg (turning gaits only; straight gaits use 1 for all)
    ('scale_rf', -1., 1.),
    ('scale_rb', -1., 1.),
    ('scale_lb', -1., 1.),
    ('lead', 0., .10),         # elegant swing: how far the shoulder (upper joint) runs ahead of the knee, share of the swing
    ('lean', 0., .014),        # m: before and while a leg steps, the body leans away from it (that side and end higher)
    ('shift', 0., .022),       # m: ... and moves away from it along the walk, onto the three standing legs
    ('trim', -.012, .012),     # m: the body sits this far toward the head over its feet (the same walking either way:
                               # it balances the robot's own weight, e.g. the neck servo at the head end)
    ('tuck', 0., .8),
    ('kick', 0., .025),        # 'kick' swing: how far (m) the lower leg swings out, away from the body, late in the swing          # 'reach' swing: how far the foot is pulled in toward the hip in the middle of the swing
                               # (0 = not at all, .8 = almost under the hip): the knee folds the lower leg in, the leg
                               # is lifted and swung on folded, then the lower leg reaches out to the next spot
    ('trail', 0., .020),       # m: the trailing legs (the side the crab walks away from) stand this much further out
                               # along the walk, so they do not end their push folded under the body (no knee left to
                               # lift with). Straight walks only.
] + [  # 20 Dec, free training only (training setting 'free'; 0 = as before): every leg its own stance and lift
    (f'{what}_{leg}', lo, hi) for what, lo, hi in (('reach', -.012, .012),   # m: this foot further out (+) / in
                                                   ('height', -.010, .010),  # m: this leg longer (+) / shorter
                                                   ('lift', 0., .015))       # m: this foot lifts this much higher
    for leg in ('lf', 'rf', 'rb', 'lb')]
PER_LEG = [n for n, _, _ in PARAMS if n.split('_')[0] in ('reach', 'height', 'lift') and '_' in n]
SCALES = ['scale_lf', 'scale_rf', 'scale_rb', 'scale_lb']
NAMES = [n for n, _, _ in PARAMS]
LOW = np.array([lo for _, lo, _ in PARAMS], float)
HIGH = np.array([hi for _, _, hi in PARAMS], float)

# What each command has to do. Dog forward (toward the head) = the crab scuttles to its right.
TASKS = {
    # wkF / bk are a pair: one gait, learned in both directions at once. Crab walk left is the exact mirror of crab walk
    # right (front and back legs swap roles: every leg does what its mirror leg does walking right), so the crab walks
    # the same way to the left as to the right. Slow and steady: the body glides level at an even speed, only the legs
    # work (mode 'pace', see score).
    'wkF': {'label': 'Crab walk right', 'direction': 1, 'mode': 'pace', 'target': .10, 'pair': 'bk'},
    'bk':  {'label': 'Crab walk left', 'direction': -1, 'mode': 'pace', 'target': .10, 'pair_of': 'wkF'},
    'wkL': {'label': 'Walk right, turning left', 'direction': 1, 'mode': 'curve', 'yaw': 15, 'vmin': .03},
    'wkR': {'label': 'Walk right, turning right', 'direction': 1, 'mode': 'curve', 'yaw': -15, 'vmin': .03},
    'bkL': {'label': 'Walk left, turning left', 'direction': -1, 'mode': 'curve', 'yaw': 15, 'vmin': .03},
    'bkR': {'label': 'Walk left, turning right', 'direction': -1, 'mode': 'curve', 'yaw': -15, 'vmin': .03},
    'vtL': {'label': 'Spin left on the spot', 'direction': 1, 'mode': 'spin', 'yaw': 20},
    'vtR': {'label': 'Spin right on the spot', 'direction': 1, 'mode': 'spin', 'yaw': -20},
}
ORDER = ['wkF', 'bk', 'wkL', 'wkR', 'bkL', 'bkR', 'vtL', 'vtR']

# Starting points: the hand-made crab gaits (they already walk), so learning can only improve on them.
BASE = {'height': .095, 'reach': .026, 'stride': .036, 'lift': .014, 'frames': 24, 'duty': .5,
        'phase_rf': .5, 'phase_rb': 0., 'phase_lb': .5, 'pitch': 0., 'roll': 0.,
        'scale_lf': 1., 'scale_rf': 1., 'scale_rb': 1., 'scale_lb': 1., 'lead': .05, 'lean': .007, 'shift': .008,
        'trim': 0., 'trail': 0., 'tuck': .4, 'kick': .010, **{n: 0. for n in PER_LEG}}


def sides(left, right):
    return {'scale_lf': left, 'scale_lb': left, 'scale_rf': right, 'scale_rb': right}


def overlap():
    """Training setting 'overlap' (0-0.4): share of a step during which the next leg already lifts."""
    return max(0., min(.4, TRAIN.get('overlap', 0.)))


def wave_duty():
    """One-leg-at-a-time walk: share of the cycle a foot is down. Each leg's swing lasts a quarter cycle plus the
    overlap, so the next leg lifts while the previous one is still coming down."""
    return 1 - .25 * (1 + overlap())


def _apply_training():
    """Training settings into the model: walking pace, the lowest foot lift, the leg timing pattern."""
    global TRAIN, PATTERN, RULES, LOW, HIGH
    TRAIN = training()
    PATTERN = PATTERNS[TRAIN['pattern']]
    lift = max(.004, min(.060, TRAIN['lift_cm'] / 100))
    PARAMS[NAMES.index('lift')] = ('lift', lift, max(.020, lift + .015))
    if TRAIN['pattern'] in ('wave', 'pairs'):         # one leg in the air at a time (walks); spins trot (task_pattern)
        low = max(.78 if TRAIN['pattern'] == 'pairs' else .75, min(.88, TRAIN.get('min_duty', .75)))
        PARAMS[NAMES.index('duty')] = ('duty', low, max(low + .005, min(.90, TRAIN.get('max_duty', .90))))
        if TRAIN['pattern'] == 'wave' and overlap():      # steps overlap: the duty follows from the overlap
            PARAMS[NAMES.index('duty')] = ('duty', wave_duty(), wave_duty() + .005)
            PARAMS[NAMES.index('frames')] = ('frames', 56, 62)   # and the cycle stays slow (smooth, not hurried)
        else:
            PARAMS[NAMES.index('frames')] = ('frames', max(16, min(62, int(TRAIN.get('min_frames', 0) or 16))), 62)  # all four feet down between steps: 1 - 4 x (1 - duty)  # three feet down at least 3/4 of the time
    else:
        PARAMS[NAMES.index('duty')] = ('duty', .45, .78)
    if TRAIN.get('free'):                             # free training: timing learned, three feet down is scored
        PARAMS[NAMES.index('duty')] = ('duty', .70, .90)
        PARAMS[NAMES.index('frames')] = ('frames', 24, 62)
    lean = max(0., min(.016, TRAIN.get('lean_cm', 1.) / 100))
    top = lean + .006
    if TRAIN.get('learn_lean'):                       # learned lean: up to tilt_mm (straight walks clip it there too)
        top = max(top, min(.016, TRAIN.get('tilt_mm', 0.) / 1000))
    PARAMS[NAMES.index('lean')] = ('lean', lean, top)
    stride = max(.012, min(.040, TRAIN.get('min_stride_cm', 0.) / 100))
    PARAMS[NAMES.index('stride')] = ('stride', stride, .052)
    reach = max(.012, min(.040, TRAIN.get('min_reach_cm', 0.) / 100))
    PARAMS[NAMES.index('reach')] = ('reach', reach, .048)
    tuck = max(0., min(.7, TRAIN.get('min_tuck', 0.)))
    PARAMS[NAMES.index('tuck')] = ('tuck', tuck, .8)
    kick = max(0., min(.020, TRAIN.get('min_kick_cm', 0.) / 100))
    PARAMS[NAMES.index('kick')] = ('kick', kick, .025)
    glide = max(0., min(.022, TRAIN.get('glide_mm', 0.) / 1000))
    PARAMS[NAMES.index('shift')] = ('shift', 0., glide)
    PARAMS[NAMES.index('trail')] = ('trail', 0., max(.005, min(.060, TRAIN.get('trail_cap_cm', 2.) / 100)))
    LOW = np.array([lo for _, lo, _ in PARAMS], float)
    HIGH = np.array([hi for _, _, hi in PARAMS], float)
    for task in ('wkF', 'bk'):
        TASKS[task]['target'] = TRAIN.get('min_cm_s', 3.) / 100
    # results learned under other rules are not compared by score
    import terrain
    # the uneven floors (training, and World physics → Floor in the Studio): the training bumps, or when it trains on flat
    # sand, the bumps it is checked on
    terrain.set_uneven((TRAIN.get('uneven_cm', 0.) or TRAIN.get('check_uneven_cm', 1.)) / 100)
    if '_make_conditions' in globals():               # (not yet while the module loads)
        _make_conditions()
    RULES = (f'sand12 feet-{feet()} pads{FOOT_PADS:g} margin{MARGIN_MM:g} mirror frame={FRAME_S * 1000:g}ms {'stock-limits' if KNEE_BEND == 80 else f'knee{KNEE_BEND:g}'} servo{SERVO_LIMIT:g} effort{LEG_EFFORT:g} steady arm-rest '
             + ' '.join(f'{k}={TRAIN[k]}' for k in sorted(TRAIN)))


STEP = {'height': .088, 'reach': .028, 'stride': .03, 'lift': .04, 'frames': 48, 'duty': .58}
TURN = {'reach': .012, 'stride': .05, 'lift': .012, 'frames': 24}   # turning works best with the feet closer in
SEEDS = {
    # high, slow steps (found by training with 5 cm lift): the start for the slow and the faster walk
    'wkF': dict(STEP), 'bk': dict(STEP),
    'wkL': dict(sides(-.2, 1.), duty=.65, **TURN), 'wkR': dict(sides(1., -.2), duty=.65, **TURN),
    'bkL': dict(sides(1., -.2), duty=.65, **TURN), 'bkR': dict(sides(-.2, 1.), duty=.65, **TURN),
    'vtL': dict(sides(-1., 1.), **TURN), 'vtR': dict(sides(1., -1.), **TURN),
}

# Test conditions: the result that counts is the worse of the first two; the third is only checked at the end.
# Floors to test every gait on. With the claw fitted the arm's weight varies too; without it only the grip does.
def _apply_feet():
    """The crab's lower legs (config 'feet'): shin length for the leg geometry, stance height range, the sand model's
    point and disc, and the disc size."""
    global L2, FOOT_PADS, REACH_OUT
    import terrain
    name = feet()
    REACH_OUT = name != 'bittle'          # sand feet step high: up and out in an arc (reach_out)
    spec = terrain.set_feet(name)
    L2 = spec['length'] or L2_BITTLE
    if name != 'bittle':
        FOOT_PADS = spec['pad']
    d = L2 - L2_BITTLE
    PARAMS[NAMES.index('height')] = ('height', .085 + d, .102 + d)


_apply_feet()
_apply_training()

# The crab walks on dry sand: it trains on loose and on packed dry sand (terrain.py) and is checked on a hard floor.
# FOOT_PADS: foot pad diameter in mm (0 = Bittle's own rounded feet), set in user-data/crab-config.json ("foot_pads").
HARD_FLOOR = {'name': 'hard floor', 'floor': 'hard', 'friction': .8, 'claw_mass': 1.0}
# The floors the crab trains on (the score that counts is the worse of the first two), and checks on at the end:
# uneven_cm 0 (training setting): flat loose and flat packed sand; checked on a hard floor and on uneven loose sand
#   (bumps up to +- check_uneven_cm).
# uneven_cm > 0: two different stretches of uneven sand, loose and packed; checked on a hard floor and flat loose sand.
def _make_conditions():
    global CONDITIONS, N_TRAIN
    heavy, light = (1.3, .7) if CLAW else (1., 1.)
    N_TRAIN = 2
    if TRAIN.get('free'):
        # Milan 20 Dec, free training with the arm: the walks that win in the simulator lose on the robot, so every try
        # is scored on the WORST of a few robots that are a bit off from the model (arm heavier / further out, softer
        # sand, slower servos). arm_scale: the arm's weight as the robot feels it (calibrated against the robot)
        a = TRAIN.get('arm_scale', 1.)
        bumps = TRAIN.get('check_uneven_cm', 1.)
        CONDITIONS = [
            {'name': f'loose dry sand, arm x{a:g}', 'floor': 'sand', 'friction': .8, 'claw_mass': 1.0, 'arm_scale': a},
            {'name': f'loose dry sand, arm x{1.3 * a:.2f} (heavier / further out)', 'floor': 'sand', 'friction': .8,
             'claw_mass': 1.0, 'arm_scale': 1.3 * a},
            {'name': f'very loose sand (soft spot), arm x{a:g}', 'floor': 'sand-soft', 'friction': .8, 'claw_mass': 1.0,
             'arm_scale': a},
            {'name': f'loose dry sand, servos 80 % speed, arm x{a:g}', 'floor': 'sand', 'friction': .8, 'claw_mass': 1.0,
             'arm_scale': a, 'servo_scale': .8},
            # checked afterwards; trained on: the first free_robots (3, or 4 = slow servos too)
            {'name': f'loose dry sand, arm x{.85 * a:.2f} (lighter)', 'floor': 'sand', 'friction': .8, 'claw_mass': 1.0,
             'arm_scale': .85 * a},
            {'name': f'uneven loose dry sand (+-{bumps:g} cm)', 'floor': 'sand-uneven', 'seed': 1, 'uneven': bumps / 100,
             'friction': .8, 'claw_mass': 1.0, 'arm_scale': a},
            {'name': 'hard floor', 'floor': 'hard', 'friction': .8, 'claw_mass': light, 'arm_scale': a}]
        N_TRAIN = int(TRAIN.get('free_robots', 3))
    elif TRAIN.get('robust'):
        # the real sand differs from spot to spot: every gait is tried on six kinds, the worst one counts
        bumps = max(.5, TRAIN.get('check_uneven_cm', 1.)) / 100
        CONDITIONS = [
            {'name': 'flat loose dry sand, legs 2 deg off', 'floor': 'sand', 'friction': .8, 'claw_mass': 1.0,
             'offsets': {8: 2., 13: -2.}},
            {'name': 'flat packed dry sand, legs 2 deg off', 'floor': 'sand-firm', 'friction': .8, 'claw_mass': heavy,
             'offsets': {9: -2., 14: 2.}},
            {'name': 'very loose sand (soft spot)', 'floor': 'sand-soft', 'friction': .8, 'claw_mass': 1.0},
            {'name': 'slippery sand', 'floor': 'sand-slippery', 'friction': .8, 'claw_mass': light},
            {'name': 'uneven loose sand', 'floor': 'sand-uneven', 'seed': 1, 'uneven': bumps, 'friction': .8, 'claw_mass': 1.0},
            {'name': 'uneven packed sand', 'floor': 'sand-uneven-firm', 'seed': 2, 'uneven': bumps, 'friction': .8,
             'claw_mass': heavy},
            {'name': 'hard floor', 'floor': 'hard', 'friction': .8, 'claw_mass': light},
            {'name': 'other uneven loose sand', 'floor': 'sand-uneven', 'seed': 3, 'uneven': bumps, 'friction': .8,
             'claw_mass': 1.0}]
        N_TRAIN = 6
    elif TRAIN.get('uneven_cm', 0.) > 0:
        CONDITIONS = [
            {'name': 'uneven loose dry sand', 'floor': 'sand-uneven', 'seed': 1, 'friction': .8, 'claw_mass': 1.0},
            {'name': 'uneven packed dry sand', 'floor': 'sand-uneven-firm', 'seed': 2, 'friction': .8, 'claw_mass': heavy},
            {'name': 'hard floor', 'floor': 'hard', 'friction': .8, 'claw_mass': light},
            {'name': 'flat loose dry sand', 'floor': 'sand', 'friction': .8, 'claw_mass': 1.0}]
    elif TRAIN.get('loose_only'):
        # Milan 18 Dec: the crab walks on loose dry sand only: it trains there (no imaginary extra weight) and is
        # checked afterwards on uneven loose sand and, for comparison, a hard floor
        bumps = TRAIN.get('check_uneven_cm', 1.)
        CONDITIONS = [
            {'name': 'flat loose dry sand', 'floor': 'sand', 'friction': .8, 'claw_mass': 1.0},
            {'name': f'uneven loose dry sand (+-{bumps:g} cm)', 'floor': 'sand-uneven', 'seed': 1, 'uneven': bumps / 100,
             'friction': .8, 'claw_mass': 1.0},
            {'name': 'hard floor', 'floor': 'hard', 'friction': .8, 'claw_mass': light}]
        N_TRAIN = 1
    elif TRAIN.get('mass_shift_g', 0.) > 0:
        bumps = TRAIN.get('check_uneven_cm', 1.)
        g = float(TRAIN['mass_shift_g'])
        CONDITIONS = [
            {'name': f'flat loose dry sand, +{g:g} g front-left', 'floor': 'sand', 'friction': .8, 'claw_mass': 1.0,
             'extra_g': {'LF': g}},
            {'name': f'flat packed dry sand, +{g:g} g back-right', 'floor': 'sand-firm', 'friction': .8, 'claw_mass': heavy,
             'extra_g': {'RB': g}},
            {'name': 'hard floor', 'floor': 'hard', 'friction': .8, 'claw_mass': light},
            {'name': f'uneven loose dry sand (+-{bumps:g} cm)', 'floor': 'sand-uneven', 'seed': 1, 'uneven': bumps / 100,
             'friction': .8, 'claw_mass': 1.0}]
    else:
        bumps = TRAIN.get('check_uneven_cm', 1.)
        CONDITIONS = [
            {'name': 'flat loose dry sand', 'floor': 'sand', 'friction': .8, 'claw_mass': 1.0},
            {'name': 'flat packed dry sand', 'floor': 'sand-firm', 'friction': .8, 'claw_mass': heavy},
            {'name': 'hard floor', 'floor': 'hard', 'friction': .8, 'claw_mass': light},
            {'name': f'uneven loose dry sand (+-{bumps:g} cm)', 'floor': 'sand-uneven', 'seed': 1, 'uneven': bumps / 100,
             'friction': .8, 'claw_mass': 1.0}]


_make_conditions()


# ============================================================================================ gait model
def ik(y, z, knee_forward):
    """Foot (y toward the head, z up, relative to the hip) -> (shoulder, knee) in OpenCat degrees; clamped flag."""
    d = math.hypot(y, z)
    clamped = d > L1 + L2 - 1e-4
    d = min(d, L1 + L2 - 1e-4)
    alpha = math.atan2(-y, -z)
    beta = math.acos(max(-1., min(1., (L1 ** 2 + d ** 2 - L2 ** 2) / (2 * L1 * d))))
    thigh = alpha - beta if knee_forward else alpha + beta
    ky, kz = -L1 * math.sin(thigh), -L1 * math.cos(thigh)
    shin = math.atan2(-(y - ky), -(z - kz))
    s = math.degrees(thigh)
    return s, math.degrees(shin) - s + 90 + KNEE_SHIFT, clamped


def reach_out(y, z, front, knee_max):
    """Sand feet step high: the knee cannot fold further than the firmware allows (KNEE_BEND degrees), so a foot closer to its
    hip than the leg can fold is moved outward instead (front feet toward the head, rear feet toward the tail) at the
    same height: the leg lifts the foot up and out in an arc, the way a crab steps, rather than stopping lower."""
    k = math.radians(max(0., knee_max - 1.))
    d_min = math.sqrt(L1 * L1 + L2 * L2 + 2 * L1 * L2 * math.cos(k))
    if math.hypot(y, z) >= d_min or abs(z) >= d_min:
        return y, z
    out = math.sqrt(d_min * d_min - z * z)
    return (out if front else -out), z


def body_trim(g, leg):
    """How the body sits over the feet, the same whichever way it walks: pitch (front feet lower), roll (left legs
    longer) and trim (feet toward the head = body toward the tail). Returns the foot offset (y, z) for this leg."""
    dz = (g['pitch'] if FRONT[leg] else -g['pitch']) + (g['roll'] if LEFT[leg] else -g['roll'])
    return g.get('trim', 0.), -dz


def neutral(g, leg):
    dy, dz = body_trim(g, leg)
    return (g['reach'] if FRONT[leg] else -g['reach']) + dy, -g['height'] + dz


def stance_row(g):
    row = [0] * 16
    for i, leg in enumerate(LEGS):
        s, k, _ = ik(*neutral(g, leg), FRONT[leg])
        row[8 + i], row[12 + i] = round(s), round(k)
    return row


def step_times(trailing=False):
    """'step' / 'reach' swing: (a, a1) = share of the swing going up (and down), and the share before the foot starts
    forward (and after it stops): a1 < a when the parts overlap (training setting blend). trailing: the trailing legs'
    own share (training setting trail_step_up), if set."""
    up = TRAIN.get('trail_step_up', 0.) if trailing else 0.
    a = max(.1, min(.45, up or TRAIN.get('step_up', .3)))
    return a, a * (1 - max(0., min(.6, TRAIN.get('blend', 0.))))


KICK_LATE = 1.94  # 'kick' swing: the foot is furthest out at 70 % of the time in the air (.7 ** 1.94 = .5)
TUCK_UP = .015   # m: 'reach' swing, how much higher a fully tucked foot is carried (the folded leg is shorter)


def swing(u, lift, shape=None, back=0., trailing=False):
    """Foot path in the air, u 0..1 -> (forward 0..1 of the step, height). 'high' (training setting SWING): the foot
    first goes almost straight up, is carried forward high and flat, and is put down almost straight (it lifts out of
    sand instead of dragging through it, and lands without scooping). 'arc': a plain half-sine arc."""
    if (shape or TRAIN.get('swing', 'high')) == 'arc':
        return (1 - math.cos(math.pi * u)) / 2, lift * math.sin(math.pi * u)
    if (shape or TRAIN.get('swing', 'high')) == 'step':
        # planted box step: like 'box', but the foot stays still over the ground while it goes up and while it goes
        # down (it keeps moving back under the gliding body at the standing speed). 'box' holds the foot still under
        # the body instead, so the gliding body carried the foot sideways through the sand while it was coming up, and
        # it landed moving. back = how far the foot moves back (share of the step) in each of those two phases.
        a, a1 = step_times(trailing)
        z = lift * (_smooth(u / a) if u < a else _smooth((1 - u) / a) if u > 1 - a else 1.)
        if u < a1:
            return -back * u / a1, z
        if u > 1 - a1:
            return 1. + back * (1 - u) / a1, z
        return -back + (1 + 2 * back) * _smooth((u - a1) / (1 - 2 * a1)), z
    if (shape or TRAIN.get('swing', 'high')) == 'box':
        # box step: straight up out of the sand to full height, then forward at that height, then straight down
        a = .3
        if u < a:
            return 0., lift * _smooth(u / a)
        if u > 1 - a:
            return 1., lift * _smooth((1 - u) / a)
        return _smooth((u - a) / (1 - 2 * a)), lift
    if shape == 'smooth':
        # up first, then forward, then down, but every joint speeds up and slows down gently (no jumps between frames:
        # a servo told to jump 40 degrees in one frame jerks the robot and draws a current spike)
        t = min(1., max(0., (u - .15) / .7))
        return t * t * t * (t * (6 * t - 15) + 10), lift * math.sin(math.pi * u) ** 1.2
    a = .2                                               # first / last 20 % of the swing: mostly up / down
    t = min(1., max(0., (u - a) / (1 - 2 * a)))
    forward = t * t * (3 - 2 * t)                        # smooth start and stop
    height = lift * (1 - abs(2 * u - 1) ** 4)            # rises fast, flat on top, comes down fast
    return forward, height


def _smooth(t):
    t = min(1., max(0., t))
    return t * t * t * (t * (6 * t - 15) + 10)           # smootherstep: starts and stops without a jerk


def elegant_swing(u, g, y0, z0, step):
    """Leg in the air (u 0..1 of the swing), joint by joint: the foot follows the high step (straight up out of the
    sand, carried high, straight down), but the shoulder (upper joint) runs a little ahead of the knee: it starts lifting
    the thigh first and the knee follows and folds and unfolds smoothly behind it. Both start and stop together, without
    a jerk. g['lead'] = how far ahead the shoulder is in the middle of the swing (learned, a share of the swing).
    Returns two foot points: the one the shoulder angle is taken from, and the one the knee angle is taken from."""
    lead = g.get('lead', .05)
    def point(t):
        fwd, up = swing(min(1., max(0., t)), g['lift'], 'smooth')
        return y0 + step * (-.5 + fwd), z0 + up
    return point(u + lead * math.sin(math.pi * u)), point(u)


def _lean(g, t, offsets):
    """Weight shift for deliberate steps: a little before a leg lifts, the body leans away from it (the legs on its
    side and at its end stand taller, the others lower) and moves along the walk away from it, onto the three legs
    that stay down; it comes back after the foot is down again. Returns height offsets per leg and the feet's shift."""
    lean, shift = g.get('lean', 0.), g.get('shift', 0.)
    if not (lean or shift) or g['duty'] < .64:            # only for one-leg-at-a-time walks
        return {leg: 0. for leg in LEGS}, 0.
    if g.get('steps_around'):                            # spin, one leg at a time around the body
        return _hold_weight(g, t, offsets, lean, shift) if TRAIN.get('hold', True) else ({leg: 0. for leg in LEGS}, 0.)
    if g.get('phase_rf', .5) < .45 and abs(g.get('phase_rb', 0.) - .5) < .01:   # 'pairs' timing (front, front, rear, rear)
        return {leg: 0. for leg in LEGS}, shift * _pair_glide(g, t, offsets)
    if TRAIN.get('hold', True) and PATTERN is PATTERNS.get('wave'):
        return _hold_weight(g, t, offsets, lean, shift)
    swing, pre, post = 1 - g['duty'], .10, .06
    z = {leg: 0. for leg in LEGS}
    y = 0.
    for leg in LEGS:
        r = ((t - offsets[leg] - g['duty'] + pre) % 1.) - pre      # time since this leg's lift-off (share of cycle)
        if r < 0:
            b = _smooth((r + pre) / pre)
        elif r <= swing:
            b = 1.
        else:
            b = 1 - _smooth((r - swing) / post)
        if b <= 0:
            continue
        for other in LEGS:
            side = 1. if LEFT[other] == LEFT[leg] else -1.
            end = 1. if FRONT[other] == FRONT[leg] else -1.
            z[other] += b * lean * (side + .6 * end) / 1.6
        y += b * shift * (1. if FRONT[leg] else -1.)       # feet toward that end = body away from it
    return z, y


def _away_from(leg, lean, shift):
    """The body's weight fully off one leg: height offsets per leg (that leg's side and end higher) and feet shift."""
    z = {}
    for other in LEGS:
        side = 1. if LEFT[other] == LEFT[leg] else -1.
        end = 1. if FRONT[other] == FRONT[leg] else -1.
        z[other] = lean * (side + .6 * end) / 1.6
        if TRAIN.get('lean_shorten'):                    # only shorter legs on the far side, none pushed longer
            z[other] = min(0., z[other])
    return z, shift * (1. if FRONT[leg] else -1.)


def _hold_weight(g, t, offsets, lean, shift):
    """Weight shift that stays: in the pause before a leg lifts (all four feet down) the body moves its weight off that
    leg, and keeps it there until the pause before the next leg lifts; then it moves straight on to the next position
    (it does not go back to the middle in between). Training setting 'hold'."""
    swing = 1 - g['duty']
    pre = min(.12, max(.03, .25 - swing))                # the pause with all four feet down (at least a short glide)
    if overlap():                                        # overlapping steps: the weight moves on during the overlap
        pre = max(pre, swing - .25 + .03)
    if TRAIN.get('shift_time', 0.):                      # smoother: a slower weight shift (it starts while the
        pre = max(pre, min(.24, TRAIN['shift_time']))    # previous foot is still in the air)
    events = {leg: (offsets[leg] + g['duty'] - pre) % 1. for leg in LEGS}
    since = sorted(LEGS, key=lambda leg: (t - events[leg]) % 1.)
    now, before = since[0], since[1]                     # the last leg the weight moved off, and the one before it
    d = (t - events[now]) % 1.
    b = _smooth(d / pre)
    z0, y0 = _away_from(before, lean, shift)
    z1, y1 = _away_from(now, lean, shift)
    z = {leg: z0[leg] + b * (z1[leg] - z0[leg]) for leg in LEGS}
    if TRAIN.get('no_prelift_press'):
        # Milan 18 Dec (video): the leg about to lift was the diagonal of the leg before, so it stood shortened; moving
        # the weight off it made it longer again just before it lifted: on the robot it pressed its foot ~7 mm into the
        # sand and dragged it in. Now it lifts from where it stands and only reaches its own height by the landing
        swing = 1 - g['duty']
        if d < pre:
            z[now] = min(z0[now], z[now])
        elif d < pre + swing:
            z[now] = min(z[now], z0[now] + (z1[now] - z0[now]) * (d - pre) / swing)
    return z, y0 + b * (y1 - y0)


def _pair_glide(g, t, offsets):
    """Front pair, then rear pair: +1 while a front foot is in the air (feet toward the front = body toward the rear),
    -1 while a rear foot is, and a smooth glide from one to the other in the pause between them (all feet down)."""
    duty = g['duty']
    def state(u):
        for leg in LEGS:
            if (u - offsets[leg]) % 1. >= duty:
                return 1. if FRONT[leg] else -1.
        return 0.
    now = state(t)
    if now:
        return now
    n = 400
    back = next(k for k in range(1, n + 1) if state(t - k / n)) / n
    ahead = next(k for k in range(1, n + 1) if state(t + k / n)) / n
    a, b = state(t - back), state(t + ahead)
    return a + (b - a) * _smooth(back / (back + ahead))


def _leg_params(g, leg):
    """20 Dec free training: the gait as one leg sees it, with that leg's own reach, height and lift added (all 0 in
    every other gait, which then comes out exactly as before)."""
    k = leg.lower()
    dr, dh, dl = g.get('reach_' + k, 0.), g.get('height_' + k, 0.), g.get('lift_' + k, 0.)
    if not (dr or dh or dl):
        return g
    return dict(g, reach=g['reach'] + dr, height=g['height'] + dh, lift=g['lift'] + dl)


MIRROR = {0: 3, 1: 2, 2: 1, 3: 0}   # LF <-> LB, RF <-> RB: the leg in the mirror image (front and back swap)


def _foot_points(g, direction):
    """Planned foot path of every leg, frame by frame, relative to its hip and without the body trim: per frame and leg
    (shoulder point, knee point) as (y toward the head, z up). On the floor the foot slides back at a constant speed
    (the body glides evenly); in the air it is carried forward."""
    n = int(round(g['frames']))
    offsets = {'LF': 0., 'RF': g['phase_rf'], 'RB': g['phase_rb'], 'LB': g['phase_lb']}
    out = []
    g0 = g
    for f in range(n):
        lean_z, lean_y = _lean(g0, f / n, offsets)
        row = []
        for leg in LEGS:
            g = _leg_params(g0, leg)                             # free training: this leg's own stance and lift
            step = direction * g['stride'] * g['scale_' + leg.lower()]
            y0 = (g['reach'] if FRONT[leg] else -g['reach']) + lean_y
            if FRONT[leg] != (direction > 0):                    # trailing leg: further out, away from the walk
                y0 += (1 if FRONT[leg] else -1) * g.get('trail', 0.)
            z0 = -g['height'] - lean_z[leg]
            ph = (f / n - offsets[leg]) % 1.
            if ph < g['duty']:                                   # on the floor, sliding back
                pt = (y0 + step * (.5 - ph / g['duty']), z0)
                row.append((pt, pt))
            elif TRAIN.get('swing') == 'reach':                   # tuck, lift, swing folded, reach out, plant
                u = (ph - g['duty']) / (1 - g['duty'])
                _, a1 = step_times()
                back = a1 * (1 - g['duty']) / g['duty']
                fy, fz = swing(u, g['lift'], 'step', back=back)  # straight up and down, the foot still over the sand
                y = y0 + step * (-.5 + fy)
                if a1 < u < 1 - a1:                              # in the air: the foot comes in toward the hip and up
                    b = math.sin(math.pi * (u - a1) / (1 - 2 * a1))   # (the lower leg folds in), then out again
                    y *= 1 - g.get('tuck', 0.) * b
                    fz += g.get('tuck', 0.) * TUCK_UP * b
                pt = (y, z0 + fz)
                row.append((pt, pt))
            elif TRAIN.get('swing') == 'kick':                    # lift, lower leg swings out, plant
                u = (ph - g['duty']) / (1 - g['duty'])
                trailing = FRONT[leg] != (step > 0)
                _, a1 = step_times(trailing)
                back = a1 * (1 - g['duty']) / g['duty']
                lift = g['lift'] * (TRAIN.get('trail_lift', 1.) if trailing else 1.)
                fy, fz = swing(u, lift, 'step', back=back, trailing=trailing)   # straight up and down, the foot still over the sand
                y = y0 + step * (-.5 + fy)
                kick_leg = TRAIN.get('kick_trailing') or FRONT[leg] == (step > 0)   # leading legs (trailing: setting)
                if kick_leg and a1 < u < 1 - a1:                 # in the air: the foot swings out, away from the body
                    s_ = (u - a1) / (1 - 2 * a1)                 # (the knee opens), furthest late in the swing, then
                    b = math.sin(math.pi * s_ ** KICK_LATE)      # comes back in over its landing point and plants
                    y += (1 if step > 0 else -1) * g.get('kick', 0.) * b   # past its landing point: leading
                                                                 # legs out, trailing legs in toward the body
                pt = (y, z0 + fz)
                row.append((pt, pt))
            elif TRAIN.get('swing') == 'elegant':                 # in the air: joint by joint
                row.append(elegant_swing((ph - g['duty']) / (1 - g['duty']), g, y0, z0, step))
            else:                                                # in the air, swinging forward
                back = step_times()[1] * (1 - g['duty']) / g['duty']   # 'step': standing speed x time before it swings
                fy, fz = swing((ph - g['duty']) / (1 - g['duty']), g['lift'], back=back)
                pt = (y0 + step * (-.5 + fy), z0 + fz)
                row.append((pt, pt))
        out.append(row)
    return out


def gait_rows(g, direction, mirror=False, limit=True):
    """Frames of 8 servo angles (shoulders LF RF RB LB, knees LF RF RB LB) and how many feet had to be clamped.
    mirror: the exact mirror image of the gait walking the other way (crab walk left = crab walk right in a mirror):
    every leg does what its mirror leg (front <-> back) does walking the other way. Only the body trim stays as it is
    (it balances the robot itself). The knees then stay within +-80 degrees so that both directions fit the limits."""
    if TRAIN.get('gait_v2') and 'v2_trail_air' in g and not mirror:   # crab walk v2 (app/crab_v2.py): planned in
        import crab_v2                                   # joint angles, no speed limiter (every step fits by design)
        rows, clamps, _ = crab_v2.gait_rows(sys.modules[__name__], g, direction)
        return rows, clamps
    plan = _foot_points(g, -direction if mirror else direction)
    if mirror:
        plan = [[tuple((-y, z) for y, z in row[MIRROR[i]]) for i in range(4)] for row in plan]
    knee_lo, knee_hi = knee_range()
    if mirror or g.get('mirrored'):                      # both directions inside the same (mirror-symmetric) limits
        knee_lo, knee_hi = max(knee_lo, -KNEE_BEND), min(knee_hi, KNEE_BEND)
    rows, clamps = [], 0
    for frame in plan:
        row = [0] * 8
        for i, leg in enumerate(LEGS):
            dy, dz = body_trim(g, leg)
            (ys, zs), (yk, zk) = frame[i]
            ys, zs, yk, zk = ys + dy, zs + dz, yk + dy, zk + dz
            if REACH_OUT:                                # sand feet: lift up and out where the knee cannot fold more
                kmax = knee_hi if FRONT[leg] else -knee_lo
                ys, zs = reach_out(ys, zs, FRONT[leg], kmax)
                yk, zk = reach_out(yk, zk, FRONT[leg], kmax)
            s, _, c1 = ik(ys, zs, FRONT[leg])
            _, k, c2 = ik(yk, zk, FRONT[leg])
            clamps += c1 or c2
            (lo, hi), (zlo, zhi) = leg_limits(leg)       # true-angle limits: firmware limits minus the servo's zero
            klo_, khi_ = max(knee_lo, zlo), min(knee_hi, zhi)
            sc, kc = min(hi, max(lo, s)), min(khi_, max(klo_, k))
            clamps += (abs(sc - s) > .5) + (abs(kc - k) > .5)
            row[i], row[4 + i] = round(sc), round(kc)
        rows.append(row)
    if (TRAIN.get('trail_joint_swing') or TRAIN.get('lead_joint_swing')) and not mirror and g.get('duty', 0.) >= .64:
        rows = _trail_joint_swing(rows, g, direction)
    return (limit_servo_speed(rows) if limit else rows), clamps


def _trail_joint_swing(rows, g, direction):
    """Trailing legs, in the air: joint by joint, at servo speed (training setting trail_joint_swing). From the last
    stance frame (s0, k0) to the first stance frame after landing (s1, k1): 1. the shoulder lifts the leg, knee held
    at k0; 2. only then the knee turns to k1 (the lower leg to its landing angle); 3. the shoulder puts the leg down to
    s1. The lift is as high as the time in the air allows (no further than the planned swing went)."""
    rows = [list(r) for r in rows]
    n = len(rows)
    step = max(1, int(SERVO_LIMIT * FRAME_S))
    offsets = {'LF': 0., 'RF': g['phase_rf'], 'RB': g['phase_rb'], 'LB': g['phase_lb']}
    for i, leg in enumerate(LEGS):
        leading = FRONT[leg] == (direction > 0)
        if not TRAIN.get('lead_joint_swing' if leading else 'trail_joint_swing'):
            continue
        air = [f for f in range(n) if ((f / n - offsets[leg]) % 1.) >= g['duty']]
        if len(air) < 3:
            continue
        first = next(f for f in air if (f - 1) % n not in air)     # first frame in the air (the swing may wrap)
        extra = 0 if leading else int(TRAIN.get('trail_extra_air', 0))
        if extra:                                        # trailing legs longer in the air: lift earlier, land later
            first = (first - extra) % n                  # (out of the pauses with all four feet down)
        frames = [(first + k) % n for k in range(len(air) + 2 * extra)]
        before, after = rows[(first - 1) % n], rows[(frames[-1] + 1) % n]
        s0, k0, s1, k1 = before[i], before[4 + i], after[i], after[4 + i]
        (lo, hi), _ = leg_limits(leg)
        need = lambda a: (math.ceil(a / step) + math.ceil(abs(k1 - k0) / step)
                          + math.ceil(abs(s0 + sign * a - s1) / step))
        if leading:
            # the shoulder turns the leg outward (that lifts the foot), past the landing angle, so that the last part
            # is a real put-down; as high as the time in the air allows (at most 40 degrees)
            sign = -1 if FRONT[leg] else 1
            lift = 40
            while lift > 0 and (need(lift) > len(frames) or not lo <= s0 + sign * lift <= hi
                                or sign * (s0 + sign * lift - s1) < step):
                lift -= 1
            if lift <= 0:
                continue
        elif TRAIN.get('trail_servo_deg') or TRAIN.get('trail_hold'):
            # slow servos: every phase planned at trail_servo_deg per frame, with trail_hold frames between phases. The
            # push-off ends hold frames before the lift (the leg then stands still), and goes no faster than that
            slow = float(TRAIN.get('trail_servo_deg') or step)
            hold = int(TRAIN.get('trail_hold', 0))
            end = (first - 1 - hold) % n                 # the push-off's last frame
            cap = float(TRAIN.get('trail_pushoff_deg', 0.))
            if cap > 0:                                  # smaller push-off: the knee opens at most cap degrees away
                for b in range(16):                      # from its landing angle at the end of the step on the ground
                    f = (end - b) % n
                    rows[f][4 + i] = min(k1 + cap, max(k1 - cap, rows[f][4 + i]))
            s0, k0 = rows[end][i], rows[end][4 + i]
            for h in range(hold):                        # stand still until the lift
                rows[(first - 1 - h) % n][i], rows[(first - 1 - h) % n][4 + i] = s0, k0
            for b in range(1, 16):                       # the push-off no faster than the slow servos
                f, f1 = (end - b) % n, (end - b + 1) % n
                for j in (i, 4 + i):
                    if abs(rows[f][j] - rows[f1][j]) > slow:
                        rows[f][j] = rows[f1][j] + math.copysign(slow, rows[f][j] - rows[f1][j])
            peak = max((rows[f][i] for f in frames), key=lambda s: abs(s - s0))
            sign = 1 if peak > s0 else -1
            sl = lambda d: math.ceil(round(abs(d) / slow, 6))
            need_s = lambda a: sl(a) + sl(k1 - k0) + sl(s0 + sign * a - s1) + 2 * hold
            lift = int(abs(peak - s0)) + 6
            while lift > 0 and (need_s(lift) > len(frames) or not lo <= s0 + sign * lift <= hi):
                lift -= 1
            top = s0 + sign * lift
            n_up, n_knee = sl(lift), sl(k1 - k0)
            n_down = len(frames) - n_up - n_knee - 2 * hold
            def ramp(a, b, m):
                return [round(a + (b - a) * (k + 1) / m) for k in range(m)] if m > 0 else []
            path = ([(s, k0) for s in ramp(s0, top, n_up)] + [(top, k0)] * hold
                    + [(top, k) for k in ramp(k0, k1, n_knee)] + [(top, k1)] * hold
                    + [(s, k1) for s in ramp(top, s1, n_down)])
            for f, (s, k) in zip(frames, path):
                rows[f][i], rows[f][4 + i] = s, k
            continue
        else:
            push = float(TRAIN.get('trail_knee_push', 0.))
            if push > 0:                                 # push-off: only the knee opens, the lower leg outward
                dy_dk = -math.cos(math.radians(k0 + s0 - 90 - KNEE_SHIFT))   # foot y per knee degree (sign)
                dk = (1 if FRONT[leg] else -1) * (1 if dy_dk > 0 else -1)
                m = max(1, math.ceil(push / step))
                for q in range(m):
                    f = (first - m + q) % n
                    rows[f][4 + i] = round(rows[f][4 + i] + dk * push * (q + 1) / m)
                s0, k0 = rows[(first - 1) % n][i], rows[(first - 1) % n][4 + i]
            peak = max((rows[f][i] for f in frames), key=lambda s: abs(s - s0))   # how far the planned swing lifted
            sign = 1 if peak > s0 else -1
            lift = max(int(abs(peak - s0)), int(TRAIN.get('trail_lift_deg', 0)))   # or as high as this
            while lift > 0 and (need(lift) > len(frames) or not lo <= s0 + sign * lift <= hi):
                lift -= 1
        top = s0 + sign * lift
        n_up, n_knee = math.ceil(lift / step), math.ceil(abs(k1 - k0) / step)
        n_down = len(frames) - n_up - n_knee             # any spare time goes to putting the foot down gently
        def ramp(a, b, m):
            return [round(a + (b - a) * (k + 1) / m) for k in range(m)] if m > 0 else []
        path = ([(s, k0) for s in ramp(s0, top, n_up)] + [(top, k) for k in ramp(k0, k1, n_knee)]
                + [(s, k1) for s in ramp(top, s1, n_down)])
        for f, (s, k) in zip(frames, path):
            rows[f][i], rows[f][4 + i] = s, k
    return rows


def task_rows(task, g, limit=True):
    """The frames of one command: crab walk left (a pair's second gait) is the mirror image of crab walk right."""
    spec = TASKS[task]
    if not mirrored():                                   # walk right and walk left each on their own
        return gait_rows(g, spec['direction'], limit=limit)
    if spec.get('pair_of'):
        return gait_rows(dict(g, mirrored=True), spec['direction'], mirror=True, limit=limit)
    if spec.get('pair'):
        return gait_rows(dict(g, mirrored=True), spec['direction'], limit=limit)
    return gait_rows(g, spec['direction'], limit=limit)


def limit_servo_speed(rows, limit=None):
    """No servo turns more than SERVO_LIMIT x FRAME_S degrees from one frame to the next, the loop back to the first
    frame included: a looping gait gets every step slowed down until it fits (the servos then lag smoothly behind the
    planned foot path instead of being yanked)."""
    step = max(1, int((limit or SERVO_LIMIT) * FRAME_S))   # whole degrees: the firmware stores whole degrees
    a = np.array(rows, float)
    n = len(a)
    for _ in range(4 * n):
        changed = False
        for f in range(n):                                   # forward and back around the loop
            for prev, cur in ((f - 1, f), ((f + 1) % n, f)):
                d = a[cur] - a[prev]
                over = np.abs(d) > step + 1e-9
                if over.any():
                    a[cur][over] = a[prev][over] + np.sign(d[over]) * step
                    changed = True
        if not changed:
            break
    return [[int(round(v)) for v in r] for r in a]


def quantise(rows):
    """Firmware stores int8: above 125 degrees every value is stored halved (angle ratio 2)."""
    ratio = 2 if max(abs(v) for r in rows for v in r) > 125 else 1
    return [[int(round(v / ratio)) for v in r] for r in rows], ratio


def params_of(task, x=None):
    g = dict(BASE, **SEEDS[task])
    if x is not None:
        g.update({n: float(v) for n, v in zip(NAMES, LOW + np.clip(x, 0, 1) * (HIGH - LOW))})
    if TASKS[task]['mode'] not in ('curve', 'spin') and not TRAIN.get('free'):
        g.update({k: 1. for k in SCALES})
    g.pop('steps_around', None)
    if TASKS[task]['mode'] == 'spin' and spin_steps():   # tank turn: left feet back, right feet forward (or the other
        g.update(sides(-1., 1.) if TASKS[task]['yaw'] > 0 else sides(1., -1.))   # way): same step on every leg
        if TRAIN.get('spin_order') != 'diagonal':
            g['steps_around'] = 1.
    if TASKS[task]['mode'] == 'pace':                    # straight walk: the body stays level, or leans at most tilt_mm
        g.update(lean=min(max(0., g.get('lean', 0.)), TRAIN.get('tilt_mm', 0.) / 1000))   # away from the stepping leg
    if TASKS[task]['mode'] != 'pace':                    # trailing legs further out: straight walks only
        g['trail'] = 0.
    elif TRAIN.get('trail_vertical'):                    # trailing feet land right under the knee (lower leg vertical)
        h = g['height']
        yv = math.sqrt(max(0., L1 ** 2 - (h - L2) ** 2)) if h > L2 else L1
        g['trail'] = max(0., yv + g['stride'] / 2 - g['reach'])
    pattern = task_pattern(task)
    if pattern:                                          # legs in sync: fixed timing pattern
        g.update(pattern)
        if pattern is PATTERNS['wave'] or pattern in (PATTERNS['around_ccw'], PATTERNS['around_cw']):
            g['duty'] = wave_duty() if overlap() else max(g['duty'], .75)   # three feet down (but in the overlap)
        elif pattern is PATTERNS['pairs']:
            g['duty'] = max(g['duty'], .78)
            air = 1 - g['duty']                          # front feet right after each other, rear feet half a cycle on
            g.update(phase_rf=air + .01, phase_rb=.5, phase_lb=.5 + air + .01)
        elif TRAIN['pattern'] in ('wave', 'pairs'):
            g['duty'] = min(g['duty'], .78)
        if task == 'bk' and not mirrored():              # walk left on its own: the legs step in the order of walk right
            ph = {'LF': 0., 'RF': g['phase_rf'], 'RB': g['phase_rb'], 'LB': g['phase_lb']}   # seen in a mirror
            mirror = {'LF': 'LB', 'RF': 'RB', 'RB': 'RF', 'LB': 'LF'}
            g.update({f'phase_{leg.lower()}': (ph[mirror[leg]] - ph[mirror['LF']]) % 1. for leg in ('RF', 'RB', 'LB')})
    for i, n in enumerate(NAMES):                        # inside the allowed range (lift at least lift_cm)
        if not (n == 'lean' and TASKS[task]['mode'] == 'pace'):
            g[n] = float(min(HIGH[i], max(LOW[i], g[n])))
    g['frames'] = int(round(g['frames']))
    return g


def to_unit(g):
    return np.array([(g[n] - lo) / (hi - lo) if hi > lo else 0. for n, lo, hi in PARAMS], float)


# ============================================================================================ simulator
def body_stillness(body_rp, body_path, yaw0):
    """How still the body is while walking, from its pose once per frame: rocking (roll / pitch, deg, spread around
    its own average), height change (mm), sideways sway and surging (mm: how far it is off a steady glide at an even
    speed along a straight line) and yawing (deg, off a steady line)."""
    if len(body_path) < 4:
        return {'rock': 0., 'tilt_mean': 0., 'height_mm': 0., 'sway_mm': 0., 'surge_mm': 0., 'yaw_wobble': 0.}
    rp = np.array(body_rp)
    a = np.array(body_path)
    t = np.arange(len(a), dtype=float)
    fwd = np.array([-math.sin(yaw0), math.cos(yaw0)])
    side = np.array([math.cos(yaw0), math.sin(yaw0)])
    xy = a[:, :2] - a[0, :2]

    def off_line(v):                                     # spread around the best straight line through it (in time)
        return float(np.std(v - np.polyval(np.polyfit(t, v, 1), t)))
    return {'rock': float(np.sqrt(rp.var(0).sum())), 'tilt_mean': float(np.hypot(*rp.mean(0))),
            # 20 Dec: direction of the average tilt (deg): + head end up, + leaning toward the dog's right side
            'tilt_head_up': float(rp.mean(0)[0]), 'tilt_right_down': float(rp.mean(0)[1]),
            'height_mm': 1000 * float(a[:, 2].std()), 'sway_mm': 1000 * off_line(xy @ side),
            'surge_mm': 1000 * off_line(xy @ fwd), 'yaw_wobble': off_line(np.unwrap(np.radians(a[:, 3])) * 180 / math.pi)}


class Lab:
    """Headless copy of the Studio simulation used to score gaits."""

    def __init__(self):
        import engine
        import skills
        self.claw = CLAW
        model = model_path(CLAW)
        self.sim = engine.Simulation(xml=model.read_text(encoding='utf-8'), directory=model.parent)
        self.c = self.sim.client
        self.servo_map = skills._servo_map(self.sim.mapping)
        self.links = {p.getJointInfo(self.sim.robot, i, physicsClientId=self.c)[12].decode(): i
                      for i in range(p.getNumJoints(self.sim.robot, physicsClientId=self.c))}
        self.claw_links = [self.links[n] for n in ('claw-forearm-link', 'claw-pincer-link') if n in self.links]
        self.claw_mass = {i: p.getDynamicsInfo(self.sim.robot, i, physicsClientId=self.c)[0] for i in self.claw_links}
        # 20 Dec: the arm hung on as weight (arm77 model): its plates and claw can be made heavier per condition
        self.arm_mass = {self.links[n]: p.getDynamicsInfo(self.sim.robot, self.links[n], physicsClientId=self.c)[0]
                         for n in ('arm-plates-link', 'arm-claw-link') if n in self.links}
        self.mass = sum(p.getDynamicsInfo(self.sim.robot, i, physicsClientId=self.c)[0]
                        for i in range(-1, p.getNumJoints(self.sim.robot, physicsClientId=self.c)))
        self.leg_ids = [j['id'] for j in self.sim.joints if self.servo_map and
                        any(self.servo_map.get(s, (None,))[0] == j['name'] for s in range(8, 16))]
        self.evaluations = 0
        # Petoi P1S servos: 0.07 s per 60 degrees without load (15 rad/s); about 10 rad/s carrying the robot. The old
        # Bittle model has 6.1 rad/s, too slow for these servos: the feet could not come up high in the simulator.
        for j in self.sim.joints:
            if j['id'] in self.leg_ids:
                j['velocity'] = SERVO_SPEED
                j['effort'] = LEG_EFFORT
        names = {p.getJointInfo(self.sim.robot, i, physicsClientId=self.c)[12].decode(): i
                 for i in range(p.getNumJoints(self.sim.robot, physicsClientId=self.c))}
        self.knee_links = [names.get(n) for n in ('left-front-knee-link', 'right-front-knee-link',
                                                  'right-back-knee-link', 'left-back-knee-link')]
        self.feet_local = None

    def find_feet(self):
        """The foot tip of every lower leg, in its link frame: where it touches the floor standing in the crab stance."""
        s, c = self.sim, self.c
        self.condition(HARD_FLOOR)
        stand = stance_row(BASE)
        s.running = False
        s.pose(self.joint_pose({**arm_hold(), **{i: stand[i] for i in range(8, 16)}}))
        p.resetBasePositionAndOrientation(s.robot, [0, 0, .2], [0, 0, 0, 1], physicsClientId=c)
        p.resetBaseVelocity(s.robot, [0, 0, 0], [0, 0, 0], physicsClientId=c)
        s.place_on_ground()
        s.running = True
        for _ in range(int(.5 * s.physics_hz)):
            s.tick()
        feet = []
        for link in self.knee_links:
            pts = [cp[5] for cp in p.getContactPoints(bodyA=s.robot, linkIndexA=link, physicsClientId=c)] if link is not None else []
            if not pts:
                feet.append(None)
                continue
            world = np.mean(np.array(pts), axis=0)
            ls = p.getLinkState(s.robot, link, physicsClientId=c)
            inv = p.invertTransform(ls[4], ls[5])
            feet.append(p.multiplyTransforms(inv[0], inv[1], world.tolist(), [0, 0, 0, 1])[0])
        self.feet_local = feet

    def foot_heights(self):
        """Height of each foot tip above the floor or the sand surface under it (LF RF RB LB), m."""
        out = []
        sand = self.sim.terrain
        for link, local in zip(self.knee_links, self.feet_local or [None] * 4):
            if link is None:
                out.append(0.)
            elif local is None:
                out.append(p.getAABB(self.sim.robot, link, physicsClientId=self.c)[0][2])
            else:
                ls = p.getLinkState(self.sim.robot, link, physicsClientId=self.c)
                pos = p.multiplyTransforms(ls[4], ls[5], local, [0, 0, 0, 1])[0]
                out.append(pos[2] - (sand.height(pos[0], pos[1]) if sand else 0.))
        return out

    def feet_slide(self):
        """Each foot tip: where it is in the world and relative to the body (x, y, m), and whether it stands (touches
        the floor or presses on the sand)."""
        s, c = self.sim, self.c
        base = p.getBasePositionAndOrientation(s.robot, physicsClientId=c)
        inv = p.invertTransform(*base)
        out = []
        for link, local in zip(self.knee_links, self.feet_local or [None] * 4):
            if link is None or local is None:
                out.append(None)
                continue
            ls = p.getLinkState(s.robot, link, physicsClientId=c)
            w = p.multiplyTransforms(ls[4], ls[5], local, [0, 0, 0, 1])[0]
            r = p.multiplyTransforms(inv[0], inv[1], w, [0, 0, 0, 1])[0]
            touching = any(cp[9] > .05 for cp in p.getContactPoints(bodyA=s.robot, linkIndexA=link, physicsClientId=c)
                           if cp[2] != s.robot)
            out.append((np.array(w[:2]), np.array(r[:2]), touching))
        return out

    def joint_pose(self, servo_angles):
        return {self.servo_map[s][0]: (a - self.servo_map[s][2]) / self.servo_map[s][1]
                for s, a in servo_angles.items() if s in self.servo_map}

    def condition(self, cond):
        p.changeDynamics(self.sim.ground, -1, lateralFriction=cond['friction'], physicsClientId=self.c)
        for i in range(-1, p.getNumJoints(self.sim.robot, physicsClientId=self.c)):
            p.changeDynamics(self.sim.robot, i, lateralFriction=cond['friction'], physicsClientId=self.c)
        for i, m in self.claw_mass.items():
            p.changeDynamics(self.sim.robot, i, mass=m * cond['claw_mass'], physicsClientId=self.c)
        for i, m in getattr(self, 'arm_mass', {}).items():   # 20 Dec: arm heavier / further out than modelled
            p.changeDynamics(self.sim.robot, i, mass=m * cond.get('arm_scale', 1.), physicsClientId=self.c)
        if not hasattr(self, 'leg_mass'):               # upper legs: where extra weight goes (training 'mass_shift_g')
            dog = {'LF': 'left-front', 'RF': 'right-front', 'RB': 'right-back', 'LB': 'left-back'}
            self.leg_mass = {}
            for leg in LEGS:
                j = next((jj for jj in range(p.getNumJoints(self.sim.robot, physicsClientId=self.c))
                          if p.getJointInfo(self.sim.robot, jj, physicsClientId=self.c)[1].decode() == f'{dog[leg]}-shoulder-joint'), None)
                if j is not None:
                    self.leg_mass[leg] = (j, p.getDynamicsInfo(self.sim.robot, j, physicsClientId=self.c)[0])
        extra = cond.get('extra_g') or {}
        for leg, (link, m0) in self.leg_mass.items():
            p.changeDynamics(self.sim.robot, link, mass=m0 + extra.get(leg, 0.) / 1000, physicsClientId=self.c)
        floor, seed = cond.get('floor', 'hard'), cond.get('seed', 1)
        import terrain
        bumps = cond.get('uneven', TRAIN.get('uneven_cm', 0.) / 100 or None)
        terrain.set_uneven(bumps)
        if (floor != self.sim.floor or FOOT_PADS != self.sim.foot_pads or (floor != 'hard') != bool(self.sim.terrain)
                or seed != getattr(self.sim, 'floor_seed', 1) or bumps != getattr(self.sim, 'floor_bumps', None)):
            self.sim.floor_bumps = bumps
            self.sim.set_floor(floor, FOOT_PADS, seed)
        elif self.sim.terrain:
            self.sim.terrain.reset()
        if self.sim.terrain:                             # feet grip the sand through their supports (terrain.py)
            for link, _ in self.sim.terrain.feet:
                p.changeDynamics(self.sim.robot, link, lateralFriction=1., physicsClientId=self.c)

    def support_margin(self):
        """Balance: how far the centre of mass (seen from above) is inside the polygon of the feet that carry weight, m
        (negative: outside, the crab tips over). Feet carry weight when they press on the floor, or on the sand."""
        s, c = self.sim, self.c
        n = p.getNumJoints(s.robot, physicsClientId=c)
        states = p.getLinkStates(s.robot, list(range(n)), computeForwardKinematics=1, physicsClientId=c)
        base = p.getBasePositionAndOrientation(s.robot, physicsClientId=c)[0]
        masses = [p.getDynamicsInfo(s.robot, i, physicsClientId=c)[0] for i in range(-1, n)]
        com = (np.array(base[:2]) * masses[0] + sum(np.array(st[0][:2]) * m for st, m in zip(states, masses[1:]))) / sum(masses)
        feet = []
        sand = s.terrain
        for k, (link, local) in enumerate(zip(self.knee_links, self.feet_local or [])):
            if link is None or local is None:
                continue
            if sand:
                idx = next((j for j, (l, _) in enumerate(sand.feet) if l == link), None)
                down = idx is not None and sand.state[idx]['load'] > .05
            else:
                down = bool(p.getContactPoints(bodyA=s.robot, bodyB=s.ground, linkIndexA=link, physicsClientId=c))
            if down:
                ls = states[link]
                feet.append(np.array(p.multiplyTransforms(ls[4], ls[5], local, [0, 0, 0, 1])[0][:2]))
        if len(feet) < 2:
            return -.05
        if len(feet) == 2:
            a, b = feet
            d = b - a
            return -abs(d[0] * (com - a)[1] - d[1] * (com - a)[0]) / max(np.linalg.norm(d), 1e-6)
        pts = np.array(feet)
        centre = pts.mean(0)
        order = np.argsort(np.arctan2(pts[:, 1] - centre[1], pts[:, 0] - centre[0]))
        pts = pts[order]
        margin = 1.
        for i in range(len(pts)):
            a, b = pts[i], pts[(i + 1) % len(pts)]
            d = b - a
            inside = (d[0] * (com - a)[1] - d[1] * (com - a)[0]) / max(np.linalg.norm(d), 1e-6)   # + left of a->b
            margin = min(margin, inside)
        return float(margin)

    def run(self, rows, ratio, cond, cycles=None, seconds=2.6, settle=.5, record=False):
        """Play gait frames from a standstill; returns what happened (and, with record, the motion for a replay)."""
        s, c = self.sim, self.c
        if self.feet_local is None:
            self.find_feet()
        self.evaluations += 1
        self.condition(cond)
        offsets = cond.get('offsets', {})               # a robot whose servos are not all exactly calibrated
        if cond.get('servo_scale'):                     # 20 Dec: slower servos than modelled (they lag behind)
            rows = limit_servo_speed([[v * ratio for v in r] for r in rows], SERVO_LIMIT * cond['servo_scale'])
            ratio = 1
        frames = [{8 + i: v * ratio + offsets.get(8 + i, 0.) for i, v in enumerate(r)} for r in rows]
        hold = arm_hold()
        s.running = False
        s.pose(self.joint_pose({**hold, **frames[0]}))
        p.resetBasePositionAndOrientation(s.robot, [0, 0, .2], [0, 0, 0, 1], physicsClientId=c)
        p.resetBaseVelocity(s.robot, [0, 0, 0], [0, 0, 0], physicsClientId=c)
        s.place_on_ground()
        s.running = True
        dt = 1 / s.physics_hz
        for _ in range(int(settle / dt)):
            s.tick()
        n = len(frames)
        total = cycles * n if cycles else max(int(math.ceil(seconds / FRAME_S)), 3 * n)   # 2 measured step cycles
        warm = n                                         # first cycle is a warm-up, not measured
        energy = tilt_sum = tilt_max = z_sum = z_sq = load_sq = 0.
        load_peak, body_rp, body_path, margins = [], [], [], []
        samples = 0
        start = None
        fell = False
        t = 0.
        trace = []
        origin = p.getBasePositionAndOrientation(s.robot, physicsClientId=c)[0]
        joint_ids = [j['id'] for j in s.joints]
        foot_lo, foot_hi = [9.] * 4, [-9.] * 4
        step_hi, cycle_hi = [9.] * 4, [-9.] * 4         # every step: the lowest of each step cycle's highest point
        slid = pushed = 0.                               # standing feet: how far they slide over the ground vs. push
        dragged = np.zeros((4, 2))                       # each foot: how far it moved (+y / -y of the body) with its
        last_feet = None                                 # point still in the sand
        for k in range(total):
            s.pose(self.joint_pose(frames[k % n]))
            if k >= warm:                                # feet that stand should stay where they are on the ground
                feet_now = self.feet_slide()
                deep = self.foot_heights()
                if last_feet:
                    yaw = p.getEulerFromQuaternion(p.getBasePositionAndOrientation(s.robot, physicsClientId=c)[1])[2]
                    ahead = np.array([-math.sin(yaw), math.cos(yaw)])          # the body's y axis (crab walk)
                    for i, (a, b) in enumerate(zip(last_feet, feet_now)):
                        if a and b and a[2] and b[2]:
                            slid += float(np.linalg.norm(b[0] - a[0]))
                            pushed += float(np.linalg.norm(b[1] - a[1]))
                        if a and b and deep[i] < -.001:
                            along = float((b[0] - a[0]) @ ahead)
                            dragged[i, 0 if along > 0 else 1] += abs(along)
                last_feet = feet_now
            if k >= warm:                                # how high every foot really gets (servo speed included)
                for i, z in enumerate(self.foot_heights()):
                    foot_lo[i], foot_hi[i] = min(foot_lo[i], z), max(foot_hi[i], z)
                    cycle_hi[i] = max(cycle_hi[i], z)
                if (k - warm + 1) % n == 0:              # a full step cycle measured: every foot stepped once
                    step_hi = [min(a, b) for a, b in zip(step_hi, cycle_hi)]
                    cycle_hi = [-9.] * 4
            if k == warm:
                pos, q = p.getBasePositionAndOrientation(s.robot, physicsClientId=c)
                start = (np.array(pos), p.getEulerFromQuaternion(q)[2], t)
            t_end = (k + 1) * FRAME_S
            while t < t_end - 1e-9:
                s.tick()
                t += dt
                if k >= warm:
                    peak = 0.
                    for st in p.getJointStates(s.robot, self.leg_ids, physicsClientId=c):
                        energy += abs(st[1] * st[3]) * dt
                        f = abs(st[3]) / LEG_EFFORT                  # how hard the servo works (1 = all it has)
                        load_sq += f * f / len(self.leg_ids)
                        peak = max(peak, f)
                    load_peak.append(peak)
                    pos, q = p.getBasePositionAndOrientation(s.robot, physicsClientId=c)
                    r, pi, _ = p.getEulerFromQuaternion(q)
                    tilt = math.degrees(math.hypot(r, pi))
                    tilt_sum += tilt * tilt
                    tilt_max = max(tilt_max, tilt)
                    z_sum += pos[2]
                    z_sq += pos[2] * pos[2]
                    samples += 1
                    if tilt > 50 or pos[2] < .035:
                        fell = True
            if k >= warm:                                # body roll and pitch once per frame (what the eye sees as wobble)
                bpos, bq = p.getBasePositionAndOrientation(s.robot, physicsClientId=c)
                rr, pp, yy = p.getEulerFromQuaternion(bq)
                body_rp.append((math.degrees(rr), math.degrees(pp)))
                body_path.append((bpos[0], bpos[1], bpos[2], math.degrees(yy)))
                margins.append(self.support_margin())
            if record:
                pos, q = p.getBasePositionAndOrientation(s.robot, physicsClientId=c)
                trace.append([round(pos[0] - origin[0], 4), round(pos[1] - origin[1], 4), round(pos[2], 4)]
                             + [round(v, 4) for v in q]
                             + [round(math.degrees(st[0]), 1) for st in p.getJointStates(s.robot, joint_ids, physicsClientId=c)])
            if fell:
                break
        pos, q = p.getBasePositionAndOrientation(s.robot, physicsClientId=c)
        yaw = p.getEulerFromQuaternion(q)[2]
        p0, yaw0, t0 = start if start else (np.array(pos), yaw, t)
        T = max(t - t0, 1e-3)
        d = np.array(pos) - p0
        # body-frame displacement at the start of the measurement
        fwd = np.array([-math.sin(yaw0), math.cos(yaw0)])      # body +y (toward the head)
        side = np.array([math.cos(yaw0), math.sin(yaw0)])      # body +x
        dyaw = math.degrees(math.atan2(math.sin(yaw - yaw0), math.cos(yaw - yaw0)))
        v_fwd = float(d[:2] @ fwd / T)
        return {'v_fwd': v_fwd, 'v_side': float(d[:2] @ side / T), 'v': float(np.linalg.norm(d[:2]) / T),
                'yaw_rate': dyaw / T, 'power': energy / T, 'tilt_rms': math.sqrt(tilt_sum / max(samples, 1)),
                'tilt_max': tilt_max, 'fell': fell, 'seconds': T,
                'bob_mm': 1000 * math.sqrt(max(0., z_sq / max(samples, 1) - (z_sum / max(samples, 1)) ** 2)),
                'wobble': (float(np.sqrt((np.diff(np.array(body_rp), axis=0) ** 2).sum(1).mean())) / FRAME_S
                           if len(body_rp) > 2 else 0.),            # body rocking, deg/s (frame to frame)
                'load': math.sqrt(load_sq / max(samples, 1)),
                'load_peak': float(np.percentile(load_peak, 95)) if load_peak else 0.,
                'lift_legs': [round(100 * max(0., hi - lo), 2) for lo, hi in zip(foot_lo, foot_hi)],
                **body_stillness(body_rp, body_path, yaw0),
                # balance (mm): 10 % of the time the centre of mass is closer than this to the edge of the standing feet
                'margin_mm': 1000 * float(np.percentile(margins, 10)) if margins else 0.,
                'margin_min_mm': 1000 * float(min(margins)) if margins else 0.,
                # feet: how high above the floor / sand surface each one gets, and how deep they sink (cm)
                # every foot, every step: how far its point came out above the sand right under it (cm)
                'clear_legs': [round(100 * (st if st < 9. else hi), 2) for st, hi in zip(step_hi, foot_hi)],
                # slip: how far the standing feet slide over the ground for each cm they push the body (0 = they grip,
                # 1 = they slide back as far as they push: the crab steps on the spot)
                'slip': round(slid / pushed, 3) if pushed > 1e-4 else 0.,
                # drag: per step, how far each foot moved on (the way the crab walks) with its point still in the sand:
                # it should come out of the sand first, then step (cm)
                'drag_legs': [round(100 * dragged[i, 0 if v_fwd >= 0 else 1] / max(1., (total - warm) / n), 2)
                              for i in range(4)],
                'sink_cm': round(100 * max(0., -min(foot_lo)), 2),
                **({'trace': trace} if record else {})}


    # ---- one move after another (sandbox sweep), with save / restore so a move can be tried again
    def start_sequence(self, rows, ratio, cond, settle=.5):
        s, c = self.sim, self.c
        self.condition(cond)
        s.running = False
        s.pose(self.joint_pose({**arm_hold(), **{8 + i: v * ratio for i, v in enumerate(rows[0])}}))
        p.resetBasePositionAndOrientation(s.robot, [0, 0, .2], [0, 0, 0, 1], physicsClientId=c)
        p.resetBaseVelocity(s.robot, [0, 0, 0], [0, 0, 0], physicsClientId=c)
        s.place_on_ground()
        s.running = True
        for _ in range(int(settle * s.physics_hz)):
            s.tick()
        self.fell, self.carry = False, 0.
        return self.where()

    def where(self):
        pos, q = p.getBasePositionAndOrientation(self.sim.robot, physicsClientId=self.c)
        return [float(pos[0]), float(pos[1]), math.degrees(p.getEulerFromQuaternion(q)[2])]

    def save(self):
        return p.saveState(physicsClientId=self.c), dict(self.sim.targets), self.fell, self.carry

    def restore(self, state):
        p.restoreState(state[0], physicsClientId=self.c)
        self.sim.targets.update(state[1])
        self.fell, self.carry = state[2], state[3]

    def forget(self, state):
        try:
            p.removeState(state[0], physicsClientId=self.c)
        except Exception:
            pass

    def segment(self, rows, ratio, seconds, trace=None):
        """Play one gait for its time from where the crab is now; returns where it ended (x, y, yaw degrees)."""
        s, c = self.sim, self.c
        frames = [{8 + i: v * ratio for i, v in enumerate(r)} for r in rows]
        dt = 1 / s.physics_hz
        joint_ids = [j['id'] for j in s.joints]
        # like the firmware: transform() into the gait's first frame first (1 degree per 4 ms for the joint that has
        # furthest to go, eased), then one frame per FRAME_S. The time of the transform counts in this move's time.
        start, first = dict(s.targets), self.joint_pose(frames[0])
        far = max((abs(v - start.get(n, v)) for n, v in first.items()), default=0.)
        blend = int(round(min(far * .004, seconds) / FRAME_S))
        poses = [{n: start.get(n, v) + (v - start.get(n, v)) * (1 - math.cos(math.pi * (i + 1) / blend)) / 2
                  for n, v in first.items()} for i in range(blend)]
        poses += [self.joint_pose(frames[k % len(frames)]) for k in range(max(1, int(round(seconds / FRAME_S)) - blend))]
        t, t_end = self.carry, 0.
        for k, pose in enumerate(poses):
            s.pose(pose)
            t_end += FRAME_S
            while t < t_end - 1e-9:
                s.tick()
                t += dt
            pos, q = p.getBasePositionAndOrientation(s.robot, physicsClientId=c)
            r, pi, _ = p.getEulerFromQuaternion(q)
            if math.degrees(math.hypot(r, pi)) > 50 or pos[2] < .035:
                self.fell = True
            if trace is not None:
                trace.append([round(pos[0], 4), round(pos[1], 4), round(pos[2], 4)] + [round(v, 4) for v in q]
                             + [round(math.degrees(st[0]), 1) for st in p.getJointStates(s.robot, joint_ids, physicsClientId=c)])
        self.carry = t - t_end
        return self.where()


STEADY_W = .5        # points per deg/s of body wobble
LOAD_W = 20.         # points per unit of average servo load (1 = every servo at full strength all the time)
LOAD_PEAK_W = 60.    # points per unit of 95th-percentile load above 80 %


WALK_ARM = {'pan': 0, 'elbow': None}    # arm while walking: servo 0 swing and elbow (None = ELBOW_REST, claw up front)


def arm_hold():
    """Arm servos while walking: the claw in its walking position (servo 0 straight, elbow 3 up front, pincer closed)."""
    return {0: WALK_ARM['pan'], 1: 0, 2: 0, 3: ELBOW_REST if WALK_ARM['elbow'] is None else WALK_ARM['elbow']}


# Straight walk (glide): points lost per unit of body motion that is not the glide itself
GLIDE_W = {'rock': 4.,        # per degree of roll / pitch rocking (spread around its average)
           'tilt': 1.,        # per degree of standing tilt above 2 degrees
           'height_mm': 3.,   # per mm of body height change
           'sway_mm': 2.,     # per mm of sideways sway
           'surge_mm': .3,    # per mm off an even speed: the body may glide a little forward and back over the feet
                              # (that keeps it balanced on three legs), but smoothly
           'yaw': 3.,         # per degree of yawing off the line
           'wobble': .05}     # per deg/s of frame-to-frame shaking


def glide_penalty(m):
    w = GLIDE_W
    return (w['rock'] * m.get('rock', 0.) + w['tilt'] * max(0., m.get('tilt_mean', 0.) - 2.)
            + w['height_mm'] * m.get('height_mm', 0.) + w['sway_mm'] * m.get('sway_mm', 0.)
            + w['surge_mm'] * m.get('surge_mm', 0.) + w['yaw'] * m.get('yaw_wobble', 0.) + w['wobble'] * m.get('wobble', 0.))


FREE_CLEAR_CM = 1.5      # free training: every foot at least this far out of the loose sand in its step
FREE_DRAG_CM = 1.        # ... and drags at most this far through the sand per step (the walks in use: about 0.8 - 1.2)
FREE_MIN_CM_S = 1.5      # ... and the crab at least this fast (more counts a little up to FREE_GOOD_CM_S)
FREE_GOOD_CM_S = 3.
FREE_KNEE_MARGIN = 20.   # ... and the front knees (servos 12, 13) at least this many degrees off their end stops


def score_free(task, m, clamps):
    """20 Dec free training (straight walks): only four plain goals, no style rules. Higher is better.
    1 sideways, straight: speed (enough, a little more is nice), no turning, no drifting forward/back
    2 not tipping: the centre of mass well inside the standing feet, a still body (rock), not leaning far
    3 feet out of the loose sand: the WORST leg counts (not the average), no dragging, no slipping
    4 inside the hardware (servo load, clamped feet; knee end stops and the feet-down rule in _evaluate_one)"""
    spec = TASKS[task]
    v = spec['direction'] * m['v_fwd']
    cm_s = 100 * v
    pts = 0.
    # 1 walk: sideways, straight
    pts -= 300 * max(0., FREE_MIN_CM_S - cm_s) / FREE_MIN_CM_S
    pts += 30 * min(cm_s, FREE_GOOD_CM_S) / FREE_GOOD_CM_S
    pts -= 25 * abs(m['yaw_rate'])                       # per deg/s of turning
    pts -= 40 * abs(m['v_side']) / max(abs(v), .01)      # forward/back drift per cm sideways
    # 2 not tipping
    pts -= 1000 * m['fell']
    margin = m.get('margin_mm', MARGIN_MM)
    pts -= 25 * max(0., MARGIN_MM - margin) + 60 * max(0., -margin)
    pts -= 20 * m.get('rock', 0.)                        # per degree of rocking
    pts -= 6 * max(0., m.get('tilt_mean', 0.) - 4.)      # leaning is allowed (it carries the arm), falling over is not
    # 3 feet out of the sand, worst leg
    clear = m.get('clear_legs') or [0.]
    pts -= 250 * max(0., TRAIN.get('free_clear_cm', FREE_CLEAR_CM) - min(clear))
    drag = m.get('drag_legs') or [0.]
    pts -= 60 * max(drag)
    pts -= 400 * sum(max(0., d - FREE_DRAG_CM) for d in drag)   # Milan 21 Dec: no foot may drag more than the walks in use
    pts -= 150 * m.get('slip', 0.)
    # 4 hardware
    pts -= 2 * clamps + LOAD_W * m.get('load', 0.) + LOAD_PEAK_W * max(0., m.get('load_peak', 0.) - .8)
    return pts


def free_hardware_penalty(g, rows, ratio):
    """Free training: front knees at least FREE_KNEE_MARGIN off their end stops (with the robot's servo zeros), and at
    most one foot in the air at any time (three feet down)."""
    a = np.array(rows, float) * ratio
    z = servo_zero()
    pen = 0.
    for col, servo in ((4, 12), (5, 13)):
        margin = 130 - a[:, col].max() - z.get(servo, 0.)
        pen += 20 * max(0., FREE_KNEE_MARGIN - margin)
    offsets = {'LF': 0., 'RF': g['phase_rf'], 'RB': g['phase_rb'], 'LB': g['phase_lb']}
    # share of the cycle with two or more feet up (a short overlap between steps is fine on the robot: walk right)
    two_up = sum(sum(g['duty'] + .005 < ((t / 400 - offsets[leg]) % 1.) < .995 for leg in LEGS) > 1 for t in range(400)) / 400
    pen += 1000 * max(0., two_up - .05)
    return pen


def score(task, m, clamps):
    """Higher is better. Straight walk: a still body gliding at an even speed (at least min_cm_s), straight, for little
    effort. Other gaits: efficient = little energy per metre (or per turn) at a useful speed, straight and steady."""
    spec = TASKS[task]
    mode = spec['mode']
    if mode == 'pace' and TRAIN.get('free'):
        return score_free(task, m, clamps)
    penalty = 1000 * m['fell'] + 2 * clamps
    # servos that work less hold the legs stiffer and do not stall: penalise high load, more so near their limit
    penalty += LOAD_W * m.get('load', 0.) + LOAD_PEAK_W * max(0., m.get('load_peak', 0.) - .8)
    # every foot must really come up lift_cm (measured, so a servo that can't keep up counts), all four the same
    out_of_sand = mode in ('pace', 'spin')              # straight walk and spin: every foot out of the sand by lift_cm
    legs = m.get('clear_legs') if out_of_sand else m.get('lift_legs')
    if legs:
        need = [TRAIN['lift_cm']] * 4
        if mode == 'pace':                               # trailing legs (rear walking right, front walking left): more
            need = [TRAIN['lift_cm'] + (TRAIN.get('trail_cm', 0.) if FRONT[leg] != (spec['direction'] > 0) else 0.)
                    for leg in LEGS]
        penalty += ((100 if out_of_sand else 15) * max(0., max(n - h for n, h in zip(need, legs)))
                    + 4 * (max(legs) - min(legs)))
        if mode == 'pace' and TRAIN.get('min_clear_cm', 0.) > 0 and m.get('clear_legs'):   # hard rule: every leg
            penalty += 2000 * sum(max(0., TRAIN['min_clear_cm'] - h) for h in m['clear_legs'])  # out of the sand
        if mode == 'pace' and TRAIN.get('trail_weight', 1.) > 1:   # the trailing legs' lift counts extra (on the robot
            trailing = [h for leg, h in zip(LEGS, legs) if FRONT[leg] != (spec['direction'] > 0)]  # they drag first)
            short = max(0., TRAIN['lift_cm'] + TRAIN.get('trail_cm', 0.) - min(trailing))
            penalty += 100 * (TRAIN['trail_weight'] - 1) * short
        if mode == 'pace' and TRAIN.get('hind_weight', 1.) > 1:    # the dog's hind legs' lift counts extra (both
            hind = [h for leg, h in zip(LEGS, legs) if not FRONT[leg]]  # directions; on the robot they drag first)
            short = max(0., TRAIN['lift_cm'] - min(hind))
            penalty += 100 * (TRAIN['hind_weight'] - 1) * short
    if mode == 'pace':
        # feet that slip: every 1 % they slide (for what they push) costs `slip` points (the crab steps on the spot)
        penalty += TRAIN.get('slip', 1.) * 100 * m.get('slip', 0.)
        # feet that drag: the foot moves on while its point is still in the sand (worst leg, per step): `drag` x 50 per cm
        penalty += TRAIN.get('drag', 1.) * 50 * max(m.get('drag_legs') or [0.])
        if TRAIN.get('all_drag_weight', 0.) > 0 and m.get('drag_legs'):     # every foot: no sweeping through sand
            penalty += TRAIN['all_drag_weight'] * 1000 * sum(max(0., d - .5) for d in m['drag_legs'])
        if TRAIN.get('trail_drag_weight', 0.) > 0 and m.get('drag_legs'):   # trailing feet: no sweeping through the sand
            penalty += TRAIN['trail_drag_weight'] * 1000 * sum(
                max(0., d - .5) for leg, d in zip(LEGS, m['drag_legs']) if FRONT[leg] != (spec['direction'] > 0))
        penalty += 2 * max(0., m.get('lag', 0.) - 3)     # slow, controlled joints: not flat out at the speed limit
        # balance: the centre of mass stays well inside the standing feet (real servos give and have play, a margin of
        # a few mm is not enough): MARGIN_MM or more, 90 % of the time; below it costs a lot, outside even more
        short = max(0., MARGIN_MM - m.get('margin_mm', MARGIN_MM))
        penalty += TRAIN.get('balance_weight', 1.) * (4 * short + 6 * max(0., -m.get('margin_mm', 0.)))
    v = spec['direction'] * m['v_fwd']
    j_per_m = m['power'] / max(v, .01)
    if mode == 'pace':                                   # glide: only the legs move, the body goes evenly
        shortfall = max(0., spec['target'] - v) / spec['target']
        straight = (abs(m['v_side']) / max(abs(v), .02) * 20 + abs(m['yaw_rate']) * 10) * TRAIN.get('yaw_weight', 1.)
        return -.2 * j_per_m - 150 * shortfall - straight - TRAIN.get('steady', 1.) * glide_penalty(m) - penalty
    penalty += .4 * max(0., m['tilt_rms'] - 5) + .2 * max(0., m['tilt_max'] - 15)
    # elegance: a calm body (little bobbing up and down, little rocking) while the feet step high
    penalty += TRAIN['elegance'] * (2 * m.get('bob_mm', 0.) + .5 * max(0., m['tilt_rms'] - 5))
    penalty += TRAIN.get('steady', 1.) * STEADY_W * m.get('wobble', 0.)
    if mode in ('efficient', 'fast'):
        shortfall = max(0., spec['vmin'] - v) / spec['vmin']
        straight = abs(m['v_side']) / max(abs(v), .02) * 20 + abs(m['yaw_rate']) * .3
        if mode == 'efficient':
            return -j_per_m - 60 * shortfall - straight - penalty
        return 100 * v - .3 * j_per_m - 60 * shortfall - straight - penalty
    if mode == 'curve':
        shortfall = max(0., spec['vmin'] - v) / spec['vmin']
        yaw_error = abs(m['yaw_rate'] - spec['yaw'])
        return -j_per_m - 60 * shortfall - 3 * yaw_error - penalty
    # spin: turn as fast as the target (20 deg/s: calm, with the servo speed limit), for little energy, without
    # wandering off. Not turning costs more than any wobble or effort it saves.
    rate = math.copysign(1, spec['yaw']) * m['yaw_rate']
    if spin_steps():                                     # controlled: the target rate (faster costs too), feet that
        target = max(3., TRAIN.get('spin_deg_s', 20.))   # don't drag, the body balanced over three feet, even turning
        miss = max(0., target - rate) + .5 * max(0., rate - 1.3 * target)
        # turning on the spot always scrapes the feet sideways a little (the legs can't step sideways): drag counts less
        penalty += TRAIN.get('drag', 1.) * 15 * max(m.get('drag_legs') or [0.])
        short = max(0., MARGIN_MM - m.get('margin_mm', MARGIN_MM))
        penalty += 4 * short + 6 * max(0., -m.get('margin_mm', 0.))
        penalty += 2 * max(0., m.get('lag', 0.) - 3)
        return -500 * miss / target - 10 * m['power'] - 300 * m['v'] - penalty   # not turning at all: -500
    shortfall = max(0., abs(spec['yaw']) - rate)
    return -8 * shortfall - 10 * m['power'] - 300 * m['v'] - penalty


def evaluate(lab, task, g, conditions=(0, 1), record=False):
    """Score one gait on the given floors; record keeps the motion on the first floor for the 3D preview.
    A paired gait (wkF / bk) is also played the other way: the score is the worse direction, minus how
    different the two are, so the crab walks the same way to the left and to the right. 'pair' has the other one."""
    pair = pair_of(task)
    one = _evaluate_one(lab, task, g, conditions, record)
    if not pair:
        return one
    other = _evaluate_one(lab, pair, g, conditions, False)
    other.pop('trace', None)
    a, b = one['metrics'], other['metrics']
    va, vb = abs(a['v_fwd']), abs(b['v_fwd'])
    mismatch = 40 * abs(va - vb) / max(TASKS[task]['target'], .02) + .5 * abs(a['yaw_rate'] + b['yaw_rate'])
    one['score'] = min(one['score'], other['score']) - mismatch
    other['score'] = one['score']
    one['pair'] = other
    return one


def _evaluate_one(lab, task, g, conditions=(0, 1), record=False):
    rows, clamps = task_rows(task, g)
    # lag: how far the servo speed limit makes a joint fall behind the planned motion (deg). A big lag means the
    # joints run flat out at the limit: not slow and controlled, and the feet do not get where they should.
    planned, _ = task_rows(task, g, limit=False)
    lag = float(np.abs(np.array(planned, float) - np.array(rows, float)).max())
    rows, ratio = quantise(rows)
    seconds = 6. if TASKS[task]['mode'] == 'pace' else 2.6      # longer: a slow walk must also stay straight
    results = [lab.run(rows, ratio, CONDITIONS[i], seconds=seconds, record=record and k == 0) for k, i in enumerate(conditions)]
    trace = results[0].pop('trace', None)
    # joint speed: the fastest any servo has to turn between two frames (deg/s). Fast, big servo moves draw current
    # spikes that can make the robot's board reset; keep them calm.
    a = np.array(rows, float) * ratio
    speed = float(np.abs(np.diff(np.vstack([a, a[:1]]), axis=0)).max() / FRAME_S)
    for m in results:
        m['joint_speed'] = speed
        m['lag'] = lag
    # smoothness: how suddenly the joints change speed (deg per frame per frame, mean over joints and frames) and how
    # much of the time a joint runs at the servo speed limit
    d1 = np.diff(np.vstack([a, a[:1]]), axis=0)
    jerk = float(np.abs(np.diff(np.vstack([d1, d1[:1]]), axis=0)).mean())
    at_limit = float((np.abs(d1) >= SERVO_LIMIT * FRAME_S - 1).mean())
    for m in results:
        m['jerk'] = round(jerk, 2)
        m['at_limit'] = round(at_limit, 3)
    smooth = TRAIN.get('smooth', 0.) * (20 * jerk + 200 * at_limit)
    scores = [score(task, m, clamps) - .1 * max(0., speed - MAX_JOINT_SPEED) - smooth for m in results]
    if TRAIN.get('free') and TASKS[task]['mode'] == 'pace':
        hw = free_hardware_penalty(g, rows, ratio)
        scores = [s_ - hw for s_ in scores]
    worst = int(np.argmin(scores))
    return {'score': float(min(scores)), 'metrics': results[worst], 'all': results, 'rows': rows, 'ratio': ratio,
            'clamps': clamps, 'trace': trace}


# ============================================================================================ optimiser
class CMAES:
    """Small CMA-ES in the unit cube (Hansen's standard settings)."""

    def __init__(self, mean, sigma=.12, popsize=10, seed=None):
        self.rng = np.random.default_rng(seed)
        self.n = n = len(mean)
        self.mean = np.array(mean, float)
        self.sigma = sigma
        self.lam = popsize
        self.mu = popsize // 2
        w = np.log(self.mu + .5) - np.log(np.arange(1, self.mu + 1))
        self.w = w / w.sum()
        self.mueff = 1 / np.sum(self.w ** 2)
        self.cc = (4 + self.mueff / n) / (n + 4 + 2 * self.mueff / n)
        self.cs = (self.mueff + 2) / (n + self.mueff + 5)
        self.c1 = 2 / ((n + 1.3) ** 2 + self.mueff)
        self.cmu = min(1 - self.c1, 2 * (self.mueff - 2 + 1 / self.mueff) / ((n + 2) ** 2 + self.mueff))
        self.damps = 1 + 2 * max(0, math.sqrt((self.mueff - 1) / (n + 1)) - 1) + self.cs
        self.pc = np.zeros(n)
        self.ps = np.zeros(n)
        self.C = np.eye(n)
        self.chiN = math.sqrt(n) * (1 - 1 / (4 * n) + 1 / (21 * n * n))
        self.gen = 0

    def ask(self):
        D, B = np.linalg.eigh(self.C)
        D = np.sqrt(np.maximum(D, 1e-20))
        self._BD = B * D
        self._B, self._D = B, D
        z = self.rng.standard_normal((self.lam, self.n))
        return np.clip(self.mean + self.sigma * z @ self._BD.T, 0, 1)

    def tell(self, xs, fitness):
        """fitness: higher is better."""
        idx = np.argsort(-np.asarray(fitness))[:self.mu]
        old = self.mean
        sel = np.asarray(xs)[idx]
        self.mean = self.w @ sel
        y = (self.mean - old) / self.sigma
        invsqrt = self._B @ np.diag(1 / self._D) @ self._B.T
        self.ps = (1 - self.cs) * self.ps + math.sqrt(self.cs * (2 - self.cs) * self.mueff) * invsqrt @ y
        self.gen += 1
        hsig = np.linalg.norm(self.ps) / math.sqrt(1 - (1 - self.cs) ** (2 * self.gen)) / self.chiN < 1.4 + 2 / (self.n + 1)
        self.pc = (1 - self.cc) * self.pc + hsig * math.sqrt(self.cc * (2 - self.cc) * self.mueff) * y
        ys = (sel - old) / self.sigma
        self.C = ((1 - self.c1 - self.cmu) * self.C + self.c1 * (np.outer(self.pc, self.pc) + (1 - hsig) * self.cc * (2 - self.cc) * self.C)
                  + self.cmu * (ys.T * self.w) @ ys)
        self.sigma *= math.exp((self.cs / self.damps) * (np.linalg.norm(self.ps) / self.chiN - 1))
        self.sigma = float(min(max(self.sigma, .01), .4))


def free_mask(task):
    """Which numbers a task may change: straight gaits keep both sides stepping the same way."""
    turning = TASKS[task]['mode'] == 'curve' or (TASKS[task]['mode'] == 'spin' and not spin_steps())
    pattern = task_pattern(task)
    glide = TASKS[task]['mode'] == 'pace'
    free = glide and bool(TRAIN.get('free'))             # 20 Dec free training: every leg its own stride, stance, lift
    return np.array([(turning or free or n not in SCALES) and not (pattern and n in pattern)
                     and (free or n not in PER_LEG)
                     and not (glide and n == 'lean' and not TRAIN.get('learn_lean')) and (glide or n != 'trail')
                     and (n != 'tuck' or TRAIN.get('swing') == 'reach')
                     and (n != 'kick' or TRAIN.get('swing') == 'kick') for n in NAMES])


def spin_steps():
    """Training setting spin_style 'steps': spins step one leg at a time around the body."""
    return TRAIN.get('spin_style', 'trot') == 'steps'


def task_pattern(task):
    """Leg timing for a task: the training setting, but spins on the spot always trot (diagonal pairs): turning on the
    spot needs it, and standing still it is stable anyway."""
    if TASKS[task]['mode'] == 'spin' and spin_steps() and TRAIN.get('spin_order') == 'diagonal':
        return PATTERNS['trot']                          # diagonal pairs, with a pause (all four down) between them
    if TASKS[task]['mode'] == 'spin' and spin_steps():
        left = TASKS[task]['yaw'] > 0                    # turning left = counter-clockwise seen from above
        if TRAIN.get('spin_order', 'with') == 'against':
            left = not left
        return PATTERNS['around_ccw' if left else 'around_cw']
    if TASKS[task]['mode'] == 'spin' and PATTERN:
        return PATTERNS['trot']
    return PATTERN


def learn(evaluate_many, task, generations=14, popsize=10, start=None, report=print, on_round=None, seed=None, record=False,
          show=None, show_every=4):
    """Optimise one command. Returns the best result (never worse than the starting gait).

    evaluate_many(task, list_of_params, conditions, record) scores a whole round at once: local_evaluator(Lab()) does
    it one by one, CrabPool does it with several crabs at the same time. on_round(task, round, results, best) is called
    after every round (round 0 = the starting gait)."""
    if isinstance(evaluate_many, Lab):              # older train_crab.py: one crab, best gait shown every few rounds
        evaluate_many = local_evaluator(evaluate_many)
    if show:
        shown_round = on_round

        def on_round(task, gen, results, best):
            if shown_round:
                shown_round(task, gen, results, best)
            if gen and gen % show_every == 0:
                show(task, best, gen)
    g0 = params_of(task, to_unit(dict(params_of(task), **start))) if start else params_of(task)
    mask = free_mask(task)
    x0 = to_unit(g0)
    floors = tuple(range(N_TRAIN))                       # the floors it trains on (the worst one counts)
    best = dict(evaluate_many(task, [g0], floors, record)[0], params=g0, generation=0)
    report(f'{task} ({TASKS[task]["label"]}): start {describe(task, best)}')
    if on_round:
        on_round(task, 0, [best], best)
    es = CMAES(x0[mask], popsize=popsize, seed=seed)
    for gen in range(1, generations + 1):
        xs = es.ask()
        params = []
        for x in xs:
            full = x0.copy()
            full[mask] = x
            params.append(params_of(task, full))
        results = evaluate_many(task, params, floors, record)
        for r, g in zip(results, params):
            r['params'] = g
            if r['score'] > best['score']:
                best = dict(r, generation=gen)
        es.tell(xs, [r['score'] for r in results])
        report(f'  generation {gen:2d}/{generations}: best {describe(task, best)}  (spread {es.sigma:.2f})')
        if on_round:
            on_round(task, gen, results, best)
    # final check on all three floors
    final = evaluate_many(task, [best['params']], tuple(range(len(CONDITIONS))), False)[0]
    best.update(check=final['all'], check_score=final['score'])
    return best


def local_evaluator(lab):
    """Score gaits one after another in this process (one crab)."""
    def evaluate_many(task, params, conditions=(0, 1), record=False):
        return [evaluate(lab, task, g, conditions, record) for g in params]
    return evaluate_many


# ============================================================================================ sandbox sweep
# Sweep a sandbox lane by lane, like mowing a lawn. The crab scuttles the whole length of a lane (crab walk right),
# then changes lane: a 45 degree spin, a short diagonal walk that already goes the way of the next lane (crab walk
# left), a 45 degree spin back so it is parallel to the lanes again, and it walks the next lane back. At the other end
# the same with the other spin directions, so both lane changes (and both spins) are used. The diagonal walk of
# lane / sin 45 moves the crab one lane width toward its front and one lane width back along the lane, so it stays
# inside the sandbox. sweep_steps gives the commands with their times; calibrate_sweep plays the whole sweep in
# physics and corrects the times until every spin is 45 degrees and every lane the right length.
def _gait(results, name):
    e = results['gaits'][name]
    return e['frames'], e['ratio']


def sweep_plan(settings=None):
    """The sweep as moves: (command, kind, amount) with amount in m (walks) or degrees (spins), in order."""
    cfg = dict(SWEEP_DEFAULT, **(settings or sweep_settings()))
    turn = max(10., min(80., float(cfg.get('turn_deg') or 45.)))
    if cfg.get('diagonal_cm'):                          # a set diagonal: the lanes are as far apart as it takes the crab
        diag = cfg['diagonal_cm'] / 100
        lane = diag * math.sin(math.radians(turn))
    else:
        lane = cfg['lane_cm'] / 100
        diag = lane / math.sin(math.radians(turn))
    length = cfg['lane_length_cm'] / 100 if cfg.get('lane_length_cm') else max(.1, cfg['size_m'] - cfg['crab_cm'] / 100)
    lanes = int(cfg.get('lanes') or 0) or max(1, int((cfg['size_m'] - cfg['depth_cm'] / 100) / lane + 1e-6) + 1)
    side = 1 if cfg['front'] == 'right' else -1         # spinning left (+yaw) turns the dog's head left
    moves = [('kwkF', 'lane', length)]
    walking_right = True
    for _ in range(lanes - 1):
        # next lane is walked the other way; the diagonal already walks that way, toward the crab's front
        nxt = 'kbk' if walking_right else 'kwkF'
        first = 'kvtL' if walking_right == (side == 1) else 'kvtR'
        back = 'kvtR' if first == 'kvtL' else 'kvtL'
        moves += [(first, 'spin', turn), (nxt, 'diagonal', diag), (back, 'spin', turn),
                  (nxt, 'lane', max(.05, length - diag * math.cos(math.radians(turn))))]
        walking_right = not walking_right
    return moves, {**cfg, 'lanes': lanes, 'lane_m': lane, 'length_m': length, 'turn_deg': turn, 'diagonal_m': diag}


def sweep_rates(results):
    """Measured speed (m/s) and turn rate (deg/s) of the learned gaits, from the training results."""
    def m(name):
        return (results['gaits'].get(name) or {}).get('metrics') or {}
    v = {'kwkF': m('wkF').get('v_fwd', .1), 'kbk': -m('bk').get('v_fwd', -.1)}
    w = {'kvtL': m('vtL').get('yaw_rate', 25.), 'kvtR': -m('vtR').get('yaw_rate', -25.)}
    return {k: max(.02, x) for k, x in v.items()} | {k: max(5., x) for k, x in w.items()}


def sweep_steps(results, settings=None, gains=None):
    """[{'command', 'seconds', 'what'}] for the sweep at speed 1 (speed dial: the times are divided by its factor)."""
    moves, info = sweep_plan(settings)
    rates = sweep_rates(results)
    gains = gains or {}
    steps = []
    for k, (command, kind, amount) in enumerate(moves):
        seconds = amount / rates[command] * gains.get(k, 1.)
        what = {'lane': f'walk the lane, {100 * amount:.0f} cm', 'diagonal': f'diagonal to the next lane, {100 * amount:.0f} cm',
                'spin': f'turn {amount:.0f} degrees'}[kind]
        steps.append({'command': command, 'seconds': round(seconds, 2), 'what': what, 'kind': kind, 'amount': amount})
    steps.append({'command': 'kbalance', 'seconds': 0., 'what': 'stop', 'kind': 'stop', 'amount': 0})
    return steps, info


def _angle(a):
    return (a + 180) % 360 - 180


def calibrate_sweep(lab, results, settings=None, record=True, cond=None, passes=2):
    """Calibrate the sweep (see _sweep_pass) twice: the second time every diagonal aims a little off its lane by
    half the sideways drift the lane walk after it showed the first time, so each lane is centred on its line."""
    drift, out = {}, None
    for n in range(passes):
        out = _sweep_pass(lab, results, settings, record=record and n == passes - 1, cond=cond, drift=drift)
        drift = out.pop('drift')
    return out


SAND = {'name': 'sand (loose, slippery)', 'friction': .5, 'claw_mass': 1.0}


def replay_sweep(lab, results, steps, cond=SAND):
    """Play calibrated sweep steps unchanged on another floor: how far off does it end up (no corrections)?"""
    moves = [st for st in steps if st['kind'] != 'stop']
    x0, y0, a0 = lab.start_sequence(*_gait(results, 'wkF'), cond)
    marks = [[x0, y0, a0]]
    for st in moves:
        marks.append(lab.segment(*_gait(results, st['command'][1:]), st['seconds']))
    yaw0 = math.radians(a0)
    side = 1 if sweep_settings()['front'] == 'right' else -1
    w = [side * ((m[0] - x0) * math.cos(yaw0) + (m[1] - y0) * math.sin(yaw0)) for m in marks]
    lanes = [round(100 * w[k + 1], 1) for k, st in enumerate(moves) if st['kind'] == 'lane']
    return {'floor': cond['name'], 'lane_positions_cm': lanes, 'heading_error_deg': round(_angle(marks[-1][2] - a0), 1),
            'fell': lab.fell}


def _sweep_pass(lab, results, settings=None, tries=4, record=True, cond=None, drift=None):
    """Play the whole sweep in physics, one move after another, and give every move the time that brings the crab
    where it should be: each lane walked to its end, each diagonal to the next lane, each spin to 45 degrees off the
    lanes and back parallel. Targets are absolute (in the sandbox), so the drift of one move is taken out by the next.
    Returns the steps (commands and times at speed 1), a report and the replay of the sweep."""
    steps, info = sweep_steps(results, settings)
    moves = [st for st in steps if st['kind'] != 'stop']
    cond = cond or CONDITIONS[0]
    lane, length = info['lane_m'], info['length_m']
    rows0 = _gait(results, 'wkF')
    x0, y0, a0 = lab.start_sequence(*rows0, cond)
    yaw0 = math.radians(a0)
    side = 1 if info['front'] == 'right' else -1
    along = np.array([-math.sin(yaw0), math.cos(yaw0)])            # lane direction (dog forward = crab right)
    across = side * np.array([math.cos(yaw0), math.sin(yaw0)])     # toward the next lane (the crab's front)

    def lane_xy(m):
        d = np.array(m[:2]) - (x0, y0)
        return float(d @ along), float(d @ across)

    marks, trace = [[x0, y0, a0]], ([] if record else None)
    heading, lane_no, end = 0., 0, length
    for k, st in enumerate(moves):
        if st['kind'] == 'spin':
            sign = 1 if st['command'] == 'kvtL' else -1
            heading = 0. if heading else sign * info['turn_deg']
        elif st['kind'] == 'diagonal':
            lane_no += 1
        elif k:
            end = 0. if end else length
        rows = _gait(results, st['command'][1:])

        def progress(m):
            """How far this move still has to go (positive) or went too far (negative)."""
            if st['kind'] == 'spin':
                return sign * _angle(a0 + heading - m[2])
            u, w = lane_xy(m)
            if st['kind'] == 'diagonal':
                return lane_no * lane - (drift or {}).get(lane_no, 0.) / 2 - w
            return (end - u) * (1 if end else -1)
        here = marks[-1]
        need = progress(here)
        state = lab.save()
        seconds, best = st['seconds'], None
        after = _gait(results, moves[k + 1]['command'][1:]) if k + 1 < len(moves) else None
        for _ in range(tries):
            lab.restore(state)
            m = lab.segment(*rows, seconds)
            if st['kind'] == 'spin' and after:          # the heading that counts: once the next gait has started
                m = lab.segment(*after, BLEND_S)
            left = progress(m)
            if best is None or abs(left) < abs(best[1]):
                best = (seconds, left)
            done = need - left
            if abs(left) < (1. if st['kind'] == 'spin' else .005) or done <= 1e-4:
                break
            seconds = min(3 * st['seconds'] + 1, max(.1, seconds * need / done))
        lab.restore(state)
        lab.forget(state)
        st['seconds'] = round(best[0], 2)
        marks.append(lab.segment(*rows, st['seconds'], trace))
    xy = [lane_xy(m) for m in marks]
    # sideways drift of each lane walk (key: lane number), from its start to its end
    found = {n: xy[k + 1][1] - xy[k][1] for n, k in enumerate(k for k, st in enumerate(moves) if st['kind'] == 'lane')}
    spins = [round(abs(_angle(marks[k + 1][2] - marks[k][2])), 1) for k, st in enumerate(moves) if st['kind'] == 'spin']
    lanes_w = [round(100 * xy[k + 1][1], 1) for k, st in enumerate(moves) if st['kind'] == 'lane']
    report = {'lanes': info['lanes'], 'seconds': round(sum(st['seconds'] for st in moves), 1), 'fell': lab.fell,
              'spins_deg': spins, 'lane_positions_cm': lanes_w,
              'heading_error_deg': round(_angle(marks[-1][2] - a0), 1),
              'box_cm': [round(100 * min(u for u, _ in xy), 1), round(100 * max(u for u, _ in xy), 1),
                         round(100 * min(w for _, w in xy), 1), round(100 * max(w for _, w in xy), 1)],
              'floor': cond['name']}
    return {'steps': steps, 'info': info, 'report': report, 'trace': trace, 'marks': marks, 'drift': found}


# ============================================================================================ skills for the real robot
NOT_SENT = {'calib', 'zero'}      # these stay firmware commands (calibration)


def skill_packet(entry):
    """A skill of the Studio table as the OpenCat skill array the firmware takes in a K packet (the same layout as in
    InstinctBittleESP_crab.h). Crab Studio sends this to the robot instead of k<name>, so the robot plays exactly the
    crab skill shown in the simulator, whatever skill table its firmware has."""
    import hashlib
    ratio = int(entry.get('ratio', 1))
    roll, pitch = int(entry.get('roll', 0)), int(entry.get('pitch', 0))
    servos = list(entry['servos'])

    def row(frame, wanted):
        values = dict(zip(servos, frame))
        return [int(values.get(s, 0)) for s in wanted]
    frames = entry['frames']
    if entry['type'] == 'gait':
        data = [len(frames), roll, pitch, ratio] + [v for f in frames for v in row(f, range(8, 16))]
    elif entry['type'] == 'posture':
        data = [1, roll, pitch, ratio] + row(frames[0], range(16))
    else:
        timing = entry.get('timing') or [[8, 0]] * len(frames)
        data = [-len(frames), roll, pitch, ratio] + list(entry.get('loop') or [0, 0, 0])
        for f, (speed, hold) in zip(frames, timing):
            data += row(f, range(16)) + [int(speed), int(hold), 0, 0]
    if not all(-128 <= v <= 127 for v in data):
        raise ValueError('skill value outside the signed-byte range')
    signature = hashlib.sha256(bytes(v & 255 for v in data)).hexdigest()[:16]
    out = {'skill': data, 'signature': signature, 'type': entry['type'], 'hz': 50}
    if entry.get('frame_ms'):                          # Crab Studio sets this frame time (',N') before the gait
        out['frame_ms'] = int(entry['frame_ms'])
    return out


def robot_skills(speed=1.):
    """All crab skills ready to send to the robot, by name (wkF, bk, vtL, up, balance, pickup, ...); gaits played at
    the speed dial's speed, exactly as the simulator plays them."""
    import skills
    table = json.loads(SKILLS_JSON.read_text(encoding='utf-8'))['skills']
    return {name: dict(skill_packet(skills.resample(entry, speed)), name=name)
            for name, entry in table.items() if name not in NOT_SENT}


# ============================================================================================ straight-leg calibration
def shift_skill_knees(values, clear_arm=False):
    """An OpenCat skill array written for Petoi's calibration (knee 0 = lower leg at 90 degrees) rewritten for the
    straight-leg calibration: same leg positions, knee servos shifted by KNEE_SHIFT. clear_arm also zeroes servos
    0-2 (the claw arm channels). None if the layout is not recognised."""
    n, ratio = values[0], values[3]
    if n < 0:
        head, width, angles, count = 7, 20, 16, -n
    elif n == 1 and len(values) == 20:
        head, width, angles, count = 4, 16, 16, 1
    elif len(values) == 4 + 8 * n:
        head, width, angles, count = 4, 8, 8, n
    elif len(values) == 4 + 12 * n:
        head, width, angles, count = 4, 12, 12, n
    else:
        return None
    knees = range(angles - 4, angles)
    frames = []
    for f in range(count):
        row = values[head + f * width: head + (f + 1) * width]
        full = [v * ratio for v in row[:angles]]
        for k in knees:
            full[k] += KNEE_SHIFT
        if clear_arm and angles == 16:
            full[0] = full[1] = full[2] = 0
        frames.append((full, row[angles:]))
    new_ratio = 2 if max(abs(v) for full, _ in frames for v in full) > 125 else 1
    out = [values[0], values[1], values[2], new_ratio] + list(values[4:head])
    for full, extra in frames:
        out += [int(round(v / new_ratio)) for v in full] + list(extra)
    return out


def negate_knees(values):
    """The same skill array with the knee servo angles (12-15) negated, or None if the layout is not recognised."""
    v, n = list(values), values[0]
    if n < 0:
        head, width, knees, count = 7, 20, (12, 13, 14, 15), -n
    elif n == 1 and len(v) == 20:
        head, width, knees, count = 4, 16, (12, 13, 14, 15), 1
    elif len(v) == 4 + 8 * n:
        head, width, knees, count = 4, 8, (4, 5, 6, 7), n
    elif len(v) == 4 + 12 * n:
        head, width, knees, count = 4, 12, (8, 9, 10, 11), n
    else:
        return None
    for f in range(count):
        for k in knees:
            v[head + f * width + k] = -v[head + f * width + k]
    return v


def _migrate_knees(claw):
    """Learned gaits from before the straight-leg calibration: rebuild their frames from the learned parameters."""
    path = results_path(claw)
    if not path.is_file():
        return
    data = json.loads(path.read_text(encoding='utf-8'))
    if data.get('knees') == 'straight':
        return
    for task, entry in data.get('gaits', {}).items():
        if task in TASKS and entry.get('params'):
            g = dict(params_of(task), **entry['params'])
            rows, _ = task_rows(task, g)
            entry['frames'], entry['ratio'] = quantise(rows)
    wk = (data.get('gaits', {}).get('wkF') or {}).get('params', {})
    data['up'] = stance_row(dict(params_of('wkF'), **wk))
    data['knees'] = 'straight'
    path.write_text(json.dumps(data, indent=1), encoding='utf-8')


def migrate_knees():
    for claw in (False, True):
        try:
            _migrate_knees(claw)
        except (OSError, ValueError, KeyError) as error:
            print('Could not convert the learned gaits to the straight-leg calibration:', error)


# ============================================================================================ several crabs at once
WORKER_TAG = '@@CRAB@@'


def _plain(value):
    return value.item() if hasattr(value, 'item') else str(value)


def worker_main():
    """One crab in its own physics world: reads gaits to try (one JSON line each) and answers with the scores."""
    import sys
    lab = Lab()
    sys.stdout.write(WORKER_TAG + json.dumps({'ready': True}) + '\n')
    sys.stdout.flush()
    for line in sys.stdin:
        job = json.loads(line)
        if job.get('quit'):
            break
        try:
            if job.get('sweep'):
                r = calibrate_sweep(lab, job['results'], job.get('settings'), record=job.get('record', True))
                r['report']['sand'] = replay_sweep(lab, job['results'], r['steps'])
            else:
                r = evaluate(lab, job['task'], job['params'], tuple(job['conditions']), job['record'])
            r['evaluations'] = lab.evaluations
        except Exception as error:   # report it instead of hanging the trainer
            r = {'error': f'{type(error).__name__}: {error}'}
        r['id'] = job['id']
        sys.stdout.write(WORKER_TAG + json.dumps(r, default=_plain) + '\n')
        sys.stdout.flush()


class CrabPool:
    """Several crabs, each in its own physics world (a separate Python process), trying gaits at the same time."""

    def __init__(self, workers, idle=None, log_dir='.'):
        import subprocess
        import sys
        import threading
        from queue import SimpleQueue
        self.idle = idle                       # called while waiting (the trainer plays the 3D preview there)
        self.inbox = SimpleQueue()
        self.arrived = threading.Event()
        self.log_path = Path(log_dir) / 'crab_workers.log'
        log = open(self.log_path, 'w', encoding='utf-8')
        flags = getattr(subprocess, 'CREATE_NO_WINDOW', 0)
        self.procs = [subprocess.Popen([sys.executable, '-u', str(Path(__file__).resolve()), '--worker'],
                                       cwd=str(APP), stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=log,
                                       text=True, encoding='utf-8', bufsize=1, creationflags=flags)
                      for _ in range(max(1, int(workers)))]
        for i, proc in enumerate(self.procs):
            threading.Thread(target=self._read, args=(i, proc), daemon=True).start()
        self.evaluations = 0
        ready = 0
        while ready < len(self.procs):           # wait until every crab has loaded its world
            i, msg = self._next()
            ready += 1

    def _read(self, i, proc):
        for line in proc.stdout:
            if line.startswith(WORKER_TAG):
                self.inbox.put((i, json.loads(line[len(WORKER_TAG):])))
                self.arrived.set()
        self.inbox.put((i, None))
        self.arrived.set()

    def _next(self):
        while True:
            if not self.inbox.empty():
                i, msg = self.inbox.get()
                if msg is None:
                    tail = self.log_path.read_text(encoding='utf-8', errors='replace')[-1500:] if self.log_path.is_file() else ''
                    raise RuntimeError('A training crab stopped unexpectedly.\n' + tail)
                return i, msg
            self.arrived.clear()
            if self.inbox.empty():
                if self.idle:
                    self.idle()
                else:
                    self.arrived.wait(.05)

    def _send(self, i, job):
        self.procs[i].stdin.write(json.dumps(job, default=_plain) + '\n')
        self.procs[i].stdin.flush()

    def evaluate_many(self, task, params, conditions=(0, 1), record=False):
        jobs = [{'id': k, 'task': task, 'params': g, 'conditions': list(conditions), 'record': bool(record)}
                for k, g in enumerate(params)]
        results = [None] * len(jobs)
        waiting = list(reversed(jobs))
        for i in range(min(len(self.procs), len(jobs))):
            self._send(i, waiting.pop())
        done = 0
        while done < len(jobs):
            i, r = self._next()
            if 'error' in r:
                raise RuntimeError('Training crab error: ' + r['error'])
            results[r.pop('id')] = r
            r.pop('evaluations', None)
            done += 1
            self.evaluations += len(conditions)
            if waiting:
                self._send(i, waiting.pop())
        return results

    def sweep(self, results, settings=None, record=True):
        """Calibrate the sandbox sweep in one of the crabs' worlds (see calibrate_sweep)."""
        self._send(0, {'id': 0, 'sweep': True, 'results': {'gaits': results['gaits']}, 'settings': settings, 'record': record})
        while True:
            i, r = self._next()
            if i == 0:
                break
        if 'error' in r:
            raise RuntimeError('Training crab error: ' + r['error'])
        r.pop('id', None)
        r.pop('evaluations', None)
        return r

    def close(self):
        for proc in self.procs:
            try:
                proc.stdin.write(json.dumps({'quit': True}) + '\n')
                proc.stdin.close()
            except OSError:
                pass
        for proc in self.procs:
            try:
                proc.kill()
            except OSError:
                pass


def describe(task, r):
    m = r['metrics']
    mode = TASKS[task]['mode']
    if mode == 'spin':
        return (f'score {r["score"]:7.1f} | turns {m["yaw_rate"]:5.0f} deg/s, {m["power"]:.2f} W, drifts {100 * m["v"]:.1f} cm/s, '
                f'wobble {m.get("wobble", 0):.0f} deg/s, servo load {100 * m.get("load", 0):.0f}%')
    v = TASKS[task]['direction'] * m['v_fwd']
    if mode == 'pace':
        return (f'score {r["score"]:7.1f} | {100 * v:4.1f} cm/s, body: rocks {m.get("rock", 0):.1f} deg, '
                f'up-down {m.get("height_mm", 0):.1f} mm, sway {m.get("sway_mm", 0):.1f} mm, surge {m.get("surge_mm", 0):.1f} mm, '
                f'yaw {m.get("yaw_wobble", 0):.1f} deg, tilt {m.get("tilt_mean", 0):.1f} deg | balance {m.get("margin_mm", 0):.0f} mm, '
                f'sinks {m.get("sink_cm", 0):.1f} cm, slips {100 * m.get("slip", 0):.0f}%, '
                f'drags {max(m.get("drag_legs") or [0.]):.1f} cm, feet up '
                + (f'{min(m["clear_legs"]):.1f}-{max(m["clear_legs"]):.1f} cm' if m.get('clear_legs') else '-')
                + f', servo load {100 * m.get("load", 0):.0f}%, lag {m.get("lag", 0):.0f} deg' + (' FELL' if m['fell'] else ''))
    extra = f', turns {m["yaw_rate"]:4.0f} deg/s' if mode == 'curve' else f', bobs {m.get("bob_mm", 0):.1f} mm' + (f', feet up {min(m["lift_legs"]):.1f}-{max(m["lift_legs"]):.1f} cm' if m.get('lift_legs') else '')
    return (f'score {r["score"]:7.1f} | {100 * v:4.1f} cm/s, {m["power"]:.2f} W, '
            f'{m["power"] / max(v, .01):5.1f} J/m{extra}, tilt {m["tilt_rms"]:.0f} deg, wobble {m.get("wobble", 0):.0f} deg/s, '
            f'servo load {100 * m.get("load", 0):.0f}%' + (' FELL' if m['fell'] else ''))


# ============================================================================================ pick up trash
# Crab arm v6 (Crab parts/arm_v6.py): servo 0 swings the arm (in Bittle's neck), servo 3 is the elbow (slot 3: Petoi's
# firmware lets it turn -120..120), servo 2 the moving finger (0 closed, -40 open). The elbow sits at the crab's
# front-right corner, its shaft turned 20 degrees from the middle plane. Like a fiddler crab's big claw: walking, the
# claw is held up in front of that corner, pointing forward and away from the body (in every stance: kup, kbalance,
# the dance). Elbow 0 = forearm 60 degrees up; - brings the claw down in front, + up over the top toward the back.
# kpickup: the butt lies straight in front of the crab (where the camera looks). The crab stands tall, swings the arm
# 20 degrees toward the middle and puts the open claw down in front of its middle, lowers its body (front legs most)
# until the jaws are around the butt, closes, stands tall, brings the claw up over the top and opens it above the
# shell behind the eyes, then goes back to holding the claw up in front.
# Checked against the 3D parts (dev-tools/check_pickup.py), all along the movement.
ELBOW_REST = 16             # claw held up in front of the front-right corner (walking position)
ELBOW_PICK = -112           # claw down in front of the crab
ELBOW_DROP = 108            # claw over the top, above the shell behind the eyes
PAN_WORK = 20               # arm swing toward the middle for picking up and dropping
PICKUP_TALL = .105          # m, hip to floor with the legs stretched
PICKUP_GRAB = (.073, .090)  # m, hip to floor while grabbing: crab's front legs (LF, LB), back legs (RF, RB)
ARM_LIMIT = {0: (-120, 120), 1: (-85, 85), 2: (-120, 120), 3: (-120, 120)}   # Petoi angleLimit (BITTLE), servos 0-3
PICKUP = [  # stance, arm swing (0), elbow (3), pincer (2), speed, hold (x 50 ms), what happens
    ('up', 0, ELBOW_REST, 0, 8, 0, 'stand, claw held up in front'),
    ('tall', 0, ELBOW_REST, 0, 6, 2, 'stretch the legs: stand tall'),
    ('tall', PAN_WORK, ELBOW_PICK, -40, 3, 4, 'swing to the middle, claw down in front of the crab, open (the camera sees it)'),
    ('grab', PAN_WORK, ELBOW_PICK, -40, 2, 6, 'lower the body: open jaws around the butt'),
    ('grab', PAN_WORK, ELBOW_PICK, 0, 6, 6, 'close: grab the trash'),
    ('tall', PAN_WORK, ELBOW_PICK, 0, 3, 2, 'stand tall: lift the trash'),
    ('up', PAN_WORK, ELBOW_DROP, 0, 3, 2, 'claw up over the top, above the shell behind the eyes'),
    ('up', PAN_WORK, ELBOW_DROP, -40, 8, 10, 'open: the trash drops on the shell'),
    ('up', PAN_WORK, ELBOW_DROP, 0, 8, 4, 'close'),
    ('up', 0, ELBOW_REST, 0, 4, 0, 'claw back up in front (walking position)'),
]


def arm_rest(row):
    """A stance row with the claw in its walking position (servo 0 straight, claw held up in front, pincer closed)."""
    row = list(row)
    row[0], row[1], row[2], row[3] = 0, 0, 0, ELBOW_REST
    return row


def legs_row(walk, front_h, back_h):
    """Stance with the crab's front legs (LF, LB) and back legs (RF, RB) at their own heights, feet where they walk."""
    row = [0] * 16
    for i, leg in enumerate(LEGS):
        y = walk['reach'] if FRONT[leg] else -walk['reach']
        s, k, _ = ik(y, -(front_h if LEFT[leg] else back_h), FRONT[leg])
        (lo, hi), (klo, khi) = leg_limits(leg)
        row[8 + i] = round(min(hi, max(lo, s)))
        row[12 + i] = round(min(khi, max(klo, k)))
    return row


def pickup_rows(results=None):
    """kpickup frames (16 servo angles each, full degrees) and their [speed, hold] timing."""
    results = results or load_results()
    walk = dict(params_of('wkF'), **((results.get('gaits') or {}).get('wkF') or {}).get('params', {}))
    stances = {'up': results.get('up') or stance_row(walk), 'tall': legs_row(walk, PICKUP_TALL, PICKUP_TALL),
               'grab': legs_row(walk, *PICKUP_GRAB)}
    rows, timing = [], []
    for stance, swing_, elbow, pincer, speed, hold, _ in PICKUP:
        row = list(stances[stance])
        row[0], row[1], row[2], row[3] = swing_, 0, pincer, elbow
        for servo, (lo, hi) in ARM_LIMIT.items():
            if not lo <= row[servo] <= hi:
                raise ValueError(f'kpickup: servo {servo} at {row[servo]} is outside Petoi\'s limit {lo}..{hi}')
        rows.append(row)
        timing.append([speed, hold])
    return rows, timing


def pickup_skill(results=None):
    """kpickup as an OpenCat behaviour (Studio skill table format)."""
    rows, timing = pickup_rows(results)
    ratio = 2 if max(abs(v) for r in rows for v in r) > 125 else 1
    return {'servos': list(range(16)), 'frames': [[int(round(v / ratio)) for v in r] for r in rows], 'ratio': ratio,
            'type': 'behavior', 'loop': [0, 0, 0], 'timing': timing, 'roll': 0, 'pitch': 0}


# kdance: dance stance and a bouncy side to side sway. Crab orientation: the crab's front is the dog's left side (LF, LB),
# its back the dog's right side (RF, RB). The back legs (RF, RB) open wide, one foot forward and one back, and stand
# lower, so the back of the crab sits low; the front legs (LF, LB) stay at walking height. Then the body sways along
# the crab's side to side (the dog's front / back) and bounces down twice per sway. Loops, then back to the stance.
DANCE = {
    'front_height': .098,   # m, hip to floor at the crab's front legs (LF, LB; walking stance about .09)
    'back_height': .066,    # m, at the crab's back legs (RF, RB): lower, so the back of the crab sits low
    'spread': .040,         # m, the back legs open this much wider: RF foot further forward, RB foot further back
    'sway': .015,           # m, body moves this far to each side
    'bounce': .016,         # m, body dips this much in the middle of every sway
    'beat_s': .30,          # s per move: middle (low) -> side (high) -> middle (low) -> other side (high)
    'repeats': 6,           # sways before it stands up again
}
# These sizes are the largest that stay inside Petoi's joint limits (the RF knee can bend at most 80 degrees with the
# flipped knee servos): anything bigger the firmware would clip, and the robot would not do what the 3D view shows.
# Four key poses per sway; Petoi's firmware eases into every frame of a behaviour (slow - fast - slow), so the body
# slows down at each side and at the bottom of each dip: a bounce. The simulator plays it the same way.
DANCE_KEYS = [(0., 1.), (1., 0.), (0., 1.), (-1., 0.)]     # (sway, dip) as a share of DANCE sway / bounce


def dance_rows(results=None):
    """kdance frames (16 servo angles each) and their [speed, hold] timing; loop = frames 1..4."""
    results = results or load_results()
    walk = dict(params_of('wkF'), **((results.get('gaits') or {}).get('wkF') or {}).get('params', {}))
    d = DANCE

    def pose(sway, dip):
        row = [0] * 16
        for i, leg in enumerate(LEGS):
            y = walk['reach'] if FRONT[leg] else -walk['reach']
            if LEFT[leg]:                                       # crab's front legs
                h = d['front_height']
            else:                                               # crab's back legs: wide open and low
                h = d['back_height']
                y += d['spread'] if FRONT[leg] else -d['spread']
            s, k, _ = ik(y - sway, -(h - dip), FRONT[leg])        # feet stay put: the body moves
            (lo, hi), (klo, khi) = leg_limits(leg)
            row[8 + i] = round(min(hi, max(lo, s)))
            row[12 + i] = round(min(khi, max(klo, k)))
        return row
    rows = [pose(0., 0.)]                                       # into the dance stance
    rows += [pose(d['sway'] * a, d['bounce'] * b) for a, b in DANCE_KEYS]
    rows.append(results.get('up') or stance_row(walk))          # stand up again
    rows = [arm_rest(r) for r in rows]                          # claw held up in front
    import skills
    timing, previous = [], rows[-1]                             # it starts from the crab stance
    for k, row in enumerate(rows):
        delta = max(abs(a - b) for a, b in zip(row, previous)) or 1
        seconds = .8 if k in (0, len(rows) - 1) else d['beat_s']
        # firmware transform(): (round(delta / (speed / 8)) + 1) steps of 8 ms
        steps = max(1, seconds / skills.STEP_S - 1)
        timing.append([max(1, min(125, round(8 * delta / steps))), 0])
        previous = row
    return rows, timing


def dance_skill(results=None):
    """kdance as an OpenCat behaviour (Studio skill table format): frames 1..n loop DANCE['repeats'] times."""
    rows, timing = dance_rows(results)
    ratio = 2 if max(abs(v) for r in rows for v in r) > 125 else 1
    n = len(DANCE_KEYS)
    return {'servos': list(range(16)), 'frames': [[int(round(v / ratio)) for v in r] for r in rows], 'ratio': ratio,
            'type': 'behavior', 'loop': [1, n, DANCE['repeats']], 'timing': timing, 'roll': 0, 'pitch': 0}


def behavior_motion(name, skill, mapping):
    """An OpenCat behaviour as a Studio function, timed like the firmware plays it."""
    import skills
    smap = skills._servo_map(mapping)
    frames, t, previous = [], 0., None
    for row, (speed, hold) in zip(skill['frames'], skill['timing']):
        angles = dict(zip(skill['servos'], row))
        if previous is not None:
            delta = max(abs(a - previous[s]) for s, a in angles.items()) * skill['ratio']
            t += skills.behavior_seconds(delta, speed)
        pose = skills._pose(angles, smap, skill['ratio'])
        frames.append({'time': round(t, 3), 'pose': pose, 'easing': 'linear'})
        if hold:
            t += hold * .05
            frames.append({'time': round(t, 3), 'pose': dict(pose), 'easing': 'linear'})
        previous = angles
    return {'name': name, 'motion_type': 'behavior', 'hz': 50, 'speed': 1, 'direction': 'forward', 'frames': frames}


# ============================================================================================ results
def load_results(claw=None):
    path = results_path(CLAW if claw is None else claw)
    if path.is_file():
        return json.loads(path.read_text(encoding='utf-8'))
    return {'gaits': {}}


def save_results(results, claw=None):
    path = results_path(CLAW if claw is None else claw)
    path.parent.mkdir(parents=True, exist_ok=True)
    results['claw'] = CLAW if claw is None else bool(claw)
    results['knees'] = 'straight'
    path.write_text(json.dumps(results, indent=1), encoding='utf-8')


def result_entry(task, best):
    return {'label': TASKS[task]['label'], 'params': best['params'], 'frames': best['rows'], 'ratio': best['ratio'],
            'score': best['score'], 'metrics': best['metrics'], 'check': best.get('check'), 'rules': RULES,
            'learned': time.strftime('%Y-%m-%d %H:%M')}


def seed_results():
    """Results file with the hand-made starting gaits (used before any learning)."""
    out = {'gaits': {}, 'up': None}
    for task in ORDER:
        g = params_of(task)
        rows, _ = task_rows(task, g)
        rows, ratio = quantise(rows)
        out['gaits'][task] = {'label': TASKS[task]['label'], 'params': g, 'frames': rows, 'ratio': ratio, 'learned': None}
    out['up'] = stance_row(params_of('wkF'))
    return out


# ---- skill table for the Studio (petoi_skills.json) --------------------------------------------------------
def write_skill_table(results):
    data = json.loads(SKILLS_JSON.read_text(encoding='utf-8'))
    skills = data['skills']
    up = arm_rest(results.get('up') or stance_row(params_of('wkF')))
    ratio = 2 if max(abs(v) for v in up) > 125 else 1
    posture = {'servos': list(range(16)), 'frames': [[int(round(v / ratio)) for v in up]], 'ratio': ratio,
               'type': 'posture', 'loop': None, 'roll': 0, 'pitch': 0}
    skills['up'] = dict(posture)
    skills['balance'] = dict(posture)
    for task, entry in results['gaits'].items():
        skills[task] = {'servos': list(range(8, 16)), 'frames': entry['frames'], 'ratio': entry['ratio'],
                        'type': 'gait', 'loop': None, 'roll': 0, 'pitch': 0}
        if entry.get('frame_ms'):                      # v2 walks played slower (needs the crab firmware's ',N')
            skills[task]['frame_ms'] = int(entry['frame_ms'])
    if 'bk' in results['gaits']:
        skills['bkF'] = dict(skills['bk'])
    skills['pickup'] = pickup_skill(results)
    skills['dance'] = dance_skill(results)
    if data.get('knees') != 'straight':                # older table: Petoi calibration (knee 0 = lower leg at 90 degrees)
        for name in ('rest',):
            entry = skills.get(name)
            if entry and entry['type'] == 'posture' and entry['servos'] == list(range(16)):
                out = shift_skill_knees([1, 0, 0, entry['ratio']] + entry['frames'][0], clear_arm=True)
                entry['frames'], entry['ratio'] = [out[4:]], out[3]
        data['knees'] = 'straight'
    data['claw'] = bool(results.get('claw', CLAW))
    SKILLS_JSON.write_text(json.dumps(data, separators=(',', ':')), encoding='utf-8')


# ---- firmware (OpenCat instinct file) ---------------------------------------------------------------------
FIRMWARE_NOTE = {
    'wkF': 'crab walk right (toward the head side)', 'bk': 'crab walk left (toward the tail side)',
    'bkF': 'same as bk', 'wkL': 'walk right, turning left', 'wkR': 'walk right, turning right',
    'bkL': 'walk left, turning left', 'bkR': 'walk left, turning right', 'vtL': 'spin left on the spot',
    'vtR': 'spin right on the spot',
}


def firmware_text(results, template=None):
    """InstinctBittleESP_crab.h: the dog skill file with the crab stance and the learned crab gaits."""
    import re
    text = (template or FIRMWARE / 'InstinctBittleESP.h').read_text(encoding='utf-8')
    gaits = dict(results['gaits'])
    if 'bk' in gaits:
        gaits['bkF'] = gaits['bk']

    def block(name, header, rows, note):
        body = '\n'.join('  ' + ', '.join(f'{v:4d}' for v in r) + ',' for r in rows)
        return f'// CRAB: {note}\nconst int8_t {name}[] PROGMEM = {{ \n{header},\n{body}\n}};'

    new = {}
    for name, e in gaits.items():
        when = e.get('learned') or 'hand-made start gait'
        new[name] = block(name, f'{len(e["frames"])}, 0, 0, {e["ratio"]}', e['frames'],
                          f'{FIRMWARE_NOTE.get(name, name)}. Learned in Crab Studio: {when}. Angle ratio {e["ratio"]}.')
    up = arm_rest(results.get('up') or stance_row(params_of('wkF')))
    ratio = 2 if max(abs(v) for v in up) > 125 else 1
    up_q = [int(round(v / ratio)) for v in up]
    for name in ('balance', 'up', 'rest'):             # rest too: the crab stance at power-on and on 'd'
        new[name] = (f'// CRAB: crab stance. Angle ratio {ratio}.\nconst int8_t {name}[] PROGMEM = {{ \n1, 0, 0, {ratio},\n  '
                     + ', '.join(f'{v:3d}' for v in up_q) + ',};')
    pick = pickup_skill(results)
    lines = '\n'.join('  ' + ', '.join(f'{v:4d}' for v in r) + f',\t{sp:2d}, {hold:2d}, 0, 0,'
                      for r, (sp, hold) in zip(pick['frames'], pick['timing']))
    new['pickup'] = (f'// CRAB: kpickup, pick up trash in front of the crab, bring the claw over the top, open it above the\n'
                     f'// shell. Servo 0 swings the arm, 3 is the elbow (+ up and back), 2 the pincer (0 closed, -40 open). '
                     f'Angle ratio {pick["ratio"]}.\nconst int8_t pickup[] PROGMEM = {{ \n'
                     f'-{len(pick["frames"])}, 0, 0, {pick["ratio"]},\n 0, 0, 0,\n{lines}\n}};')
    dance = dance_skill(results)
    lines = '\n'.join('  ' + ', '.join(f'{v:4d}' for v in r) + f',\t{sp:2d}, {hold:2d}, 0, 0,'
                      for r, (sp, hold) in zip(dance['frames'], dance['timing']))
    first, last, repeats = dance['loop']
    new['dance'] = (f'// CRAB: kdance: hind legs wide open (the back sits low), then a bouncy side to side sway, '
                    f'{repeats} times. Angle ratio {dance["ratio"]}.\nconst int8_t dance[] PROGMEM = {{ \n'
                    f'-{len(dance["frames"])}, 0, 0, {dance["ratio"]},\n {first}, {last}, {repeats},\n{lines}\n}};')
    keep = set(new) | {'calib', 'zero'}                 # calib/zero stay all zeros: legs straight down

    def shifted(m):
        name = m.group(1)
        if name in keep:
            return m.group(0)
        values = [int(v) for v in re.findall(r'-?\d+', re.sub(r'//[^\n]*', '', m.group(2)))]
        out = shift_skill_knees(values, clear_arm=(name == 'rest'))
        if out is None:
            return m.group(0)
        return f'const int8_t {name}[] PROGMEM = {{ \n' + ', '.join(str(v) for v in out) + ',\n};'
    text = re.sub(r'const int8_t (\w+)\[\] PROGMEM = \{(.*?)\};', shifted, text, flags=re.S)
    added = []
    for name, b in new.items():
        pattern = re.compile(r'const int8_t ' + re.escape(name) + r'\[\] PROGMEM = \{.*?\};', re.S)
        text, count = pattern.subn(lambda m: b, text, count=1)
        if not count:                                    # a skill the dog does not have (wkR, bkR, vtR)
            anchor = text.index('const char* skillNameWithType')
            anchor = text.rfind('\n', 0, anchor)
            text = text[:anchor] + '\n' + b + '\n' + text[anchor:]
            added.append(name)
    if added:
        text = re.sub(r'(const char\* skillNameWithType\[\]=\{)', lambda m: m.group(1) + ''.join(f'"{n}I",' for n in added), text)
        text = re.sub(r'(const int8_t\* progmemPointer\[\] = \{)(?!zero, \})', lambda m: m.group(1) + ''.join(f'{n}, ' for n in added), text)
        count = len(re.search(r'const char\* skillNameWithType\[\]=\{(.*?)\};', text, re.S).group(1).split('","'))
        text = re.sub(r'//number of skills: \d+', f'//number of skills: {count}', text, count=1)
    if knees_reversed():                               # knee servos mounted flipped: negate every knee angle
        def negated(m):
            values = [int(v) for v in re.findall(r'-?\d+', re.sub(r'//[^\n]*', '', m.group(2)))]
            out = negate_knees(values)
            if out is None:
                return m.group(0)
            return f'const int8_t {m.group(1)}[] PROGMEM = {{ \n' + ', '.join(str(v) for v in out) + ',\n};'
        text = re.sub(r'const int8_t (\w+)\[\] PROGMEM = \{(.*?)\};', negated, text, flags=re.S)
        text = '// CRAB: knee servos mounted flipped: all knee angles (servos 12-15) negated for the robot.\n' + text
    header = ('// =====================================================================================\n'
              '// Bittle X CRAB instincts, written by Crab Studio (crab/app/crab_lab.py). Selected by #define CRAB.\n'
              '// The dog skill file with the crab stance (up, balance) and the crab gaits learned in the simulator:\n'
              '// ' + ', '.join(sorted(gaits)) + ', the claw behaviour pickup (kpickup) and the dance (kdance).\n'
              '// Gaits: 8 values per frame, shoulders LF RF RB LB (servo 8-11), knees LF RF RB LB (servo 12-15).\n'
              '// Angle ratio 2: every stored value is half the real angle.\n'
              '// =====================================================================================\n')
    return header + text


def write_firmware(results, claw=None):
    """Write the instinct file to crab/firmware and, when found, into the OpenCat source folder (old one kept as .bak).
    A copy for this claw setting stays in crab/firmware (InstinctBittleESP_crab_claw.h / _noclaw.h)."""
    claw = CLAW if claw is None else bool(claw)
    text = (f'// Crab Studio: crab gaits for the crab with {claw_word(claw).upper()} '
            f'(switch: Robot control -> Move -> Claw)\n') + firmware_text(results)
    written = []
    target = FIRMWARE / 'InstinctBittleESP_crab.h'
    target.write_text(text, encoding='utf-8')
    written.append(target)
    (FIRMWARE / ('InstinctBittleESP_crab_claw.h' if claw else 'InstinctBittleESP_crab_noclaw.h')).write_text(text, encoding='utf-8')
    srcs = []
    for base in (CRAB.parent, CRAB.parent / 'Firmware'):   # next to the crab folder, or in the repo's Firmware folder
        opencat = base / 'OpenCatEsp32-Quadruped-Robot-main' / 'OpenCatEsp32-Quadruped-Robot-main'
        srcs += [opencat / 'src', opencat / 'OpenCatEsp32' / 'src']
    for src in srcs:
        if src.is_dir():
            dest = src / 'InstinctBittleESP_crab.h'
            if dest.is_file():
                dest.with_suffix('.h.bak').write_text(dest.read_text(encoding='utf-8'), encoding='utf-8')
            dest.write_text(text, encoding='utf-8')
            written.append(dest)
    return written


# ---- Studio functions (My skills) -------------------------------------------------------------------------
def gait_motion(name, entry, mapping):
    """A learned gait as a Studio function (motion_type gait), one keyframe per firmware frame."""
    servo_map = {}
    for joint, m in mapping.items():
        if isinstance(m.get('servo'), int):
            servo_map[m['servo']] = (joint, m.get('sign', 1), float(m.get('offset', 0)))
    frames = []
    frame_s = entry.get('frame_ms', FRAME_S * 1000) / 1000   # v2 walks may be played slower (48 ms a frame)
    for k, row in enumerate(entry['frames']):
        pose = {}
        for i, v in enumerate(row):
            joint, sign, offset = servo_map[8 + i]
            pose[joint] = (v * entry['ratio'] - offset) / sign
        frames.append({'time': round(k * frame_s, 4), 'pose': pose, 'easing': 'linear'})
    n = len(frames)
    frames.append({'time': round(n * frame_s, 4), 'pose': dict(frames[0]['pose']), 'easing': 'linear'})
    return {'name': name, 'motion_type': 'gait', 'hz': 50, 'speed': 1, 'direction': 'forward', 'frames': frames}


def notify_studio(port=8775):
    """Ask the running Crab Studio to load the new results (skill table and My skills)."""
    import urllib.request
    try:
        req = urllib.request.Request(f'http://127.0.0.1:{port}/api/crab/reload', data=b'{}', method='POST',
                                     headers={'Content-Type': 'application/json'})
        with urllib.request.urlopen(req, timeout=10) as r:
            return json.loads(r.read().decode())
    except Exception as error:   # the Studio may not be running when this is used from a terminal
        return {'error': str(error)}


migrate_knees()


if __name__ == '__main__':
    import sys
    if '--worker' in sys.argv:
        worker_main()
