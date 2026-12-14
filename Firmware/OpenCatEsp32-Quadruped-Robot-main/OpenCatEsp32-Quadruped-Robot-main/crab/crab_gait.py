"""Generate src/InstinctBittleESP_crab.h: Bittle X with crab legs and a crab walk.

    python crab_gait.py

Reads ../src/InstinctBittleESP.h (the normal dog skills) and writes ../src/InstinctBittleESP_crab.h with
the standing posture (up, balance) and the walking gaits (wkF, wkL, trF, trL, bk, bkF, bkL) replaced.
Every other skill stays the original dog skill. The firmware uses this file when OpenCatEsp32.ino has
#define CRAB.

Crab stance ("< >" legs): the front thighs point toward the head, the rear thighs toward the tail, and the
shins stand vertical, so the knees are the outermost points like the sketch. The robot still walks along
its own length (dog forward = the crab scuttles sideways), so the gait is a trot whose foot paths are
solved with inverse kinematics for this stance.

Angle convention (OpenCat): phi is measured from straight down, positive toward the tail.
thigh phi = shoulder angle, shin phi = shoulder + knee - 90.  Servo order in a gait frame:
shoulders LF RF RB LB (servos 8-11), knees LF RF RB LB (servos 12-15).

Tested in PyBullet with Bittle Studio's Bittle model (knee limits widened to the firmware's -80..200),
with and without the crab claw arm: wkF about 9-11 cm/s, body pitch within -12..+3 degrees, roll within +-5.
"""
import math
import re
from pathlib import Path

# ---- tune here ------------------------------------------------------------------------------------
HEIGHT = 0.095   # m, hip to ground in the crab stance (higher = straighter legs)
REACH = 0.026    # m, how far each foot sits outward of its hip (front feet toward the head, rear toward the tail)
LIFT = 0.014     # m, foot lift during a step
TURN = 1.2       # turning gaits: stride of the inner side = 1 - TURN (negative = steps backward)
GAITS = {        # name: (frames per cycle, stride in m, direction +1 toward the head / -1 toward the tail, turn, lift)
    'wkF': (20, 0.036, +1, 0, LIFT),
    'wkL': (20, 0.036, +1, TURN, LIFT),
    'trF': (18, 0.036, +1, 0, LIFT),
    'trL': (18, 0.036, +1, TURN, LIFT),
    'bk':  (20, 0.036, -1, 0, LIFT),
    'bkF': (20, 0.036, -1, 0, LIFT),
    'bkL': (20, 0.036, -1, TURN, 0.012),
}
# Frame counts were chosen so the walk stays stable with and without the claw arm (+-30 % arm weight) in the sim.
# ----------------------------------------------------------------------------------------------------

L1, L2 = 0.0492, 0.057                 # thigh and shin length (Bittle X), m
LEGS = ['LF', 'RF', 'RB', 'LB']        # OpenCat leg order
FRONT = {'LF': True, 'RF': True, 'RB': False, 'LB': False}
TROT = {'LF': 0.0, 'RB': 0.0, 'RF': 0.5, 'LB': 0.5}   # diagonal pairs move together
DUTY = 0.5
HERE = Path(__file__).resolve().parent
SOURCE = HERE.parent / 'src' / 'InstinctBittleESP.h'
TARGET = HERE.parent / 'src' / 'InstinctBittleESP_crab.h'


def ik(y, z, knee_forward):
    """Foot position relative to the hip (y toward the head, z up) -> (shoulder, knee) in degrees."""
    d = min(math.hypot(y, z), L1 + L2 - 1e-6)
    alpha = math.atan2(-y, -z)
    beta = math.acos((L1 ** 2 + d ** 2 - L2 ** 2) / (2 * L1 * d))
    thigh = alpha - beta if knee_forward else alpha + beta
    knee_y, knee_z = -L1 * math.sin(thigh), -L1 * math.cos(thigh)
    shin = math.atan2(-(y - knee_y), -(z - knee_z))
    shoulder = math.degrees(thigh)
    return shoulder, math.degrees(shin) - shoulder + 90


def neutral(leg):
    return (REACH if FRONT[leg] else -REACH), -HEIGHT


def stance_row():
    row = [0] * 16
    for i, leg in enumerate(LEGS):
        s, k = ik(*neutral(leg), FRONT[leg])
        row[8 + i], row[12 + i] = round(s), round(k)
    return row


def gait_rows(frames, stride, direction, turn, lift=LIFT):
    rows = []
    for f in range(frames):
        row = [0] * 8
        for i, leg in enumerate(LEGS):
            scale = 1.0
            if turn:
                scale = (1 - turn) if leg[0] == 'L' else (1 + turn)
                scale = max(-1.0, min(1.0, scale))
            step = stride * scale
            y0, z0 = neutral(leg)
            phase = (f / frames - TROT[leg]) % 1.0
            if phase < DUTY:                                   # foot on the ground, sliding back
                u = phase / DUTY
                y, z = y0 + direction * step * (0.5 - u), z0
            else:                                              # foot in the air, swinging forward
                u = (phase - DUTY) / (1 - DUTY)
                y = y0 + direction * step * (-0.5 + (1 - math.cos(math.pi * u)) / 2)
                z = z0 + lift * math.sin(math.pi * u)
            s, k = ik(y, z, FRONT[leg])
            row[i], row[4 + i] = round(s), round(k)
        rows.append(row)
    return rows


def scaled(rows):
    """OpenCat stores int8 angles; above 125 degrees every value is stored halved (angle ratio 2)."""
    ratio = 2 if max(abs(v) for r in rows for v in r) > 125 else 1
    return [[round(v / ratio) for v in r] for r in rows], ratio


def array(name, header, rows, note):
    body = '\n'.join('  ' + ', '.join(f'{v:3d}' for v in r) + ',' for r in rows)
    return f'// CRAB: {note}\nconst int8_t {name}[] PROGMEM = {{ \n{header},\n{body}\n}};'


NOTES = {
    'wkF': 'crab walk toward the head side (the crab scuttles to its right)',
    'wkL': 'crab walk while turning left',
    'trF': 'crab trot, faster cadence than wkF',
    'trL': 'crab trot while turning left',
    'bk': 'crab walk toward the tail side (the crab scuttles to its left)',
    'bkF': 'same as bk',
    'bkL': 'crab walk toward the tail side while turning',
}


def main():
    text = SOURCE.read_text(encoding='utf-8')
    new = {}
    for name, (frames, stride, direction, turn, lift) in GAITS.items():
        rows, ratio = scaled(gait_rows(frames, stride, direction, turn, lift))
        new[name] = array(name, f'{frames}, 0, 0, {ratio}', rows, f'{NOTES[name]}. Angle ratio {ratio}.')
    stance, ratio = scaled([stance_row()])
    for name in ('balance', 'up'):
        new[name] = (f'// CRAB: crab stance, front knees toward the head, rear knees toward the tail, shins vertical. '
                     f'Angle ratio {ratio}.\nconst int8_t {name}[] PROGMEM = {{ \n1, 0, 0, {ratio},\n  '
                     + ', '.join(f'{v:3d}' for v in stance[0]) + ',};')
    for name, block in new.items():
        pattern = re.compile(r'const int8_t ' + re.escape(name) + r'\[\] PROGMEM = \{.*?\};', re.S)
        text, count = pattern.subn(lambda m: block, text, count=1)
        if count != 1:
            raise SystemExit(f'{name} not found in {SOURCE.name}')
    header = ('// =====================================================================================\n'
              '// Bittle X CRAB instincts. Copy of InstinctBittleESP.h with the standing posture and the\n'
              '// walking gaits replaced by a crab stance and a crab trot. Selected by #define CRAB in OpenCatEsp32.ino.\n'
              '// Replaced: up, balance, wkF, wkL, trF, trL, bk, bkF, bkL. All other skills are the original dog skills.\n'
              '// Gaits are 8 values per frame: shoulders LF RF RB LB (servo 8-11), knees LF RF RB LB (servo 12-15).\n'
              '// Angle ratio 2 means every stored value is half the real angle (front knees go past 127 degrees).\n'
              '// Generated by crab/crab_gait.py: change the numbers there and run it again instead of editing here.\n'
              '// =====================================================================================\n')
    TARGET.write_text(header + text, encoding='utf-8')
    print('crab stance (servo 8-15):', stance_row()[8:])
    print('written', TARGET)


if __name__ == '__main__':
    main()
