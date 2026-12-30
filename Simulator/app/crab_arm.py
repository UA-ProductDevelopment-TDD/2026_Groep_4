"""CRAB 21 Dec: the claw arm in the simulator, driven exactly like the robot's firmware (CRAB_ARM, src/crabArm.h).

The arm model (robot-models/bittle/*_noclaw_arm_feet3d4.urdf, scripts/build_arm_model_21dec.py) has three joints whose
angles ARE the firmware's arm angles: arm-shoulder-joint (servo 0, + = up), arm-elbow-joint (servo 1, -90 = claw down),
arm-finger-joint (servo 2, claw + = open; the finger turns 0.8 deg per servo degree).

As on the robot the arm owns those joints: skills, gaits and the timeline cannot move them, only y commands can
(console 'y...', Robot control → Move → Claw arm, or the arm's joint sliders). During the grab (yg) the sequence also
owns the legs: the crab squats ARM_SQUAT_MM with its feet where they stand (same leg IK as the firmware).

The keyframes, rest pose, limits and squat depth are read from the firmware file itself, so the simulator always plays
what the robot plays. If that file cannot be read the copy below (21 Dec) is used.
"""
import math
import re
from pathlib import Path

FIRMWARE = (Path(__file__).resolve().parents[2] / 'Firmware' / 'OpenCatEsp32-Quadruped-Robot-main' /
            'OpenCatEsp32-Quadruped-Robot-main' / 'OpenCatEsp32' / 'src' / 'crabArm.h')
JOINTS = ('arm-shoulder-joint', 'arm-elbow-joint', 'arm-finger-joint')
SERVOS = {'arm-shoulder-joint': 0, 'arm-elbow-joint': 1, 'arm-finger-joint': 2}
FINGER_PER_DEG = 12 / 15        # pinion 12 teeth : finger 15
# Milan 21 Dec: on the robot the claw is LEVEL at elbow 0 (12:37) and straight down at elbow -95 (11:15), in the CAD
# straight down is -90. So the real elbow turns 90 deg for 95 commanded: the simulator draws elbow x 90/95
# (was a 5 deg offset, which tipped the resting claw ~4 deg up).
ELBOW_SCALE = 90 / 95
LEG_L1, LEG_L2 = 49.2, 61.5     # mm, as in the firmware (v3 sand feet)

DEFAULTS = {
    'min': [-90, -120, -10], 'max': [80, 120, 100], 'speed': 60, 'claw_speed': 90, 'start': [8, 0, 0], 'squat_mm': 30,
    'nudge_deg': 3, 'nudge_ms': 1000,
    'lean_mm': 20, 'far': [40, 0, 20], 'near': [25, 0], 'grab_shoulder': 5, 'lean_extra_mm': 3, 'left_elbow': -60, 'mid_elbow': -70, 'left_grab_ms': 700,
    # (shoulder, elbow, claw, squat 0..1, lean 0..1), ms, lean only (ygl / ygr), ygl: 1 = elbow at left_elbow, 2 = grab row
    'seq': [([8, 0, 0, 0, 0], 0, False, 0), ([8, -90, 80, 0, 0], 900, False, 1), ([5, -90, 80, 0, 0], 500, False, 1),
            ([5, -90, 80, 0, 1], 700, True, 1), ([5, -90, 80, 1, 1], 700, False, 1), ([5, -90, 0, 1, 1], 450, False, 2),
            ([5, -90, 0, 1, 1], 250, False, 0), ([5, -90, 0, 0, 1], 700, False, 0), ([5, -90, 0, 0, 0], 700, True, 0),
            ([40, -50, 0, 0, 0], 700, False, 0), ([80, 90, 0, 0, 0], 1100, False, 0), ([80, 90, 0, 0, 0], 500, False, 0),
            ([80, 90, 80, 0, 0], 900, False, 0), ([80, 90, 80, 0, 0], 1000, False, 0), ([8, 0, 0, 0, 0], 1500, False, 0)],
}


def _nums(text):
    return [float(v) for v in re.findall(r'-?\d+(?:\.\d+)?', text)]


def firmware_settings():
    """ARM_SEQ, ARM_START, ARM_MIN/MAX, speeds and ARM_SQUAT_MM from crabArm.h (defaults if missing)."""
    out = {k: (list(v) if isinstance(v, list) else v) for k, v in DEFAULTS.items()}
    try:
        src = re.sub(r'//[^\n]*', '', FIRMWARE.read_text(encoding='utf-8', errors='replace'))
        for name, value in re.findall(r'#define\s+(ARM_\w+)\s+(-?\d+(?:\.\d+)?)', src):   # e.g. ARM_ELBOW_DOWN
            src = re.sub(rf'\b{name}\b', value, src)
            if name == 'ARM_GRAB_SHOULDER':
                out['grab_shoulder'] = float(value)
    except OSError:
        return out
    def one(pattern, key, n=None):
        m = re.search(pattern, src, re.S)
        if m:
            v = _nums(' '.join(g for g in m.groups() if g))
            if n is None or len(v) == n:
                out[key] = v if n else v[0]
    one(r'ARM_MIN\[3\]\s*=\s*\{([^}]*)\}', 'min', 3)
    one(r'ARM_MAX\[3\]\s*=\s*\{([^}]*)\}', 'max', 3)
    one(r'ARM_START\[3\]\s*=\s*\{([^}]*)\}', 'start', 3)
    one(r'ARM_SPEED_DPS\s*=\s*([-\d.]+)', 'speed')
    one(r'CLAW_SPEED_DPS\s*=\s*([-\d.]+)', 'claw_speed')
    one(r'ARM_SQUAT_MM\s*=\s*([-\d.]+)', 'squat_mm')
    one(r'ARM_LEAN_MM\s*=\s*([-\d.]+)', 'lean_mm')
    one(r'ARM_FAR_SQUAT_MM\s*=\s*([-\d.]+)\s*,\s*ARM_FAR_FARSIDE_MM\s*=\s*([-\d.]+)\s*,\s*ARM_FAR_SHOULDER\s*=\s*([-\d.]+)', 'far', 3)
    one(r'ARM_NEAR_SQUAT_MM\s*=\s*([-\d.]+)\s*,\s*ARM_NEAR_SHOULDER\s*=\s*([-\d.]+)', 'near', 2)
    one(r'ARM_LEAN_EXTRA_MM\s*=\s*([-\d.]+)', 'lean_extra_mm')
    one(r'ARM_LEFT_ELBOW\s*=\s*([-\d.]+)', 'left_elbow')
    one(r'ARM_MID_ELBOW\s*=\s*([-\d.]+)', 'mid_elbow')
    one(r'ARM_LEFT_GRAB_MS\s*=\s*([-\d.]+)', 'left_grab_ms')
    one(r'ARM_NUDGE_DEG\s*=\s*([-\d.]+)', 'nudge_deg')
    one(r'ARM_NUDGE_MS\s*=\s*([-\d.]+)', 'nudge_ms')
    m = re.search(r'ARM_SEQ\[\]\s*=\s*\{(.*?)\};', src, re.S)
    if m:
        keys = [(_nums(a), int(float(ms)), flag.strip() == 'true', int(left or 0)) for a, ms, flag, left in
                re.findall(r'\{\s*\{([^}]*)\}\s*,\s*([\d.]+)\s*,\s*(true|false)\s*(?:,\s*(\d+))?\s*\}', m.group(1))]
        if len(keys) >= 2 and all(len(k[0]) == 5 for k in keys):
            out['seq'] = keys
    return out


def leg_squat(s, k, dz, dy=0.):
    """Leg with shoulder s and knee k (servo angles, model knee, deg): the same foot with the body dz mm lower and
    dy mm toward the dog's tail (= crab's left; the foot moves dy toward the head in the leg plane, the same for all four
    legs in servo angles). Same maths as legSquatAngles() in the firmware (there the robot knee is -k)."""
    t, sh = math.radians(s), math.radians(k + s)
    y = -LEG_L1 * math.sin(t) - LEG_L2 * math.sin(sh) + dy
    z = -LEG_L1 * math.cos(t) - LEG_L2 * math.cos(sh) + dz
    d = min(math.hypot(y, z), LEG_L1 + LEG_L2 - .01)
    alpha = math.atan2(-y, -z)
    beta = math.acos(max(-1., min(1., (LEG_L1 ** 2 + d * d - LEG_L2 ** 2) / (2 * LEG_L1 * d))))
    # two knee bends reach the same foot: keep the one the leg started with (28 Dec: picking the shoulder closest to the
    # start made the front right knee snap to the other side in the middle of ygl 30)
    th = alpha - beta if k >= 0 else alpha + beta
    ky, kz = -LEG_L1 * math.sin(th), -LEG_L1 * math.cos(th)
    shin = math.atan2(-(y - ky), -(z - kz))
    s2 = math.degrees(th)
    return s2, math.degrees(shin) - s2


class Arm:
    def __init__(self, sim):
        self.sim = sim
        self.cfg = firmware_settings()
        self.squat_mm = float(self.cfg['squat_mm'])
        self.ang = list(self.cfg['start'])
        self.mode = 'idle'
        self.lean_mm = float(self.cfg['lean_mm'])
        self.far = [float(v) for v in self.cfg['far']]     # ygf: claw-side squat mm, far-side squat mm, shoulder deg
        self.near = [float(v) for v in self.cfg['near']]   # ygb
        self.grab_shoulder = float(self.cfg['grab_shoulder'])
        self.lean_extra_mm = float(self.cfg['lean_extra_mm'])
        self.squat_now = self.squat_mm   # squat depth of the running grab
        self.far_squat_now = self.squat_mm   # the same for the legs away from the claw
        self.tilt_now = 0.        # + = ygf (further out), - = ygb (closer in), 0 = normal grab
        self.left_elbow = float(self.cfg['left_elbow'])
        self.mid_elbow = float(self.cfg['mid_elbow'])
        self.legs = None          # while the arm owns the legs (grab, lean): {leg: (shoulder joint, its map, knee joint, its map, s, k)}
        self.squat = 0.           # 0..1 of squat_mm
        self.lean = 0.            # 0..1 of lean_now
        self.lean_now = 0.        # mm, + = crab's left
        self.log = []

    # ---- what the simulator's joints get ----
    def joint_values(self):
        lo_hi = {j['name']: (j['lower'], j['upper']) for j in self.sim.joints}
        out = {}
        for name, i in SERVOS.items():
            if name in lo_hi:
                v = self.ang[i] * FINGER_PER_DEG if i == 2 else self.ang[i] * ELBOW_SCALE if i == 1 else self.ang[i]
                out[name] = max(lo_hi[name][0], min(lo_hi[name][1], v))
        if self.legs:
            out.update(self.leg_values())
        return out

    def take_legs(self):
        if self.legs:
            return
        servo_map = {m['servo']: (name, m) for name, m in self.sim.mapping.items() if isinstance(m.get('servo'), int)}
        self.legs = {}
        for leg in range(4):
            if leg + 8 in servo_map and leg + 12 in servo_map:
                (sn, sm), (kn, km) = servo_map[leg + 8], servo_map[leg + 12]
                to_servo = lambda name, m: self.sim.targets[name] * m.get('sign', 1) + m.get('offset', 0)
                self.legs[leg] = (sn, sm, kn, km, to_servo(sn, sm), to_servo(kn, km))
        self.squat = self.lean = 0.

    def leg_values(self):
        out = {}
        to_joint = lambda v, m: (v - m.get('offset', 0)) / (m.get('sign', 1) or 1)
        for leg, (sn, sm, kn, km, s, k) in self.legs.items():
            dz = self.squat_now if leg in (0, 3) else self.far_squat_now   # legs 0 LF, 3 LB = claw side
            s2, k2 = leg_squat(s, k, self.squat * dz, self.lean * self.lean_now)
            out[sn], out[kn] = to_joint(s2, sm), to_joint(k2, km)
        return out

    def _clamp(self, i, v):
        return max(self.cfg['min'][i], min(self.cfg['max'][i], v))

    def _say(self, text):
        self.log = (self.log + [text])[-20:]
        return text

    def _print(self):
        return self._say(f'arm shoulder {self.ang[0]:.1f}  elbow {self.ang[1]:.1f}  claw {self.ang[2]:.1f}')

    # ---- y commands, as crabArmCommand() ----
    def move_to(self, sh, el, cl):
        self.frm = list(self.ang)
        self.to = [self._clamp(i, v) for i, v in enumerate((sh, el, cl))]
        dist = max(abs(a - b) for a, b in zip(self.to, self.frm))
        speed = self.cfg['claw_speed'] if self.to[:2] == self.frm[:2] else self.cfg['speed']
        self.dur = max(.02, 1.5 * dist / speed)
        self.t = 0.
        self.mode = 'move'

    def play(self, lean_mm=0., tilt_mm=0.):
        if self.legs and self.lean and (self.lean_now or self.tilt_now):   # still leaning (yl / yf ...): grab from there
            self.sim.pose({})
            self.legs = None
        self.take_legs()
        self.lean_now, self.tilt_now = lean_mm, tilt_mm
        base, far_side, grab_sh = (self.far if tilt_mm > 0 else (self.near[0], self.near[0], self.near[1]) if tilt_mm < 0
                                   else (self.squat_mm, self.squat_mm, self.grab_shoulder))
        extra = self.lean_extra_mm * abs(lean_mm) / 20
        self.squat_now, self.far_squat_now = base + extra, far_side + extra
        self.keys = []
        for a, ms, lean_only, left in self.cfg['seq']:
            if lean_mm or not lean_only:
                a = list(a)
                if a[0] == self.cfg['grab_shoulder']:   # ygf / ygb: other shoulder angle during the grab
                    a[0] = grab_sh
                if lean_mm >= 0 and left == 1:    # yg / ygl: claw comes down tilted (elbow left_elbow), turns straight down as it closes
                    a[1] = self.left_elbow if lean_mm > 0 else self.mid_elbow
                if lean_mm >= 0 and left == 2:
                    ms = self.cfg['left_grab_ms']
                self.keys.append((a, ms / 1000))
        self.keys[0] = (list(self.ang) + [0., 0.], 0)
        self.squat = self.lean = 0.
        self.seg, self.t = 1, 0.
        self.mode = 'play'

    def lean_to(self, mm):
        now = self.lean * self.lean_now if self.legs else 0.
        if self.mode == 'play' or (not self.legs and not mm):
            return
        self.take_legs()
        self.tilt_now, self.squat = 0., 0.
        self.lean_from, self.lean_target = now, mm
        self.dur, self.t = max(.02, 1.5 * abs(mm - now) / 20), 0.
        self.mode = 'lean'

    def command(self, text):
        cmd = str(text).lstrip()
        c, rest = (cmd[:1], cmd[1:]) if cmd else ('', '')
        try:
            if c == 'g':
                lean = tilt = 0.
                n = 0
                while rest[n:n + 1] in ('l', 'r', 'f', 'b') and rest[n:n + 1]:
                    ch = rest[n]
                    lean = self.lean_mm if ch == 'l' else -self.lean_mm if ch == 'r' else lean
                    tilt = 1. if ch == 'f' else -1. if ch == 'b' else tilt
                    n += 1
                v = _nums(rest[n:])
                if v and lean and 5 <= v[0] <= 35:
                    lean = v[0] if lean > 0 else -v[0]
                self.play(lean, tilt)
                msg = 'arm grab'
                if lean:
                    msg += f', leaning {abs(lean):.0f} mm {"left" if lean > 0 else "right"}'
                if tilt:
                    msg += f', {"further out" if tilt > 0 else "closer in"} (squat {self.squat_now:.0f} / {self.far_squat_now:.0f} mm, shoulder {(self.far if tilt > 0 else self.near)[-1]:.0f})'
                return self._say(msg)
            if c in ('l', 'r', 'm'):
                v = _nums(rest)
                mm = 0. if c == 'm' else v[0] if v and 5 <= v[0] <= 35 else self.lean_mm
                self.lean_to(-mm if c == 'r' else mm)
                return ''
            if c == 't':
                which = self.near if rest[:1] == 'b' else self.far
                v = _nums(rest[1:])
                if v and 5 <= v[0] <= 60:
                    which[0] = v[0]
                if which is self.far and len(v) > 1 and -20 <= v[1] <= 60:
                    which[1] = v[1]
                if len(v) > len(which) - 1 and -10 <= v[len(which) - 1] <= 40:
                    which[-1] = v[len(which) - 1]
                return self._say(f'arm reach: ygf squat claw side {self.far[0]:.0f} / far side {self.far[1]:.0f} mm shoulder {self.far[2]:.0f}, '
                                 f'ygb squat {self.near[0]:.0f} mm shoulder {self.near[1]:.0f}')
            if c == 'z':
                self.move_to(*self.cfg['start']); return self._say('arm rest')
            if c in ('k', 'j'):
                v = _nums(rest)
                attr = 'left_elbow' if c == 'k' else 'mid_elbow'
                if v and 30 <= abs(v[0]) <= 110:
                    setattr(self, attr, -abs(v[0]))
                return self._say(f'arm {"ygl" if c == "k" else "yg"} elbow {getattr(self, attr):.0f}')
            if c == 'x':
                self.mode, self.legs = 'idle', None; return self._print()
            if c == 'q':
                if rest[:1] == 'l':
                    v = _nums(rest[1:])
                    if v and 0 <= v[0] <= 15:
                        self.lean_extra_mm = v[0]
                else:
                    v = _nums(rest)
                    if v and 5 <= v[0] <= 50:
                        self.squat_mm = v[0]
                return self._say(f'arm squat {int(self.squat_mm)} mm (+{self.lean_extra_mm:.1f} mm per 20 mm lean)')
            if c == 'n':   # shoulder wake-up nudge: robot only, the simulator's shoulder never lets go
                return self._say('arm shoulder nudge: robot only')
            if c in 'sec' and c:
                v = _nums(rest)
                to = list(self.ang)
                to['sec'.index(c)] = v[0] if v else 0.
                self.move_to(*to); return ''
            if c == 'a':
                v = _nums(rest)[:3]
                self.move_to(*(v + self.ang[len(v):])); return ''
            if c == '':
                return self._print()
        except (ValueError, IndexError):
            pass
        return self._say('arm: use yg, ygl, ygr, yl, yr, ym, yz, yx, yq <mm>, yt <mm>, yql <mm>, ys/ye/yc <deg>, yj <deg>, yk <deg>, ya <s> <e> <c>')

    def slider(self, pose):
        """Joint sliders: set the arm straight away (the robot gets ys/ye/yc from the Studio)."""
        for name, i in SERVOS.items():
            if name in pose:
                v = float(pose[name])
                v = v / FINGER_PER_DEG if i == 2 else v / ELBOW_SCALE if i == 1 else v
                self.ang[i] = self._clamp(i, v)
                self.mode, self.legs = 'idle', None

    def reset(self):
        self.ang, self.mode, self.legs, self.squat, self.lean = list(self.cfg['start']), 'idle', None, 0., 0.

    # ---- time, as crabArmUpdate() ----
    def _tangent(self, k, i):
        if k == 0 or k == len(self.keys) - 1:
            return 0.
        d0 = (self.keys[k][0][i] - self.keys[k - 1][0][i]) / self.keys[k][1]
        d1 = (self.keys[k + 1][0][i] - self.keys[k][0][i]) / self.keys[k + 1][1]
        return 0. if d0 * d1 <= 0 else 2 * d0 * d1 / (d0 + d1)

    def advance(self, dt):
        """Returns True while the arm (or the squat) is moving."""
        if self.mode == 'move':
            self.t += dt
            u = min(1., self.t / self.dur)
            k = u * u * (3 - 2 * u)
            self.ang = [a + (b - a) * k for a, b in zip(self.frm, self.to)]
            if u >= 1:
                self.mode = 'idle'
                self._print()
            return True
        if self.mode == 'lean':
            self.t += dt
            u = min(1., self.t / self.dur)
            k = u * u * (3 - 2 * u)
            self.lean = 1.
            self.lean_now = self.lean_from + (self.lean_target - self.lean_from) * k
            if u >= 1:
                self.mode = 'idle'
                if not self.lean_target:
                    self.sim.pose({})
                    self.legs = None
                self._say(f'arm lean {self.lean_target:.0f} mm')
            return True
        if self.mode != 'play':
            return False
        self.t += dt
        while self.mode == 'play':
            T = self.keys[self.seg][1]
            u = min(1., self.t / T) if T > 0 else 1.
            u2, u3 = u * u, u * u * u
            h00, h10, h01, h11 = 2 * u3 - 3 * u2 + 1, u3 - 2 * u2 + u, -2 * u3 + 3 * u2, u3 - u2
            for i in range(5):
                v = (h00 * self.keys[self.seg - 1][0][i] + h10 * self._tangent(self.seg - 1, i) * T
                     + h01 * self.keys[self.seg][0][i] + h11 * self._tangent(self.seg, i) * T)
                if i < 3:
                    self.ang[i] = self._clamp(i, v)
                elif i == 3:
                    self.squat = max(0., min(1., v))
                else:
                    self.lean = max(0., min(1., v))
            if u < 1:
                break
            self.t -= T
            self.seg += 1
            if self.seg >= len(self.keys):
                self.sim.pose({})   # legs back where they stood before the grab
                self.mode, self.legs, self.squat, self.lean = 'idle', None, 0., 0.
                self._print()
        return True

    def state(self):
        return {'angles': [round(a, 1) for a in self.ang], 'mode': self.mode, 'squat_mm': self.squat_mm,
                'squat': round(self.squat, 3), 'lean_mm': round(self.lean * self.lean_now, 1) if self.legs else 0.,
                'log': self.log[-5:],
                # the firmware's power-on values, for Studio's grab settings (console.js GRAB_SETTINGS)
                'defaults': {'squat': self.cfg['squat_mm'], 'extra': self.cfg['lean_extra_mm'], 'lean': self.cfg['lean_mm'],
                             'midElbow': -self.cfg['mid_elbow'], 'leftElbow': -self.cfg['left_elbow'],
                             'farClaw': self.cfg['far'][0], 'farFar': self.cfg['far'][1], 'farShoulder': self.cfg['far'][2],
                             'nearSquat': self.cfg['near'][0], 'nearShoulder': self.cfg['near'][1],
                             'nudgeDeg': self.cfg['nudge_deg'], 'nudgeMs': self.cfg['nudge_ms']}}
