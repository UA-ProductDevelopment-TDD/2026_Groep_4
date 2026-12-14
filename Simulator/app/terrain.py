"""Ground models for Crab Studio's simulator: a hard floor, or dry sand that the feet sink into.

Sand (dry, loose granular media such as playground sand) follows resistive force theory (Li, Zhang and Goldman, "A
terradynamics of legged locomotion on granular media", Science 2013): the sand pushes back on a foot with a stress that
grows with depth, alpha x depth. Integrated over the foot, the bearing force is alpha x (volume of the foot below the
surface), and the drag on a foot moving sideways through the sand is alpha x (frontal area x depth).

Sand is plastic, it does not spring back:
- a loaded foot sinks until the sand under it carries its load (deeper = stronger), and stays at that depth;
- a foot lifted a little and put down again in the same hole stands on the packed bottom of the hole;
- a foot that moves on while it is still in the sand ploughs through it (drag), and lifting it out costs a little.
How it is done: every foot stands on its own invisible support under the sand surface, at the depth the sand has given
way to (the foot only touches its own support; the body still touches the sand surface). Grip grows with depth.

Calibrated on Bittle's own feet in dry playground sand: standing, the rounded foot ends sink in all the way (about
5-8 mm); walking, they dig in. With foot pads (wide discs under the feet) they sink far less.
"""
import math
from pathlib import Path

import numpy as np
import pybullet as p

# alpha: N per m^3 (1.5e6 = 1.5 N/cm^3). friction: grip of a foot standing on sand, before the depth adds to it.
FLOORS = {
    'hard': {'label': 'Hard floor'},
    # alpha: calibrated so the sand feet v2 standing still have their point in (5 mm) and the disc on the surface, as
    # on the real playground sand (13 Dec 2026): about 6 mm loose, 5.5 mm packed
    'sand': {'label': 'Dry sand, loose (playground)', 'alpha': 2.5e6, 'friction': .55},
    'sand-firm': {'label': 'Dry sand, packed', 'alpha': 4.0e6, 'friction': .6},
    # the real sand differs from spot to spot: robust training (training setting 'robust') also uses these
    'sand-soft': {'label': 'Dry sand, very loose (soft spot)', 'alpha': 1.2e6, 'friction': .5},
    'sand-slippery': {'label': 'Dry sand, slippery', 'alpha': 2.5e6, 'friction': .38},
    # uneven sand: the surface goes up and down (bumps and hollows 6-25 cm across, plus ripples), up to `uneven` m
    'sand-uneven': {'label': 'Dry sand, loose, uneven', 'alpha': 2.5e6, 'friction': .55, 'uneven': .02},
    'sand-uneven-firm': {'label': 'Dry sand, packed, uneven', 'alpha': 4.0e6, 'friction': .6, 'uneven': .02},
}
UNEVEN = {'m': None}         # set_uneven(): bump height for the uneven floors (None: as in FLOORS)
FOOT = {'radius': .005, 'area': .70e-4, 'width': .0095}   # Bittle's foot: rounded end r 5 mm, leg 10 x 9 mm
# Sand feet v1 (Crab parts/feet_v1.py): a pointed tip, and a disc of the chosen diameter (1.6 mm thick) on a hinge 5 mm
# above the point, like a ski pole's basket. The point goes in first, then the disc carries the foot.
PAD = {'thickness': .0016, 'spike': .005, 'spike_area': 11e-6, 'spike_width': .0045, 'pivot': math.radians(15.)}
# The disc hangs on a hinge whose axis is parallel to the knee axis: it lies flat on the sand while the lower leg leans
# up to `pivot` forward or back (15 degrees each way on the printed feet). Leaning further, or sideways (the hinge does
# not turn that way), tilts the disc: its low edge digs into the sand (more bearing there, and it ploughs).
# The crab's lower legs (Crab parts): knee axis to the point (m), the point under the disc (m), disc diameter (mm).
# 'bittle' = Petoi's own lower legs with the round feet (the simulator then uses Bittle's own model).
FEET = {
    'bittle': {'label': "Bittle's own lower legs and feet", 'pad': 0., 'length': None},
    'v2': {'label': 'sand feet v2: point 5 mm under a 22 mm disc', 'pad': 22., 'length': .0535, 'spike': .005,
           'spike_area': 11e-6, 'spike_width': .0045, 'pivot': 15.},
    'v3': {'label': 'sand feet v3: point 13 mm under a 22 mm disc', 'pad': 22., 'length': .0615, 'spike': .013,
           'spike_area': 24e-6, 'spike_width': .0068, 'pivot': 15.},
    # v3 legs with disc v4 (Crab parts/feet_disc_v4.py): 30 mm disc, 4 mm lower, the point 9 mm under it. The sand bears
    # on the disc less its opening round the leg (521 mm2 = a 25.75 mm disc); it turns about 35 degrees each way.
    'v3d4': {'label': 'sand feet v3 + disc v4 (30 mm, drafted)', 'pad': 25.75, 'length': .0615, 'spike': .009,
             'spike_area': 13.6e-6, 'spike_width': .0046, 'pivot': 35.},
}


def set_feet(name):
    """Use these feet in the sand model (point and disc sizes)."""
    spec = FEET[name]
    for k in ('spike', 'spike_area', 'spike_width'):
        if k in spec:
            PAD[k] = spec[k]
    if 'pivot' in spec:
        PAD['pivot'] = math.radians(spec['pivot'])
    return spec


def set_uneven(metres):
    UNEVEN['m'] = None if metres is None else float(metres)


class Field:
    """A sand surface height (m) over (x, y): bumps and hollows 6-25 cm across plus ripples 2-4 cm across, at most
    about +-amplitude, the same every time for one seed."""

    def __init__(self, amplitude, seed=1):
        rng = np.random.default_rng(seed)
        comps = []
        for _ in range(7):
            lam = rng.uniform(.06, .25)
            comps.append((lam, rng.uniform(0, 2 * np.pi), rng.uniform(0, 2 * np.pi), lam))
        for _ in range(4):
            lam = rng.uniform(.02, .04)
            comps.append((lam, rng.uniform(0, 2 * np.pi), rng.uniform(0, 2 * np.pi), .25 * lam))
        self.k = np.array([[2 * np.pi / l * np.cos(a), 2 * np.pi / l * np.sin(a)] for l, a, _, _ in comps])
        self.phase = np.array([ph for _, _, ph, _ in comps])
        w = np.array([wt for *_, wt in comps])
        g = np.linspace(-.5, .5, 201)
        X, Y = np.meshgrid(g, g)
        raw = np.sin(np.outer(X.ravel(), self.k[:, 0]) + np.outer(Y.ravel(), self.k[:, 1]) + self.phase) @ w
        self.w = w * amplitude / np.abs(raw).max()
        self.offset = 0.
        self.offset = -self(0., 0.)                       # the crab starts on the mean surface

    def __call__(self, x, y):
        return float(np.sin(self.k[:, 0] * x + self.k[:, 1] * y + self.phase) @ self.w) + self.offset
SINK_SPEED = .06      # m/s: how fast sand gives way under a foot at most
LOADED = .05          # N: a foot carrying more than this stands; less, it is lifting or ploughing
PLOUGH_V = .005       # m/s: drag on a ploughing foot reaches its full value above this speed


def _spike(depth):
    """Volume of the point below the surface: its cross-section grows from 0 at the tip to spike_area at the disc."""
    p, a = PAD['spike'], PAD['spike_area']
    d = min(depth, p)
    return a * d * d / (2 * p) + a * max(0., depth - p)


_STRIPS = (np.arange(32) + .5) / 32 * 2 - 1              # disc strips across, -1..1 of the radius
_CHORD = 2 * np.sqrt(1 - _STRIPS ** 2) / 32 * 2            # their width share (x radius^2 = area of each strip)
_GRID = np.linspace(0., 1., 48)


def disc_depth_area(centre, pad, tilt=0.):
    """Integral of depth over the disc's underside below the surface (m^3), its centre `centre` m below the surface,
    tilted `tilt` rad (one edge that much lower, the other higher)."""
    r = pad / 2
    d = centre + _STRIPS * r * math.sin(tilt)
    return float(np.sum(np.maximum(0., d) * _CHORD) * r * r)


def _volumes(depths, pad, tilt):
    """volume() for many depths at once (numpy), a padded foot."""
    p, a = PAD['spike'], PAD['spike_area']
    d = np.maximum(0., depths)
    dm = np.minimum(d, p)
    spike = a * dm * dm / (2 * p) + a * np.maximum(0., d - p)
    r = pad / 2
    under = (depths - p)[:, None] + _STRIPS[None, :] * r * math.sin(tilt)
    return spike + np.sum(np.maximum(0., under) * _CHORD, axis=1) * r * r


def volume(depth, pad, tilt=0.):
    """Bearing volume (m^3): the sand carries alpha x this when the foot's lowest point is depth (m) down. For an upright
    column it is its volume below the surface; for a disc it is its underside area x its depth."""
    if depth <= 0 and not (pad and tilt):
        return 0.
    if pad:
        # bearing: the point, then the disc's underside at its depth (a buried disc still carries alpha x depth per unit
        # area: resistive force theory, not just the volume it displaced). A tilted disc: its low edge carries first.
        return _spike(max(0., depth)) + disc_depth_area(depth - PAD['spike'], pad, tilt)
    r = FOOT['radius']
    if depth <= r:
        return math.pi * depth * depth * (r - depth / 3)
    return math.pi * r * r * (r - r / 3) + FOOT['area'] * (depth - r)


def depth_for(vol, pad, tilt=0.):
    """Inverse of volume(): how deep the foot is when that much of it is below the surface."""
    if vol <= 0:
        return 0.
    if pad and tilt > 1e-3:                               # tilted disc: on a grid, then a finer grid (fast)
        lo, hi = 0., .06
        for _ in range(2):
            d = lo + (hi - lo) * _GRID
            v = _volumes(d, pad, tilt)
            k = int(np.searchsorted(v, vol))
            if k >= len(d):
                return float(hi)
            lo, hi = float(d[max(0, k - 1)]), float(d[k])
        return hi
    if pad:
        lo, hi = 0., .1
        for _ in range(28):
            mid = (lo + hi) / 2
            if volume(mid, pad, tilt) < vol:
                lo = mid
            else:
                hi = mid
        return hi
    r = FOOT['radius']
    cap = math.pi * r * r * (r - r / 3)
    if vol >= cap:
        return r + (vol - cap) / FOOT['area']
    d = min(r, (vol / (math.pi * r)) ** .5)            # Newton on pi d^2 (r - d/3) = vol
    for _ in range(6):
        f = math.pi * d * d * (r - d / 3) - vol
        df = math.pi * (2 * r * d - d * d)
        d = min(r, max(1e-6, d - f / max(df, 1e-12)))
    return d


def frontal(depth, pad, tilt=0.):
    """Integral of (foot width x depth) over the part below the surface (m^3): drag = alpha x this. A tilted disc
    ploughs with its underside too, like a blade (a flat one slides over the sand)."""
    if pad and tilt:
        return frontal(depth, pad) + math.sin(tilt) * disc_depth_area(depth - PAD['spike'], pad, tilt)
    if depth <= 0:
        return 0.
    w = FOOT['width']
    if pad:                                               # the point (triangle, widening upward), then the disc's edge
        p = PAD['spike']
        ws = PAD['spike_width']
        if depth <= p:
            out = ws * depth ** 3 / (6 * p)
        else:
            out = ws * (depth * p / 2 - p * p / 3)
        dd = depth - p
        if dd > 0:
            t = min(dd, PAD['thickness'])
            out += pad * t * (dd - t / 2) + w * max(0., dd - t) ** 2 / 2
        return out
    return w * depth * depth / 2


def _obj_vertices(path):
    pts = []
    with open(path, encoding='utf-8', errors='ignore') as f:
        for line in f:
            if line.startswith('v '):
                pts.append([float(v) for v in line.split()[1:4]])
    return np.array(pts, float)


def foot_tips(sim):
    """For every lower leg (link with 'knee' in its name): (link index, foot tip in the link frame). The tip is the
    collision-mesh point furthest from the knee joint."""
    c, robot = sim.client, sim.robot
    out = []
    for i in range(p.getNumJoints(robot, physicsClientId=c)):
        name = p.getJointInfo(robot, i, physicsClientId=c)[12].decode()
        if 'knee' not in name:
            continue
        ls = p.getLinkState(robot, i, computeForwardKinematics=1, physicsClientId=c)
        inv = p.invertTransform(ls[4], ls[5])
        best = None
        for shape in p.getCollisionShapeData(robot, i, physicsClientId=c):
            if shape[2] != p.GEOM_MESH or not shape[4]:
                continue
            path = Path(shape[4].decode())
            if path.suffix.lower() != '.obj' or not path.is_file():
                continue
            verts = _obj_vertices(path) * np.array(shape[3])
            world = p.multiplyTransforms(ls[0], ls[1], shape[5], shape[6])      # local frame is relative to the COM frame
            pos, orn = p.multiplyTransforms(inv[0], inv[1], world[0], world[1])
            rot = np.array(p.getMatrixFromQuaternion(orn)).reshape(3, 3)
            local = verts @ rot.T + np.array(pos)
            k = int(np.argmax(np.linalg.norm(local, axis=1)))
            if best is None or np.linalg.norm(local[k]) > np.linalg.norm(best):
                best = local[k]
        if best is None:                                  # no mesh: lowest corner of the link box, straight down
            lo, hi = p.getAABB(robot, i, physicsClientId=c)
            best = np.array(p.multiplyTransforms(inv[0], inv[1], [(lo[0] + hi[0]) / 2, (lo[1] + hi[1]) / 2, lo[2]], [0, 0, 0, 1])[0])
        out.append((i, [float(v) for v in best]))
    return out


def disc_tilt(orientation, tip):
    """How far the disc is from lying flat (rad): the lower leg's lean beyond the hinge's reach (PAD pivot) forward or
    back, and all of its sideways lean (the hinge axis is the knee axis, the link's z; the leg runs along its x)."""
    m = p.getMatrixFromQuaternion(orientation)               # row-major 3 x 3
    ax, ay, az = m[2], m[5], m[8]                             # hinge axis (link z)
    sg = -1. if tip[0] >= 0 else 1.
    nx, ny, nz = sg * m[0], sg * m[3], sg * m[6]              # the disc's up when it sits square on the leg
    dn = nx * ax + ny * ay + nz * az
    px, py, pz = nx - dn * ax, ny - dn * ay, nz - dn * az     # both projected across the hinge axis
    du = az
    qx, qy, qz = -du * ax, -du * ay, 1. - du * az
    if px * px + py * py + pz * pz < 1e-12 or qx * qx + qy * qy + qz * qz < 1e-12:
        return 0.
    cx, cy, cz = py * qz - pz * qy, pz * qx - px * qz, px * qy - py * qx
    turn = math.atan2(ax * cx + ay * cy + az * cz, px * qx + py * qy + pz * qz)   # how far the hinge would have to turn
    turn = max(-PAD['pivot'], min(PAD['pivot'], turn))
    c, s = math.cos(turn), math.sin(turn)                     # the disc turned as far as the hinge goes (Rodrigues)
    kz = ax * ny - ay * nx                                    # z of axis x normal
    up = nz * c + kz * s + az * dn * (1 - c)
    return math.acos(max(-1., min(1., up)))


class Sand:
    """Dry sand under the robot of a Simulation (see the module notes). Call before_step(dt) before every physics step;
    remove() puts the hard floor back."""

    HALF = (.015, .015, .01)   # support pad under each foot (invisible), m

    def __init__(self, sim, floor='sand', pad_mm=0., feet=None, seed=1):
        self.sim, self.c, self.robot = sim, sim.client, sim.robot
        spec = FLOORS[floor]
        self.alpha, self.friction = spec['alpha'], spec['friction']
        amp = UNEVEN['m'] if UNEVEN['m'] is not None else spec.get('uneven', 0.)
        self.field = Field(amp, seed) if spec.get('uneven') and amp > 0 else None
        if self.field:                                    # the flat floor goes below the hollows (the body still lands on it)
            p.resetBasePositionAndOrientation(sim.ground, [0, 0, -amp - .015], [0, 0, 0, 1], physicsClientId=self.c)
        self.pad = max(0., float(pad_mm or 0.)) / 1000
        self.feet = feet or foot_tips(sim)
        n = p.getNumJoints(self.robot, physicsClientId=self.c)
        shape = p.createCollisionShape(p.GEOM_BOX, halfExtents=self.HALF, physicsClientId=self.c)
        self.supports, self.state = [], []
        for link, _ in self.feet:
            body = p.createMultiBody(0, shape, basePosition=[0, 0, -1], physicsClientId=self.c)
            for other in range(-1, n):                    # each support only touches its own foot
                p.setCollisionFilterPair(body, self.robot, -1, other, int(other == link), physicsClientId=self.c)
            p.setCollisionFilterPair(sim.ground, self.robot, -1, link, 0, physicsClientId=self.c)   # feet go into the sand
            p.changeDynamics(self.robot, link, lateralFriction=1., physicsClientId=self.c)
            self.supports.append(body)
            self.state.append({'depth': 0., 'anchor': None, 'load': 0.})
        self.sink = [0.] * len(self.feet)

    def height(self, x, y):
        """Sand surface height at (x, y), m."""
        return self.field(x, y) if self.field else 0.

    def remove(self):
        if self.field:
            p.resetBasePositionAndOrientation(self.sim.ground, [0, 0, 0], [0, 0, 0, 1], physicsClientId=self.c)
        for body in self.supports:
            p.removeBody(body, physicsClientId=self.c)
        for link, _ in self.feet:
            p.setCollisionFilterPair(self.sim.ground, self.robot, -1, link, 1, physicsClientId=self.c)
            p.changeDynamics(self.robot, link, lateralFriction=self.sim.friction, physicsClientId=self.c)
        self.supports = []

    def reset(self):
        for st in self.state:
            st.update(depth=0., anchor=None, load=0.)

    def before_step(self, dt):
        c, robot = self.c, self.robot
        for k, ((link, tip), body, st) in enumerate(zip(self.feet, self.supports, self.state)):
            ls = p.getLinkState(robot, link, computeLinkVelocity=1, computeForwardKinematics=1, physicsClientId=c)
            pos = np.array(p.multiplyTransforms(ls[4], ls[5], tip, [0, 0, 0, 1])[0])
            (wx, wy, wz), (rx, ry, rz) = ls[7], (pos[0] - ls[0][0], pos[1] - ls[0][1], pos[2] - ls[0][2])
            vel = np.array((ls[6][0] + wy * rz - wz * ry, ls[6][1] + wz * rx - wx * rz, ls[6][2] + wx * ry - wy * rx))
            surface = self.field(pos[0], pos[1]) if self.field else 0.
            depth = surface - pos[2]                          # below the sand surface
            tilt = st['tilt'] = disc_tilt(ls[5], tip) if self.pad else 0.
            raw = sum(cp[9] for cp in p.getContactPoints(bodyA=body, bodyB=robot, linkIndexB=link, physicsClientId=c))
            load = st['load'] = .8 * st['load'] + .2 * raw      # smoothed: contact impulses are spiky
            loaded = load > LOADED
            if depth < -.002:                                 # foot in the air: fresh sand under it
                st.update(depth=0., anchor=None)
            elif not loaded:
                if st['anchor'] is None or np.hypot(*(pos[:2] - st['anchor'])) > .004:
                    st['depth'] = max(0., depth)              # moved on: fresh sand at the depth the foot is at
                if depth > 0:                                 # in the sand without standing: it ploughs
                    vh = vel[:2]
                    drag = self.alpha * frontal(depth, self.pad, tilt)
                    fh = -drag * vh / (np.linalg.norm(vh) + PLOUGH_V)
                    fz = -.2 * self.alpha * volume(depth, self.pad, tilt) * vel[2] / (abs(vel[2]) + PLOUGH_V) if vel[2] > 0 else 0.
                    p.applyExternalForce(robot, link, [float(fh[0]), float(fh[1]), float(fz)], pos.tolist(), p.WORLD_FRAME,
                                         physicsClientId=c)
            else:                                             # standing: the sand gives way until it carries the load
                st['anchor'] = pos[:2].copy()                 # (where it last stood: put down here again, it is the same hole)
                need = depth_for(load / self.alpha, self.pad, tilt)
                if need > st['depth']:
                    st['depth'] = min(need, st['depth'] + SINK_SPEED * dt)
            # the sand under the foot follows it sideways (a sliding foot slides over sand at the same depth; how hard
            # that is, is the grip below)
            top = surface - st['depth']
            p.resetBasePositionAndOrientation(body, [float(pos[0]), float(pos[1]), top - self.HALF[2]],
                                              [0, 0, 0, 1], physicsClientId=c)
            # grip: friction on the sand plus the sand in front of the sunken foot
            grip = min(2.5, self.friction + self.alpha * frontal(st['depth'], self.pad, tilt) / max(load, LOADED))
            if abs(grip - st.get('grip', -1.)) > .02:
                st['grip'] = grip
                p.changeDynamics(body, -1, lateralFriction=float(grip), physicsClientId=c)
            self.sink[k] = max(0., st['depth'])


# ---- servos that give a little, like real ones ------------------------------------------------------------------
# A real P1S is not a perfect position servo: under load it gives way in proportion (about its full strength at 10
# degrees off), and its gears have about a degree of play. Done by moving each leg servo's target by load / stiffness
# plus the play. The load is the torque the servo held, smoothed over about 40 ms (a servo's own control loop is not
# faster), and the play only changes side when the load clearly pushes the other way (more than 0.03 Nm): gear teeth
# stay against the side they were pushed to. (Without both, the servos chattered and the crab crept and shook while
# standing still.)
SERVO_STIFFNESS = 1.4          # Nm per radian (0.25 Nm at 10 degrees)
SERVO_PLAY = math.radians(1.)  # gear play, each way
SERVO_LOAD_S = .04             # s, smoothing of the load
SERVO_PLAY_NM = .03            # Nm, load that moves the gears to the other side of their play
SERVO_PLAY_RATE = math.radians(60.)   # rad/s, how fast the gears cross their play


class ServoGive:
    def __init__(self, sim):
        self.sim = sim
        self.ids = [j['id'] for j in sim.joints if ('knee' in j['name'] or 'shoulder' in j['name'])]
        self.torque = {i: 0. for i in self.ids}
        self.play = {i: 0. for i in self.ids}

    def offsets(self):
        states = p.getJointStates(self.sim.robot, self.ids, physicsClientId=self.sim.client)
        dt = 1. / self.sim.physics_hz
        a = min(1., dt / SERVO_LOAD_S)
        out = {}
        for i, st in zip(self.ids, states):
            t = self.torque[i] + a * (st[3] - self.torque[i])
            self.torque[i] = t
            side = SERVO_PLAY if t > SERVO_PLAY_NM else -SERVO_PLAY if t < -SERVO_PLAY_NM else self.play[i]
            step = SERVO_PLAY_RATE * dt
            self.play[i] += max(-step, min(step, side - self.play[i]))
            out[i] = t / SERVO_STIFFNESS + self.play[i]
        return out
