"""Crab walk v2 (Milan, 18 Dec): the straight crab walk planned directly in joint angles.

Why: the old generator planned a foot path, turned it into angles and then let a speed limiter smooth every joint,
forward and backward in time. That limiter started moves early, while the foot was still in the sand, and the weight
shift made the leg about to lift longer just before it lifted (the foot pressed in and dragged). Here every frame is
planned so that no joint turns more than MAX_STEP degrees from one frame to the next: what the robot gets is the plan.

Rules (crab walk rebuild spec):
- one foot in the air at a time, a short pause on all four feet between steps; plant, then shift, then lift
- weight shift only by shortening the far legs; the leg about to lift is never made longer
- level body (no roll or pitch)
- trailing legs: knee push-off outward, shoulder up high, knee in to vertical, shoulder down to plant
- leading legs: shoulder up, knee out to its landing angle, shoulder down (a stamp, no low sweep)
- the swing may be one fluid motion, but each joint reaches its extreme in that order, and the knee does not move
  while the foot is less than CLEAR_M above the sand
- trailing and leading legs get their own air time (frames), the cycle length is a parameter

Numbers (all in the gait's params, prefix v2_):
  v2_pause   frames on all four feet before each step (the weight shift happens there)
  v2_trail_air, v2_lead_air   frames in the air (trailing, leading); 2 x (trail + lead + 2 x pause) = frames
  v2_trail_lift, v2_lead_lift  shoulder lift, degrees
  v2_push    trailing knee push-off, degrees (outward)
  v2_overlap frames by which the next joint's move starts before the last one ends (fluid motion)
  lean       m: shortening of the far legs (weight off the stepping leg)
  height, reach, stride, trail, trim: as in crab_lab
"""
import math

MAX_STEP = 5.          # degrees per frame, every joint (servo limit 6: a margin)
CLEAR_M = .010         # the knee only moves once the foot is this far above the sand


def _air_plan(legs_in_order, trailing, g, n):
    """Start frame and air frames per leg: trailing / leading air, a pause before each step."""
    p = int(g['v2_pause'])
    start, air, t = {}, {}, 0
    for leg in legs_in_order:
        a = int(g['v2_trail_air'] if trailing[leg] else g['v2_lead_air'])
        t += p                                           # the pause first: plant, shift ...
        start[leg], air[leg] = t % n, a                  # ... then lift
        t += a
    return start, air, t


def _ramp(a, b, m):
    """m frames from a to b (the last one is b), each change at most MAX_STEP when m is large enough."""
    return [a + (b - a) * (k + 1) / m for k in range(m)] if m > 0 else []


def _vertical_swing(C, leg, s0, k0, s1, k1, a, height, out=0.):
    """a frames: up from (s0, k0) (straight, or leaning out by at most out m), across high, straight down onto
    (s1, k1); as high as the frames allow (at most height m) with no joint turning more than MAX_STEP a frame."""
    out *= 1 if C.FRONT[leg] else -1
    def fk(s, k):
        t = math.radians(s)
        sh = math.radians(k + s - 90 - C.KNEE_SHIFT)
        return (-C.L1 * math.sin(t) - C.L2 * math.sin(sh), -C.L1 * math.cos(t) - C.L2 * math.cos(sh))
    y0, z0 = fk(s0, k0)
    y1, z1 = fk(s1, k1)
    def angles(y, z):
        s, k, _ = C.ik(y, z, C.FRONT[leg])
        return s, k
    def seg(p, q, m):
        return [angles(p[0] + (q[0] - p[0]) * (j + 1) / m, p[1] + (q[1] - p[1]) * (j + 1) / m) for j in range(m)]
    def frames_for(p, q, prev):
        for m in range(1, a + 1):
            pts = seg(p, q, m)
            last, ok = prev, True
            for s, k in pts:
                if abs(s - last[0]) > MAX_STEP or abs(k - last[1]) > MAX_STEP:
                    ok = False
                    break
                last = (s, k)
            if ok:
                return m
        return a + 1
    h = height
    while h > .005:
        top = max(z0, z1) + h
        A, B = (y0 + out, top), (y1, top)
        m1 = frames_for((y0, z0), A, (s0, k0))
        m2 = frames_for(A, B, angles(*A))
        m3 = frames_for(B, (y1, z1), angles(*B))
        if m1 + m2 + m3 <= a:
            spare = a - m1 - m2 - m3
            m3 += spare                                   # spare time: put the foot down more gently
            path = seg((y0, z0), A, m1) + seg(A, B, m2) + seg(B, (y1, z1), m3)
            return [(s, k) for s, k in path]
        h -= .002
    raise ValueError(f'v2: no straight-up swing fits for {leg}')


def gait_rows(C, g, direction):
    """Frames (shoulders LF RF RB LB, knees LF RF RB LB) for the straight crab walk; returns (rows, clamps, info)."""
    global MAX_STEP
    # degrees a joint may turn per frame: 5 at 24 ms a frame; a v2 walk played at 48 ms a frame (frame_ms 48,
    # firmware ',45') may turn about twice as far per frame (v2_max_step 10)
    MAX_STEP = float(g.get('v2_max_step', 5.))
    n = int(round(g['frames']))
    LEGS, FRONT = C.LEGS, C.FRONT
    offsets = {'LF': 0., 'RF': g['phase_rf'], 'RB': g['phase_rb'], 'LB': g['phase_lb']}
    order = sorted(LEGS, key=lambda leg: offsets[leg] % 1.)
    trailing = {leg: FRONT[leg] != (direction > 0) for leg in LEGS}
    start, air, total = _air_plan(order, trailing, g, n)
    if total != n:
        raise ValueError(f'v2: 2 x (trail air + lead air + 2 x pause) must be {n} frames, is {total}')
    p = int(g['v2_pause'])
    lean = g.get('lean', 0.)
    # weight state: after the pause before leg X, the far legs of X are shortened (shorten only)
    def away(x):
        up = {}
        for o in LEGS:
            side = 1. if C.LEFT[o] == C.LEFT[x] else -1.
            end = 1. if FRONT[o] == FRONT[x] else -1.
            up[o] = max(0., -lean * (side + .6 * end) / 1.6)   # how much shorter (m)
        return up
    up = [{leg: 0. for leg in LEGS} for _ in range(n)]
    for j, x in enumerate(order):
        prev = order[j - 1]
        a0, a1 = away(prev), away(x)
        s = start[x]
        for f in range(n):                                # state from this pause until the next one
            d = (f - (s - p)) % n
            span = air[x] + p                             # until the pause before the next leg
            if d >= span:
                continue
            b = 1. if d >= p else (d + 1) / p             # the shift during the pause (linear: at most lean/p a frame)
            for leg in LEGS:
                v = a0[leg] + b * (a1[leg] - a0[leg])
                if leg == x:                              # never longer before its own lift
                    v = max(v, a0[leg])
                up[f][leg] = v
    rows = [[0] * 8 for _ in range(n)]
    clamps = 0
    info = {}
    body_v = None
    for i, leg in enumerate(LEGS):
        a = air[leg]
        stance = n - a
        lead_stance = n - int(g['v2_lead_air'])
        if body_v is None:
            body_v = g['stride'] / lead_stance            # m per frame (the leading stride sets the speed)
        stride = body_v * stance
        y0 = (g['reach'] if FRONT[leg] else -g['reach'])
        if trailing[leg]:
            y0 += (1 if FRONT[leg] else -1) * g.get('trail', 0.)
        dy, dz = C.body_trim(dict(g, pitch=0., roll=0.), leg)
        land = (start[leg] + a) % n
        def stance_angles(f):
            ph = ((f - land) % n) / stance                # 0 at landing .. 1 at lift-off
            y = y0 + direction * stride * (.5 - ph)
            z = -g['height'] + up[f][leg]
            s, k, c = C.ik(y + dy, z + dz, FRONT[leg])
            return s, k, c
        for q in range(stance):
            f = (land + q) % n
            s, k, c = stance_angles(f)
            clamps += c
            rows[f][i], rows[f][4 + i] = s, k
        # push-off (trailing): the knee alone opens outward over the last stance frames
        if trailing[leg] and g.get('v2_push', 0.) > 0:
            s_end, k_end = rows[(start[leg] - 1) % n][i], rows[(start[leg] - 1) % n][4 + i]
            dy_dk = -math.cos(math.radians(k_end + s_end - 90 - C.KNEE_SHIFT))
            dk = (1 if FRONT[leg] else -1) * (1 if dy_dk > 0 else -1)
            push = g['v2_push']
            m = math.ceil(push / MAX_STEP) + 1
            hold = int(g.get('v2_push_hold', 0))          # frames the push-off is held, finished, before the lift
            for q in range(m + hold):
                f = (start[leg] - m - hold + q) % n
                rows[f][4 + i] += dk * push * min(q + 1, m) / m
        f0, f1 = (start[leg] - 1) % n, land
        s0, k0 = rows[f0][i], rows[f0][4 + i]
        s1, k1 = rows[f1][i], rows[f1][4 + i]
        if trailing[leg] and g.get('v2_trail_vertical'):
            # Milan 18 Dec: the trailing lower leg must not swing out. The foot goes straight up out of the sand, moves
            # over to above its landing point high up, and goes straight down: both joints together, every frame
            # within MAX_STEP (planned frame by frame, nothing smoothed afterwards)
            path = _vertical_swing(C, leg, s0, k0, s1, k1, a, g['v2_trail_vertical'] / 100,
                                   g.get('v2_trail_out', 0.) / 1000)
            for q, (s, k) in enumerate(path):
                f = (start[leg] + q) % n
                rows[f][i], rows[f][4 + i] = s, k
            info[leg] = {'trailing': True, 'start': start[leg], 'air': a, 'lift_deg': 0, 'knee_from': 0,
                         'down_from': 0, 'overlap': 0, 'vertical': True}
            continue
        sign = -1 if FRONT[leg] else 1                    # shoulder turning that lifts the foot
        lift = g['v2_trail_lift'] if trailing[leg] else g['v2_lead_lift']
        (lo, hi), _ = C.leg_limits(leg)
        ov = int(g.get('v2_overlap', 0))
        def fk_z(s, k):
            t = math.radians(s)
            sh = math.radians(k + s - 90 - C.KNEE_SHIFT)
            return -C.L1 * math.cos(t) - C.L2 * math.cos(sh)
        ground = max(fk_z(s0, k0), fk_z(s1, k1))
        best = None
        while lift > 0:
            top = min(hi, max(lo, s0 + sign * lift))
            nu = math.ceil(abs(top - s0) / MAX_STEP)
            nk = math.ceil(abs(k1 - k0) / MAX_STEP)
            nd = math.ceil(abs(top - s1) / MAX_STEP)
            for o in range(min(ov, nu, nk, nd), -1, -1):   # most overlap that keeps the knee rule
                kst = max(nu - o, 0)                      # knee starts here
                while True:
                    dst = max(nu, kst + nk - o)           # shoulder down starts here (after the top is reached)
                    if dst + nd > a:
                        break
                    sh = _ramp(s0, top, nu) + [top] * (a - nu)
                    for q, v in enumerate(_ramp(top, s1, nd)):
                        if dst + q < a:
                            sh[dst + q] = v
                    for q in range(dst + nd, a):
                        sh[q] = s1
                    kn = [k0] * kst + _ramp(k0, k1, nk) + [k1] * a
                    kn = kn[:a]
                    # the knee moves only while the foot is CLEAR_M above the sand
                    low = [fk_z(sh[q], kn[q]) - ground < CLEAR_M for q in range(a)]
                    moving = [abs(kn[q] - (kn[q - 1] if q else k0)) > .01 for q in range(a)]
                    if not any(lw and mv for lw, mv in zip(low, moving)):
                        best = (lift, sh, kn, kst, dst, o)
                        break
                    kst += 1
                if best:
                    break
            if best:
                break
            lift -= 1
        if not best:
            raise ValueError(f'v2: no swing fits for {leg}')
        lift, sh, kn, kst, dst, o = best
        for q in range(a):
            f = (start[leg] + q) % n
            rows[f][i], rows[f][4 + i] = sh[q], kn[q]
        info[leg] = {'trailing': trailing[leg], 'start': start[leg], 'air': a, 'lift_deg': lift, 'knee_from': kst,
                     'down_from': dst, 'overlap': o}
    out = []
    for r in rows:
        row = []
        for i, leg in enumerate(LEGS):
            (lo, hi), (klo, khi) = C.leg_limits(leg)
            klo, khi = max(klo, C.knee_range()[0]), min(khi, C.knee_range()[1])
            if g.get('v2_knee_margin'):                   # stay a few degrees inside the Studio's joint limits
                klo, khi = klo + g['v2_knee_margin'], khi - g['v2_knee_margin']
            s, k = min(hi, max(lo, r[i])), min(khi, max(klo, r[4 + i]))
            clamps += (abs(s - r[i]) > .5) + (abs(k - r[4 + i]) > .5)
            row.append((i, s, k))
        o = [0] * 8
        for i, s, k in row:
            o[i], o[4 + i] = round(s), round(k)
        out.append(o)
    worst = max(abs(out[f][j] - out[f - 1][j]) for f in range(n) for j in range(8))
    info['max_step'] = worst
    return out, clamps, info
