"""Bittle X crab parts: claw arm (2 servos), claw pincer and crab shell. Geometry only; run build.py to export.

All numbers are millimetres. Coordinates for placing parts on the robot use Bittle's body frame:
x = dog's right, y = dog's head, z = up, origin = body centre (same as the simulator's base link).

Parts
  neck_yoke     link 1: grips the head servo (servo 0, turns like the head did) and carries the elbow servo
                at the height of the front hips, outboard of the left front leg (the crab's right front leg).
  forearm_claw  link 2: bolts to the elbow servo arm, carries the fixed jaw of the claw.
  pincer        the moving jaw: pivots on an M2 screw, a rubber band / spring closes it, a wire on its tail opens it.
  crab_shell    slips over Bittle's black back cover (sits on the cover's sloped sides), with two eye stalks.
  crab_eye      x2, black eyes pressed onto the stalks.
  fit_test      small coupon to check the servo pocket and servo-arm pocket before printing the big parts.
"""
import math

import cadquery as cq
import numpy as np
from shapely.geometry import Point, LineString, Polygon
from shapely.ops import unary_union

# ---- Petoi servo (P1S / P1L), measured from Petoi's official Bittle model (ros_opencat) -- check with calipers
SERVO_L = 24.2        # long side of the servo body
SERVO_W = 12.2        # thin side
SERVO_H = 23.7        # body height along the output shaft (top face to bottom), without the output boss
SHAFT_FROM_END = 6.1  # output shaft centre to the nearest short end
BOSS_H = 3.5          # output boss above the top face
EAR_EACH = 4.4        # mounting ears past each short end (Petoi's model shows ears; pockets get a slot for them,
EAR_DEPTH = 10.8      # ears sit within this depth below the top face. If your servo has no ears the slot stays empty)
FIT = 0.25            # clearance per side in servo pockets
EAR_SCREW = 2.0       # ear screw hole centre past the end of the servo body
WALL = 2.2            # cradle wall
# Petoi servo arm (the one-sided arm that comes with the servo), from the pocket in Bittle's leg shells
HORN_HUB_R = 4.3      # hub radius
HORN_ARM_W = 8.4      # arm width
HORN_ARM_L = 8.3      # arm length from the shaft centre
HORN_T = 2.4          # pocket depth
SCREW_CLEAR = 2.3     # M2 clearance hole
SCREW_PILOT = 1.7     # M2 self-tapping pilot hole
SCREW_HEAD = 4.4      # M2 head counterbore

# ---- where things sit on the robot (body frame, mm) ----------------------------------------------------
NECK = np.array([0.277, 47.725, 11.839])          # head servo axis point (simulator neck-joint origin)
NECK_AXIS = np.array([0.0, 0.5, 0.866025])        # head servo axis, tilted 30 deg forward
NECK_FWD = np.array([0.0, 0.866025, -0.5])        # head "forward" at angle 0
LEG_OUTER_X = -56.1                               # outer face of the left front thigh shell
LEG_GAP = 6.0                                     # clearance between the elbow pod and the thigh
ELBOW = np.array([LEG_OUTER_X - LEG_GAP - WALL - SERVO_H - 0.3, 62.0, -2.0])   # elbow servo top face centre
ELBOW_AXIS = np.array([-1.0, 0.0, 0.0])           # elbow servo output points outward (dog's left)
FOREARM_IN = BOSS_H + 0.2                          # forearm inner face, measured outward from the servo top face
FOREARM_T = 6.0
CLAW_T = 10.0
SHELL_BOTTOM_Z = 17.0                             # underside of the shell skirt (frame top is 15.6)
COVER_Z = 12.51                                   # cover origin height in the body frame

# =========================================================================================== helpers
def frame(origin, xdir, zdir):
    return cq.Plane(origin=tuple(map(float, origin)), xDir=tuple(map(float, xdir)), normal=tuple(map(float, zdir)))


def place(shape, origin, xdir, zdir):
    """Move a shape built in local coordinates to a frame given in body coordinates."""
    loc = cq.Location(frame(origin, xdir, zdir))
    return shape.moved(loc)


def poly_to_solid(poly, z0, z1, smooth=True, spacing=0.9):
    """Extrude a shapely polygon (with holes) between z0 and z1 in the local XY plane."""
    def ring(coords):
        pts = [(float(x), float(y)) for x, y in list(coords)[:-1]]
        # thin the points so the spline stays smooth
        out = [pts[0]]
        for p in pts[1:]:
            if math.dist(p, out[-1]) > spacing:
                out.append(p)
        if math.dist(out[0], out[-1]) < spacing:
            out.pop()
        return out
    wp = cq.Workplane('XY', origin=(0, 0, z0))
    outer = ring(poly.exterior.coords)
    w = wp.spline(outer, periodic=True).close() if smooth else wp.polyline(outer).close()
    solid = w.extrude(z1 - z0)
    for hole in poly.interiors:
        pts = ring(hole.coords)
        h = cq.Workplane('XY', origin=(0, 0, z0 - 1))
        h = (h.spline(pts, periodic=True).close() if smooth else h.polyline(pts).close()).extrude(z1 - z0 + 2)
        solid = solid.cut(h)
    return solid


def capsule(a, b, r):
    return LineString([a, b]).buffer(r, quad_segs=24)


def rounded(poly, r):
    """Round every corner of a shapely shape (convex and concave)."""
    return poly.buffer(r, quad_segs=16).buffer(-2 * r, quad_segs=16).buffer(r, quad_segs=16)


def cyl(x, y, r, z0, z1):
    return cq.Workplane('XY', origin=(x, y, z0)).circle(r).extrude(z1 - z0)


def box(x0, x1, y0, y1, z0, z1):
    return cq.Workplane('XY').box(x1 - x0, y1 - y0, z1 - z0, centered=False).translate((x0, y0, z0))


def servo_cradle(wall=None):
    """Pocket for a Petoi servo in local coords: shaft on the origin, top face at z=0, body below (z<0),
    long side along +x (shaft SHAFT_FROM_END from the -x end). Returns (outer, pocket)."""
    x0, x1 = -SHAFT_FROM_END - FIT, SERVO_L - SHAFT_FROM_END + FIT
    y0, y1 = -SERVO_W / 2 - FIT, SERVO_W / 2 + FIT
    zb = -SERVO_H - FIT
    e0, e1 = x0 - EAR_EACH, x1 + EAR_EACH
    W = WALL if wall is None else wall
    outer = (cq.Workplane('XY').box(e1 - e0 + 2 * W, y1 - y0 + 2 * W, -zb + W - 0.5, centered=False)
             .translate((e0 - W, y0 - W, zb - W)).edges('|Z').fillet(3.4).edges('<Z').fillet(2.6))
    pocket = box(x0, x1, y0, y1, zb, 10).union(box(e0, e1, y0, y1, -EAR_DEPTH, 10))
    cable = box(x1 - 1, x1 + WALL + 1, -3.2, 3.2, zb - 0.01, zb + 6)          # cable exit, far end, bottom
    holes = None
    for xs in (2.0, SERVO_L - SHAFT_FROM_END - 6.0):                            # two M2 pinch screws, +y wall
        h = (cq.Workplane('XZ', origin=(xs, 0, -SERVO_H / 2)).circle(SCREW_PILOT / 2).extrude(-(y1 + WALL + 1)))
        holes = h if holes is None else holes.union(h)
    # two M2 self-tapping screws through the servo's ears into the shelf they rest on (put in from the output side,
    # before the servo arm goes on). Holes 2 mm past each end of the body, in the middle of the ear.
    for xe in (-SHAFT_FROM_END - EAR_SCREW, SERVO_L - SHAFT_FROM_END + EAR_SCREW):
        holes = holes.union(cyl(xe, 0, SCREW_PILOT / 2, -EAR_DEPTH - 6.0, -EAR_DEPTH + 0.1))      # M2 x 6
    return outer, pocket.union(cable).union(holes)


# ====================================================================================== neck yoke
def sweep_tube(points, rx, ry):
    """Smooth elliptic tube along a spline through body-frame points (Bittle-like rounded arm)."""
    pts = [cq.Vector(*map(float, p)) for p in points]
    path = cq.Wire.assembleEdges([cq.Edge.makeSpline(pts)])
    t0 = (pts[1] - pts[0]).normalized()
    up = cq.Vector(0, 0, 1)
    xd = up.cross(t0).normalized() if abs(t0.dot(up)) < 0.95 else cq.Vector(1, 0, 0)
    plane = cq.Plane(origin=pts[0], xDir=xd, normal=t0)
    return cq.Workplane(plane).ellipse(rx, ry).sweep(cq.Workplane().add(path), isFrenet=False, transition='round')


def neck_yoke():
    # --- head servo cradle: z = servo shaft (toward the neck mount = down), body above, x = head forward
    outer_h, pocket_h = servo_cradle()
    flip = cq.Location(cq.Vector(0, 0, 0), cq.Vector(1, 0, 0), 180)
    outer_h = place(outer_h.val().moved(flip), NECK, NECK_FWD, NECK_AXIS)
    pocket_h = place(pocket_h.val().moved(flip), NECK, NECK_FWD, NECK_AXIS)
    trim = place(cq.Workplane('XY').box(90, 90, 40).translate((0, 0, -20 + 3.0)).val(), NECK, NECK_FWD, NECK_AXIS)
    cradle = cq.Workplane().add(outer_h).cut(trim)

    # --- elbow servo pod: shaft on ELBOW, top face outward (-x), body inward, long side forward (+y)
    outer_e, pocket_e = servo_cradle()
    outer_e = place(outer_e.val(), ELBOW, (0, 1, 0), ELBOW_AXIS)
    pocket_e = place(pocket_e.val(), ELBOW, (0, 1, 0), ELBOW_AXIS)
    # round collar around the elbow output, like the servo bosses on Bittle's frame
    collar = place(cq.Workplane('XY').circle(10.5).circle(5.2).extrude(1.6).val(), ELBOW + np.array([0.6, 0, 0]),
                   (0, 1, 0), ELBOW_AXIS)
    pod = cq.Workplane().add(outer_e).union(cq.Workplane().add(collar))

    # --- shoulder arm: a smooth arch from the cradle's front over the left front hip down onto the pod.
    # stays in front of the body frame (y > 64.6) and above the hip (z > 6.3)
    path = [(-6.0, 62.5, 21.5), (-24.0, 70.0, 23.0), (-46.0, 74.0, 18.0), (-66.0, 72.0, 10.0), (ELBOW[0] + 12.0, 70.0, 4.0)]
    arm = sweep_tube(path, 6.8, 4.2)
    root = cq.Workplane('XY').sphere(7.0).translate(path[0])
    yoke = cradle.union(arm).union(root).union(pod)
    yoke = yoke.cut(cq.Workplane().add(pocket_h)).cut(cq.Workplane().add(pocket_e))
    yoke = yoke.cut(box(-14, 14, 36, 64.8, -20, 14.8))       # stay out of the frame / neck mount
    # zip-tie slots (2.5 mm ties) through the arm for the elbow and pincer servo cables: one near the elbow, one near
    # the neck; the cables run along the arm to the body
    for k in (1, 2):
        a, b = np.array(path[k - 1], float), np.array(path[k + 1], float)
        t = (b - a) / np.linalg.norm(b - a)
        side = np.cross([0, 0, 1.0], t)
        slot = cq.Workplane('XY').box(3.4, 1.6, 30).val()
        slot = place(slot, np.array(path[k], float), t, (0, 0, 1))
        yoke = yoke.cut(cq.Workplane().add(slot))
    solids = sorted(yoke.val().Solids(), key=lambda s: s.Volume(), reverse=True)
    if len(solids) > 1:
        print(f'neck_yoke: dropped {len(solids) - 1} loose piece(s) of {sum(s.Volume() for s in solids[1:]):.0f} mm3')
    return cq.Workplane().add(solids[0])


# ============================================================================== forearm + claw
# 2D design in the forearm plane: u = along the forearm away from the elbow, v = up (body +z at elbow 0)
PIVOT = (61.0, -10.0)         # pincer pivot (M2 screw)
TAIL = (52.0, -19.5)          # wire hole on the pincer tail: pull it toward the elbow to open
POST_FIXED = (47.0, 11.0)     # rubber band / spring post on the palm
POST_PINCER = (70.5, -9.0)    # rubber band / spring post on the pincer: a band between the posts closes the claw
OPEN_DEG = 40                 # how far the pincer can open


def arc_banana(c, r, a0, a1, w0, w1, n=40):
    """Tapered curved finger: circles along an arc from angle a0 to a1 (deg), width w0 -> w1."""
    parts = []
    for t in np.linspace(0, 1, n):
        a = math.radians(a0 + (a1 - a0) * t)
        parts.append(Point(c[0] + r * math.cos(a), c[1] + r * math.sin(a)).buffer((w0 + (w1 - w0) * t) / 2, quad_segs=12))
    return unary_union(parts)


def ellipse(c, a, b, n=120):
    return Polygon([(c[0] + a * math.cos(t), c[1] + b * math.sin(t)) for t in np.linspace(0, 2 * math.pi, n)])


def claw_outlines():
    forearm = capsule((0, 0), (34, 0), 8.0).union(Point(0, 0).buffer(9.5, quad_segs=32))
    palm = ellipse((51, 0.5), 17.0, 15.0)
    # upper (fixed) jaw: a big rounded hook from the top of the palm down to the tip
    upper = arc_banana((64, -6), 19.0, 104, 2, 12.0, 6.6)
    upper_teeth = unary_union([Point(64 + 13.2 * math.cos(math.radians(a)), -6 + 13.2 * math.sin(math.radians(a))).buffer(1.8)
                               for a in (24, 44, 64)])
    fixed = rounded(unary_union([forearm, palm, upper, upper_teeth]), 1.4)
    guides = unary_union([capsule((u, -7.5), (u, -10.5), 2.6) for u in (12, 26)])
    fixed = unary_union([fixed, guides])
    # lower (moving) jaw: curls up to meet the upper tip
    lower = arc_banana((66.5, 8.5), 19.0, 250, 334, 9.6, 5.6)
    lower_teeth = unary_union([Point(66.5 + 14.6 * math.cos(math.radians(a)), 8.5 + 14.6 * math.sin(math.radians(a))).buffer(1.5)
                               for a in (286, 304, 322)])
    hub = Point(PIVOT).buffer(6.0)
    tail = capsule(PIVOT, TAIL, 4.0)
    post_root = Point(POST_PINCER).buffer(3.4)
    pincer = rounded(unary_union([lower, lower_teeth, hub, tail, post_root]), 1.0)
    return fixed, pincer


def forearm_claw_local():
    fixed, pincer = claw_outlines()
    z_in = FOREARM_IN
    half = z_in + CLAW_T / 2
    # inner layer everywhere; outer layer only where the pincer never sweeps
    inner = poly_to_solid(fixed, z_in, half, smooth=False, spacing=0.5)
    sweep = unary_union([rotate_poly(pincer, PIVOT, -a) for a in np.linspace(-2, OPEN_DEG + 2, 12)]).buffer(0.8)
    outer2d = fixed.difference(sweep).buffer(-0.6).buffer(0.6)
    forearm_zone = capsule((0, 0), (34, 0), 8.0).union(Polygon([(-12, -13), (33, -13), (33, 13), (-12, 13)]))
    claw_outer = outer2d.difference(forearm_zone.buffer(-2.0)).buffer(-0.3).buffer(0.3)   # 2 mm overlap with the arm
    arm_outer = outer2d.intersection(forearm_zone)
    arm_outer = max(arm_outer.geoms, key=lambda g: g.area) if arm_outer.geom_type == 'MultiPolygon' else arm_outer
    body = inner.union(poly_to_solid(arm_outer, z_in, z_in + FOREARM_T, smooth=False, spacing=0.5))      # full-depth overlap: robust boolean
    claw_parts = claw_outer.geoms if claw_outer.geom_type == 'MultiPolygon' else [claw_outer]
    for g in claw_parts:
        if g.area > 4:
            body = body.union(poly_to_solid(g, z_in, z_in + CLAW_T, smooth=False, spacing=0.5))
    # elbow hub: stepped boss like Bittle's leg shells
    body = body.union(cyl(0, 0, 8.6, z_in + FOREARM_T - 0.3, z_in + FOREARM_T + 1.5))
    # servo arm pocket on the inner face + horn screw with counterbore on the outside
    horn = (cq.Workplane('XY', origin=(0, 0, z_in - 1)).circle(HORN_HUB_R + 0.15).extrude(HORN_T + 1)
            .union(box(0, HORN_ARM_L + 0.2, -HORN_ARM_W / 2 - 0.15, HORN_ARM_W / 2 + 0.15, z_in - 1, z_in + HORN_T)))
    body = body.cut(horn).cut(cyl(0, 0, SCREW_CLEAR / 2, z_in - 1, z_in + 20))
    body = body.cut(cyl(0, 0, SCREW_HEAD / 2 + 0.2, z_in + HORN_T + 1.2, z_in + 20))   # servo-arm screw (M2x8) head
    body = body.cut(cq.Workplane('XY', origin=(0, 0, z_in + FOREARM_T + 1.0)).circle(7.6).circle(6.8).extrude(1))   # ring like Bittle's joints
    # pincer pivot (M2 self-tapping), band post, wire guide holes
    body = body.cut(cyl(*PIVOT, SCREW_PILOT / 2, z_in - 1, z_in + 20))
    body = body.union(cyl(*POST_FIXED, 1.5, z_in + CLAW_T - 0.1, z_in + CLAW_T + 3.5))
    body = body.union(cyl(*POST_FIXED, 2.2, z_in + CLAW_T + 2.8, z_in + CLAW_T + 3.8))
    for u in (12, 26):
        body = body.cut(cq.Workplane('XY', origin=(u, -9.2, z_in - 1)).circle(0.9).extrude(CLAW_T + 2))
    return body


def rotate_poly(poly, centre, deg):
    from shapely import affinity
    return affinity.rotate(poly, deg, origin=centre)


def pincer_local():
    _, pincer = claw_outlines()
    z0 = FOREARM_IN + CLAW_T / 2 + 0.2
    body = poly_to_solid(pincer, z0, FOREARM_IN + CLAW_T, smooth=False, spacing=0.5)
    body = body.cut(cyl(*PIVOT, SCREW_CLEAR / 2, z0 - 1, z0 + 10))
    body = body.cut(cyl(*PIVOT, SCREW_HEAD / 2 + 0.2, FOREARM_IN + CLAW_T - 1.0, z0 + 10))
    body = body.cut(cyl(*TAIL, 0.7, z0 - 1, z0 + 10))                  # wire hole (0.5-1 mm steel wire)
    body = body.union(cyl(*POST_PINCER, 1.5, FOREARM_IN + CLAW_T - 0.1, FOREARM_IN + CLAW_T + 3.5))
    body = body.union(cyl(*POST_PINCER, 2.2, FOREARM_IN + CLAW_T + 3.0, FOREARM_IN + CLAW_T + 3.8))
    return body


# ================================================================================== crab shell
SHELL_C = (0.0, -12.0)        # centre of the oval (body x, y)
SHELL_A = 44.0                # half width across the body (x): crab front-to-back
SHELL_B = 50.0                # half length along the body (y): crab left-to-right
SHELL_TOP = 37.0              # top of the dome (body z)
EYE_X = -24.0                 # eye stalks toward the crab's front (dog's left, -x)
EYE_DY = 13.0


def shell_height(x, y):
    """Dome surface height above SHELL_BOTTOM_Z (super-ellipse dome)."""
    rx, ry = (x - SHELL_C[0]) / SHELL_A, (y - SHELL_C[1]) / SHELL_B
    r = (abs(rx) ** 2.4 + abs(ry) ** 2.4) ** (1 / 2.4)
    return (SHELL_TOP - SHELL_BOTTOM_Z) * max(0.0, 1 - r ** 2.2) ** 0.55


def crab_shell():
    # dome: stacked super-ellipse slices lofted together
    H = SHELL_TOP - SHELL_BOTTOM_Z
    zs = list(SHELL_BOTTOM_Z + H * np.array([0, .18, .35, .5, .62, .72, .8, .87, .92, .96, .985]))
    wires = []
    for z in zs:
        h = (z - SHELL_BOTTOM_Z) / H
        s = (1 - (h ** (1 / 0.55))) ** (1 / 2.2)                      # radius factor at this height
        s = max(s, 0.08)
        pts = []
        for t in np.linspace(0, 2 * math.pi, 64, endpoint=False):
            c, sn = math.cos(t), math.sin(t)
            r = 1 / ((abs(c) ** 2.4 + abs(sn) ** 2.4) ** (1 / 2.4))
            pts.append((SHELL_C[0] + SHELL_A * s * r * c, SHELL_C[1] + SHELL_B * s * r * sn, z))
        wires.append(cq.Wire.makePolygon([cq.Vector(*p) for p in pts], close=True))
    # use splines for a smooth surface
    wires = [cq.Wire.assembleEdges([cq.Edge.makeSpline([cq.Vector(*v.toTuple()) for v in w.Vertices()] , periodic=True)])
             for w in wires]
    dome = cq.Workplane().add(cq.Solid.makeLoft(wires, True))
    # skirt band: a 3 mm step at the rim (Bittle's stepped edge)
    band = poly_to_solid(Polygon([(SHELL_C[0] + (SHELL_A + 1.2) * math.cos(t) / ((abs(math.cos(t)) ** 2.4 + abs(math.sin(t)) ** 2.4) ** (1 / 2.4)),
                                   SHELL_C[1] + (SHELL_B + 1.2) * math.sin(t) / ((abs(math.cos(t)) ** 2.4 + abs(math.sin(t)) ** 2.4) ** (1 / 2.4)))
                                  for t in np.linspace(0, 2 * math.pi, 96, endpoint=False)]), SHELL_BOTTOM_Z, SHELL_BOTTOM_Z + 3.0)
    shell = dome.union(band)
    # eye stalks
    for dy in (-EYE_DY, EYE_DY):
        x, y = EYE_X, SHELL_C[1] + dy
        z0 = SHELL_BOTTOM_Z + shell_height(x, y) - 3
        stalk = cq.Workplane('XY', origin=(x, y, z0)).circle(4.6).extrude(11).faces('>Z').edges().fillet(1.4)
        shell = shell.union(stalk).union(cyl(x, y, 1.5, z0 + 10.5, z0 + 15.0))     # peg for the eye
    # little bumps along the crab's front edge (cute carapace spines)
    for dy in (-30, -20, 20, 30):
        x = SHELL_C[0] - SHELL_A * 0.93
        y = SHELL_C[1] + dy
        z = SHELL_BOTTOM_Z + 3.0
        shell = shell.union(cq.Workplane('XY').sphere(3.0).translate((x - 1.2, y, z)))
    # cavity: slips over the cover's sloped sides (cover outline measured at cover z 4.5 and 10.3)
    cx, cy = 0.14 - 0.68, -0.73
    def rr_wire(w, h, r, z):
        poly = Polygon([(-w / 2 + r, -h / 2 + r), (w / 2 - r, -h / 2 + r), (w / 2 - r, h / 2 - r), (-w / 2 + r, h / 2 - r)]).buffer(r, quad_segs=8)
        pts = [cq.Vector(cx + x, cy + y, z) for x, y in list(poly.exterior.coords)[:-1]]
        return cq.Wire.makePolygon(pts, close=True)
    levels = [(62.4, 67.1, 9.0, SHELL_BOTTOM_Z - 1.0),
              (61.9, 66.6, 9.0, COVER_Z + 4.5),
              (47.2, 44.4, 6.0, COVER_Z + 10.3),
              (47.2, 44.4, 6.0, COVER_Z + 10.9)]
    cav = cq.Solid.makeLoft([rr_wire(*l) for l in levels], True)
    shell = shell.cut(cq.Workplane().add(cav))
    # notch so the claw arm's head-servo cradle can swing past the shell (neck -15..+45 deg, 2 mm clearance)
    big, _ = servo_cradle(wall=WALL + 2.0)
    flip = cq.Location(cq.Vector(0, 0, 0), cq.Vector(1, 0, 0), 180)
    for a in range(-15, 46, 5):
        c = place(big.val().moved(flip), NECK, NECK_FWD, NECK_AXIS)
        c = c.rotate(cq.Vector(*NECK), cq.Vector(*(NECK + NECK_AXIS)), a)
        shell = shell.cut(cq.Workplane().add(c))
    return shell


def crab_eye():
    """Black eye, pushed onto the stalk peg (a drop of glue). Flat side down, highlights facing -x (the crab's front)."""
    ell = cq.Solid.makeSphere(1.0, angleDegrees1=-90, angleDegrees2=90)
    ell = ell.transformGeometry(cq.Matrix([[6.2, 0, 0, 0], [0, 5.6, 0, 0], [0, 0, 8.4, 7.6]]))
    eye = cq.Workplane().add(ell).cut(box(-10, 10, -10, 10, -10, 0.6))
    eye = eye.cut(cyl(0, 0, 1.5 + 0.12, 0.0, 0.6 + 4.6))                  # socket for the stalk peg
    eye = eye.translate((0, 0, -0.6))
    for (dy, z, r) in ((-1.8, 11.0, 1.6), (0.6, 7.8, 0.95)):
        eye = eye.cut(cq.Workplane('YZ', origin=(-8, dy, z)).circle(r).extrude(4.2))
    return eye


def fit_test():
    """Servo pocket ring + servo-arm pocket, 3 mm tall: print it, push the servo and its arm in."""
    outer, pocket = servo_cradle()
    ring = outer.cut(pocket).intersect(box(-20, 30, -20, 20, -6, 1))
    plate = cq.Workplane('XY').circle(9.5).extrude(4).translate((40, 0, 0))
    horn = (cq.Workplane('XY', origin=(40, 0, -1)).circle(HORN_HUB_R + 0.15).extrude(HORN_T + 1)
            .union(box(40, 40 + HORN_ARM_L + 0.2, -HORN_ARM_W / 2 - 0.15, HORN_ARM_W / 2 + 0.15, -1, HORN_T)))
    plate = plate.union(box(40, 40 + 14, -6, 6, 0, 4)).cut(horn).cut(cyl(40, 0, SCREW_CLEAR / 2, -1, 10))
    return ring.union(plate)
