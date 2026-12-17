"""Crab-arm sculpt v1 (Milan: 'volume, more crab-like sculpting'). Same joints and functional cuts as arm_v6.
Plate A -> merus: lofted half-ellipse shell, flat inner face on the shoulder spline (prints on that face, no
supports), domed outer face, swollen knee at the elbow end, blunt spines on the top edge, tubercles on the dome.
Plate B -> carpus: arm_v6 B with rounded edges (its outer face carries the A-B screw heads; the claw swings 2 mm
above it, so it can't grow that way)."""
import numpy as np, cadquery as cq
from shapely.geometry import Polygon
import arm_v6 as A, p1s as S

ZC, Y0, Y1 = A.ZC, A.Y0, A.Y1
XE = A.a_end_x(ZC)


def prof(x):
    t = np.clip(x / (XE - 4), 0, 1)
    top = ZC + 9.5 + 6.0 * np.sin(np.pi * min(t * 0.85, 1))
    bot = ZC - 9.5 + 3.5 * np.sin(np.pi * t) ** 1.5 - 1.0 * t
    d = 7.0 + 7.0 * np.sin(np.pi * min(t * 0.8, 1)) ** 0.7          # dome height over the inner face
    return top, bot, d


def section(x, n=24):
    top, bot, d = prof(x)
    zc, az = (top + bot) / 2, (top - bot) / 2
    th = np.linspace(np.pi / 2, -np.pi / 2, n)
    pts = [(Y0 + d * np.cos(a), zc + az * np.sin(a)) for a in th]          # (y, z) half ellipse, flat side at Y0
    return cq.Workplane('YZ', origin=(x, 0, 0)).moveTo(Y0, zc + az).spline(pts[1:-1] + [(Y0, zc - az)], includeCurrent=True).close()


def merus():
    xs = np.linspace(4.0, XE - 10.0, 9)
    wires = [section(x).wires().val() for x in xs]
    body = cq.Workplane().add(cq.Solid.makeLoft(wires, False))
    hub = cq.Workplane('XZ', origin=(0, Y0, 0)).center(0, ZC).circle(10.5).extrude(-(Y1 - Y0 + 3.0))
    hub = hub.faces('>Y').edges().fillet(4.0)
    tk, bk, dk = prof(XE)
    knee = cq.Workplane().add(cq.Solid.makeSphere(1.0)).val().scale(1.0)
    kz = ZC + 4.0
    kn = cq.Workplane('XZ', origin=(0, Y0, 0)).center(XE + 3, kz).ellipse(12.0, 14.0).extrude(-dk * 0.55)
    kn = kn.faces('>Y').edges().fillet(dk * 0.5)
    body = body.union(hub).union(kn)
    # spines along the top edge, flat-sided (print on the inner face)
    for x in np.linspace(-16, -70, 5):
        top, _, d = prof(x)
        tri = [(x + 3.5, top - 3.0), (x - 2.5, top + 4.0), (x - 4.0, top - 3.0)]
        sp = cq.Workplane('XZ', origin=(0, Y0, 0)).polyline(tri).close().extrude(-(0.55 * d))
        try:
            sp = sp.edges('|Y').fillet(0.8)
        except Exception:
            pass
        body = body.union(sp)
    # tubercles on the dome
    for x, fz in [(-25, .35), (-38, -.2), (-50, .3), (-60, -.3), (-70, .25), (-32, .7), (-56, .75)]:
        top, bot, d = prof(x)
        zc, az = (top + bot) / 2, (top - bot) / 2
        a = np.arcsin(np.clip(fz, -1, 1)); y = Y0 + d * np.cos(a); z = zc + az * np.sin(a)
        body = body.union(cq.Workplane().add(cq.Solid.makeSphere(1.6, cq.Vector(x, y - 0.6, z))))
    # cut at B's inner face plane
    za, zb = -50, 80
    pts = [(A.a_end_x(za), za), (A.a_end_x(zb), zb), (-300, zb), (-300, za)]
    cut = cq.Workplane('XZ', origin=(0, Y0 - 1, 0)).polyline(pts).close().extrude(-40)
    body = body.cut(cut)
    # functional cuts, as plate A
    sock = S.spline_socket(A.FACE)
    body = body.cut(cq.Workplane().add(sock.val().moved(A.V1.sh_loc())))
    for p in A.joint_pts():
        q = A.to_servo(p)
        h = cq.Workplane('XY', origin=(q[0], q[1], A.B_Z[0] - 6.0)).circle(2.1 / 2).extrude(6.1)
        body = body.cut(A.to_body(h))
    return body


def carpus():
    b = A.plate_b_local()
    try:
        b = b.faces('<Z or >Z').edges().fillet(1.5)
    except Exception as e:
        print('B fillet failed', e)
    return A.to_body(b)


if __name__ == '__main__':
    m = merus(); print('merus', m.val().isValid(), round(m.val().Volume()), [round(v, 1) for v in (lambda b: (b.xmin, b.ymin, b.zmin, b.xmax, b.ymax, b.zmax))(m.val().BoundingBox())])
    cq.exporters.export(m, '/tmp/merus.step')
    b = carpus(); print('carpus', b.val().isValid(), round(b.val().Volume()))
    cq.exporters.export(b, '/tmp/carpus.step')


# ---- carpus v2: domed band on B's outer face beyond the claw's sweep (claw stays at z_s >= 4 within r 41) ----
R_FREE = 45.0


def _path():
    o, jc = A.b_2d()
    P = np.array([(jc[0], jc[1] - 2), (jc[0] + 2, jc[1] - 25), (32.0, 34.0)], float)
    t = np.linspace(0, 1, 200)
    # quadratic Bezier-ish smooth path through the band's points
    p = ((1 - t) ** 2)[:, None] * P[0] + (2 * (1 - t) * t)[:, None] * P[1] + (t ** 2)[:, None] * P[2]
    r = np.hypot(p[:, 0], p[:, 1]); p = p[r >= R_FREE]
    return p, jc


def carpus_dome():
    p, jc = _path()
    z0 = A.B_Z[1] - 0.3
    L = np.r_[0, np.cumsum(np.linalg.norm(np.diff(p, axis=0), axis=1))]
    secs = []
    for s in np.linspace(0, L[-1] - 0.5, 8):
        i = np.searchsorted(L, s); i = min(max(i, 1), len(p) - 1)
        c = p[i]; tdir = p[i] - p[i - 1]; tdir /= np.linalg.norm(tdir); nrm = np.array([-tdir[1], tdir[0]])
        f = s / L[-1]
        h = 9.0 * (1 - f ** 2.5) + 1.2          # tall at the knee end, fades toward the servo
        w = 8.5 - 1.5 * f
        th = np.linspace(0, np.pi, 20)
        pts = [cq.Vector(*(c + nrm * w * np.cos(a)), z0 + h * np.sin(a)) for a in th]
        e = cq.Edge.makeSpline(pts); l = cq.Edge.makeLine(pts[-1], pts[0])
        secs.append(cq.Wire.assembleEdges([e, l]))
    dome = cq.Workplane().add(cq.Solid.makeLoft(secs, False))
    knob = cq.Workplane().add(cq.Solid.makeSphere(9.5, cq.Vector(p[0][0], p[0][1], z0)))
    knob = knob.intersect(cq.Workplane('XY', origin=(0, 0, z0)).rect(400, 400).extrude(30))
    dome = dome.union(knob)
    for k, (x, y) in enumerate([(50, 60), (45, 52), (40, 45)]):   # tubercles
        pass
    return dome


def carpus2():
    b = A.plate_b_local().union(carpus_dome())
    o, _ = A.b_2d()
    # keep inside B's outline (lofted dome must not hang past the plate edge)
    pts = [(float(a), float(c)) for a, c in list(o.exterior.coords)[:-1]]
    b = b.intersect(cq.Workplane('XY', origin=(0, 0, A.B_Z[0] - 1)).polyline(pts).close().extrude(40))
    for pj in A.joint_pts():                       # screw-head access through the dome
        q = A.to_servo(pj)
        b = b.cut(cq.Workplane('XY', origin=(q[0], q[1], A.B_Z[1] - 2.5)).circle(3.0).extrude(30))
    return A.to_body(b)
