"""Smooth TPU sock (v14): same shape and fit as claw_v12.soft_sock, but built from real smooth surfaces
(B-spline outlines, lofted round edges) instead of 0.2 mm stacked slices. Clean STL in any print orientation."""
import numpy as np
import cadquery as cq
from shapely.geometry import Polygon
from shapely.geometry.polygon import orient
from shapely.ops import unary_union

import claw_v13  # noqa: F401  (v13 sock start, 2.7 mm earlier)
import claw_v8 as C8
import claw_v9 as C9
import claw_v10 as C10
import claw_v12 as C12
import crab_parts as P

W0, W1 = C8.W0, C8.W1
GRIP_R = C12.GRIP_R
N_ROUND = 8                       # loft sections over each rounded edge
CORNER = (49.42, 4.21)            # the air cushion's one sharp corner (finger coords)


def _resample(ring, step=0.25):
    pts = np.asarray(ring)[:-1]
    closed = np.vstack([pts, pts[:1]])
    seg = np.linalg.norm(np.diff(closed, axis=0), axis=1)
    s = np.r_[0, np.cumsum(seg)]
    n = max(int(s[-1] / step), 12)
    t = np.linspace(0, s[-1], n, endpoint=False)
    return np.c_[np.interp(t, s, closed[:, 0]), np.interp(t, s, closed[:, 1])]


def _spline(q, z):
    q = q.copy()
    for _ in range(2):                                   # light smoothing inside, end points kept
        q[1:-1] = 0.25 * q[:-2] + 0.5 * q[1:-1] + 0.25 * q[2:]
    return cq.Edge.makeSplineApprox([cq.Vector(float(x), float(y), z) for x, y in q], tol=0.01, maxDeg=5)


def ring_wire(poly, z, kind):
    """Closed wire at height z with a fixed topology, so sections can be lofted:
    kind 'back': straight back edge (the sock's open end, min u) + one smooth B-spline round the rest;
    kind 'corner': one smooth B-spline from the sharp corner nearest CORNER all the way round back to it."""
    poly = orient(_poly(poly), 1.0)
    p = _resample(poly.exterior.coords)
    n = len(p)
    if kind == 'back':
        back = np.where(p[:, 0] < p[:, 0].min() + 0.02)[0]
        hi, lo = back[np.argmax(p[back, 1])], back[np.argmin(p[back, 1])]
        # CCW: from the high back corner the ring runs down the back edge to the low corner, then round the rest
        idx = (np.arange(n + 1) + lo) % n
        q = p[idx[: (hi - lo) % n + 1]]
        V = lambda a: cq.Vector(float(a[0]), float(a[1]), z)      # noqa: E731
        edges = [_spline(q, z), cq.Edge.makeLine(V(p[hi]), V(p[lo]))]
    else:
        i0 = int(np.argmin(np.linalg.norm(p - np.array(CORNER), axis=1)))
        q = p[(np.arange(n + 1) + i0) % n]
        edges = [_spline(q, z)]
    return cq.Wire.assembleEdges(edges)


def _poly(g):
    g = g if g.geom_type == 'Polygon' else max(g.geoms, key=lambda x: x.area)
    return g


def prism(poly, z0, z1, kind='back'):
    w = ring_wire(poly, z0, kind)
    return cq.Workplane().add(cq.Solid.extrudeLinear(w, [], cq.Vector(0, 0, z1 - z0)))


def loft(polys_z, kind='back'):
    wires = [ring_wire(g, z, kind) for g, z in polys_z]
    return cq.Workplane().add(cq.Solid.makeLoft(wires, ruled=False))


EDGE_R = 1.0     # round on the top and bottom outer edges. A 2 mm rolling round cannot follow the grip waves
                 # (crest radius 1.07 mm): it makes cusps/ridges. 1.0 mm follows them cleanly.


def sock(side, walls=2, r=EDGE_R):
    outline, band, cavity, cushion = C12._sock_regions(walls)
    tb_soft = C10.TB_SOFT if walls < 3 else C10.TB
    z_cav = (W0 + C10.TB - C10.FIT, W1 - C10.TB + C10.FIT)
    z_cus = (W0 + tb_soft, W1 - tb_soft)
    # outline run 1.5 mm past the open back end, rounded, then cut back square (the round ends cleanly there)
    u0 = outline.bounds[0]
    back = outline.intersection(C12._box(u0, -50, u0 + 0.3, 50))
    ext = unary_union([outline, C12._box(u0 - 1.5, back.bounds[1], u0 + 0.2, back.bounds[3])])
    body = prism(ext, W0, W1)
    # round the top and bottom edges all round the outside (the open back end stays square)
    sp = [e for e in body.edges().vals() if e.geomType() != 'LINE' and abs(e.Center().z - (W0 + W1) / 2) > (W1 - W0) / 2 - 0.01]
    body = cq.Workplane().add(body.val().fillet(r, sp))
    body = body.cut(P.box(u0 - 5, u0, -50, 50, W0 - 1, W1 + 1))
    body = body.cut(prism(cushion, z_cus[0], z_cus[1], 'corner'))
    body = body.cut(prism(cavity, z_cav[0], z_cav[1]))
    if side < 0:
        body = body.mirror('XZ')
    u, d = C10.pin_d()
    body = body.cut(P.cyl(u, side * d, C8.M25_CLEAR / 2, W1 - C10.TB - 1, W1 + 1))
    vu, vd = C10.vent_d()
    return body.cut(P.cyl(vu, side * vd, C10.VENT_R, W1 - C10.TB - 1, W1 + 1))
