"""Arm v6 (sketch v6, Milan OK): two flat plates, both print flat without supports.
A  shoulder plate, 9 mm, in the shoulder hub plane: on the shoulder servo's cross arm, reaches out past the legs.
B  side plate, 5 mm, perpendicular to the elbow shaft (tilted 18 deg, so level at grab): from A back along the body
   and down to the elbow. Elbow servo through a cut-out, ears on B's inner face, 2 x M2 into B.
A + B: 2 x M2.5x7 through B (heads sunk 2.5 mm) into A's end.
Claw (claw16 frame) straight on the elbow servo arm; jaws' centre line (claw v = 0) at body y = 0 at grab.
Body frame mm, REST pose."""
import numpy as np, cadquery as cq
from shapely.geometry import LineString, Point, Polygon, box as sbox
from shapely.ops import unary_union
import p1s as S
import upper_arm as V1
import arm_v4 as A4
import crab_parts as P

SHAFT, ZC, FACE, TOP, Y0, Y1 = A4.SHAFT, A4.ZC, A4.FACE, A4.TOP, A4.Y0, A4.Y1
TOP = S.SPLINE_TOP + 0.2 + 0.8 + 1.5      # plate A outer face: spline top + gap + 0.8 floor + 1.5 for the screw head
Y1 = SHAFT[1] + TOP
E_GRAB, E_REST, N_REST, X_REST = A4.E_GRAB, A4.E_REST, A4.N_REST, A4.X_REST
Y_REST = np.cross(N_REST, X_REST)
B_Z = (S.EAR_Z[1], S.EAR_Z[1] + 5.0)           # B between these heights in the elbow servo frame (ears on its inner face)
el_loc, to_body = A4.el_loc, A4.to_body
FIT = 0.2


def to_servo(p):
    d = np.asarray(p, float) - E_REST
    return np.array([d @ X_REST, d @ Y_REST, d @ N_REST])


def el_pt(p):
    return A4.el_pt(p)


# --- A: shoulder plate ---------------------------------------------------------------------------------------
def a_end_x(z):
    """x where B's inner face plane crosses height z (in A's plane)"""
    # dot((x,y,z)-E, N) = B_Z[0]
    return E_REST[0] + (B_Z[0] - (z - E_REST[2]) * N_REST[2]) / N_REST[0]


def a_2d():
    hub = Point(0, ZC).buffer(10.0, resolution=48)
    xe = a_end_x(ZC) - 3
    bar = LineString([(-8, ZC + 1), (xe + 10, ZC + 2)]).buffer(7.0, cap_style=1)
    end = sbox(xe - 2, ZC - 6, xe + 14, ZC + 13)
    shape = unary_union([hub, bar, end]).convex_hull.buffer(0)
    # cut at B's inner face (a line in the x-z plane)
    za, zb = -50, 80
    cut = Polygon([(a_end_x(za), za), (a_end_x(zb), zb), (-300, zb), (-300, za)])
    return P.rounded(shape.difference(cut), 2.0)


def solid_xz(poly, y0, y1):
    pts = [(float(a), float(b)) for a, b in list(poly.exterior.coords)[:-1]]
    return cq.Workplane('XZ', origin=(0, y1, 0)).polyline(pts).close().extrude(y1 - y0)


JOINT_Z = (ZC - 1.5, ZC + 8.5)                  # the two A-B screws (body z, on A's mid plane)
YM = (Y0 + Y1) / 2


def joint_pts():
    return [np.array([a_end_x(z), YM, z]) for z in JOINT_Z]


FLOOR_T = 0.8


def plate_a():
    body = solid_xz(a_2d(), Y0, Y1)
    # no white servo arm: socket on the shoulder servo's spline teeth, stock M2 x 4 centre screw from the outside,
    # head flush in a short counterbore
    cut = S.spline_socket(FACE)
    body = body.cut(cq.Workplane().add(cut.val().moved(V1.sh_loc())))
    for p in joint_pts():                       # M2.5 pilot into A's end, along the elbow axis direction
        q = to_servo(p)
        h = cq.Workplane('XY', origin=(q[0], q[1], B_Z[0] - 6.0)).circle(2.1 / 2).extrude(6.1)
        body = body.cut(to_body(h))
    return body


# --- B: side plate ---------------------------------------------------------------------------------------------
def b_2d():
    """outline in the elbow servo frame (x_s, y_s)"""
    j = [to_servo(np.array([a_end_x(z), YM, z])) for z in (ZC - 6, ZC + 13)]
    jc = (j[0] + j[1]) / 2
    pts = [(jc[0], jc[1] - 2), (jc[0] + 2, jc[1] - 25), (32.0, 34.0), (12.0, 20.0)]
    band = LineString(pts).buffer(10.0, cap_style=1, join_style=1, resolution=24)
    pad = P.rounded(sbox(-11.5, S.EAR_Y[0] - 3, 11.5, S.EAR_Y[1] + 3), 4.0)
    tab = Point(jc[0], jc[1]).buffer(12.0).union(sbox(jc[0] - 12, jc[1] - 12, jc[0] + 12, jc[1] + 5.5))
    shape = unary_union([band, pad, tab])
    shape = shape.intersection(sbox(-100, -100, 100, to_servo(np.array([0, Y1, 0]))[1] + 0.0))
    return P.rounded(shape, 2.5), jc


def plate_b_local():
    o, _ = b_2d()
    pts = [(float(a), float(b)) for a, b in list(o.exterior.coords)[:-1]]
    body = cq.Workplane('XY', origin=(0, 0, B_Z[0])).polyline(pts).close().extrude(B_Z[1] - B_Z[0])
    f = FIT
    body = body.cut(V1.box(S.X[0] - f, S.X[1] + f, S.Y[0] - f, S.Y[1] + f, B_Z[0] - 1, B_Z[1] + 1))      # servo cut-out
    for y in S.EAR_SLOTS:                                                                            # ear screws (M2 self-tapping)
        body = body.cut(cq.Workplane('XY', origin=(0, y, B_Z[0] - 1)).circle(0.85).extrude(7))
    for p in joint_pts():
        q = to_servo(p)
        body = body.cut(cq.Workplane('XY', origin=(q[0], q[1], B_Z[0] - 1)).circle(1.4).extrude(7))
        body = body.cut(cq.Workplane('XY', origin=(q[0], q[1], B_Z[1] - 2.5)).circle(2.8).extrude(3))
    return body


def plate_b():
    return to_body(plate_b_local())


def arm():
    return plate_a().union(plate_b())


elbow_servo, claw_parts = A4.elbow_servo, A4.claw_parts

if __name__ == '__main__':
    a = plate_a(); b = plate_b()
    print('A', a.val().isValid(), 'B', b.val().isValid())
    print('joint pts', [p.round(1) for p in joint_pts()], 'jc', b_2d()[1].round(1))
