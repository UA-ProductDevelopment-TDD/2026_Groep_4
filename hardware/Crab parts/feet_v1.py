"""Crab sand feet v1: new lower legs for Bittle X (knee servo stays as Petoi mounts it) with a pointed tip and a
pivoting disc above it, like the basket of a ski pole: in sand the point goes in and the disc carries the crab.

Lower leg: Petoi's own shank (github.com/PetoiCamp/NonCodeFiles, stl/Bittle & BittleX/Bittle_shank.stl) up to the top
of its servo frame, unchanged (the P1S knee servo screws in as before, 2 x M2 through its ears), then a new tapering
leg down to a pointed tip at the same distance from the knee as Petoi's foot (53.5 mm), so the walking does not change.
Petoi's shank is not symmetric (its cable notch and leg are on one side): two mirror-image legs, A and B, put on
opposite corners, make the whole crab symmetric (front to back and left to right).

Disc: 22 mm across, hangs 5 mm above the tip on a hinge across the leg (parallel to the knee axis: the legs only swing
in that plane), free +-30 degrees (the slot around the point stops it). It hangs level by its own weight.
Hinge: 1 x M2.5 round head x 7 mm per foot, through the disc's thin ear (head sunk into it), through the leg (turns on
the screw) and into the thick ear (self-tapping, 3 mm of thread).

Shank frame (mm): x across the servo frame (6.7..14.7, the print bed face is x = 6.7), y in the leg's plane (servo
centre line y = 6.08), z along the leg (knee shaft z = 6.1, tip z = 59.6).
"""
from pathlib import Path

import cadquery as cq
import numpy as np
import trimesh

HERE = Path(__file__).resolve().parent
SHANK_STL = HERE / 'Bittle_shank.stl'

Y0 = 6.08                    # servo / leg centre line
KNEE_Z = 6.1                 # knee shaft
TIP_Z = KNEE_Z + 53.5        # tip: as far from the knee as Petoi's foot
BED_X = 6.7                  # print bed face of the shank
BAND_X = (6.7, 14.7)
CUT_Z = 31.0                 # Petoi's shank is kept up to here
WEB_T = 2.5                  # leg thickness (x) at the hinge and the point
WEB_X = (BED_X, BED_X + WEB_T)
WEB_W = 7.0                  # leg width (y) at the hinge
WEB_Z = 42.0                 # the thin leg starts here
PROTRUDE = 5.0               # point below the disc
DISC_D, DISC_T = 22.0, 1.6
DISC_BOTTOM = TIP_Z - PROTRUDE
DISC_TOP = DISC_BOTTOM - DISC_T
PIVOT_Z = DISC_TOP - 3.5     # hinge axis (along x), 3.5 mm above the disc
PIVOT_Y = Y0
GAP = 0.25                   # ear to leg
EAR_R = 3.2
EAR1 = (WEB_X[0] - GAP - 2.5, WEB_X[0] - GAP)      # thin ear: screw head side (counterbored)
EAR2 = (WEB_X[1] + GAP, WEB_X[1] + GAP + 3.0)      # thick ear: the screw threads in here
HOLE_FREE, HOLE_PILOT = 2.9, 2.1                   # M2.5: turns freely / self-tapping in PLA
HEAD_D, HEAD_SINK = 5.6, 1.5                       # round head 5 x 2.5, 1.5 mm sunk into the thin ear
SWING = 30.0                 # disc freedom each way, degrees
SLOT_CLEAR = 0.35


def box(x0, x1, y0, y1, z0, z1):
    return cq.Workplane('XY').box(x1 - x0, y1 - y0, z1 - z0, centered=False).translate((x0, y0, z0))


def yz_profile(points, x0, x1):
    """Extrude a closed (y, z) outline along x from x0 to x1."""
    wp = cq.Workplane('YZ', origin=(x0, 0, 0)).polyline(points).close()
    return wp.extrude(x1 - x0)


def spike(clear=0.0):
    """The thin part of the leg: from WEB_Z down to the point (y-symmetric, crab-claw taper)."""
    half = WEB_W / 2 + clear
    pts = [(PIVOT_Y - half, WEB_Z - 1)]
    # straight sides around the hinge, then a curved taper to the point
    z_taper = PIVOT_Z + 2.5
    pts.append((PIVOT_Y - half, z_taper))
    for t in np.linspace(0, 1, 9)[1:]:
        w = half * (1 - t) ** 1.35 + (0.35 + clear) * t
        pts.append((PIVOT_Y - w, z_taper + t * (TIP_Z - z_taper)))
    pts += [(2 * PIVOT_Y - y, z) for y, z in reversed(pts)]
    body = yz_profile(pts, WEB_X[0] - clear, WEB_X[1] + clear)
    if not clear:
        # thin the point on the free face (keep the bed face flat): 2.5 mm at the taper start to 1.0 at the tip
        cut = (cq.Workplane('XZ').polyline([(WEB_X[1], z_taper), (WEB_X[1] + 5, z_taper), (WEB_X[1] + 5, TIP_Z + 2),
                                            (WEB_X[0] + 1.0, TIP_Z + 2), (WEB_X[0] + 1.0, TIP_Z)]).close()
               .extrude(30, both=True))
        body = body.cut(cut)
    return body


def lever():
    """From the top of Petoi's servo frame (full 8 mm) to the thin leg (2.5 mm on the bed face)."""
    z0, z1 = CUT_Z - 2.0, WEB_Z

    def wire(cx, cy, w, h, r, z):
        face = cq.Sketch().rect(w, h).vertices().fillet(r).reset()._faces.Faces()[0]
        return face.outerWire().moved(cq.Location(cq.Vector(cx, cy, z)))
    # three sections, so the leg narrows smoothly from Petoi's frame to the thin leg (thickness stays on the bed face)
    secs = [(z0, BAND_X[1] - BAND_X[0], 13.0, 2.0), (35.5, 5.6, 9.6, 1.6), (z1, WEB_T, WEB_W, .8)]
    wires = [wire(BED_X + t / 2, Y0, t, w, r, z) for z, t, w, r in secs]
    return cq.Workplane(obj=cq.Solid.makeLoft(wires, False))


def new_leg():
    leg = lever().union(spike())
    hole = cq.Workplane('YZ', origin=(WEB_X[0] - 1, 0, 0)).center(PIVOT_Y, PIVOT_Z).circle(HOLE_FREE / 2).extrude(WEB_T + 2)
    return leg.cut(hole)


def rot_x(shape, deg):
    return shape.rotate((0, PIVOT_Y, PIVOT_Z), (1, PIVOT_Y, PIVOT_Z), deg)


def disc():
    cx = (WEB_X[0] + WEB_X[1]) / 2
    plate = (cq.Workplane('XY').workplane(offset=DISC_TOP).center(cx, Y0).circle(DISC_D / 2).extrude(DISC_T)
             .edges('>Z').chamfer(.5))
    ear_pts = []
    for a in np.linspace(np.pi, 2 * np.pi, 13):                       # upper half circle round the hinge (z up = -)
        ear_pts.append((PIVOT_Y + EAR_R * np.cos(a), PIVOT_Z + EAR_R * np.sin(a)))
    ear_pts += [(PIVOT_Y + 4.2, DISC_TOP + .3), (PIVOT_Y - 4.2, DISC_TOP + .3)]
    body = plate
    for x0, x1 in (EAR1, EAR2):
        body = body.union(yz_profile(ear_pts, x0, x1))
    # hinge holes: free + head counterbore in the thin ear, pilot in the thick ear
    free = cq.Workplane('YZ', origin=(EAR1[0] - 1, 0, 0)).center(PIVOT_Y, PIVOT_Z).circle(HOLE_FREE / 2).extrude(EAR1[1] - EAR1[0] + 2)
    head = cq.Workplane('YZ', origin=(EAR1[0] - 1, 0, 0)).center(PIVOT_Y, PIVOT_Z).circle(HEAD_D / 2).extrude(1 + HEAD_SINK)
    pilot = cq.Workplane('YZ', origin=(EAR2[0] - .1, 0, 0)).center(PIVOT_Y, PIVOT_Z).circle(HOLE_PILOT / 2).extrude(EAR2[1] - EAR2[0] + 1)
    body = body.cut(free).cut(head).cut(pilot)
    # slot for the point: everywhere the leg goes while the disc swings +-SWING (that also is the stop)
    room = None
    sp = spike(SLOT_CLEAR).intersect(box(WEB_X[0] - 2, WEB_X[1] + 2, -20, 30, PIVOT_Z + EAR_R + .2, TIP_Z + 5))
    for deg in np.linspace(-SWING, SWING, 13):
        r = rot_x(sp, deg)
        room = r if room is None else room.union(r)
    return body.cut(room)


def to_mesh(shape, tol=.02):
    v, f = shape.val().tessellate(tol, .2)
    return trimesh.Trimesh([(p.x, p.y, p.z) for p in v], f, process=True)


def shank_top():
    m = trimesh.load(SHANK_STL)
    return m.slice_plane([0, 0, CUT_Z], [0, 0, -1], cap=True)


def mirror_y(m):
    out = m.copy()
    out.apply_transform(trimesh.transformations.reflection_matrix([0, Y0, 0], [0, 1, 0]))
    return out


def build(out=HERE / 'print'):
    out.mkdir(exist_ok=True)
    leg_cq = new_leg()
    disc_cq = disc()
    leg_new = to_mesh(leg_cq)
    keep = shank_top()
    leg_a = trimesh.boolean.union([keep, leg_new], engine='manifold')
    leg_b = mirror_y(leg_a)
    d = to_mesh(disc_cq)
    cq.exporters.export(disc_cq, str(out / 'feet1_disc.step'))
    cq.exporters.export(leg_cq, str(out / 'feet1_leg_new_part_only.step'))
    leg_a.export(out / 'feet1_leg_A.stl')
    leg_b.export(out / 'feet1_leg_B.stl')
    d.export(out / 'feet1_disc.stl')
    return leg_a, leg_b, d, leg_cq, disc_cq


if __name__ == '__main__':
    a, b, d, _, _ = build()
    for name, m in (('leg A', a), ('leg B', b), ('disc', d)):
        print(name, 'watertight', m.is_watertight, 'volume', round(m.volume, 1), 'mm3', 'bounds', m.bounds.round(2).tolist())


def print_oriented(out=HERE / 'print'):
    """STL files lying the way they print: legs on their flat face (x = 6.7), discs flat side down, ears up."""
    a = trimesh.load(out / 'feet1_leg_A.stl')
    b = trimesh.load(out / 'feet1_leg_B.stl')
    d = trimesh.load(out / 'feet1_disc.stl')
    for m in (a, b):
        m.apply_transform(trimesh.transformations.rotation_matrix(-np.pi / 2, [0, 1, 0]))
    d.apply_transform(trimesh.transformations.rotation_matrix(np.pi, [1, 0, 0]))
    for m in (a, b, d):
        m.apply_translation(-m.bounds[0])
    a.export(out / 'feet1_leg_A_print.stl')
    b.export(out / 'feet1_leg_B_print.stl')
    d.export(out / 'feet1_disc_print.stl')
    return a, b, d
