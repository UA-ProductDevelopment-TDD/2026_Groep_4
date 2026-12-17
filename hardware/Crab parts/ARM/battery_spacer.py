"""Battery spacer v1: drops the Bittle X battery so it slides in under the arm-mount clamp.
Top: 2 mushroom pegs that lock in the yellow plate's keyhole slot (like the battery does).
Bottom: a copy of the plate's keyhole slot + head pocket, so the battery locks into the spacer the same way.
Body frame mm (x right, y to head, z up); plate underside z = 0.29."""
import numpy as np, trimesh, cadquery as cq, shapely.geometry as sg
PLATE_BOT = 0.29
SLOT_T, POCKET_T, ROOF_T = 1.2, 2.0, 1.0   # plate is only 1.2 thick around the slot (0.29..1.49); battery gap 1.3 (Milan)
T = SLOT_T + POCKET_T + ROOF_T            # 4.2 mm drop
W, Y0, Y1, R = 9.0, -28.5, 28.5, 3.0      # outline
KEYS = (-17.1, 5.9)                       # keyhole centres in the plate
SLIDE = 11.6                              # keyhole -> second detent
NECK_H, HEAD_D, HEAD_H = 1.3, 5.0, 1.0      # same as the battery: 2.3 total, head 1.0
RIB_W, BAR_PAST = 1.9, 1.0               # bar joining the two heads, runs along the slot
PEG_SLIDE = 5.8                           # pegs lock at the plate's first detent
POCKET_W = 6.2

def slot_poly():
    p = trimesh.load('/tmp/plate_body.stl')
    s = p.section(plane_origin=(0, 0, 1.2), plane_normal=(0, 0, 1))
    for e in s.discrete:
        P = sg.Polygon(e[:, :2])
        b = P.bounds
        if abs(b[0]) < 6 and abs(b[2]) < 6:
            return P.simplify(0.02)

def spacer():
    z0 = PLATE_BOT - T
    body = cq.Workplane('XY').workplane(offset=z0).center(0, (Y0 + Y1) / 2).rect(2 * W, Y1 - Y0).extrude(T)
    body = body.edges('|Z').fillet(R)
    P = slot_poly()
    pts = [tuple(c) for c in P.exterior.coords][:-1]
    slot = cq.Workplane('XY').workplane(offset=z0 - 0.1).polyline(pts).close().extrude(SLOT_T + 0.1)
    body = body.cut(slot)
    # battery peg is a dog-bone (2 heads joined by a bar): one continuous pocket over the whole slot
    pk = (cq.Workplane('XY').workplane(offset=z0 + SLOT_T - 0.01)
          .center(0, (KEYS[0] + KEYS[1] + SLIDE) / 2).slot2D(KEYS[1] - KEYS[0] + SLIDE + POCKET_W + 1.2, POCKET_W, 90)
          .extrude(POCKET_T + 0.01))
    body = body.cut(pk)
    # top peg = dog-bone like the battery's: one bar along the slot joining both heads
    ya, yb = KEYS[0] + PEG_SLIDE, KEYS[1] + PEG_SLIDE
    bar = (cq.Workplane('XY').workplane(offset=PLATE_BOT - 0.01).center(0, (ya + yb) / 2)
           .slot2D(yb - ya + RIB_W + 2 * BAR_PAST, RIB_W, 90).extrude(NECK_H + 0.01))
    body = body.union(bar)
    for y in (ya, yb):
        head = (cq.Workplane('XY').workplane(offset=PLATE_BOT + NECK_H).center(0, y).circle(HEAD_D / 2).extrude(HEAD_H)
                .faces('>Z').edges().chamfer(0.4))
        body = body.union(head)
    return body

if __name__ == '__main__':
    import sys
    s = spacer()
    print('valid', s.val().isValid(), 'bb', s.val().BoundingBox().__dict__)
    out = sys.argv[1] if len(sys.argv) > 1 else '/tmp/'
    cq.exporters.export(s, out + 'battery_spacer.step')
    # print orientation: flat bottom on the bed, pegs up
    m = s.translate((0, 0, -(PLATE_BOT - T)))
    cq.exporters.export(m, out + 'battery_spacer.stl', tolerance=0.01, angularTolerance=0.1)
