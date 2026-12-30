"""Camera spacer v12: for a yellow plate that is mounted turned round (slides on towards the TAIL): snap on the head side, stop on the tail side of the FRONT window. Battery port free at the back window. More play for the battery. build(comp, test=True) makes only the rail + lock as a test print (Fusion). Prints standing on the U of the Seeed tray (face x 44.1 on the bed). Body frame, mm: -x = crab front, +y = dog's head, +z = up. Yellow plate underside z = 0.29.
One print: battery spacer (dog-bone on top, copy of the plate slot below) + camera holder (front) + Seeed tray (back)."""
import adsk.core, adsk.fusion, math
SLOT = [[-0.906, -26.415], [-0.294, -20.678], [-0.364, -20.19], [-0.658, -19.796], [-1.565, -19.311], [-2.084, -18.844], [-2.295, -18.565], [-2.571, -18.02], [-2.7, -17.573], [-2.747, -17.184], [-2.675, -16.41], [-2.423, -15.75], [-2.011, -15.175], [-1.218, -14.501], [-1.014, -14.045], [-1.015, -12.789], [-1.132, -12.465], [-1.504, -11.846], [-1.6, -11.306], [-1.577, -11.032], [-1.23, -9.743], [-1.11, -8.69], [-1.11, -8.16], [-1.23, -7.107], [-1.577, -5.818], [-1.6, -5.544], [-1.504, -5.004], [-1.059, -4.228], [-1.0, -3.889], [-1.0, 2.778], [-1.056, 3.108], [-1.218, 3.401], [-1.974, 4.035], [-2.369, 4.555], [-2.631, 5.153], [-2.75, 5.95], [-2.631, 6.747], [-2.369, 7.345], [-1.974, 7.865], [-1.218, 8.499], [-1.014, 8.955], [-1.015, 10.211], [-1.132, 10.535], [-1.504, 11.154], [-1.6, 11.694], [-1.577, 11.968], [-1.23, 13.257], [-1.11, 14.31], [-1.11, 14.84], [-1.23, 15.893], [-1.577, 17.182], [-1.6, 17.456], [-1.504, 17.996], [-1.059, 18.772], [-0.989, 19.36], [-0.904, 19.641], [-0.416, 20.234], [-0.268, 20.702], [-0.906, 26.815], [-0.893, 27.067], [-0.75, 27.38], [-0.51, 27.593], [-0.246, 27.688], [0.11, 27.7], [0.382, 27.652], [0.657, 27.482], [0.857, 27.188], [0.909, 26.942], [0.272, 20.867], [0.291, 20.539], [0.416, 20.234], [0.904, 19.641], [0.989, 19.36], [1.059, 18.772], [1.504, 17.996], [1.6, 17.456], [1.577, 17.182], [1.23, 15.893], [1.11, 14.84], [1.11, 14.31], [1.23, 13.257], [1.577, 11.968], [1.6, 11.694], [1.504, 11.154], [1.132, 10.535], [1.015, 10.211], [1.014, 8.955], [1.218, 8.499], [1.974, 7.865], [2.369, 7.345], [2.631, 6.747], [2.75, 5.95], [2.631, 5.153], [2.369, 4.555], [1.974, 4.035], [1.218, 3.401], [1.056, 3.108], [1.0, 2.778], [1.0, -3.889], [1.059, -4.228], [1.504, -5.004], [1.6, -5.544], [1.577, -5.818], [1.23, -7.107], [1.11, -8.16], [1.11, -8.69], [1.23, -9.743], [1.577, -11.032], [1.6, -11.306], [1.504, -11.846], [1.132, -12.465], [1.015, -12.789], [1.014, -14.045], [1.218, -14.501], [2.011, -15.175], [2.423, -15.75], [2.675, -16.41], [2.747, -17.184], [2.7, -17.573], [2.571, -18.02], [2.295, -18.565], [2.084, -18.844], [1.565, -19.311], [0.658, -19.796], [0.44, -20.043], [0.314, -20.348], [0.294, -20.678], [0.909, -26.542], [0.857, -26.788], [0.695, -27.046], [0.51, -27.193], [0.246, -27.288], [-0.246, -27.288], [-0.51, -27.193], [-0.75, -26.98], [-0.897, -26.635]]
O = adsk.fusion.FeatureOperations
NEW, JOIN, CUT = O.NewBodyFeatureOperation, O.JoinFeatureOperation, O.CutFeatureOperation
VR = adsk.core.ValueInput.createByReal
P3 = lambda x, y, z: adsk.core.Point3D.create(x/10, y/10, z/10)
# ---- numbers ----
PB = 0.29                                   # plate underside
SLOT_T, POCKET_T, ROOF_T, GROOVE_T = 0.8, 2.4, 1.0, 2.0   # SLOT_T = lip the battery heads hook behind (was 1.2)
SLOT_MIN = 1.3                              # narrowest half width of the battery slot (plate: 1.0, but the plate can flex)
Z0 = PB - (SLOT_T + POCKET_T + ROOF_T + GROOVE_T)   # -5.91 = battery top
GZ = PB - GROOVE_T                          # ribbon groove floor
RIBBON_W = 7.5                              # groove width (ribbon about 6)
CAM_C, CAM_TILT = (-30.5, -8.0), 35.0
CAM_BASE, CAM_BASE_T, CAM_BARREL = 8.2, 2.6, 7.0    # ESTIMATES from photos
SEEED_X0, SEEED_L, SEEED_W = 21.7, 21.0, 17.8
# battery header on the robot's board, measured from the photos of 28 Dec (+-0.7): x 14.6..22.7, y -12.8..-6.9
PORT_Y0, PORT_Y1, PORT_X1 = -13.8, -5.3, 24.0   # opening: tail side, ribbon side, outer end
CABLE_TOP = -2.7                            # top of the tail side link: 3 mm for the cable under the plate
SNAP_Y, SNAP_LIP = 10.2, 8.45                # snap tongue outer face (1.0 thick), lip edge (0.45 over the board)
PCB_BOT, STACK = -13.2, 5.6                 # board underside; underside -> top of the camera board

class M:
    def __init__(s, comp): s.c = comp; s.n = 0
    def prism(s, ax, pts, a, b, op, name, body=None, taper=None):
        base = {'x': s.c.yZConstructionPlane, 'y': s.c.xZConstructionPlane, 'z': s.c.xYConstructionPlane}[ax]
        pi = s.c.constructionPlanes.createInput(); pi.setByOffset(base, VR(a/10)); pl = s.c.constructionPlanes.add(pi); pl.isLightBulbOn = False; pl.name = name + ' plane'
        k = s.c.sketches.add(pl); k.name = name; k.isLightBulbOn = False
        mk = {'x': lambda u, v: P3(a, u, v), 'y': lambda u, v: P3(u, a, v), 'z': lambda u, v: P3(u, v, a)}[ax]
        k.isComputeDeferred = True
        if pts[0] == 'circle':
            _, u, v, r = pts; k.sketchCurves.sketchCircles.addByCenterRadius(k.modelToSketchSpace(mk(u, v)), r/10)
        else:
            q = [k.modelToSketchSpace(mk(u, v)) for u, v in pts]; L = k.sketchCurves.sketchLines
            first = prev = L.addByTwoPoints(q[0], q[1])
            for i in range(2, len(q)): prev = L.addByTwoPoints(prev.endSketchPoint, q[i])
            L.addByTwoPoints(prev.endSketchPoint, first.startSketchPoint)
        k.isComputeDeferred = False
        n = pl.geometry.normal; sg = {'x': n.x, 'y': n.y, 'z': n.z}[ax]
        inp = s.c.features.extrudeFeatures.createInput(k.profiles.item(0), op); inp.setDistanceExtent(False, VR((b-a)/10*(1 if sg > 0 else -1)))
        if body is not None: inp.participantBodies = [body]
        f = s.c.features.extrudeFeatures.add(inp); f.name = name; return f

    def prismw(s, pts, a, b, op, name, body):
        # profile in the plane of the camera base: (e, y), extruded along the camera axis w
        q = lambda e, y, w: P3(cam(e, w)[0], y, cam(e, w)[1])
        k0 = s.c.sketches.add(s.c.xYConstructionPlane); k0.name = name + ' points'; k0.isLightBulbOn = False
        t = [k0.sketchPoints.add(k0.modelToSketchSpace(q(*p, a))) for p in ((0, 0), (5, 0), (0, 5))]
        pi = s.c.constructionPlanes.createInput(); pi.setByThreePoints(*t); pl = s.c.constructionPlanes.add(pi); pl.isLightBulbOn = False
        k = s.c.sketches.add(pl); k.name = name; k.isLightBulbOn = False
        v = [k.modelToSketchSpace(q(e, y, a)) for e, y in pts]; L = k.sketchCurves.sketchLines
        first = prev = L.addByTwoPoints(v[0], v[1])
        for p in v[2:]: prev = L.addByTwoPoints(prev.endSketchPoint, p)
        L.addByTwoPoints(prev.endSketchPoint, first.startSketchPoint)
        n = pl.geometry.normal; t = math.radians(CAM_TILT); up = -n.x*math.sin(t) - n.z*math.cos(t)
        inp = s.c.features.extrudeFeatures.createInput(k.profiles.item(0), op); inp.setDistanceExtent(False, VR((b-a)/10*(1 if up > 0 else -1)))
        inp.participantBodies = [body]
        f = s.c.features.extrudeFeatures.add(inp); f.name = name; return f

def box(x0, x1, y0, y1): return [(x0, y0), (x1, y0), (x1, y1), (x0, y1)]
def cam(e, w):
    a = math.radians(CAM_TILT); return (CAM_C[0] + e*math.cos(a) - w*math.sin(a), CAM_C[1] - e*math.sin(a) - w*math.cos(a))
def capsule(yc0, yc1, r, n=12):
    p = [(r*math.cos(math.pi*i/n), yc1 + r*math.sin(math.pi*i/n)) for i in range(n+1)]
    return p + [(-r*math.cos(math.pi*i/n), yc0 - r*math.sin(math.pi*i/n)) for i in range(n+1)]

def slot_outline():
    # copy of the plate slot, narrow spots opened up where the battery necks slide; still a small click at the end
    return [(math.copysign(max(abs(x), SLOT_MIN), x) if -20.5 < y < 20.9 and abs(x) > .2 else x, y) for x, y in SLOT]

def build(comp, test=False):
    # full version: the camera arm comes from camera_arm_v12.step, the round clip from camera_clip_v12.py
    m = M(comp)
    f = m.prism('z', box(-9, 9, -28.5, 28.5), Z0, PB, NEW, 'Spacer block'); b = f.bodies.item(0); b.name = 'Camera spacer'
    es = adsk.core.ObjectCollection.create()
    for e in b.edges:
        g = e.geometry
        if isinstance(g, adsk.core.Line3D) and abs(g.startPoint.z - g.endPoint.z) > .1: es.add(e)
    fi = comp.features.filletFeatures.createInput(); fi.addConstantRadiusEdgeSet(es, VR(.3), True); comp.features.filletFeatures.add(fi).name = 'Spacer corners'
    if not test:
        # --- arms (all profiles in x-z, straight in y) ---
        # the 45 degree edge prints without support; past it the springy click tongue stands on the bed
        back = [(8, 0), (19, 0), (33, -14), (34.4, -14), (26.4, -6), (44.1, -6), (44.1, -15.2), (20.4, -15.2), (20.4, -5.7), (8, -5.7)]
        for sy, nm in ((1, 'head side'), (-1, 'tail side')):
            y0, y1 = (9.2, 12.0) if sy > 0 else (-12.0, -9.2)
            pts = back if sy > 0 else [(PORT_X1, 19-PORT_X1), (33, -14), (34.4, -14), (26.4, -6), (44.1, -6), (44.1, -15.2), (PORT_X1, -15.2)]
            m.prism('y', pts, y0, y1, JOIN if sy > 0 else NEW, 'Seeed side wall ' + nm, b if sy > 0 else None)
        # tail side: the link to the spacer runs outside the battery port
        wall = [x for x in comp.bRepBodies if x != b][0]
        link = m.prism('z', [(8, PORT_Y0-2.6), (24.5, PORT_Y0-2.6), (28.9, -12), (28.9, -9.2), (PORT_X1, -9.2), (PORT_X1, PORT_Y0), (8, PORT_Y0)], -15.2, CABLE_TOP, NEW, 'Port link', None).bodies.item(0)
        far = -40
        m.prism('y', [(7, -5.7), (20.4, -5.7), (20.4, -15.3), (7, -15.3)], far, 0, CUT, 'Port link above the battery', link)
        m.prism('y', [(19-CABLE_TOP, CABLE_TOP), (30, -11), (30, 1), (19-CABLE_TOP, 1)], far, 0, CUT, 'Port link slope', link)
        t = adsk.core.ObjectCollection.create(); t.add(wall); t.add(link)
        ci = comp.features.combineFeatures.createInput(b, t); ci.operation = JOIN; comp.features.combineFeatures.add(ci).name = 'Join port link'
        m.prism('y', [(8, -3.2), (20.4, -4.8), (20.4, -5.7), (8, -5.7)], PORT_Y1, 9.2, JOIN, 'Ribbon floor back', b)
        m.prism('y', [(8, -.2), (20.4, -.2), (20.4, -5.7), (8, -5.7)], PORT_Y1, -4.1, JOIN, 'Rib between ribbon and battery cable', b)
        # --- Seeed tray: board rests on the middle strip, header plastic hangs beside it ---
        m.prism('y', [(20.4, PCB_BOT-2), (22.9, PCB_BOT-2), (22.9, PCB_BOT), (21.5, PCB_BOT), (21.5, PCB_BOT+.9), (20.4, PCB_BOT+.9)], -5.7, 9.2, JOIN, 'Tray end inner', b)
        m.prism('y', [(44.1, PCB_BOT-2), (41.5, PCB_BOT-2), (41.5, PCB_BOT), (42.9, PCB_BOT), (42.9, PCB_BOT+.9), (44.1, PCB_BOT+.9)], -9.2, 9.2, JOIN, 'Tray end outer', b)
        m.prism('y', [(20.4, PCB_BOT-2), (44.1, PCB_BOT-2), (44.1, PCB_BOT), (20.4, PCB_BOT)], -5.7, 5.7, JOIN, 'Tray strip', b)
        zt = PCB_BOT + STACK
        for sy, nm in ((1, 'head side'), (-1, 'tail side')):
            a, c = sorted((sy*SNAP_Y, sy*13))
            m.prism('y', [(34.2, -14), (25.9, -5.7), (44.3, -5.7), (44.3, -14)], a, c, CUT, 'Tongue thin ' + nm, b)
            m.prism('x', [(sy*9.4, zt+.1), (sy*SNAP_LIP, zt+.1), (sy*SNAP_LIP, zt+.5), (sy*9.3, zt+1.6), (sy*SNAP_Y, zt+1.6), (sy*SNAP_Y, -7.6)], 27.4, 37.2, JOIN, 'Hook ' + nm, b)
    # --- ribbon groove over the spacer (only as wide as the ribbon), floor sloping down to both sides ---
    m.prism('y', [(-9.5, 1), (9.5, 1), (9.5, -3.3), (4, GZ), (-4, GZ), (-9.5, -3.3)], -RIBBON_W/2, RIBBON_W/2, CUT, 'Ribbon groove', b)
    # --- battery side: copy of the plate slot + head pocket ---
    m.prism('z', slot_outline(), Z0 - .2, Z0 + SLOT_T, CUT, 'Battery slot (copy of the plate)', b)
    m.prism('z', capsule(-17.1, 17.5, 3.1), Z0 + SLOT_T, Z0 + SLOT_T + POCKET_T, CUT, 'Battery head pocket', b)
    # --- top dog-bone, same as on the battery ---
    ya, yb = -17.1 + 5.8, 5.9 + 5.8
    g_ = RIBBON_W/2 + .3   # the bar stops at both sides of the ribbon groove
    m.prism('z', [p for p in capsule(ya - 1, 0, .95) if p[1] < -.01] + [(.95, -g_), (-.95, -g_)], PB - .5, PB + 1.3, JOIN, 'Dog-bone bar tail side', b)
    m.prism('z', [p for p in capsule(0, yb + 1, .95) if p[1] > .01] + [(-.95, g_), (.95, g_)], PB - .5, PB + 1.3, JOIN, 'Dog-bone bar head side', b)
    for y in (ya, yb): m.prism('z', ('circle', 0, y, 2.5), PB + 1.3, PB + 2.3, JOIN, 'Dog-bone head', b)
    def edges(test):
        c = adsk.core.ObjectCollection.create()
        for e in b.edges:
            g = e.pointOnEdge; bb = e.boundingBox
            if test(e, g.x*10, g.y*10, g.z*10, (bb.maxPoint.y - bb.minPoint.y)*10): c.add(e)
        return c
    def fillet(c, r, name):
        i = comp.features.filletFeatures.createInput(); i.addConstantRadiusEdgeSet(c, VR(r/10), False); comp.features.filletFeatures.add(i).name = name
    # rounded where the ribbon passes
    e2 = None if test else edges(lambda e, x, y, z, l: abs(x - 20.4) < .02 and abs(z + 4.8) < .02 and l > 5)
    
    if e2: fillet(e2, .6, 'Round floor ends')
    hd = edges(lambda e, x, y, z, l: abs(z - (PB + 2.3)) < .02 and isinstance(e.geometry, adsk.core.Circle3D))
    ci = comp.features.chamferFeatures.createInput2(); ci.chamferEdgeSets.addEqualDistanceChamferEdgeSet(hd, VR(.04), False); comp.features.chamferFeatures.add(ci).name = 'Head chamfer'
    lock(m, b)
    return b

def lock(m, b):
    # The mount slides on towards the tail (-y), because the plate is mounted turned round. Front window (camera side).
    # 1: fixed stop against the tail edge of the window. 2: springy snap behind the head edge;
    # its foot stands just above the battery, so it can't open with the battery on.
    m.prism('z', [(-8, 28.5), (-18.6, 28.5), (-19.6, 27.5), (-19.6, 26.3), (-14.6, 26.3), (-8, 18.4)], -5, 0, JOIN, 'Lock wing', b)
    m.prism('x', [(26.8, 0), (13.0, 0), (13.0, -5.35), (14.3, -5.35), (14.3, -1.5), (14.9, -.9), (25.9, -.9), (26.8, -1.8)], -14.6, -19.6, JOIN, 'Lock tongue and foot', b)
    m.prism('x', [(15.0, -.2), (13.4, -.2), (13.4, 2.4), (14.1, 3.1), (15.0, 3.1)], -16.2, -19.3, JOIN, 'Lock click', b)
    m.prism('z', [(-8, -11), (-19.6, -11), (-19.6, -14.65), (-8, -14.65)], -4, 0, JOIN, 'Stop arm', b)
    m.prism('z', [(-16.2, -12.6), (-19.3, -12.6), (-19.3, -14.65), (-16.2, -14.65)], -.2, 1.9, JOIN, 'Stop', b)
