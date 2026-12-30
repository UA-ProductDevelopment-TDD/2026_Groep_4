"""Camera clip v12 (Fusion): the half ring of v5, thicker, with real fillets at the arm. Body frame, mm.
Local axes: e = across the clip (towards the battery), y = dog's head, w = camera axis (45 degrees, away from the body)."""
import adsk.core, adsk.fusion, math
O = adsk.fusion.FeatureOperations
VR = adsk.core.ValueInput.createByReal
R_IN, WALL, WIDTH = 3.15, 1.2, 3.5      # inner radius as printed in v5, fingers 1.8 -> 1.2 (v11 too stiff in PETG), width 2.3 -> 3.5
W0, E0 = 29.38, -17.037                 # clip face on the body side (outer face stays at 32.88, where the arm ends), ring centre
ARM_Y, FIL = -4.47, 1.2                 # arm face the clip grows out of, fillet in the plane of the ring
FACE_FIL = 0.8                          # fillet along the two flat sides of the clip
S = math.sqrt(.5)
def B(e, y, w):
    e += E0
    return adsk.core.Point3D.create((e*S - w*S)/10, y/10, (-e*S - w*S)/10)

def build(comp):
    def plane(w, name):
        k = comp.sketches.add(comp.xYConstructionPlane); k.name = name + ' points'; k.isLightBulbOn = False
        t = [k.sketchPoints.add(k.modelToSketchSpace(B(*p, w))) for p in ((0, 0), (5, 0), (0, 5))]
        pi = comp.constructionPlanes.createInput(); pi.setByThreePoints(*t); pl = comp.constructionPlanes.add(pi); pl.isLightBulbOn = False
        return pl
    def ext(pl, k, d, op, name, body=None):
        n = pl.geometry.normal; up = -(n.x + n.z)
        i = comp.features.extrudeFeatures.createInput(k.profiles.item(0), op); i.setDistanceExtent(False, VR(d/10*(1 if up > 0 else -1)))
        if body: i.participantBodies = [body]
        f = comp.features.extrudeFeatures.add(i); f.name = name; return f
    # arm stub: lies fully inside the real arm, only there to carry the fillets
    p0 = plane(W0 - 1.3, 'Arm stub'); k = comp.sketches.add(p0); k.name = 'Arm stub'; k.isLightBulbOn = False
    q = [k.modelToSketchSpace(B(e, y, W0 - 1.3)) for e, y in ((-5.25, -7.0), (5.25, -7.0), (5.25, ARM_Y), (-5.25, ARM_Y))]
    L = k.sketchCurves.sketchLines; a = b = L.addByTwoPoints(q[0], q[1])
    for p in q[2:]: b = L.addByTwoPoints(b.endSketchPoint, p)
    L.addByTwoPoints(b.endSketchPoint, a.startSketchPoint)
    body = ext(p0, k, WIDTH + 1.3 + STUB_END, O.NewBodyFeatureOperation, 'Arm stub').bodies.item(0); body.name = 'Camera clip'
    # half ring with fillets in its own plane
    p1 = plane(W0, 'Clip'); k = comp.sketches.add(p1); k.name = 'Clip'; k.isLightBulbOn = False
    m = lambda e, y: k.modelToSketchSpace(B(e, y, W0))
    C = k.sketchCurves; ln, arc = C.sketchLines, C.sketchArcs
    ro = R_IN + WALL; yc = ARM_Y + FIL; ec = math.sqrt((ro + FIL)**2 - yc**2); te, ty = ec*ro/(ro + FIL), yc*ro/(ro + FIL)
    ti, to = math.radians(20), math.radians(20)
    def mid(c, r, a0, a1): t = (a0 + a1)/2; return (c[0] + r*math.cos(t), c[1] + r*math.sin(t))
    # angle measured from +e towards +y; mouth at +y
    pts = {}
    inA, inB = (R_IN*math.cos(ti), R_IN*math.sin(ti)), (-R_IN*math.cos(ti), R_IN*math.sin(ti))
    ouA, ouB = (ro*math.cos(to), ro*math.sin(to)), (-ro*math.cos(to), ro*math.sin(to))
    arc.addByThreePoints(m(*inA), m(0, -R_IN), m(*inB))
    for s in (1, -1):
        t0, t1 = math.atan2(ty, te), to
        g = (ro*math.cos((t0 + t1)/2), ro*math.sin((t0 + t1)/2))
        arc.addByThreePoints(m(s*te, ty), m(s*g[0], g[1]), m(s*ouA[0], ouA[1]))
        # rounded tip that guides the camera in
        c = ((inA[0] + ouA[0])/2, (inA[1] + ouA[1])/2); r = WALL/2
        arc.addByThreePoints(m(s*inA[0], inA[1]), m(s*(c[0] - r*math.sin(ti)), c[1] + r*math.cos(ti)), m(s*ouA[0], ouA[1]))
        # fillet arc: centre (s*ec, yc)
        a0, a1 = math.atan2(ty - yc, te - ec), -math.pi/2
        if a0 > 0: a0 -= 2*math.pi
        h = (a0 + a1)/2 if abs(a0 - a1) < math.pi else (a0 + a1)/2 + math.pi
        arc.addByThreePoints(m(s*te, ty), m(s*(ec + FIL*math.cos(h)), yc + FIL*math.sin(h)), m(s*ec, ARM_Y))
        ln.addByTwoPoints(m(s*ec, ARM_Y), m(s*ec, ARM_Y - 1))
    ln.addByTwoPoints(m(ec, ARM_Y - 1), m(-ec, ARM_Y - 1))
    print('profiles', k.profiles.count, 'fillet reaches e', round(ec, 2))
    ext(p1, k, WIDTH, O.JoinFeatureOperation, 'Clip', body)
    # fillets along the flat sides, where the clip meets the arm face
    es = adsk.core.ObjectCollection.create()
    for ed in body.edges:
        g = ed.geometry
        if not isinstance(g, adsk.core.Line3D): continue
        u, v = ed.startVertex.geometry, ed.endVertex.geometry
        if abs(u.y*10 - ARM_Y) > .01 or abs(v.y*10 - ARM_Y) > .01: continue
        w0, w1 = -(u.x + u.z)*10*S, -(v.x + v.z)*10*S
        if abs(w0 - w1) < .01 and (abs(w0 - W0) < .01 or abs(w0 - W0 - WIDTH) < .01): es.add(ed)
    print('side edges', es.count)
    i = comp.features.filletFeatures.createInput(); i.addConstantRadiusEdgeSet(es, VR(FACE_FIL/10), False); comp.features.filletFeatures.add(i).name = 'Clip side fillets'
    return body
STUB_END = -0.05
