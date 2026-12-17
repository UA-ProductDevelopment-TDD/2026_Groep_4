import adsk.core, adsk.fusion, math, json
VI = adsk.core.ValueInput.createByString
cm = 0.1
def pt(x, y, z): return adsk.core.Point3D.create(x*cm, y*cm, z*cm)
NEW = adsk.fusion.FeatureOperations.NewBodyFeatureOperation
CUT = adsk.fusion.FeatureOperations.CutFeatureOperation
INTER = adsk.fusion.FeatureOperations.IntersectFeatureOperation
_D = json.load(open(r'C:\Users\milan\Documents\GitHub\2026_Groep_4\hardware\Crab parts\ARM\fusion_scripts\v9_data.json'))
E = _D['E']; AX = _D['AX']; CZ = _D['CZ']
N = [-0.9510565162951535, 0.0, 0.3090169943749474]; X = [0.3090169943749474, 0.0, 0.9510565162951535]; Yv = [0.0, 1.0, 0.0]
E2 = [E[j] + AX * X[j] + CZ * N[j] for j in range(3)]
BZ = [-3.5, 1.5]; SC = [-6.4, -6.33, 6.4, 18.34]; EARS = [-8.25, 20.25]; JQ = _D['JQ']
def L2B(xs, ys, zs, e=E): return pt(*[e[j] + xs * X[j] + ys * Yv[j] + zs * N[j] for j in range(3)])
def P(des, n, v, c=''):
    up = des.userParameters; p = up.itemByName(n)
    if p: p.expression = v
    else: up.add(n, VI(v), 'mm', c)
def S2(k, p):
    q = k.modelToSketchSpace(p); return adsk.core.Point3D.create(q.x, q.y, 0)
def poly(k, pts):
    L = k.sketchCurves.sketchLines; q = [S2(k, p) for p in pts]
    for i in range(len(q)): L.addByTwoPoints(q[i], q[(i + 1) % len(q)])
def build():
    app = adsk.core.Application.get(); des = adsk.fusion.Design.cast(app.activeProduct); root = des.rootComponent
    P(des, 'PLATE_B_T', '5 mm', 'plate B thickness'); P(des, 'B_EAR_PILOT_D', '1.7 mm'); P(des, 'B_JOINT_D', '2.8 mm'); P(des, 'B_CB_D', '5.6 mm'); P(des, 'B_CB_DEPTH', '2.5 mm')
    occ = [o for o in root.allOccurrences if o.component.name == 'Plate B'][0]; c = occ.component
    ex = c.features.extrudeFeatures; cps = c.constructionPlanes
    def plane_off(base, mm, name):
        pi = cps.createInput(); pi.setByOffset(base, VI('%.4f mm' % mm)); p = cps.add(pi); p.name = name; return p
    def extr(k, dist, op, name, body=None, sym=True, profs=None):
        col = adsk.core.ObjectCollection.create()
        for p in (profs or [k.profiles.item(i) for i in range(k.profiles.count)]): col.add(p)
        i = ex.createInput(col, op)
        if sym: i.setSymmetricExtent(VI(dist), True)
        else: i.setDistanceExtent(False, VI(dist))
        if body is not None: i.participantBodies = [body]
        f = ex.add(i); f.name = name; return f
    def circ(k, p, expr, d):
        ci = k.sketchCurves.sketchCircles.addByCenterRadius(S2(k, p), d * cm / 2)
        q = S2(k, p); dm = k.sketchDimensions.addDiameterDimension(ci, adsk.core.Point3D.create(q.x + .3, q.y + .3, 0)); dm.parameter.expression = expr
    pi = cps.createInput(); pi.setByAngle(c.yConstructionAxis, VI('-72 deg'), c.xYConstructionPlane)
    tilt = cps.add(pi); tilt.name = 'elbow servo plane (through Y axis, 18 deg tilt)'
    n = tilt.geometry.normal; nv = [n.x, n.y, n.z]; sgn = 1 if sum(nv[j] * N[j] for j in range(3)) > 0 else -1
    def off_for(e): return sum((e[j] + BZ[0] * N[j]) * nv[j] for j in range(3)) * 1.0
    pj = plane_off(tilt, off_for(E), 'B joint face (inner)')
    pn = plane_off(tilt, off_for(E2), 'B servo face (inner, ears)')
    k = c.sketches.add(pj); k.name = 'B side outline'; poly(k, [L2B(x, y, BZ[0]) for x, y in _D['B_SIL']])
    body = extr(k, '80 mm', NEW, 'B side outline').bodies.item(0); body.name = 'Plate B'
    pi = cps.createInput(); pi.setByAngle(c.yConstructionAxis, VI('18 deg'), c.xYConstructionPlane)
    tp = cps.add(pi); tp.name = 'B top-view plane (normal along the servo)'
    tn = tp.geometry.normal; print('top plane normal', round(tn.x,3), round(tn.y,3), round(tn.z,3))
    k = c.sketches.add(tp); k.name = 'B top path (crank toward the belly)'; poly(k, [L2B(0, y, z) for y, z in _D['B_STRIP']])
    extr(k, '300 mm', INTER, 'B crank', body)
    k = c.sketches.add(pn); k.name = 'servo cut-out'
    poly(k, [L2B(SC[0], SC[1], BZ[0], E2), L2B(SC[2], SC[1], BZ[0], E2), L2B(SC[2], SC[3], BZ[0], E2), L2B(SC[0], SC[3], BZ[0], E2)])
    extr(k, '30 mm', CUT, 'servo cut-out', body)
    k = c.sketches.add(pn); k.name = 'ear pilots'
    for y in EARS: circ(k, L2B(0, y, BZ[0], E2), 'B_EAR_PILOT_D', 1.7)
    extr(k, '30 mm', CUT, 'ear pilots', body)
    k = c.sketches.add(pj); k.name = 'A-B screw holes'
    for q in JQ: circ(k, L2B(q[0], q[1], BZ[0]), 'B_JOINT_D', 2.8)
    extr(k, '30 mm', CUT, 'A-B screw holes', body)
    po = plane_off(pj, 5.0 * sgn, 'B joint face (outer)')
    k = c.sketches.add(po); k.name = 'A-B screw heads'
    for q in JQ: circ(k, L2B(q[0], q[1], BZ[1]), 'B_CB_D', 5.6)
    extr(k, '-B_CB_DEPTH' if sgn > 0 else 'B_CB_DEPTH', CUT, 'A-B screw head counterbores', body, sym=False)
    print('Plate B vol mm3 %.1f bodies %d' % (body.volume * 1000, c.bRepBodies.count), 'E2', [round(v, 2) for v in E2])

def run(_context: str):
    app = adsk.core.Application.get(); des = adsk.fusion.Design.cast(app.activeProduct); r = des.rootComponent
    print(app.activeDocument.name)
    r.asBuiltJoints.itemByName('Shoulder').jointMotion.rotationValue = 0; r.asBuiltJoints.itemByName('Elbow').jointMotion.rotationValue = 0
    ua = [o for o in r.occurrences if o.component.name == 'Upper arm'][0]; uc = ua.component
    for o in list(uc.occurrences):
        if o.component.name == 'Plate B': o.deleteMe()
    o = uc.occurrences.addNewComponent(adsk.core.Matrix3D.create()); o.component.name = 'Plate B'
    build()
    pb = [o for o in r.allOccurrences if o.component.name=='Plate B'][0]
    bB = pb.component.bRepBodies.item(0).createForAssemblyContext(pb)
    claw = []
    for o in r.allOccurrences:
        if 'Claw v15:1' in o.fullPathName: claw += [b.createForAssemblyContext(o) for b in o.component.bRepBodies]
    e = r.asBuiltJoints.itemByName('Elbow'); hits = []
    for a in range(-90, 91, 10):
        e.jointMotion.rotationValue = math.radians(a)
        col = adsk.core.ObjectCollection.create(); col.add(bB)
        for b in claw: col.add(b)
        res = des.analyzeInterference(des.createInterferenceInput(col))
        v = [round(x.interferenceBody.volume*1000,1) for x in res if bB in (x.entityOne, x.entityTwo)]
        if v: hits.append((a, v))
    e.jointMotion.rotationValue = 0
    print('B vs claw hits', hits)
