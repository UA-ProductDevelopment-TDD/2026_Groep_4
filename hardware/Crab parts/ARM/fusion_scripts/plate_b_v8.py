
import adsk.core, adsk.fusion, math
VI = adsk.core.ValueInput.createByString
cm = 0.1
def pt(x, y, z): return adsk.core.Point3D.create(x*cm, y*cm, z*cm)
NEW = adsk.fusion.FeatureOperations.NewBodyFeatureOperation
JOIN = adsk.fusion.FeatureOperations.JoinFeatureOperation
CUT = adsk.fusion.FeatureOperations.CutFeatureOperation
def P(des, n, v, c=''):
    up = des.userParameters; p = up.itemByName(n)
    if p: p.expression = v
    else: up.add(n, VI(v), 'mm', c)
class B:
    def __init__(s, comp): s.c = comp; s.ex = comp.features.extrudeFeatures
    def off(s, base, expr, name):
        pi = s.c.constructionPlanes.createInput(); pi.setByOffset(base, VI(expr)); p = s.c.constructionPlanes.add(pi); p.name = name; return p
    def sk(s, plane, name):
        k = s.c.sketches.add(plane); k.name = name; return k
    def poly(s, k, pts3):
        L = k.sketchCurves.sketchLines; q = [k.modelToSketchSpace(p) for p in pts3]
        for i in range(len(q)): L.addByTwoPoints(q[i], q[(i+1) % len(q)])
    def circ(s, k, c3, d_expr, d_val):
        c = k.sketchCurves.sketchCircles.addByCenterRadius(k.modelToSketchSpace(c3), d_val*cm/2)
        tp = k.modelToSketchSpace(c3); tp = adsk.core.Point3D.create(tp.x + 0.3, tp.y + 0.3, 0)
        dm = k.sketchDimensions.addDiameterDimension(c, tp); dm.parameter.expression = d_expr
        return c
    def extrude(s, k, dist, op, name, body=None, profs=None, sym=False):
        col = adsk.core.ObjectCollection.create()
        for p in (profs if profs is not None else [k.profiles.item(i) for i in range(k.profiles.count)]): col.add(p)
        inp = s.ex.createInput(col, op)
        if sym: inp.setSymmetricExtent(VI(dist), True)
        else: inp.setDistanceExtent(False, VI(dist))
        if body is not None: inp.participantBodies = [body]
        f = s.ex.add(inp); f.name = name; return f
def find_occ(root, name):
    for o in root.allOccurrences:
        if o.component.name == name: return o

import json
_D = json.load(open(r'C:\Users\milan\Documents\GitHub\2026_Groep_4\hardware\Crab parts\ARM\fusion_scripts\v8_data.json'))
B_OUT = _D['B_OUT']
E = _D['E']; N = [-0.9510565162951535, 0.0, 0.3090169943749474]; X = [0.3090169943749474, 0.0, 0.9510565162951535]; Yv = [0.0, 0.9999999999999999, -0.0]
BZ = [-3.5, 1.5]; SC = [-6.4, -6.33, 6.4, 18.34]; EARS = [-8.25, 20.25]; JQ = _D['JQ']
def L2B(xs, ys, zs): return pt(*[E[j] + xs * X[j] + ys * Yv[j] + zs * N[j] for j in range(3)])
def build():
    app = adsk.core.Application.get(); des = adsk.fusion.Design.cast(app.activeProduct); root = des.rootComponent
    P(des, 'PLATE_B_T', '5 mm', 'plate B thickness')
    P(des, 'B_EAR_PILOT_D', '1.7 mm', 'elbow servo ear screws (M2 self-tapping)')
    P(des, 'B_JOINT_D', '2.8 mm', 'M2.5 clearance A-B')
    P(des, 'B_CB_D', '5.6 mm', 'M2.5 head counterbore')
    P(des, 'B_CB_DEPTH', '2.5 mm', 'M2.5 head sunk depth')
    occ = find_occ(root, 'Plate B'); c = occ.component; b = B(c)
    pi = c.constructionPlanes.createInput()
    pi.setByAngle(c.yConstructionAxis, VI('-72 deg'), c.xYConstructionPlane)
    tilt = c.constructionPlanes.add(pi); tilt.name = 'elbow servo plane (through Y axis, 18 deg tilt)'
    n = tilt.geometry.normal; nv = [n.x, n.y, n.z]
    sgn = 1 if sum(nv[j] * N[j] for j in range(3)) > 0 else -1
    o = tilt.geometry.origin
    d = sum((E[j] + BZ[0] * N[j]) * nv[j] for j in range(3)) - sum([o.x*10, o.y*10, o.z*10][j] * nv[j] for j in range(3))
    print('tilt normal', [round(v,4) for v in nv], 'sign', sgn, 'offset', round(d, 3))
    pin = b.off(tilt, '%.4f mm' % d, 'B inner face (servo ears)')
    k = b.sk(pin, 'B outline'); b.poly(k, [L2B(x, y, BZ[0]) for x, y in B_OUT])
    T = 'PLATE_B_T' if sgn > 0 else '-PLATE_B_T'
    body = b.extrude(k, T, NEW, 'Plate B').bodies.item(0); body.name = 'Plate B'
    k = b.sk(pin, 'servo cut-out'); b.poly(k, [L2B(SC[0], SC[1], BZ[0]), L2B(SC[2], SC[1], BZ[0]), L2B(SC[2], SC[3], BZ[0]), L2B(SC[0], SC[3], BZ[0])])
    b.extrude(k, '30 mm', CUT, 'servo cut-out', body, sym=True)
    k = b.sk(pin, 'ear pilots')
    for y in EARS: b.circ(k, L2B(0, y, BZ[0]), 'B_EAR_PILOT_D', 1.7)
    profs = [k.profiles.item(i) for i in range(k.profiles.count)]
    b.extrude(k, '30 mm', CUT, 'ear pilots', body, sym=True)
    k = b.sk(pin, 'A-B screw holes')
    for q in JQ: b.circ(k, L2B(q[0], q[1], BZ[0]), 'B_JOINT_D', 2.8)
    b.extrude(k, '30 mm', CUT, 'A-B screw holes', body, sym=True)
    pout = b.off(pin, T, 'B outer face')
    k = b.sk(pout, 'A-B screw heads')
    for q in JQ: b.circ(k, L2B(q[0], q[1], BZ[1]), 'B_CB_D', 5.6)
    b.extrude(k, '-B_CB_DEPTH' if sgn > 0 else 'B_CB_DEPTH', CUT, 'A-B screw head counterbores', body)
    print('Plate B vol mm3 %.1f' % (body.volume * 1000))
    bb = body.boundingBox; print('B bbox', [round(v*10,1) for v in bb.minPoint.asArray()], [round(v*10,1) for v in bb.maxPoint.asArray()])
