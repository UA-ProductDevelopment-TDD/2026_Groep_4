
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

B_OUT = [[-8.1591, -13.2211], [-8.9153, -13.0168], [-9.4911, -12.7444], [-10.411, -12.0173], [-10.7528, -11.6008], [-11.1431, -10.9216], [-11.3577, -10.3218], [-11.4868, -9.5492], [-11.497, 21.3513], [-11.2863, 22.567], [-11.0801, 23.0647], [-10.6651, 23.7291], [-10.1284, 24.2997], [-9.4908, 24.7546], [-8.7766, 25.0765], [-8.0134, 25.2527], [2.1677, 25.29], [2.7295, 25.3435], [3.434, 25.6023], [4.0298, 26.0588], [5.1866, 27.3165], [6.2327, 28.1678], [26.0894, 42.0794], [44.6462, 57.0269], [45.1949, 57.8301], [45.395, 58.7819], [44.8651, 64.4511], [44.6805, 64.9085], [44.245, 65.5048], [43.8653, 65.8198], [42.9161, 66.3575], [42.5432, 66.7065], [42.1353, 67.353], [41.9419, 68.0926], [41.9409, 78.995], [42.224, 79.9285], [42.8429, 80.6825], [43.7031, 81.1424], [44.4288, 81.25], [63.4288, 81.25], [64.1546, 81.1424], [65.0148, 80.6825], [65.6336, 79.9285], [65.8212, 79.4757], [65.9288, 78.75], [65.9173, 66.9554], [65.7469, 66.2586], [65.1445, 65.1044], [65.0172, 64.3546], [65.8877, 54.157], [65.9201, 52.8924], [65.76, 51.4327], [65.2769, 49.705], [64.7353, 48.5171], [63.947, 47.2782], [63.1005, 46.2843], [62.1652, 45.4327], [37.768, 25.8327], [17.2551, 11.4949], [16.5424, 11.0939], [15.3411, 10.5771], [13.0664, 9.9784], [12.4297, 9.604], [12.0786, 9.2573], [11.6123, 8.3931], [11.5, 7.6008], [11.4868, -9.5495], [11.3576, -10.3222], [11.0801, -11.0547], [10.6651, -11.7191], [10.1284, -12.2897], [9.1416, -12.9231], [8.5418, -13.1377], [7.7692, -13.2668], [-7.4386, -13.28]]
E = [-100.34472970560971, -7.599999999999994, -23.777816479772696]; N = [-0.9510565162951535, 0.0, 0.3090169943749474]; X = [0.3090169943749474, 0.0, 0.9510565162951535]; Yv = [0.0, 0.9999999999999999, -0.0]
BZ = [-3.5, 1.5]; SC = [-6.4, -6.33, 6.4, 18.34]; EARS = [-8.25, 20.25]; JQ = [[48.6715, 78.25, -3.5], [59.1862, 78.25, -3.5]]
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
