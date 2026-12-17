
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

A_OUT = [[0.2945, 12.9348], [-81.0557, 16.6875], [-81.4311, 16.7793], [-81.7819, 16.9416], [-82.0949, 17.1684], [-82.3584, 17.4511], [-82.5626, 17.7792], [-82.6999, 18.1404], [-82.7652, 18.5213], [-82.756, 18.9077], [-77.6449, 34.7287], [-77.3399, 35.2197], [-76.9073, 35.6029], [-76.3832, 35.8465], [-76.0043, 35.9207], [-70.4459, 35.9282], [0.9476, 32.8845], [2.2388, 32.6757], [2.934, 32.4894], [3.7964, 32.1808], [4.452, 31.8838], [5.2526, 31.4388], [6.0613, 30.883], [6.6177, 30.4264], [7.2759, 29.7894], [7.7505, 29.2483], [8.3324, 28.4582], [8.8033, 27.6726], [9.1217, 27.027], [9.4583, 26.1752], [9.6672, 25.4864], [9.8712, 24.5266], [9.9952, 23.2245], [9.9759, 22.2433], [9.8606, 21.2688], [9.6503, 20.3103], [9.347, 19.3771], [8.9538, 18.478], [8.4743, 17.6218], [7.9132, 16.8167], [7.2759, 16.0706], [6.5685, 15.3904], [5.7979, 14.7829], [4.9714, 14.2538], [4.097, 13.8083], [3.1832, 13.4507], [2.2388, 13.1843], [1.2727, 13.0118]]
SPL = [[-2.2863, -0.2465], [-2.6439, -0.04], [-2.6688, 0.0008], [-2.6481, 0.0439], [-2.2863, 0.253], [-2.2766, 0.3299], [-2.5716, 0.6189], [-2.5866, 0.6547], [-2.5548, 0.7012], [-2.1524, 0.8137], [-2.1238, 0.8858], [-2.3401, 1.2434], [-2.3347, 1.2952], [-2.2961, 1.3149], [-1.8832, 1.3236], [-1.8376, 1.3863], [-1.957, 1.7815], [-1.9551, 1.8157], [-1.9317, 1.8406], [-1.9026, 1.8456], [-1.4956, 1.7504], [-1.4359, 1.7998], [-1.4532, 2.2174], [-1.428, 2.258], [-1.3802, 2.2588], [-1.0142, 2.0675], [-0.944, 2.1005], [-0.8569, 2.5092], [-0.836, 2.5363], [-0.8076, 2.544], [-0.7758, 2.5312], [-0.4689, 2.2549], [-0.3928, 2.2694], [-0.2067, 2.6436], [-0.17, 2.6667], [-0.1257, 2.6487], [0.1057, 2.3007], [0.183, 2.2959], [0.4528, 2.6084], [0.4826, 2.6251], [0.5118, 2.6211], [0.536, 2.5969], [0.6738, 2.2023], [0.7474, 2.1783], [1.0908, 2.4166], [1.1386, 2.417], [1.1643, 2.382], [1.1995, 1.9656], [1.2649, 1.9241], [1.6567, 2.0696], [1.6993, 2.0613], [1.7193, 2.0178], [1.6498, 1.6057], [1.7029, 1.5492], [2.1136, 1.5923], [2.1578, 1.5739], [2.1663, 1.5269], [1.9965, 1.145], [2.0338, 1.0772], [2.4423, 1.0169], [2.4724, 1.0006], [2.4846, 0.9738], [2.4771, 0.9405], [2.2177, 0.6127], [2.237, 0.5377], [2.6222, 0.3754], [2.6482, 0.3353], [2.6323, 0.2949], [2.2996, 0.042], [2.2996, -0.0354], [2.6324, -0.2884], [2.6482, -0.3288], [2.6221, -0.3689], [2.237, -0.531], [2.2177, -0.6062], [2.4771, -0.9338], [2.4846, -0.9672], [2.4724, -0.994], [2.4423, -1.0103], [2.0337, -1.0707], [1.9965, -1.1385], [2.1663, -1.5204], [2.1577, -1.5675], [2.1185, -1.5861], [1.7028, -1.5427], [1.6498, -1.5992], [1.7193, -2.0112], [1.7032, -2.0515], [1.6567, -2.063], [1.2649, -1.9176], [1.1995, -1.9591], [1.1643, -2.3755], [1.1506, -2.4016], [1.1197, -2.4162], [1.0866, -2.4075], [0.7475, -2.1718], [0.6738, -2.1958], [0.536, -2.5904], [0.4976, -2.6188], [0.4563, -2.6055], [0.1831, -2.2893], [0.1057, -2.2942], [-0.1257, -2.6421], [-0.1502, -2.6584], [-0.1844, -2.6563], [-0.2092, -2.6327], [-0.3928, -2.2629], [-0.4689, -2.2483], [-0.7759, -2.5247], [-0.8224, -2.5358], [-0.8569, -2.5027], [-0.944, -2.094], [-1.0141, -2.061], [-1.3846, -2.2544], [-1.414, -2.2568], [-1.4429, -2.2385], [-1.4533, -2.2059], [-1.4359, -1.7933], [-1.4956, -1.7439], [-1.8977, -1.8382], [-1.9401, -1.8288], [-1.9582, -1.7798], [-1.8376, -1.3797], [-1.8832, -1.317], [-2.301, -1.308], [-2.3434, -1.2709], [-2.3377, -1.2325], [-2.1238, -0.8793], [-2.1524, -0.8072], [-2.5548, -0.6946], [-2.5856, -0.658], [-2.5716, -0.6123], [-2.2766, -0.3233]]
JP = [[-81.9757, 70.65, 21.43], [-78.7265, 70.65, 31.43]]
N = [-0.9510565162951535, 0.0, 0.3090169943749474]; X = [0.3090169943749474, 0.0, 0.9510565162951535]
Y0 = 67.65; SH = [0.0, 63.650000000000006, 22.93]; BZ0 = -3.5
def build():
    app = adsk.core.Application.get(); des = adsk.fusion.Design.cast(app.activeProduct); root = des.rootComponent
    P(des, 'PLATE_A_T', '6 mm', 'plate A thickness (spline top + 0.2 gap + floor + 1.5 head)')
    P(des, 'A_SOCKET_DEPTH', '3.7 mm', 'spline socket depth from the inner face (spline 3.5 + 0.2)')
    P(des, 'A_SOCKET_FLOOR', '0.8 mm', 'floor between spline top and M2 head')
    P(des, 'A_SCREW_D', '2.4 mm', 'stock M2x4 clearance')
    P(des, 'A_HEAD_D', '4.4 mm', 'M2 head counterbore')
    occ = find_occ(root, 'Plate A'); c = occ.component; b = B(c)
    pin = b.off(c.xZConstructionPlane, '67.65 mm', 'A inner face (servo side)')
    k = b.sk(pin, 'A outline'); b.poly(k, [pt(x, Y0, z) for x, z in A_OUT])
    body = b.extrude(k, 'PLATE_A_T', NEW, 'Plate A').bodies.item(0); body.name = 'Plate A'
    k = b.sk(pin, 'spline socket (servo teeth, +0.05)'); b.poly(k, [pt(xs, Y0, SH[2] - ys) for xs, ys in SPL])
    b.extrude(k, 'A_SOCKET_DEPTH', CUT, 'spline socket', body)
    p2 = b.off(pin, 'A_SOCKET_DEPTH', 'socket floor')
    k = b.sk(p2, 'M2 hole'); b.circ(k, pt(0, Y0 + 3.7, SH[2]), 'A_SCREW_D', 2.4)
    b.extrude(k, 'A_SOCKET_FLOOR + 0.1 mm', CUT, 'M2 hole', body)
    p3 = b.off(pin, 'A_SOCKET_DEPTH + A_SOCKET_FLOOR', 'head seat')
    k = b.sk(p3, 'M2 head'); b.circ(k, pt(0, Y0 + 4.5, SH[2]), 'A_HEAD_D', 4.4)
    b.extrude(k, 'PLATE_A_T - A_SOCKET_DEPTH - A_SOCKET_FLOOR + 0.1 mm', CUT, 'M2 head counterbore', body)
    pm = b.off(c.xZConstructionPlane, '70.65 mm', 'A mid plane')
    for i, p in enumerate(JP):
        a = [p[j] + N[j] * (BZ0 - 6.0 - BZ0) for j in range(3)]
        a = [p[j] - N[j] * 6.0 for j in range(3)]
        e = [p[j] + N[j] * 0.1 for j in range(3)]
        rr = 1.05
        k = b.sk(pm, 'A-B screw pilot %d (M2.5)' % (i + 1))
        L = k.sketchCurves.sketchLines
        q = lambda v: k.modelToSketchSpace(pt(*v))
        ax = L.addByTwoPoints(q(a), q(e)); ax.isConstruction = True
        a2 = [a[j] + X[j] * rr for j in range(3)]; e2 = [e[j] + X[j] * rr for j in range(3)]
        L.addByTwoPoints(ax.startSketchPoint, q(a2)); L.addByTwoPoints(q(a2), q(e2)); L.addByTwoPoints(q(e2), ax.endSketchPoint)
        L.addByTwoPoints(ax.startSketchPoint, ax.endSketchPoint)
        rv = c.features.revolveFeatures
        ri = rv.createInput(k.profiles.item(0), ax, CUT); ri.setAngleExtent(False, VI('360 deg')); ri.participantBodies = [body]
        rv.add(ri).name = 'A-B screw pilot %d' % (i + 1)
    print('Plate A vol mm3 %.1f' % (body.volume * 1000))
