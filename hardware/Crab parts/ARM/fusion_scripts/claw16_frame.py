import adsk.core, adsk.fusion, math
SPL = [[-2.2863, -0.2465], [-2.6439, -0.04], [-2.6688, 0.0008], [-2.6481, 0.0439], [-2.2863, 0.253], [-2.2766, 0.3299], [-2.5716, 0.6189], [-2.5866, 0.6547], [-2.5548, 0.7012], [-2.1524, 0.8137], [-2.1238, 0.8858], [-2.3401, 1.2434], [-2.3347, 1.2952], [-2.2961, 1.3149], [-1.8832, 1.3236], [-1.8376, 1.3863], [-1.957, 1.7815], [-1.9551, 1.8157], [-1.9317, 1.8406], [-1.9026, 1.8456], [-1.4956, 1.7504], [-1.4359, 1.7998], [-1.4532, 2.2174], [-1.428, 2.258], [-1.3802, 2.2588], [-1.0142, 2.0675], [-0.944, 2.1005], [-0.8569, 2.5092], [-0.836, 2.5363], [-0.8076, 2.544], [-0.7758, 2.5312], [-0.4689, 2.2549], [-0.3928, 2.2694], [-0.2067, 2.6436], [-0.17, 2.6667], [-0.1257, 2.6487], [0.1057, 2.3007], [0.183, 2.2959], [0.4528, 2.6084], [0.4826, 2.6251], [0.5118, 2.6211], [0.536, 2.5969], [0.6738, 2.2023], [0.7474, 2.1783], [1.0908, 2.4166], [1.1386, 2.417], [1.1643, 2.382], [1.1995, 1.9656], [1.2649, 1.9241], [1.6567, 2.0696], [1.6993, 2.0613], [1.7193, 2.0178], [1.6498, 1.6057], [1.7029, 1.5492], [2.1136, 1.5923], [2.1578, 1.5739], [2.1663, 1.5269], [1.9965, 1.145], [2.0338, 1.0772], [2.4423, 1.0169], [2.4724, 1.0006], [2.4846, 0.9738], [2.4771, 0.9405], [2.2177, 0.6127], [2.237, 0.5377], [2.6222, 0.3754], [2.6482, 0.3353], [2.6323, 0.2949], [2.2996, 0.042], [2.2996, -0.0354], [2.6324, -0.2884], [2.6482, -0.3288], [2.6221, -0.3689], [2.237, -0.531], [2.2177, -0.6062], [2.4771, -0.9338], [2.4846, -0.9672], [2.4724, -0.994], [2.4423, -1.0103], [2.0337, -1.0707], [1.9965, -1.1385], [2.1663, -1.5204], [2.1577, -1.5675], [2.1185, -1.5861], [1.7028, -1.5427], [1.6498, -1.5992], [1.7193, -2.0112], [1.7032, -2.0515], [1.6567, -2.063], [1.2649, -1.9176], [1.1995, -1.9591], [1.1643, -2.3755], [1.1506, -2.4016], [1.1197, -2.4162], [1.0866, -2.4075], [0.7475, -2.1718], [0.6738, -2.1958], [0.536, -2.5904], [0.4976, -2.6188], [0.4563, -2.6055], [0.1831, -2.2893], [0.1057, -2.2942], [-0.1257, -2.6421], [-0.1502, -2.6584], [-0.1844, -2.6563], [-0.2092, -2.6327], [-0.3928, -2.2629], [-0.4689, -2.2483], [-0.7759, -2.5247], [-0.8224, -2.5358], [-0.8569, -2.5027], [-0.944, -2.094], [-1.0141, -2.061], [-1.3846, -2.2544], [-1.414, -2.2568], [-1.4429, -2.2385], [-1.4533, -2.2059], [-1.4359, -1.7933], [-1.4956, -1.7439], [-1.8977, -1.8382], [-1.9401, -1.8288], [-1.9582, -1.7798], [-1.8376, -1.3797], [-1.8832, -1.317], [-2.301, -1.308], [-2.3434, -1.2709], [-2.3377, -1.2325], [-2.1238, -0.8793], [-2.1524, -0.8072], [-2.5548, -0.6946], [-2.5856, -0.658], [-2.5716, -0.6123], [-2.2766, -0.3233]]
cm = 0.1
VI = adsk.core.ValueInput.createByString
def P3(u, v, w): return adsk.core.Point3D.create(u*cm, v*cm, w*cm)
def S2(k, u, v, w):
    p = k.modelToSketchSpace(P3(u, v, w)); return adsk.core.Point3D.create(p.x, p.y, 0)
BASE = 3.5177467602873715
AX = (32.5, 0.0)            # elbow axis on the jaw centre line
OLD = (34.0, 7.6)
PX, PY, W_AXIS, SERVO_FRONT = 40.91, 9.0, 11.917746760287372, 27.507598198494296
def build():
    app = adsk.core.Application.get(); des = adsk.fusion.Design.cast(app.activeProduct)
    up = des.userParameters
    for n, v, c in (('ELBOW_BOSS_R', '4.2 mm', 'boss round the elbow socket'), ('ELBOW_BOSS_H', '4.4 mm', 'boss height above the underside'),
                    ('GEAR_ROOM_R', '8.5 mm', 'finger gear sweep room'), ('PINION_ROOM_R', '7.1 mm', 'pinion sweep room'),
                    ('E_SOCKET_DEPTH', '3.7 mm', 'elbow spline socket depth'), ('E_SOCKET_FLOOR', '0.8 mm', 'floor under the M2 head'),
                    ('E_SCREW_D', '2.4 mm', 'M2 clearance'), ('E_HEAD_D', '4.4 mm', 'M2 head hole')):
        if not up.itemByName(n): up.add(n, VI(v), 'mm', c)
    occ = [o for o in des.rootComponent.allOccurrences if o.component.name == 'claw frame'][0]
    c = occ.component; body = c.bRepBodies.item(0); ex = c.features.extrudeFeatures
    J, C, N = adsk.fusion.FeatureOperations.JoinFeatureOperation, adsk.fusion.FeatureOperations.CutFeatureOperation, adsk.fusion.FeatureOperations.NewBodyFeatureOperation
    pi = c.constructionPlanes.createInput(); pi.setByOffset(c.xYConstructionPlane, VI('%.6f mm' % BASE)); under = c.constructionPlanes.add(pi); under.name = 'claw underside'
    def extr(k, profs, dist, op, name, bodies=None):
        col = adsk.core.ObjectCollection.create()
        for p in profs: col.add(p)
        i = ex.createInput(col, op); i.setDistanceExtent(False, VI(dist))
        if bodies: i.participantBodies = bodies
        f = ex.add(i); f.name = name; return f
    def circ(k, u, v, d_expr, r):
        ci = k.sketchCurves.sketchCircles.addByCenterRadius(S2(k, u, v, BASE), r*cm)
        dm = k.sketchDimensions.addDiameterDimension(ci, S2(k, u + 1, v + 1, BASE)); dm.parameter.expression = d_expr
        return ci
    # 1 fill the old off-centre socket
    k = c.sketches.add(under); k.name = 'old elbow socket fill'
    k.sketchCurves.sketchCircles.addByCenterRadius(S2(k, OLD[0], OLD[1], BASE), 0.27)
    extr(k, [k.profiles.item(0)], '14.8 mm', J, 'old elbow socket fill', [body])
    # 2 boss on the centre line, clear of the claw servo and the finger gear sweep
    k = c.sketches.add(under); k.name = 'elbow boss'
    circ(k, AX[0], AX[1], 'ELBOW_BOSS_R * 2', 4.2)
    circ(k, PX, -PY, 'GEAR_ROOM_R * 2', 8.5)
    L = k.sketchCurves.sketchLines
    L.addByTwoPoints(S2(k, SERVO_FRONT + 0.3, -10, BASE), S2(k, SERVO_FRONT + 0.3, 10, BASE))
    good = [p for p in [k.profiles.item(i) for i in range(k.profiles.count)] if 35 < p.areaProperties().area * 100 < 56]
    print('boss profiles', [round(k.profiles.item(i).areaProperties().area * 100, 1) for i in range(k.profiles.count)])
    boss = extr(k, good, 'ELBOW_BOSS_H', N, 'elbow boss').bodies.item(0); boss.name = 'elbow boss'
    # 3 pinion sweep room (cylinder along u)
    pi = c.constructionPlanes.createInput(); pi.setByOffset(c.yZConstructionPlane, VI('30.6 mm')); pp = c.constructionPlanes.add(pi); pp.name = 'pinion room start'
    k = c.sketches.add(pp); k.name = 'pinion room'
    ci = k.sketchCurves.sketchCircles.addByCenterRadius(S2(k, 30.6, -PY, W_AXIS), 0.71)
    dm = k.sketchDimensions.addDiameterDimension(ci, S2(k, 30.6, -PY + 2, W_AXIS + 2)); dm.parameter.expression = 'PINION_ROOM_R * 2'
    extr(k, [k.profiles.item(0)], '6.1 mm', C, 'pinion room', [boss])
    cb = c.features.combineFeatures; tools = adsk.core.ObjectCollection.create(); tools.add(boss)
    ci_ = cb.createInput(body, tools); ci_.operation = J; cb.add(ci_).name = 'join elbow boss'
    # 4 spline socket + M2
    k = c.sketches.add(under); k.name = 'elbow spline socket'
    q = [S2(k, AX[0] - x, AX[1] - y, BASE) for x, y in SPL]
    for i in range(len(q)): k.sketchCurves.sketchLines.addByTwoPoints(q[i], q[(i + 1) % len(q)])
    extr(k, [k.profiles.item(0)], 'E_SOCKET_DEPTH', C, 'elbow spline socket', [body])
    pi = c.constructionPlanes.createInput(); pi.setByOffset(under, VI('E_SOCKET_DEPTH')); p2 = c.constructionPlanes.add(pi); p2.name = 'elbow socket floor'
    k = c.sketches.add(p2); k.name = 'elbow M2 hole'; circ(k, AX[0], AX[1], 'E_SCREW_D', 1.2)
    k.sketchCurves.sketchCircles.item(0)
    extr(k, [k.profiles.item(0)], 'E_SOCKET_FLOOR + 0.1 mm', C, 'elbow M2 hole', [body])
    pi = c.constructionPlanes.createInput(); pi.setByOffset(under, VI('E_SOCKET_DEPTH + E_SOCKET_FLOOR')); p3 = c.constructionPlanes.add(pi); p3.name = 'elbow head seat'
    k = c.sketches.add(p3); k.name = 'elbow M2 head'; circ(k, AX[0], AX[1], 'E_HEAD_D', 2.2)
    extr(k, [k.profiles.item(0)], '20 mm', C, 'elbow M2 head hole', [body])
    print('frame vol %.1f' % (body.volume * 1000), 'bodies', c.bRepBodies.count)
