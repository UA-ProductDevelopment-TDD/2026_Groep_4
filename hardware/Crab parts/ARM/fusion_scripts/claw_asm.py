
import adsk.core, adsk.fusion, math
G = {"M": [[-0.30901699437494745, -3.7843667304341506e-17, -0.9510565162951536, -90.29680198299465], [1.2246467991473532e-16, -1.0, 0.0, 5.329070518200751e-15], [-0.9510565162951536, -1.1647083184890926e-16, 0.30901699437494745, 8.707129520926099]], "PX": 40.910000000000004, "PY": 9.0, "W0": 5.0, "W1": 17.0, "W_AXIS": 11.917746760287372, "SERVO_FRONT": 27.507598198494296, "OPEN": 45.0}
D = r'C:\Users\milan\Documents\GitHub\2026_Groep_4\hardware\Crab parts\ARM\fusion_ref\claw\\'
def build():
    app = adsk.core.Application.get()
    hubfolder = None
    for d in app.documents:
        if d.name == 'Motor hub' and d.dataFile: hubfolder = d.dataFile.parentFolder
    doc = app.documents.add(adsk.core.DocumentTypes.FusionDesignDocumentType)
    des = adsk.fusion.Design.cast(app.activeProduct); des.designType = adsk.fusion.DesignTypes.ParametricDesignType
    root = des.rootComponent
    im = app.importManager
    def comp(name):
        o = root.occurrences.addNewComponent(adsk.core.Matrix3D.create()); o.component.name = name; return o
    def imp(fn, target):
        im.importToTarget(im.createSTEPImportOptions(D + fn + '.step'), target.component)
        o = target.component.occurrences.item(target.component.occurrences.count - 1)
        o.component.name = fn.replace('_', ' '); return o
    groups = {'Frame (fixed finger)': ['claw_frame', 'sock_fixed', 'servo_strap'], 'Claw servo (reference)': ['claw_servo'],
              'Moving finger': ['moving_finger', 'sock_moving', 'pivot_cap'], 'Pinion': ['pinion']}
    occ = {}
    for g, fns in groups.items():
        o = comp(g); occ[g] = o
        for fn in fns: imp(fn, o)
    cm = 0.1
    sk = root.sketches.add(root.xYConstructionPlane); sk.name = 'claw joint axes'
    q = lambda x, y, z: sk.modelToSketchSpace(adsk.core.Point3D.create(x*cm, y*cm, z*cm))
    L = sk.sketchCurves.sketchLines
    piv = L.addByTwoPoints(q(G['PX'], -G['PY'], G['W0']), q(G['PX'], -G['PY'], G['W1'])); piv.isConstruction = True
    pax = L.addByTwoPoints(q(G['SERVO_FRONT'], -G['PY'], G['W_AXIS']), q(G['SERVO_FRONT'] + 10, -G['PY'], G['W_AXIS'])); pax.isConstruction = True
    for g in ('Frame (fixed finger)', 'Claw servo (reference)'): occ[g].isGrounded = True
    aj = root.asBuiltJoints; K = adsk.fusion.JointKeyPointTypes.StartKeyPoint
    ji = aj.createInput(occ['Moving finger'], occ['Frame (fixed finger)'], adsk.fusion.JointGeometry.createByCurve(piv, K))
    ji.setAsRevoluteJointMotion(adsk.fusion.JointDirections.ZAxisJointDirection)
    jf = aj.add(ji); jf.name = 'Finger pivot'
    ji = aj.createInput(occ['Pinion'], occ['Frame (fixed finger)'], adsk.fusion.JointGeometry.createByCurve(pax, K))
    ji.setAsRevoluteJointMotion(adsk.fusion.JointDirections.ZAxisJointDirection)
    jp = aj.add(ji); jp.name = 'Servo / pinion'
    Lf = jf.jointMotion.rotationLimits
    Lf.isMinimumValueEnabled = True; Lf.minimumValue = math.radians(-G['OPEN'] - 10)
    Lf.isMaximumValueEnabled = True; Lf.maximumValue = 0.0
    b0 = occ['Moving finger'].boundingBox
    jf.jointMotion.rotationValue = math.radians(-G['OPEN'])
    b1 = occ['Moving finger'].boundingBox
    print('finger y min closed %.1f open %.1f' % (b0.minPoint.y*10, b1.minPoint.y*10))
    jf.jointMotion.rotationValue = 0
    ml = None
    try:
        mi = root.motionLinks.createInput(jf, jp)
        mi.valueOne = adsk.core.ValueInput.createByString('12 deg'); mi.valueTwo = adsk.core.ValueInput.createByString('15 deg')
        mi.isReversed = True
        ml = root.motionLinks.add(mi); ml.name = 'Gears 12:15'
        print('motion link ok')
    except Exception as e:
        print('motion link failed', e)
    tb = adsk.fusion.TemporaryBRepManager.get()
    def ov(o1, o2):
        t = 0
        for a in o1.component.allOccurrences:
            for x in a.bRepBodies:
                for b in o2.component.allOccurrences:
                    for y in b.bRepBodies:
                        X = tb.copy(x); Y = tb.copy(y); tb.booleanOperation(X, Y, adsk.fusion.BooleanTypes.IntersectionBooleanType); t += X.volume
        return t * 1000
    for deg in (0, -G['OPEN'] / 2, -G['OPEN']):
        jf.jointMotion.rotationValue = math.radians(deg)
        print('finger %.0f: pinion %.1f deg, finger-pinion overlap %.3f mm3, finger-frame %.3f' % (deg, math.degrees(jp.jointMotion.rotationValue), ov(occ['Moving finger'], occ['Pinion']), ov(occ['Moving finger'], occ['Frame (fixed finger)'])))
    jf.jointMotion.rotationValue = 0
    app.activeViewport.fit()
    if hubfolder:
        ok = doc.saveAs('Claw v15', hubfolder, 'Crab claw v15 sub-assembly (servo 1 mm closer, spline fit 0.0)', '')
        print('saved', ok)
