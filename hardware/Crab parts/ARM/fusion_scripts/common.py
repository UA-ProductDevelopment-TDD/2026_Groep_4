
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
