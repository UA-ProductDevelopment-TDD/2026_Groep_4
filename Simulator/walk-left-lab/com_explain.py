import os
import sys
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import numpy as np
import pybullet as p
import lb_cycles as L
C = L.C
res = C.load_results()
rd = lambda e: np.array([[int(v) for v in (f.split() if isinstance(f, str) else f)] for f in e['frames']])
Z = C.servo_zero(); ZV = np.array([Z.get(8 + i, 0) for i in range(4)] + [Z.get(12 + i, 0) for i in range(4)])
wk, bk = rd(res['gaits']['wkF']), rd(res['gaits']['bk'])
t = 0
names = ['LF sh', 'RF sh', 'RB sh', 'LB sh', 'LF kn', 'RF kn', 'RB kn', 'LB kn']
studio = lambda r: [v if i < 4 else -v for i, v in enumerate(r)]
print('frame 0, Studio convention (knees flipped):')
print('  walk right true :', dict(zip(names, studio(wk[t]))))
print('  walk left  true :', dict(zip(names, studio(bk[t]))))
print('  zeros added     :', dict(zip(names, studio(ZV))))
print('  walk right SENT :', dict(zip(names, studio(wk[t] + ZV))))
print('  walk left  SENT :', dict(zip(names, studio(bk[t] + ZV))))
# where is the weight, front-back, in the model?
lab = C.Lab(); lab.find_feet()
s, c = lab.sim, lab.c
n = p.getNumJoints(s.robot, physicsClientId=c)
base = p.getBasePositionAndOrientation(s.robot, physicsClientId=c)
inv = p.invertTransform(*base)
st = p.getLinkStates(s.robot, list(range(n)), computeForwardKinematics=1, physicsClientId=c)
m = [p.getDynamicsInfo(s.robot, i, physicsClientId=c)[0] for i in range(-1, n)]
pts = [np.zeros(3)] + [np.array(p.multiplyTransforms(inv[0], inv[1], x[0], [0, 0, 0, 1])[0]) for x in st]
com = sum(pt * mm for pt, mm in zip(pts, m)) / sum(m)
hips = {}
for j in range(n):
    nm = p.getJointInfo(s.robot, j, physicsClientId=c)[1].decode()
    if 'shoulder' in nm:
        hips[nm] = np.array(p.multiplyTransforms(inv[0], inv[1], st[j][4], [0, 0, 0, 1])[0])
print('hips (body frame, cm):', {k: np.round(100 * v[:2], 1).tolist() for k, v in hips.items()})
print('centre of mass (body frame, cm):', np.round(100 * com[:2], 1).tolist(), 'total mass', round(sum(m), 3), 'kg')
heavy = sorted(((mm, p.getJointInfo(s.robot, i, physicsClientId=c)[12].decode() if i >= 0 else 'body') for i, mm in zip(range(-1, n), m)), reverse=True)[:6]
print('heaviest parts:', [(nm, round(mm, 3)) for mm, nm in heavy])
