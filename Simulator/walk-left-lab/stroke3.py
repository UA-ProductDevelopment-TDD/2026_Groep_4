import os
import sys
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import stroke as S
import lb_cycles as L
import numpy as np
C = S.C
wk = S.walks['walk right (wkF)']
print('wkF rules knee:', [w for w in C.load_results()['gaits']['wkF']['rules'].split() if w.startswith('knee')])
p = C.load_results()['gaits']['wkF']['params']
print('wkF params:', {k: round(v, 3) if isinstance(v, float) else v for k, v in p.items()})
# planned (unclipped generator) vs stored frames, front knees
g = dict(C.params_of('wkF'), **p)
rows, cl = C.task_rows('wkF', g)
rows = np.array(rows, float)
st = np.array(wk, float)
for li, leg in enumerate(['LF', 'RF', 'RB', 'LB']):
    print(f'{leg}: stored knee {st[:, 4 + li].min():.0f}..{st[:, 4 + li].max():.0f}, generator now (knee limit {C.KNEE_BEND}) '
          f'{rows[:, 4 + li].min():.0f}..{rows[:, 4 + li].max():.0f}; frames at the stored max: '
          f'{int((st[:, 4 + li] == st[:, 4 + li].max()).sum())}')
    ys = [L.fk(a, b)[0] * 100 for a, b in zip(st[:, li], st[:, 4 + li])]
    yg = [L.fk(a, b)[0] * 100 for a, b in zip(rows[:, li], rows[:, 4 + li])]
    print(f'    foot along walk (hip frame) stored {min(ys):+.1f}..{max(ys):+.1f} cm, unclamped {min(yg):+.1f}..{max(yg):+.1f} cm')
print('clamps now:', cl)
