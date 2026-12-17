import os
import sys
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..') + r'\app')
import crab_lab as C
res = C.load_results()
for nm, e in (('active bk', res['gaits']['bk']), ('true mirror', res['walks']['try: walk left, true mirror']['bk']),
              ('wkF', res['gaits']['wkF'])):
    p = e.get('params', {})
    print(nm, {k: round(v, 3) if isinstance(v, float) else v for k, v in p.items() if 'phase' in k or k in ('duty', 'frames')})
print('params_of bk', {k: v for k, v in C.params_of('bk').items() if 'phase' in k or k in ('duty',)})
print('PARAMS learnable:', [n for n, *_ in C.PARAMS])
print('pattern', C.TRAIN.get('pattern'), 'overlap', C.TRAIN.get('overlap'))
