import os
import sys
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import lb_cycles as L, order as O
import numpy as np
r = L.C.load_results()
rows = [[int(v) for v in f.split()] if isinstance(f, str) else f for f in r['gaits']['bk']['frames']]
a = np.array(rows)
step = np.abs(np.diff(np.vstack([a, a[:1]]), axis=0)).max()
print('in use:', r['gaits']['bk']['learned'][:80])
print('order', O.seq(rows)[0], '| limit problems', L.check_limits(rows), '| biggest step per frame', step,
      '| front knees', a[:, 4:6].min(), '..', a[:, 4:6].max(), '| hind knees', a[:, 6:8].min(), '..', a[:, 6:8].max(),
      '| knee_limit', L.C._config().get('knee_limit'))
