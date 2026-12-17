import os
﻿"""Worker for lb_cycles.py: one physics world; reads JSON jobs on stdin, plays raw walk-left frames, writes metrics."""
import json, sys
from pathlib import Path

APP = Path(os.path.join(os.path.dirname(os.path.abspath(__file__)), '..') + r'\app')
sys.path.insert(0, str(APP))
import crab_lab as C  # noqa: E402

TAG = '@@LBW '


def emit(obj):
    import time
    for i in range(20):
        try:
            sys.stdout.write(TAG + json.dumps(obj, default=float) + '\n')
            sys.stdout.flush()
            return
        except OSError:
            time.sleep(.1 * (i + 1))
    raise SystemExit('stdout broken')
cfg = json.loads(sys.stdin.readline())
# no set_training here: it rewrites crab-config.json, and 12 workers doing that at once lose keys (knee_limit). The main
# script stored the rules once before starting the workers; crab_lab read them at import.
if C.KNEE_BEND != cfg['knee'] or C.TRAIN.get('hind_weight') != cfg['rules'].get('hind_weight'):
    emit({'error': f'worker config mismatch: knee {C.KNEE_BEND}, hind_weight {C.TRAIN.get("hind_weight")}'})
    sys.exit(1)
lab = C.Lab()
lab.find_feet()
emit({'ready': True, 'knee': C.KNEE_BEND})
for line in sys.stdin:
    job = json.loads(line)
    out = []
    for k, ci in enumerate(job['conds']):
        m = lab.run(job['rows'], 1, C.CONDITIONS[ci], seconds=6., record=bool(job.get('record')) and k == 0)
        m['lag'] = job['lag']
        s = C.score('bk', m, job['clamps'])
        trace = m.pop('trace', None)
        out.append({'score': s, 'm': {kk: v for kk, v in m.items() if not isinstance(v, (dict,))}, 'trace': trace})
    emit({'id': job['id'], 'res': out})

