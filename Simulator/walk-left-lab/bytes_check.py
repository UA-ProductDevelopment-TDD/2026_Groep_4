import os
import json, urllib.request
import numpy as np
S = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..') + r''
old = json.load(open(S + r'\results\learned_gaits_noclaw.before-true-angles-20261217-2145.json', encoding='utf-8'))['gaits']
sk = json.load(urllib.request.urlopen('http://127.0.0.1:8775/api/crab/robot-skills'))
cfg = json.load(urllib.request.urlopen('http://127.0.0.1:8775/api/crab/config'))
z = {int(k): v for k, v in cfg['servo_zero'].items()}
ZV = np.array([z.get(8 + i, 0) for i in range(4)] + [z.get(12 + i, 0) for i in range(4)])
rd = lambda e: np.array([[int(v) for v in (f.split() if isinstance(f, str) else f)] for f in e['frames']])
for g in ['wkF', 'vtL', 'vtR', 'wkL', 'wkR', 'bkL', 'bkR', 'bk']:
    s = sk[g]['skill']; n = s[0]
    stored = np.array(s[4:4 + 8 * n]).reshape(n, 8)
    sent = stored + ZV
    o = rd(old[g])
    same = sent.shape == o.shape and bool((sent == o).all())
    print(f'{g}: robot gets {"EXACTLY the same bytes as before the zeros" if same else "different values than before (new walk)"} ({n} frames)')
