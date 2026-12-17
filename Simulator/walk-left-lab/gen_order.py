import os
﻿"""Walk left with walk right's step order (LF -> RB -> RF -> LB): the trainer's own walk-left generator, fed walk
right's settings, steps in that order and shifts the body's weight for it. Then the back legs get the rectangle stroke
on that timing. Headless, 4 workers. --save NAME keeps the named variant."""
import copy, sys
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import lb_cycles as L
import rect_step as R
import order as O
import straight_up_walk as W

C = L.C
res = C.load_results()
wk = res['gaits']['wkF']
rules = L.parse_rules(wk['rules']); rules.pop('uneven_cm', None)
C.set_training(feet_kind='v3d4', uneven_cm=0., **rules)
assert C._config().get('knee_limit') == 120 and C.KNEE_BEND == 120
g = dict(C.params_of('bk'), **wk['params'])
base, clamps = C.task_rows('bk', g)
base = [list(map(int, r)) for r in base]
print('generator walk left:', O.seq(base)[1], '| clamps', clamps, '| limit problems', len(L.check_limits(base)))

variants = {'walk right order, its own swing': base}
for es in (-4, -3, -2):
    for ls in (1, 2):
        for H in (.020, .025):
            rows, cl, lag, info = R.build2(base, base, es, ls, H, 0., 0., 0.)
            ok = all(i['need'] <= i['air'] and i['end_err'] < 3 for i in info.values()) and lag <= 2 and not cl \
                and not L.check_limits(rows)
            if ok:
                variants[f'walk right order + rectangle (lift {-es} earlier, land {ls} later, up {100*H:.1f})'] = rows
for n, rows in variants.items():
    print(f'{n:62s} order {O.seq(rows)[0]}')

pool = L.Pool(4, rules, None)
names = list(variants)
try:
    rr = pool.run([{'rows': variants[n], 'clamps': 0, 'lag': 0., 'record': True} for n in names])
finally:
    pool.close()
print()
for n, r in zip(names, rr):
    fp = R.foot_paths(r[0]['trace'])
    lf = {leg: R.low_forward(fp[leg]) for leg in fp}
    m, u = r[0]['m'], r[1]['m']
    print(f'{n:62s} score {L.judge(r):5.0f} | flat {100*abs(m["v_fwd"]):.1f} cm/s ({"left" if m["v_fwd"] < 0 else "RIGHT"}), '
          f'slip {100*m.get("slip",0):.0f}%, out/drag {L.legs_line(m)} | uneven {L.legs_line(u)} | back fwd while low '
          f'LB {lf["LB"][0]:.2f} RB {lf["RB"][0]:.2f} | fell {m["fell"] or u["fell"]}', flush=True)

if '--keep' in sys.argv:
    pick = [n for n in variants if 'lift 2 earlier, land 2 later, up 2.5' in n][0]
    rows = variants[pick]
    assert not L.check_limits(rows)
    st = res['walks']['try: walk left, back legs rectangle step']['bk']
    e = copy.deepcopy(st)
    e['frames'] = [' '.join(str(x) for x in f) for f in rows] if isinstance(st['frames'][0], str) else rows
    e['learned'] = f'try 2026-12-17 walk left in walk right step order (LF, RB, RF, LB): {pick}'
    e['rules'] = wk['rules'] + ' order=LF-RB-RF-LB'
    e['params'] = wk['params']
    r = rr[names.index(pick)]
    e['metrics'] = {k: v for k, v in r[0]['m'].items() if k != 'trace'}
    e['score'] = L.judge(r)
    rs = C.load_results()
    rs['walks']['try: walk left, walk right step order'] = {'bk': e}
    C.save_results(rs)
    print('kept as "try: walk left, walk right step order":', pick)



