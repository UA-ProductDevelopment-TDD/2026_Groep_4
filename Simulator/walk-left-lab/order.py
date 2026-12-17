import os
"""Step order of the walks (from the frames), and walk left re-phased to walk right's order (each front-leg step is
followed by the diagonally opposite back leg). Evaluated headless, 4 workers. --save keeps + returns the best name."""
import copy, json, sys
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import lb_cycles as L
import rect_step as R
import numpy as np

C = L.C
res = C.load_results()
rd = lambda e: [[int(v) for v in (f.split() if isinstance(f, str) else f)] for f in e['frames']]
walks = {'walk right (wkF)': rd(res['gaits']['wkF']),
         'mirror walk': rd(res['walks']['try: walk left = exact mirror of walk right']['bk']),
         'cycle 2': rd(res['walks']['try: mirror walk left, cycle 2']['bk']),
         'straight up + raised': rd(res['walks']['try: walk left, back feet straight up first + back end raised']['bk']),
         'rectangle step': rd(res['walks']['try: walk left, back legs rectangle step']['bk'])}


def order(rows):
    ev = []
    for li, leg in enumerate(L.LEGS):
        a, Lw = L.air_window(rows, li)
        ev.append((a, leg, (a + Lw) % len(rows)))
    ev.sort()
    return ev


def seq(rows):
    ev = order(rows)
    k = [e[1] for e in ev].index('LF')
    ev = ev[k:] + ev[:k]
    return ' -> '.join(e[1] for e in ev), ', '.join(f'{leg} lifts {a} lands {b}' for a, leg, b in sorted(order(rows), key=lambda e: L.LEGS.index(e[1])))


for name, rows in walks.items():
    s, detail = seq(rows)
    print(f'{name:22s} {s}   ({detail})')


def roll_legs(rows, legs, k):
    a = np.array(rows)
    for leg in legs:
        li = L.LEGS.index(leg)
        a[:, li] = np.roll(a[:, li], k)
        a[:, 4 + li] = np.roll(a[:, 4 + li], k)
    return a.tolist()


variants = {
    'rectangle step (now)': walks['rectangle step'],
    'rectangle, back legs swapped in time': roll_legs(walks['rectangle step'], ['LB', 'RB'], 30),
    'rectangle, front legs swapped in time': roll_legs(walks['rectangle step'], ['LF', 'RF'], 30),
    'straight up + raised, back legs swapped': roll_legs(walks['straight up + raised'], ['LB', 'RB'], 30),
    'straight up + raised, front legs swapped': roll_legs(walks['straight up + raised'], ['LF', 'RF'], 30),
}
print()
for n, rows in variants.items():
    print(f'{n:42s} order {seq(rows)[0]} | limit problems {len(L.check_limits(rows))}')

if '--eval' in sys.argv or '--save' in sys.argv:
    st = res['walks']['try: walk left, back legs rectangle step']['bk']
    rules = L.parse_rules(st['rules']); rules.pop('uneven_cm', None); rules['hind_weight'] = 2.0
    for k in ('lb_cycle', 'mirror_of_wkF', 'back_rectangle', 'back_feet_up', 'back_raised_cm', 'back_in_cm'):
        rules.pop(k, None)
    rules = {k: v for k, v in rules.items() if not isinstance(v, str) or k in ('swing', 'pattern', 'spin_style', 'spin_order')}
    C.set_training(feet_kind='v3d4', uneven_cm=0., **rules)
    assert C._config().get('knee_limit') == 120
    pool = L.Pool(4, rules, None)
    names = list(variants)
    try:
        rr = pool.run([{'rows': variants[n], 'clamps': 0, 'lag': 0., 'record': True} for n in names])
    finally:
        pool.close()
    out = []
    print()
    for n, r in zip(names, rr):
        fp = R.foot_paths(r[0]['trace'])
        lf = {leg: R.low_forward(fp[leg]) for leg in fp}
        m, u = r[0]['m'], r[1]['m']
        sc = L.judge(r)
        out.append((sc, n))
        print(f'{n:42s} score {sc:5.0f} | flat {100*abs(m["v_fwd"]):.1f} cm/s, slip {100*m.get("slip",0):.0f}%, out/drag '
              f'{L.legs_line(m)} | uneven out/drag {L.legs_line(u)} | back foot fwd while low LB {lf["LB"][0]:.2f} RB {lf["RB"][0]:.2f} cm'
              f' | step height LB {lf["LB"][1]:.1f} RB {lf["RB"][1]:.1f} | fell {m["fell"] or u["fell"]}', flush=True)
    if '--save' in sys.argv:
        pick = sys.argv[sys.argv.index('--save') + 1]
        rows = variants[pick]
        assert not L.check_limits(rows)
        e = copy.deepcopy(st)
        e['frames'] = [' '.join(str(x) for x in f) for f in rows] if isinstance(st['frames'][0], str) else rows
        e['learned'] = f'try 2026-12-17 walk right step order (LF, RB, RF, LB): {pick}'
        e['rules'] = st['rules'] + ' order=LF-RB-RF-LB'
        r = rr[names.index(pick)]
        e['metrics'] = {k: v for k, v in r[0]['m'].items() if k != 'trace'}
        e['score'] = L.judge(r)
        rs = C.load_results()
        rs['walks']['try: walk left, walk right step order'] = {'bk': e}
        C.save_results(rs)
        print('kept as "try: walk left, walk right step order":', pick)
