"""Crab walk v2, step 1: one hand-tuned walk left from the rules (app/crab_v2.py), no training.

Prints the frames the robot gets for one trailing and one leading leg, checks it in the simulator on loose dry sand
(and, for comparison, uneven loose sand and a hard floor), and with 'save' keeps it as 'v2: walk left hand-tuned'.
With 'use' it is also put in use (the walk in use before stays kept) and Crab Studio reloads it.
Nothing else changes: the old walks, results and scripts stay as they are. Run from the Simulator folder:
    .venv\\Scripts\\python.exe scripts\\crab_v2_handtune.py [save] [use]
"""
import math
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / 'app'))
import crab_lab as C

NAME = 'v2: walk left hand-tuned'
BASE_WALK = 'try: walk left, Milan order'    # stance numbers (height, reach, stride, trail) come from this walk
V2 = {
    'frames': 62,
    'v2_pause': 2,          # frames on all four feet before each step (the weight shift)
    'v2_trail_air': 17,     # trailing legs in the air (dog front legs, walking left)
    'v2_lead_air': 10,      # leading legs in the air: 2 x (17 + 10 + 2 x 2) = 62
    'v2_trail_lift': 40,    # shoulder lift, degrees
    'v2_lead_lift': 30,
    'v2_push': 10,          # trailing knee push-off, degrees outward
    'v2_overlap': 2,        # frames each joint's move overlaps the next one's (fluid, extremes still in order)
    'lean': .004,           # m: far legs shortened (weight off the stepping leg)
    'pitch': 0., 'roll': 0.,
}


def fk(g, leg, s, k):
    dy, dz = C.body_trim(dict(g, pitch=0., roll=0.), leg)
    t = math.radians(s)
    ky, kz = -C.L1 * math.sin(t), -C.L1 * math.cos(t)
    sh = math.radians(k + s - 90 - C.KNEE_SHIFT)
    return 1000 * (ky - C.L2 * math.sin(sh) - dy), 1000 * (kz - C.L2 * math.cos(sh) - dz)


def table(g, rows, info, leg):
    i = C.LEGS.index(leg)
    n = len(rows)
    inf = info[leg]
    role = 'trailing' if inf['trailing'] else 'leading'
    print(f'\n{leg} ({role}): lifts at frame {inf["start"]}, {inf["air"]} frames in the air, shoulder lift '
          f'{inf["lift_deg"]} deg, knee moves from air frame {inf["knee_from"]}, shoulder down from {inf["down_from"]}')
    print(' f      | shoulder knee | foot y (toward head) z  (mm)')
    for q in range(-6, inf['air'] + 3):
        f = (inf['start'] + q) % n
        up = 0 <= q < inf['air']
        y, z = fk(g, leg, rows[f][i], rows[f][4 + i])
        print(f'{f:2d} {"UP  " if up else "down"} | {rows[f][i]:5d} {rows[f][4 + i]:5d}   | {y:6.1f} {z:6.1f}')


def main():
    global NAME
    save, use = 'save' in sys.argv, 'use' in sys.argv
    for a in sys.argv[1:]:                                # variants: name=... and key=value numbers
        if a.startswith('name='):
            NAME = a[5:]
        elif '=' in a:
            k, v = a.split('=', 1)
            V2[k] = float(v)
    frame_ms = V2.pop('frame_ms', None)                   # e.g. frame_ms=48: played at 48 ms a frame (firmware ',45')
    if frame_ms:
        C.FRAME_S = frame_ms / 1000                       # the simulator plays every frame this long (this run only)
    C.TRAIN.update(gait_v2=True, loose_only=True, mass_shift_g=0.)
    C._make_conditions()
    r = C.load_results()
    g = dict(C.params_of('bk'), **r['walks'][BASE_WALK]['bk']['params'])
    g.update(V2)
    import crab_v2
    rows, clamps, info = crab_v2.gait_rows(C, g, C.TASKS['bk']['direction'])
    sent, _ = C.task_rows('bk', g)
    assert sent == rows, 'task_rows does not give the v2 frames'
    print(f'v2 walk left: {len(rows)} frames, biggest change between frames {info["max_step"]} deg, clamped {clamps}')
    table(g, rows, info, 'LF')
    table(g, rows, info, 'LB')
    if 'tables' in sys.argv:                              # only the tables
        return
    lab = C.Lab()
    best = C.evaluate(lab, 'bk', g, (0,))
    best['params'] = {k: g[k] for k in C.NAMES if k in g} | {k: v for k, v in g.items() if k.startswith('v2_')}
    final = C.evaluate(lab, 'bk', g, tuple(range(len(C.CONDITIONS))))
    print()
    for c, m in zip(C.CONDITIONS, final['all']):
        print(f'  {c["name"][:32]:32s} v {100 * abs(m["v_fwd"]):.1f} cm/s clear {m["clear_legs"]} drag '
              f'{[round(float(x), 2) for x in m["drag_legs"]]} margin_min {m["margin_min_mm"]:.0f} '
              f'rock {m.get("rock", 0):.1f} fell {m["fell"]}')
    print('score (loose sand)', round(best['score']))
    if save:
        best['check'] = final['all']
        best.pop('trace', None)
        best.pop('all', None)
        entry = C.result_entry('bk', best)
        entry['learned'] += ' v2 hand-tuned'
        if frame_ms:
            entry['frame_ms'] = int(frame_ms)             # Crab Studio sets this frame time before playing it
            entry['learned'] += f' {int(frame_ms)}ms'
        r = C.load_results()
        before = r['gaits']['bk']
        name_before = next((k for k, v in r['walks'].items() if v.get('bk', {}).get('learned') == before.get('learned')),
                           None)
        if name_before is None:                           # keep the walk in use before
            r['walks'][f'in use before v2 ({before.get("learned")})'] = {'bk': before}
        r['walks'][NAME] = {'bk': entry}
        if use:
            r['gaits']['bk'] = entry
            r.setdefault('feet_gaits', {}).setdefault(C.feet(), {})['bk'] = entry
        C.save_results(r)
        if use:
            C.write_skill_table(r)
            print('reload:', C.notify_studio())
        chk = C.load_results()
        print('kept:', NAME in chk['walks'], '| in use:', chk['gaits']['bk'].get('learned'))


if __name__ == '__main__':
    main()
