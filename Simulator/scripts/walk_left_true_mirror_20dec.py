"""20 Dec (Milan): walk left = TRUE mirror of the walk right in use, frame for frame, same timing, nothing capped.

Front <-> back swapped (LF <- LB, RF <- RB, RB <- RF, LB <- LF), every shoulder and knee angle changes sign. Checks:
  - every value inside the Studio's / firmware's limits (leg_limits), nothing clipped by the 3D model;
  - kinematics: each mirrored foot path (relative to its own shoulder) equals the source foot path mirrored (x -> -x);
  - shin angle from vertical at touchdown and mid-stance, per leg, for walk right and the mirror.
    .venv\\Scripts\\python.exe scripts\\walk_left_true_mirror_20dec.py [save] [use]
"""
import sys
from pathlib import Path

import numpy as np
import pybullet as p

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / 'app'))
import crab_lab as C

NAME = 'walk left = true mirror of walk right (20 Dec)'
SOURCE = 'walk right as before remount (front knees capped 95)'
MIRROR = {0: 3, 1: 2, 2: 1, 3: 0}                          # LF <- LB, RF <- RB, RB <- RF, LB <- LF
DOG = ['left-front', 'right-front', 'right-back', 'left-back']
CRAB = {'LF': 'front-left?', 'RF': 'head end right', 'RB': 'tail end right', 'LB': 'tail end left'}


def mirrored(frames):
    out = []
    for r in frames:
        row = [0] * 8
        for i, j in MIRROR.items():
            row[i] = -r[j]
            row[4 + i] = -r[4 + j]
        out.append(row)
    return out


def kinematics(lab, frames):
    """Per frame, per leg: foot tip relative to its shoulder joint (base frame, m) and knee joint position."""
    s, c = lab.sim, lab.c
    names = {p.getJointInfo(s.robot, j, physicsClientId=c)[1].decode(): j for j in range(p.getNumJoints(s.robot, physicsClientId=c))}
    sh = [names[f'{d}-shoulder-joint'] for d in DOG]
    kn = [names[f'{d}-knee-joint'] for d in DOG]
    p.resetBasePositionAndOrientation(s.robot, [0, 0, 1], [0, 0, 0, 1], physicsClientId=c)
    feet, knees, clipped = [], [], 0
    for r in frames:
        want = lab.joint_pose({8 + i: v for i, v in enumerate(r)})
        s.pose(want)
        clipped += sum(abs(s.targets[k] - v) > 1e-6 for k, v in want.items())
        fr, kr = [], []
        for leg in range(4):
            link = lab.knee_links[leg]
            ls = p.getLinkState(s.robot, link, computeForwardKinematics=1, physicsClientId=c)
            tip = p.multiplyTransforms(ls[4], ls[5], lab.feet_local[leg], [0, 0, 0, 1])[0]
            sj = p.getLinkState(s.robot, sh[leg], computeForwardKinematics=1, physicsClientId=c)[4]
            kj = p.getLinkState(s.robot, kn[leg], computeForwardKinematics=1, physicsClientId=c)[4]
            fr.append(np.array(tip) - np.array(sj))
            kr.append(np.array(tip) - np.array(kj))
        feet.append(fr)
        knees.append(kr)
    return np.array(feet), np.array(knees), clipped


def shin_report(feet, shins, label):
    """Shin angle from vertical (deg, + = foot toward the body centre along the body) at touchdown and mid-stance."""
    print(f'\n{label}: shin from vertical, + = foot in under the body (deg)')
    for leg in range(4):
        z = feet[:, leg, 2]
        stance = z <= z.min() + 0.003
        n = len(z)
        downs = [k for k in range(n) if stance[k] and not stance[k - 1]]
        td = downs[0] if downs else int(np.argmin(z))
        k, block = td, []
        while stance[k % n] and len(block) < n:
            block.append(k % n)
            k += 1
        mid = block[len(block) // 2]
        side = -1 if leg in (0, 3) else 1                    # left legs at x < 0
        def ang(k):
            v = shins[k, leg]                                 # knee -> foot
            inward = -side * v[0]                             # toward the body's middle (x = 0)
            return f'{np.degrees(np.arctan2(inward, -v[2])):6.1f} (fore-aft {np.degrees(np.arctan2(v[1], -v[2])):5.1f})'
        print(f'  {C.LEGS[leg]} ({DOG[leg]:11s}) touchdown f{td:2d} {ang(td)}   mid-stance f{mid:2d} {ang(mid)}'
              f'   stance {len(block)}/{n} frames')


def main():
    save, use = 'save' in sys.argv, 'use' in sys.argv
    r = C.load_results()
    wk = r['walks'][SOURCE]['wkF']
    assert r['gaits']['wkF']['frames'] == wk['frames'], 'walk right in use is not the capped-95 one'
    src = wk['frames']
    rows = mirrored(src)
    a = np.array(rows)
    print(f'source: {SOURCE}, {len(src)} frames, ratio {wk["ratio"]}')
    print('mirror min', a.min(0).tolist(), '\nmirror max', a.max(0).tolist())
    bad = []
    for i, leg in enumerate(C.LEGS):
        (slo, shi), (klo, khi) = C.leg_limits(leg)
        if a[:, i].min() < slo or a[:, i].max() > shi:
            bad.append(f'shoulder {leg}')
        if a[:, 4 + i].min() < klo or a[:, 4 + i].max() > khi:
            bad.append(f'knee {leg}')
    print('outside Studio limits:', bad or 'none')
    z = C.servo_zero()
    sent = {s: [] for s in range(8, 16)}
    for row in rows:
        for i, v in enumerate(row):
            s = 8 + i
            t = v + z.get(s, 0.)
            sent[s].append(-t if s >= 12 and C.knees_reversed() else t)
    print('sent to robot (after zero, knee flip) min/max:', {s: (round(min(v)), round(max(v))) for s, v in sent.items()})

    lab = C.Lab()
    lab.find_feet()
    lab.sim.running = False
    fs, ss, c1 = kinematics(lab, src)
    fm, sm, c2 = kinematics(lab, rows)
    print('\njoint values clipped by the 3D model: source', c1, 'mirror', c2)
    worst = 0.
    for i, j in MIRROR.items():
        exp = fs[:, j].copy()
        exp[:, 1] *= -1                                       # mirror front <-> back (body long axis = y)
        worst = max(worst, float(np.abs(fm[:, i] - exp).max()))
    print(f'foot path check: largest difference mirror vs mirrored source {1000 * worst:.2f} mm')
    shin_report(fs, ss, 'walk right in use')
    shin_report(fm, sm, 'walk left true mirror')

    C.TRAIN.update(loose_only=True, mass_shift_g=0.)
    C._make_conditions()
    stored = {'bk': rows, 'wkF': src}
    real = C.task_rows
    C.task_rows = lambda task, g, limit=True: (stored[task], 0) if task in stored else real(task, g, limit)
    g = dict(C.params_of('bk'), **wk['params']) if wk.get('params') else C.params_of('bk')
    g['frames'] = len(rows)
    lab = C.Lab()
    best = C.evaluate(lab, 'bk', g, (0,))
    final = C.evaluate(lab, 'bk', g, tuple(range(len(C.CONDITIONS))))
    m = best['metrics'] if 'metrics' in best else best
    print('\nsim walk left (loose sand):', {k: round(float(m[k]), 3) for k in ('v_fwd', 'v_side', 'yaw_rate', 'rock', 'slip') if k in m},
          'score', round(best['score']))
    if save:
        best['check'] = final['all']
        best.pop('trace', None)
        best.pop('all', None)
        best['rows'], best['ratio'] = rows, wk['ratio']
        best['params'] = {k: g[k] for k in C.NAMES if k in g}
        entry = C.result_entry('bk', best)
        entry['learned'] = '20 Dec: true mirror of ' + SOURCE
        entry['label'] = NAME
        r = C.load_results()
        r['walks'][NAME] = {'bk': entry}
        if use:
            r['gaits']['bk'] = entry
            r.setdefault('feet_gaits', {}).setdefault(C.feet(), {})['bk'] = entry
        C.save_results(r)
        if use:
            C.write_skill_table(r)
            print('reload:', C.notify_studio())
        chk = C.load_results()
        print('kept:', NAME in chk['walks'], '| in use:', chk['gaits']['bk'].get('learned'),
              '| frames equal:', chk['gaits']['bk']['frames'] == rows)


if __name__ == '__main__':
    main()


