"""Crab tour: drives the crab around with the learned gaits (results/learned_gaits.json), like the Move pad does.

Press ▶ Run file with "Enable physics" ticked. Change TOUR to make your own route: (command, seconds).
"""
import json
import sys
from pathlib import Path

from bittle_sim import ctx
import PetoiRobot

TOUR = [('wkF', 3), ('vtL', 4), ('bk', 3), ('wkL', 4), ('vtR', 4), ('bkR', 4), ('trF', 3)]
NAMES = {'wkF': 'walk right', 'bk': 'walk left', 'trF': 'run right', 'wkL': 'walk right, turning left',
         'wkR': 'walk right, turning right', 'bkL': 'walk left, turning left', 'bkR': 'walk left, turning right',
         'vtL': 'spin left', 'vtR': 'spin right'}

here = Path.cwd().resolve()
app = next((d / 'app' for d in [here, *here.parents] if (d / 'app' / 'crab_lab.py').is_file()), None)
sys.path.insert(0, str(app))
import crab_lab as C   # noqa: E402

results = C.load_results()
if not results.get('gaits'):
    results = C.seed_results()
up = results.get('up') or C.stance_row(C.params_of('wkF'))

PetoiRobot.rotateJoints('I', [[i, a] for i, a in enumerate(up) if i in (0, 1, 2) or i >= 8])
ctx.set_position([0, 0, .14], [0, 0, 0])
ctx.sleep(.8)
rate = ctx.rate(50)
for command, seconds in TOUR:
    gait = results['gaits'][command]
    rows, ratio = gait['frames'], gait['ratio']
    start = ctx.get_state()
    for k in range(int(seconds / .02)):
        PetoiRobot.rotateJoints('I', [[8 + i, v * ratio] for i, v in enumerate(rows[k % len(rows)])])
        rate.sleep()
    end = ctx.get_state()
    moved = sum((a - b) ** 2 for a, b in zip(end['position'][:2], start['position'][:2])) ** .5
    turned = 57.3 * (end['rotation'][2] - start['rotation'][2])
    print(f'{command:3s} {NAMES[command]:28s} moved {100 * moved:5.1f} cm, turned {turned:5.0f} deg in {seconds} s'
          + ('' if gait.get('learned') else '   (hand-made gait: run train_crab.py to learn it)'))
PetoiRobot.rotateJoints('I', [[i, a] for i, a in enumerate(up) if i >= 8])
print('Tour finished.')
