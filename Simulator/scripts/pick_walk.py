"""Pick the crab walk: every walk the trainer learned stays in the results, so you can go back to an older one.

Press ▶ Run file with PICK = '' to list the kept walks (with what they did in the simulator when they were learned).
Put a name from that list in PICK and run it again: that walk becomes the crab walk (Robot control → Move, the
Functions "Crab: ..." and what is sent to the robot). The walk it replaces is kept too, so you can always switch back.
To train further from a kept walk, put its name in START_FROM in train_crab.py.
"""
import sys
from pathlib import Path

# -------------------------------------------------------------------------------------------- settings
PICK = ''               # '' = list the kept walks; or the name of one, exactly as listed, to use it
WRITE_FIRMWARE = True   # also write the Arduino instinct file (only needed if you upload the firmware again)
# --------------------------------------------------------------------------------------------------------------

here = Path.cwd().resolve()
app = next((d / 'app' for d in [here, *here.parents] if (d / 'app' / 'crab_lab.py').is_file()), None)
if app is None:
    raise SystemExit('crab_lab.py not found: run this from Crab Studio')
sys.path.insert(0, str(app))
import crab_lab as C          # noqa: E402
import terrain                # noqa: E402

WALK = ('wkF', 'bk')        # the straight crab walk; a kept "tank turns" holds vtL / vtR (spin left / right)


def feet_of(entry):
    """Which lower legs a walk was learned for (from its rules)."""
    rules = entry.get('rules', '')
    for word in rules.split():
        if word.startswith('feet-'):
            return word[5:]
    return 'bittle'


def summary(walk):
    e = walk.get('wkF') or next(iter(walk.values()), {})
    m = e.get('metrics') or {}
    parts = [f'learned {e.get("learned", "?")}', f'feet {feet_of(e)}']
    rules = e.get('rules', '')
    servo = next((w[5:] for w in rules.split() if w.startswith('servo') and w[5:].replace('.', '').isdigit()), None)
    if servo:
        parts.append(f'servos {servo} deg/s')
    if m and e.get('task', 'wkF') in ('vtL', 'vtR') or 'vtL' in walk:
        parts.append('tank turns ' + ', '.join(f'{t} {abs(walk[t].get("metrics", {}).get("yaw_rate", 0)):.0f} deg/s'
                                                 for t in ('vtL', 'vtR') if t in walk))
    elif m:
        parts.append(f'{100 * abs(m.get("v_fwd", 0)):.1f} cm/s')
        if m.get('clear_legs'):
            parts.append(f'feet out of the sand {min(m["clear_legs"]):+.1f} to {max(m["clear_legs"]):+.1f} cm')
        if 'slip' in m:
            parts.append(f'slips {100 * m["slip"]:.0f}%')
    checks = e.get('check') or []
    if checks and 'vtL' not in walk:
        parts.append('checked: ' + ', '.join(f'{100 * abs(c.get("v_fwd", 0)):.1f}' for c in checks) + ' cm/s')
    return ', '.join(parts)


results = C.load_results()
walks = results.setdefault('walks', {})
in_use = {t: results['gaits'][t] for t in WALK if t in results['gaits']}

if not PICK:
    print('In use now:\n  ' + summary(in_use))
    print('\nKept walks (put the name in PICK):')
    for name, walk in walks.items():
        print(f"  '{name}'\n      {summary(walk)}")
    if not walks:
        print('  (none yet)')
    raise SystemExit(0)

if PICK not in walks:
    raise SystemExit(f'No kept walk named "{PICK}". Set PICK = \'\' and run to list them.')
chosen = walks[PICK]
tasks = [t for t in chosen if t in C.TASKS]
if not tasks:
    raise SystemExit(f'"{PICK}" has no gaits.')

# keep what is in use now for these commands, then switch
current = {t: results['gaits'][t] for t in tasks if t in results['gaits']}
first = current.get(tasks[0], {})
name = f'learned {first.get("learned", "?")}' + (' (tank turns)' if 'wkF' not in tasks else '')
if current and name not in walks and name != PICK:
    walks[name] = current
for t in tasks:
    results['gaits'][t] = chosen[t]

# the standing pose that goes with it, for the legs it was learned for
feet = feet_of(chosen[tasks[0]])
spec = terrain.FEET.get(feet, terrain.FEET['bittle'])
C.L2 = spec['length'] or C.L2_BITTLE
C.REACH_OUT = feet != 'bittle'
if 'wkF' in chosen:
    results['up'] = C.stance_row(dict(C.params_of('wkF'), **chosen['wkF']['params']))
C.save_results(results)
C.write_skill_table(results)
print(f'Now in use ({", ".join(tasks)}): "{PICK}"\n  {summary(chosen)}')
if feet != C.feet():
    print(f'Note: this walk was learned for the {feet} legs; the simulator is set to {C.feet()} (FEET in train_crab.py).')
reply = C.notify_studio()
print('Studio updated: Robot control → Move and Functions → "Crab: ..." use it.'
      if reply.get('ok') else f'Saved; restart Crab Studio to load it ({reply.get("error")}).')
if WRITE_FIRMWARE:
    for path in C.write_firmware(results):
        print('Arduino instinct file:', path)
