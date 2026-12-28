"""Checks that Crab Studio on this computer uses the same settings as the real crab (see handoff/STUDIO_SETUP.md).

Start Crab Studio first, then run this from the repository folder (Windows):

    Simulator\\.venv\\Scripts\\python.exe Simulator\\dev-tools\\check_setup.py              only checks
    Simulator\\.venv\\Scripts\\python.exe Simulator\\dev-tools\\check_setup.py --set-floor  also sets the sand and the foot size

It talks only to Crab Studio on this computer. Nothing is sent to the robot, and no walk or calibration changes.
"""
import json
import sys
import urllib.request
from pathlib import Path

URL = 'http://127.0.0.1:8775'
SIMULATOR = Path(__file__).resolve().parents[1]
FLOOR, FOOT_PADS = 'sand-uneven', 25.75
# joint in the 3D model: (servo, direction)
SERVOS = {'left-front-shoulder-joint': (8, 1), 'right-front-shoulder-joint': (9, -1),
          'right-back-shoulder-joint': (10, -1), 'left-back-shoulder-joint': (11, 1),
          'left-front-knee-joint': (12, 1), 'right-front-knee-joint': (13, -1),
          'right-back-knee-joint': (14, -1), 'left-back-knee-joint': (15, 1),
          'arm-shoulder-joint': (0, 1), 'arm-elbow-joint': (1, 1), 'arm-finger-joint': (2, 1)}


def call(path, body=None):
    data = None if body is None else json.dumps(body).encode()
    request = urllib.request.Request(URL + path, data=data, headers={'Content-Type': 'application/json'})
    with urllib.request.urlopen(request, timeout=20) as response:
        return json.loads(response.read())


def main():
    try:
        config = call('/api/crab/config')
    except OSError:
        sys.exit('Crab Studio is not running. Start "Simulator/Start Crab Studio.cmd" and run this again.')
    if '--set-floor' in sys.argv:
        call('/api/command', {'action': 'settings', 'floor': FLOOR, 'foot_pads': FOOT_PADS, 'servo_give': True})
    project = call('/api/project')
    shared = json.loads((SIMULATOR / 'crab-config.milan.json').read_text(encoding='utf-8'))
    own_file = SIMULATOR / 'user-data' / 'crab-config.json'
    own = json.loads(own_file.read_text(encoding='utf-8')) if own_file.is_file() else {}
    mapping = project['mapping']
    checks = [
        ('Settings file user-data/crab-config.json is the shared one', own == shared,
         'different or missing: ' + (', '.join(sorted(k for k in {*own, *shared} if own.get(k) != shared.get(k))) or '-')),
        ('Joint zeros', config['servo_zero_typed'] == shared['servo_zero'], config['servo_zero_typed']),
        ('Joint zeros switched on', config['servo_zero_enabled'] is True, config['servo_zero_enabled']),
        ('No extra gain per servo', not config['servo_gain'], config['servo_gain']),
        ('Knee servos reversed', config['knees_reversed'] is True, config['knees_reversed']),
        ('Old claw model off', config['claw'] is False, config['claw']),
        ('Moving arm on the crab', config['arm_model'] == 'arm' and 'arm-elbow-joint' in mapping, config['arm_model']),
        ('Servo numbers and directions',
         all(j in mapping and (mapping[j]['servo'], mapping[j]['sign']) == want for j, want in SERVOS.items()), 'see Servo setup'),
        ('No extra offsets in Servo setup', not any(m.get('offset') for m in mapping.values()), 'offsets must be 0'),
        ('Floor: dry sand, loose, uneven', project['floor'] == FLOOR, project['floor']),
        ('Foot pads 25.75 mm', project['foot_pads'] == FOOT_PADS, project['foot_pads']),
        ('Real servos on', project['servo_give'] is True, project['servo_give']),
        ('Gravity, friction, physics rate', (project['gravity'], project['friction'], project['physics_hz']) == (-9.81, .8, 240),
         (project['gravity'], project['friction'], project['physics_hz'])),
        ('Robot base not pinned', project['fixed'] is False, project['fixed']),
    ]
    for name, good, found in checks:
        print(('OK     ' if good else 'WRONG  ') + name + ('' if good else f'  (now: {found})'))
    wrong = sum(not good for _, good, _ in checks)
    print('\nEverything matches.' if not wrong else f'\n{wrong} wrong. See handoff/STUDIO_SETUP.md.')
    sys.exit(bool(wrong))


if __name__ == '__main__':
    main()
