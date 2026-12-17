# Crab walking — handoff (14 Dec 2026)

How the Bittle X crab walks, where everything is, and what to do next. Written for the team and for Claude Code.

## Folders in this repo
- `Simulator/` — Crab Studio: 3D simulator, sand physics, gait trainer, Bluetooth link to the robot.
  Start: `Setup Crab Studio.cmd` once, then `Start Crab Studio.cmd`.
- `Firmware/OpenCatEsp32-Quadruped-Robot-main/.../OpenCatEsp32/` — robot firmware (Petoi OpenCat + crab changes).
- `hardware/Crab parts/` — 3D-print parts (legs, sand feet, discs, claw). See its README.

## The crab
- Crab front (eyes) = the dog's left side. Crab right (claw side) = the dog's head end.
- Legs: front right = dog LF (servos 8/12), front left = dog LB (11/15), back right = dog RF (9/13),
  back left = dog RB (10/14). Walking right (wkF) = toward the dog's head; walking left = bk.
- Lower legs on the outside (knees point out). Feet: v3 legs + 30 mm disc v4 (`feet_disc_v4.py`), point 9 mm under
  the disc, disc tilts about 35 degrees. In the simulator: feet `v3d4` (effective pad 25.75 mm: the opening round the
  leg is taken off the bearing area).

## Rule: simulator and robot do exactly the same
Gaits are timed like Petoi's firmware (24 ms per frame), servo speed limited to 250 deg/s, knee limit as in the
firmware. Anything learned in the simulator is sent unchanged to the robot.

## Walk in use
"try: taller, feet further out, box step": hip 9.0 cm above the floor, feet 3.5 cm out, box step (foot straight up out
of the sand, forward, straight down). On the robot this walks a lot better than the earlier walks.
Older walks are kept; switch with `Simulator/scripts/pick_walk.py`.

## Training rules (Simulator/scripts/train_crab.py, overnight.py)
- Feet must lift out of the sand (lift 1 cm), no dragging (`DRAG`: a foot moving on with its point still in the sand
  costs points), box swing, weight shift that holds, slip and steadiness penalties, checked on uneven sand.
- `try_walk.py`: test a change (height, reach, lift, swing) in ~30 s, prints per leg how far it lifts out and drags.
  Kept as a walk to pick. Use this before any long training.
- `train_crab.py`: ~30-45 min (GENERATIONS 40). Run it on your own PC in the Studio script panel.
- The Studio script panel runs its own saved copy of a script: edit the setting there, then press Run.

## Firmware (crab build)
`OpenCatEsp32.ino`: `#define CRAB` and `#define QUIET`. Changes against Petoi (old files kept as `*.before-*`):
- Knees fold to 100 degrees (was 80): `angleLimit`, CRAB block in `src/OpenCat.h`. The simulator uses the same
  number: `"knee_limit": 100` in `Simulator/user-data/crab-config.json` (80 for a robot on Petoi's own firmware).
- Power-on: the robot stands in the crab stance and keeps its servos on; `rest` is the crab stance too.
- `src/InstinctBittleESP_crab.h`: crab stance + the learned gaits (written by Crab Studio, pick_walk/train_crab).
- `QUIET`: no beeps (`src/sound.h`).
- Kept as Petoi: servo centres (calibration stays valid), 24 ms timing, gyro corrections.

Upload with Arduino IDE: board package **esp32 by Espressif 2.0.12** (3.x does not compile), board ESP32 Dev Module,
Partition Scheme **Huge APP (3MB No OTA/1MB SPIFFS)** (the default 1.25 MB is too small). After upload, Serial
Monitor 115200: answer **n** to resetting joint calibration and **n** to IMU calibration.

## Status and next steps
1. Upload the crab firmware (was at the partition-scheme step).
2. Check: power-on into crab stance, no beeps, walk left/right from Crab Studio.
3. Retrain with the 100-degree knee (train_crab.py, starts from the walk in use). The trailing back-left leg (dog RB)
   could not lift higher at 80 degrees; that is what the extra knee bend is for. Check with try_walk.py first.
4. Tank turns (vtL/vtR) are trained by overnight.py; straight walk drifts a little to one side.
