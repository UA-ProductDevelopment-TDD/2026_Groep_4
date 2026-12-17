# Crab walk left = mirror of walk right (17 Dec 2026)

Notes for Milan (and whoever flashes the robot next). Paths are relative to the repo.

## What was wrong

Walk right (`wkF`) works on the robot. In walk right the **hind legs trail**, and their knees fold up to
**111° (RB) and 116° (LB)**. Walk left should be the exact mirror of that, which means the **front knees**
must fold just as far. But:

- the CRAB firmware only let the knees fold to **100°** (`OpenCat.h`, `angleLimit`, `{-100, 200}`), and
- the simulator was set to `knee_limit` 100 as well.

So every mirrored walk left so far was **cut off at 100° on the front knees**. The front foot could not fold
up near the shoulder, so it came down early and on a slant and dug into the sand. The hind knees never had this
problem: they fold the other way, and the firmware allows up to 125° there (the one-byte limit).

Moving the leg by hand shows the joints can do it. Only the firmware limit was stopping it.

## What changed in this branch

1. **Firmware, front knee limit**: `Firmware/OpenCatEsp32-Quadruped-Robot-main/OpenCatEsp32-Quadruped-Robot-main/OpenCatEsp32/src/OpenCat.h`,
   `angleLimit`, `#ifdef CRAB` block:
   - before: `{-200, 80},  {-200, 80},  {-80, 200}, {-80, 200}, {-100, 200}, {-100, 200}, {-100, 200}, {-100, 200},`
   - after:  `{-200, 80},  {-200, 80},  {-80, 200}, {-80, 200}, {-120, 200}, {-120, 200}, {-100, 200}, {-100, 200},`
   - Only the front knees (servos 12, 13) change. The knee angles sent to the robot are negated (flipped knee
     servos), so a front-knee fold of 116° is sent as -116.
2. **Firmware, no dog pose at power-on**: same file, `currentAng` / `previousAng`. Under `#ifdef CRAB` they now
   start at the crab stance (`0,0,0,16, 0,0,0,0, -54,-50,52,55, -65,-59,63,69`, the same as `up`/`rest` in
   `InstinctBittleESP_crab.h`) instead of the dog pose (shoulders 75, knees -55). The first move at boot therefore
   goes from the crab stance to the crab stance, with no pass through the dog pose. The dog build is unchanged.
3. **New walk left**: `'try: walk left = exact mirror of walk right'` in `Simulator/results/learned_gaits_noclaw.json`.
   - It is **walk right's own 60 frames**: each leg plays its mirror leg's angles, negated (LF<->LB, RF<->RB). It
     was checked frame by frame, and no training was done.
   - Front knees fold up to 116° (LF) and 111° (RF). Every angle fits inside the new limits.
   - Sim (knee_limit 120): it walks left at 2.3 cm/s on flat loose sand, against 1.9 cm/s for walk right, with the
     same lift and drag, mirrored.
   - It is **in use as `bk`** in this branch. The generated `InstinctBittleESP_crab.h` files hold it too.
4. Other kept walk-left tries from today, all in the results: `+1/+2/+3 cm further out`, `plant then push A/B`,
   `plant then push B knee120`, `knee120 plant then push`. These were "plant then push" tweaks at 100°: only a few
   degrees different, and they looked the same on the robot.

Walk right, the spins and the curving walks are unchanged (byte for byte the same as `b3d40c5`).

## To use it

- **Flash the firmware first.** Until then the robot still stops the front knees at 100°, and the mirrored walk
  left digs in again.
  - Sketch: `Firmware/OpenCatEsp32-Quadruped-Robot-main/OpenCatEsp32-Quadruped-Robot-main/OpenCatEsp32/OpenCatEsp32.ino`
  - Board package: esp32 by Espressif **2.0.12**. Board: **ESP32 Dev Module**. Partition Scheme: **Huge APP**.
  - Library needed: WebSockets (Links2004 / Markus Sattler).
  - After the upload, answer **n**, **n** to the calibration prompts in the Serial Monitor (115200).
- **Simulator**: set `"knee_limit": 120` in `Simulator/user-data/crab-config.json` (per computer, not in git), then
  restart Crab Studio. Without it the sim clips the front knees at 100° again.
- In Studio: reload the page, connect over Bluetooth, Robot control -> Move -> ← (Scuttle left). Studio uploads
  the walk over Bluetooth itself.
- To go back to an older walk left: run `Simulator/scripts/pick_walk.py` with that walk's name in `PICK`.

The firmware was **not compiled or flashed** from this branch yet: the PC it was made on has esp32 core 3.3.12
and no WebSockets library installed.
