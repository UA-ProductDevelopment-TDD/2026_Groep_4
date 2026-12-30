# Crab walking: handoff for the camera-from-above feedback loop (24 Dec 2026)

Start here if you are building the localization with the camera above the sand. This describes how the crab walks and
turns today, how to send it a move, and what the feedback loop has to correct. The feedback loop itself is not built yet.

**30 Dec: the walks in use changed.** Sections 3 and 4 are updated; the full story is in `handoff/WALKS_HANDOFF_30DEC.md`.

Older background: `CRAB_WALKING_HANDOFF.md`, `handoff/LEFT_WALK_HUSTLE_HANDOFF.md`. Where they differ, this file is newer.

## 1. Start

**New on this computer? Follow [STUDIO_SETUP.md](STUDIO_SETUP.md) instead of this section.** It also sets the sand and the foot size.

1. Get the latest `main`. On a new computer run `Simulator/Setup Crab Studio.cmd` once.
2. Run `Simulator/Start Crab Studio.cmd` and open http://127.0.0.1:8775 in Chrome or Edge.
3. **If you used Crab Studio before on this computer, do this once.** Your old settings win over the new robot
   calibration, and with the old zeros the knees get wrong angles.
   1. Close Crab Studio.
   2. In `Simulator/user-data/`, rename your `crab-config.json` to `crab-config.old.json`.
   3. Copy `Simulator/crab-config.milan.json` into `Simulator/user-data/` and rename the copy to `crab-config.json`.
   4. Start Crab Studio again.
   5. Check: http://127.0.0.1:8775/api/crab/config must show
      `"servo_zero_typed":{"8":8,"12":-15,"9":-12,"13":10,"10":6,"14":-3,"11":-4,"15":3}`.

   You then have exactly Milan's zeros, knee limit, feet, arm and training settings. On a computer that never ran Crab
   Studio this is not needed: the zeros load by themselves from `Simulator/robot-calibration.json`.
4. Connect the robot over Bluetooth. Robot control > Move: right arrow = walk right, left arrow = walk left, the two
   spin buttons = tank turns, square = stop.

## 2. Directions seen from above

- Crab **front** (eyes) = the dog's left side. Crab **right** = the dog's head end. Crab **left** = the dog's tail end.
- The crab walks sideways, so its heading (where the eyes look) is 90 degrees from the direction it travels.
- In the simulator numbers, `v_fwd` is positive to the crab's right, and `yaw_rate` is positive counterclockwise
  seen from above (turn left).

## 3. The four moves in use

| Move | Command | Kept walk it comes from | One cycle |
|---|---|---|---|
| Walk right | `kwkF` | walk right as before remount (front knees capped 95) | 60 frames, 1.44 s |
| Walk left | `kbk` | walk left v3 B - stance and push of walk right (28 Dec) | 60 frames, 1.44 s |
| Tank turn left | `kvtL` | tank turn left 16 Dec tuned for arm (24 Dec) | 61 frames, 1.46 s |
| Tank turn right | `kvtR` | tank turn right 16 Dec tuned for arm (24 Dec) | 62 frames, 1.49 s |
| Stop (crab stance) | `kbalance` | | |

A move loops until the next command. One frame is 24 ms.

`wkL`, `wkR`, `bkL`, `bkR` (walking while turning) also exist, but they date from 30 November: before the arm, and before
the present feet and walks. Do not count on them. For now, steer with stop, tank turn, walk.

## 4. Results

### On the real robot, on sand (this counts)

| Move | Result |
|---|---|
| Walk left v3 B (in use since 30 Dec) | Tested 30 Dec with arm + shell: very good and fast, about one foot disc per step. |
| Walk right "as before remount" (in use since 28 Dec) | Tested 28 Dec with arm + shell: good, but only about a quarter disc per step. |
| Walk left "true mirror of walk right (20 Dec)" | Tested 28 Dec: terrible. Do not use. |
| Walk left LONG | Tested 22 Dec: good, kept. |
| Walk right LONG (previous one) | Tested 22 Dec: fast, but squats with the knees almost in the sand. Replaced by UPRIGHT. |
| Walk right UPRIGHT (no longer in use) | No sand-test result noted. |
| Tank turns of 16 Dec | Tested with the arm 24 Dec: work decently. |
| Tank turns of 23 Dec | Tested 24 Dec: bad. Right makes fast steps and hardly turns, left does not really turn. Do not use. |
| Tank turns v2 of 24 Dec | Never tested on the robot. |
| Tank turns "tuned for arm" (in use) | The 16 Dec turns with at most 8 degrees change per joint. **Not tested on sand yet.** |

If the tuned turns disappoint, go back to `tank turn left / right in use before 23 Dec training (16 Dec)` with
`Simulator/scripts/pick_walk.py` (`PICK = ''` lists every kept walk).

**Never measured on the robot:** speed in cm/s, turn speed in degrees/s, and drift. The camera is the first thing that
can measure them.

### In the simulator (24 tests per move: average, lowest to highest; for the walks in use before 28 Dec)

| Move | Speed along the walk | Sideways drift | Turning |
|---|---|---|---|
| Walk right | 1.8 cm/s (1.7 to 1.8) | 0.1 cm/s | -0.1 deg/s (-0.2 to 0.0) |
| Walk left | 1.6 cm/s (1.5 to 1.6) | 0.2 cm/s | 0.1 deg/s (-0.2 to 0.2) |
| Tank turn left | wanders 0.1 cm/s | 0.1 cm/s | 0.3 deg/s (0.1 to 0.6) |
| Tank turn right | wanders 0.3 cm/s | 0.0 cm/s | -0.6 deg/s (-1.0 to -0.3) |

**Do not use the simulated turn speeds.** The simulator ranked the turns the wrong way round: it gave the 23 Dec turns
3 to 5 deg/s and the 16 Dec turns almost nothing, and on the robot it was the opposite. Its walking speeds are not
checked either. The arm was simulated level (shoulder 0) as a fixed weight.

All numbers, per test: `gaits.<move>.metrics` and `.check` in `Simulator/results/learned_gaits_noclaw.json`. The same file
holds every walk ever kept, under `walks`. Training logs: `Simulator/results/training-logs-dec-2026/`. Training scripts:
`Simulator/scripts/train_long_with_arm_21dec.py` (both walks), `train_upright_right_22dec.py` (walk right) and
`train_tank_turns_tune_frames_24dec.py` (turns).

## 5. Sending moves from your own code

The Bluetooth link to the robot lives in the **browser page** of Crab Studio, not in its Python server.
`POST /api/skill` therefore moves only the simulated crab.

**Through the open Studio page** (easiest). After connecting, from the browser console or a script in that page:

```js
const skills = await (await fetch('/api/crab/robot-skills')).json();
const link = window.bittleHardware.link;
await link.playFirmware(skills.vtL, 'turn left');    // wkF, bk, vtL, vtR; loops until the next one
await link.stopWith(skills.balance);                 // stop in the crab stance
```

`playFirmware` adds the servo zeros, flips the knees and sets the 24 ms timing. Studio **stops the robot when its page is
hidden**, so keep that tab visible: put the camera view in another window, not in another tab on top of it.

**Straight from Python over Bluetooth.** Copy what `Simulator/app/web/bittle-link/link.js` does: `mapSkill` (servo zeros
and knee flip), `uploadSkill` (`K` + the numbers as signed bytes + `~`, in one write) and `gaitTiming` (`gb`, then 12 times
`,`). Skipping `mapSkill` sends wrong leg angles. Only one program can hold the Bluetooth connection at a time.

The firmware also has its own copies of the gaits, played by the bare text command `kwkF`. Those do not have the servo
zeros and may be older. Send the moves as above instead.

**Timing.** Starting a different move takes roughly 0.7 to 1.6 s (worked out from the waits in the code, not measured): the
upload, plus the timing commands if the last ones were more than 4 s ago. A step cycle takes about 1.5 s. Correct about once per few cycles, not per camera frame.

## 6. Suggested first steps for the feedback loop

1. **Measure each move with the camera:** let it run 20 to 30 s, three times, and note cm/s, degrees/s and drift. Use
   these numbers instead of the simulator's.
2. **Track heading and position:** two markers or one ArUco marker on the shell gives both. Remember the 90 degrees
   between heading and travel direction.
3. **Correct in steps:** walk; when the heading is off by more than a threshold (start around 10 degrees), tank turn until
   the camera says it is right; walk on. Stop turning a little early and use a smaller threshold to end the turn than to
   start it, otherwise it keeps swinging back and forth.
4. If stop-and-turn is too slow, the next thing to train is a slightly curved version of the two walks in use.

The ready-made sweep (`sweep` in the results file) has turn times from 17 Dec, for older walks. It has to be timed again.

## 7. The robot itself

- **Servo zeros:** `Simulator/robot-calibration.json`, updated 24 Dec to what Milan's Studio uses. The two knees on the crab's
  right side (servos 12 and 13) were remounted on 20 Dec, and 40 degrees of that is stored **in the robot**. Do not reset the
  joint calibration on the robot, and do not press "Knee zero into robot" again.
- **Firmware:** `Firmware/.../OpenCatEsp32/`, with `CRAB`, `QUIET` and `CRAB_ARM` on. Board package esp32 2.0.12, ESP32 Dev
  Module, partition Huge APP. Answer **n** to both calibration questions. Moves do not need a firmware upload.
- **Arm:** it changes the balance, so test with the arm mounted and level. Its shoulder servo can cut out after a few
  seconds of holding. `yn 3 1000` prevents that. It is the default in the firmware here, but the robot may not have
  this version yet: then send it after every restart. Arm commands are listed at the top of `src/crabArm.h`.
- **Battery:** below about 7.2 V the servos get weak and the walk gets worse. Charge before measuring.

## 8. Unfinished drafts in this repo

`hardware/Crab parts/COUNTERWEIGHT/` and `hardware/Crab parts/belly cam/context/` are designs in progress. Do not print
from them without asking Milan. The belly camera is a different camera from the one above the sand.
