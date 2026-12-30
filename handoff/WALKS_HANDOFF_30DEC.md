# Crab walks: handoff of 30 December 2026

Read this to see which walks the crab uses now, what works on the robot, and what to work on next. It is newer than the
walk tables in `CAMERA_FEEDBACK_HANDOFF.md` and the older walk handoffs.

The crab as tested: the level arm (long plate A, about 77 g), hermit shell v4 with cover v2 (magnets), no nuts or washers.

## 1. The four moves in use

| Move | Command | Kept walk it comes from | One cycle |
|---|---|---|---|
| Walk left | `kbk` | walk left v3 B - stance and push of walk right (28 Dec) | 60 frames, 1.44 s |
| Walk right | `kwkF` | walk right as before remount (front knees capped 95) | 60 frames, 1.44 s |
| Tank turn left | `kvtL` | tank turn left 16 Dec tuned for arm (24 Dec) | 61 frames, 1.46 s |
| Tank turn right | `kvtR` | tank turn right 16 Dec tuned for arm (24 Dec) | 62 frames, 1.49 s |

One frame is 24 ms. All moves are in `Simulator/results/learned_gaits_noclaw.json`: the ones in use under `gaits`, every
walk ever kept under `walks`. The two walks that work on the robot also have a copy under a clear name:
`walk left GOOD ON ROBOT (v3 B, 30 Dec)` and `walk right GOOD ON ROBOT with shell (28 Dec)`.

## 2. What the robot said (sand, arm and shell on)

| Walk | Robot verdict |
|---|---|
| Walk left v3 B (in use) | **Very good, 30 Dec.** Fast: each step is about one whole foot disc long. |
| Walk right "as before remount" (in use) | **Good, 28 Dec.** But slow: each step is only about a quarter of a foot disc. |
| Tank turns of 16 Dec (the tuned ones are in use) | Work. |
| Walk left "true mirror of walk right (20 Dec)" | Terrible, 28 Dec. Do not use. |
| Tank turns of 23 Dec | Bad, 24 Dec. Do not use. |
| Walk left LONG (21 Dec) | All right, 22 Dec (arm, no shell). |
| Walk right LONG (21 Dec) | Fast but squats, knees almost in the sand. |
| Walk left v3 A and v3 C (28 Dec) | Not tried yet. |
| Walks "with shell (28 Dec)" | Not tried on the robot. |

**First estimate from a photo and a video of the sand (30 Dec, by eye, about ±15 %):**

| Walk | Step on the sand per cycle | Per cycle (disc = 30 mm) | Speed (cycle 1.44 s) | Simulator says |
|---|---|---|---|---|
| Walk left v3 B | 0.8 to 0.9 disc: 13 separate prints in one track, no drag marks, all feet clearly lift | about 24 to 27 mm | about 1.7 to 1.9 cm/s | 1.8 cm/s |
| Walk right (in use) | about ¼ disc (Milan); a trail of overlapping crescents every 0.4 to 0.5 disc or less, probably walk right: the foot slides or lands in its old print | about 8 to 15 mm | about 0.5 to 1 cm/s | 1.9 cm/s |

The disc is the 30 mm foot disc v4 (`hardware/Crab parts/feet_disc_v4.py`). A print in the sand is wider than the disc,
so these numbers are rough. The cycle in the video (about 1.45 s) matches the 60 frames sent. The simulator gives both
walks the same speed; on the robot walk left B is two to three times faster. In the video, the leading leg at the
crab's back-left throws some sand when it swings.

**Speed and turn rate are not measured properly yet.** The overhead camera should measure them (cm per cycle, cm/s,
drift, deg/s per move).

## 3. Loading a walk into Crab Studio

1. In `Simulator/results/learned_gaits_noclaw.json`, copy the kept walk (from `walks`) into `gaits` under its move
   (`bk` walk left, `wkF` walk right, `vtL`, `vtR`), or use `Simulator/scripts/pick_walk.py` (`PICK = ''` lists them).
2. Press **F5** on the Crab Studio page. No restart needed: Studio reads the walks from the file when the page asks.
3. Connect the robot again and play the move.

Studio sends the stored angles and adds the robot's zeros to every angle (`servo_zero` in `user-data/crab-config.json`,
the same values as `Simulator/robot-calibration.json`: knee 12 -15, knee 13 +10, knee limit 140). Never add the zeros
to the walk itself.

## 4. Lessons

- **The simulator cannot judge walking or turning in this sand.** It ranked the tank turns the wrong way round, and it
  gives the good walk right and the terrible mirror walk left almost the same numbers. Use it only as a safety check:
  no falling, balance, arm and knees clear of the sand, shell clear of the legs (6.8 mm), knee margin.
- Its cm/s and deg/s do not match the robot. It gives walk left B and walk right the same speed (1.8 to 1.9 cm/s);
  on the robot B is two to three times faster.
- Keep the step cycle at 56 frames or more. A 30-frame cycle (the 23 Dec turn right) is too fast for the servos.
- Start from the stored angle frames, not from the training numbers: since the 17 Dec zero correction, the numbers no
  longer give the same frames.
- No mirroring: walk left and walk right are made separately, each with its own leg order. The mirror walk left was
  terrible.
- Knees 12 and 13 at most about 105 degrees as sent. The terrible mirror sent up to 124.

How walk left v3 B was made (`Simulator/scripts/train_walk_left_v3_28dec.py`): the shape of "walk left with shell"
(its own timing and leg order), with each joint's middle position and swing size taken over from the good walk right's
matching leg (leading leg to leading leg, trailing to trailing). Then a short tuning, at most 8 degrees per joint, safety
only. The built shapes are in `Simulator/results/walk_left_v3/left_v3_built.json` (copy it to
`Simulator/user-data/long_training/` to run the script again).

## 5. Arm, claw and camera files on main (30 Dec): what is tested

Milan pushed all his work to main on 30 Dec. Drafts are marked here. "Not confirmed" means nobody has said it was
tried on the robot.

| Files | State |
|---|---|
| Firmware `OpenCatEsp32.ino`, `src/OpenCat.h`, `motion.h`, `reaction.h`, `crabArm.h` | Arm control and the `yg` / `ygl` grabs have run on the robot. The 28 Dec fix in `crabArm.h` for the leg flip at `ygl 30` compiles and passed a calculation test only: **not tried on the robot**. |
| Crab Studio `app/crab_arm.py`, `app/web/bittle-link/console.js`, `console.css` | The "Grab settings" fields were tested only in a browser with a fake robot connection: **not tried on the robot**. |
| `hardware/Crab parts/pincer + arm Milan/parts to print/` | **Do not print yet:** 04 and 05 (claw shells, rebuilt for the deeper servo, waiting for the test print `TEST_claw_servo_pocket_PLA`) and 10, 11, 12 (shoulder mount, lid, spacers: being redesigned). The others: not confirmed. |
| `hardware/Crab parts/belly cam/camera_spacer_v12_print.stl` | The current camera mount. **Not test-fitted yet.** Older versions are in `fusion/old_do_not_print/`. |
| `hardware/Crab parts/ARM/blender_v4/frame/` (frame v20, claw cage files) | Arm frame redesign. **Draft, do not print.** Old versions and renders were left off GitHub (1.4 GB); they are on Milan's laptop. |
| `hardware/Crab parts/COUNTERWEIGHT/blender_v5/small_claw_v17.blend` | Counterweight claw redesign. **Draft, do not print.** |
| `Simulator/scripts/train_walk_right_v3_30dec.py` | Walk right v3 training (see section 6). |

## 6. Next

- **Milan:** make walk right as fast as walk left B. Goal on the sand: about the same step as B (about 25 mm per
  cycle), a clean lift, and each foot landing one step ahead instead of in its old print. What B has that walk right
  lacks (feet traced in the simulator with the body held still): B's two leading legs reach 60 to 68 mm per cycle and
  are almost always in the air except for a short planted push; walk right's leading legs reach only 34 to 45 mm and
  stay down about a quarter of the cycle. Joint swing sizes and middle positions are almost the same in both. A walk right built the same way (B's stride and push carried over per leg role to walk right's own leg order,
  not mirrored) was made as three kept walks (30 Dec), each tuned for safety only (at most 8 degrees per joint), not yet tried on the robot: `walk right v3 1 - leading legs step like walk left B` (B's leading-leg steps in walk right's own timing; the most B-like), `v3 2 - halfway to walk left B` (every leg halfway; safest in the simulator) and `v3 3 - knee timing of walk left B` (drags more in the simulator; try last). Script: `Simulator/scripts/train_walk_right_v3_30dec.py`, built shapes in `Simulator/results/walk_right_v3/`, log in `Simulator/results/training-logs-dec-2026/log-rightv3-tune.txt`. A heavier arm frame that rests at about
  22 degrees is coming; the walks may need a short re-tune for it.
- **For the camera work (and its AI):**
  - Measure each move with the overhead camera: cm per cycle, cm/s, sideways drift, heading change per cycle for
    walking, deg/s for the turns. Do each a few times, on the same sand. Send the numbers back: they are the first real
    speeds, and the walk training needs them.
  - Compare walk left B and walk right step by step from the video: foot landing points, how long each foot is on the
    ground, and how far the body moves per cycle. That shows where walk right loses its step.
  - For steering, use stop, tank turn, walk (see `CAMERA_FEEDBACK_HANDOFF.md`). With walk left much faster than walk
    right, do not assume both directions cover the same distance per cycle.
