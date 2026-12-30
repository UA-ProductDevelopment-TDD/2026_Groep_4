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

**Speed and turn rate on the robot are not measured yet.** The step lengths above are by eye. The overhead camera
should measure them (cm per cycle, cm/s, drift, deg/s per move).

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
- Its cm/s and deg/s do not match the robot. Walk left v3 B is about 1.6 cm/s in the simulator, and on the robot it
  is by far the fastest walk.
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

## 5. Next

- **Milan:** make walk right as fast as walk left B. The key is somewhere in B: its big swing per step with its own
  timing. A walk right built the same way (B's stride and push carried over per leg role to walk right's own leg order,
  not mirrored) is being prepared as kept walks `walk right v3 ... (30 Dec)`. A heavier arm frame that rests at about
  22 degrees is coming; the walks may need a short re-tune for it.
- **For the camera work (and its AI):**
  - Measure each move with the overhead camera: cm per cycle, cm/s, sideways drift, heading change per cycle for
    walking, deg/s for the turns. Do each a few times, on the same sand. Send the numbers back: they are the first real
    speeds, and the walk training needs them.
  - Compare walk left B and walk right step by step from the video: foot landing points, how long each foot is on the
    ground, and how far the body moves per cycle. That shows where walk right loses its step.
  - For steering, use stop, tank turn, walk (see `CAMERA_FEEDBACK_HANDOFF.md`). With walk left much faster than walk
    right, do not assume both directions cover the same distance per cycle.
