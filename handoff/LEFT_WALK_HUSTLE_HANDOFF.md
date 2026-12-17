# Left walk hustle: handoff (17 Dec 2026, evening)

Branch `left-walk-hustle`. This continues `handoff/CRAB_WALK_LEFT_HANDOFF.md` (read that first: words, directions, Crab
Studio, scripts). This file covers what changed on 17 Dec afternoon and evening: real servo calibration, the walk-left
experiments, what we learned, and the balance training.

## Start here (teammate)

1. In GitHub Desktop: Fetch origin, then switch to branch `left-walk-hustle` (or clone the repo and pick it).
2. Start `Simulator/Start Crab Studio.cmd`, open the page it shows (http://127.0.0.1:8775).
3. Robot control → Move → Claw: **No claw** (the walks in this branch are the no-claw ones).
4. Connect the robot over Bluetooth. Joints panel: all legs at 0 must stand straight down (the zeros in
   `Simulator/robot-calibration.json`, section 1).
5. Press → (walk right, works) and ← (walk left in use, see section 6). Film from the side on sand.
6. To try another walk left: `Simulator/scripts/pick_walk.py` (PICK = '' lists them), run it, reload the page.
7. To train: open `Simulator/scripts/train_walk_left_balance.py` in the script panel, set it bigger for your PC
   (section 0), ▶ Run file.

## 0. Why the training settings are small (read this before training)

All training here ran on Noam's PC (16 GB RAM). Crab Studio crashed once with 12 training crabs + 12 preview crabs, so
everything was run with **`CRABS = 4`, `PREVIEW = False`, 16 to 30 `GENERATIONS`, `POPULATION = 16`**. These limits are
**only because Noam's computer can't handle more**, not because the walk needs so little. On a stronger PC use more:
`CRABS = 'auto'` (one per core), `POPULATION` 24 to 32, `GENERATIONS` 40+, `PREVIEW = True` if you want to watch, and
`ROBUST = True` (six kinds of sand, the worst counts) for a sturdier walk. Remember `learn()` saves only at the end:
stopping a run early loses it.

## 1. Real servo calibration (most important change)

Noam measured, per servo, the Joints-panel angle that puts each real leg **straight down**. Every servo has its own zero:

| Crab leg | Shoulder servo: zero | Knee servo: zero |
|---|---|---|
| Front right | 8: 8 | 12: -7 |
| Back right | 9: -12 | 13: 4 |
| Back left | 10: 6 | 14: -3 |
| Front left | 11: -4 | 15: 3 |

(Crab names: front right = dog's left-front, back right = dog's right-front, back left = dog's right-back, front left =
dog's left-back. Values are as typed in Studio's Joints panel, i.e. simulation joint degrees.)

- Stored in git in **`Simulator/robot-calibration.json`** (`servo_zero`, `servo_zero_enabled`, `knee_limit` 120, feet
  `v3d4`), so a fresh clone uses them automatically. `Simulator/user-data/crab-config.json` (not in git) overrides them
  if it sets the same keys. Set `"servo_zero_enabled": false` to switch them off. Restart Studio after a change.
  Re-measure the zeros if a servo is replaced or recalibrated (Joints panel: move each leg until it is straight down).
- **The simulator and the trainer think in true angles** (0 = straight down). **Studio adds each servo's zero to every
  angle it sends to the robot**, in one place: `Simulator/app/web/bittle-link/link.js` (`mapAngle`, `mapSkill`,
  `setZeroOffsets`). That covers walks, spins, postures (crab stance...), K uploads, streaming, Joints/console sliders and
  i-commands. Angles read back from the robot get the zero taken off. `hardware.js` loads the zeros from `/api/crab/config`.
- Zero pose / "Calibrate all legs straight down" now send true 0 as angles instead of the firmware's kzero/kcalib.
- The trainer's limits are per servo: firmware limit minus that servo's zero (`crab_lab.leg_limits`, `servo_zero`).
- Not covered (firmware's own): the stance at boot and anything the robot plays before Studio sends something. The
  alternative is Petoi's EEPROM calibration; **never both** (double correction). Studio's "Save as robot zero" button is
  blocked while `servo_zero` is on.
- Walk right (wkF), the spins (vtL/vtR) and the curves (wkL/wkR/bkL/bkR) were **converted to true angles** (old frames
  minus the zeros), so the robot gets **exactly the same bytes as before** (checked frame by frame,
  `walk-left-lab/bytes_check.py`). The old versions are kept as "<gait> with zeros added (17 Dec 21:45)".

## 2. What walk right really does (true angles, Studio knee sign)

Walk right works on the robot. In true angles:
- Body lower than we thought: feet 8.2 to 8.5 cm under the hips. Left/right only 0.14 cm different (most of the
  "lopsided stance" was calibration).
- Order RB, RF, LB, LF (per side, trailing leg first), one foot up at a time.
- Trailing (dog hind) legs fold to 114 / 119 deg, foot up 3.6 cm and in to 2.0 to 2.5 cm from the hip.
- Leading (dog front) legs fold at most 103 to 106 deg, kick out to 5.5 to 6.2 cm in the air (past the landing point),
  stamp down, stand 1.7 to 5.4 cm out, short pull.

## 3. Walk-left experiments of 17 Dec (all kept, pick with `pick_walk.py`)

| Kept walk ("try: walk left, ...") | Idea | Robot result |
|---|---|---|
| walk right rules / v2 / v3 (pause) | generator with walk right's numbers, lean variants | "diagonal pair lifts at the same time" (a lean of 0.3 cm shortens the diagonal leg enough to lift it on the robot) |
| walk right logic | exact mirror (uncorrected angles) | dug in |
| swing and stamp | Noam's idea: knee kicks out, shoulder stamps down, pull back | trailing legs tucked in too far, dug in |
| swing and stamp v2 | trailing legs vertical, shoulder lifts, push outward | tipped toward the front, front legs slid back |
| balance stamp (+ diagonal) | weight shift away from each lifting foot, level stance | not tested yet when this was written |
| true mirror / true mirror, level | exact mirror of walk right **in true angles** (now a real mirror on the robot) | test only (see below) |

**The true mirror is a test, not the plan.** A claw is coming on one side, so both walks will need relearning anyway.
Nothing in the trainer forces mirroring; walk left is still learned on its own (`MIRROR = False`).

## 4. What we learned (rules for the next training)

1. **Balance first.** At most one foot off the ground, the other three keep the body inside their triangle. In the sim
   every walk so far keeps the weight only just inside, or just outside, the triangle (margin -15 to +3 mm), and walk
   right gets away with it by being quick. Small weight changes (a servo mount, cables, later the claw) then decide
   between walking and tipping.
2. **No big lean.** Leaning away from the stepping leg by shortening the diagonal leg makes that leg lift on the robot
   (servo lag + play), even when the sim says it stays down. Keep `TILT` at a few mm.
3. **Walk right's stroke logic is what works:** leading legs lift straight up, kick out past the landing point, stamp
   down, short slow pull with the lower leg near vertical; trailing legs fold in close and high, then push. Sand
   literature (Goldman lab, SandBot PNAS 2009, terradynamics Science 2013) agrees: land on undisturbed sand, slow short
   pull, lower leg near vertical.
4. **The sim is optimistic for the trailing legs.** Judge walk left on real sand, film from the side.
5. Hand-check calibration and weight: on a pencil crosswise (front-back and left-right) the crab-stance robot should
   balance within ~0.5 cm of the middle between the hips (hips are 10.4 cm apart front-back, 9 cm left-right).

## 5. Balance training (new trainer settings)

Script: `Simulator/scripts/train_walk_left_balance.py` (copy of `train_walk_left.py`). New, opt-in settings in
`Simulator/app/crab_lab.py` (defaults change nothing):
- `BALANCE_WEIGHT` (`balance_weight`, default 1): multiplies the balance penalty (body inside the three standing feet,
  `MARGIN_MM` 10 mm). Used: 4.
- `MASS_SHIFT` (`mass_shift_g`, default 0): grams added to one corner of the robot while training: front-left on the
  loose-sand floor, back-right on the packed floor (score = the worse one), so the walk must stay balanced when the
  weight shifts. Used: 30 g. For the claw, raise it and/or put it on the claw side.
- Also used: `SWING 'kick'`, `OVERLAP 0` (never two feet up), `LEGS_IN_SYNC 'wave'`, `MIN_KICK 1.0`, `MIN_SPEED 1.5`,
  `START_FROM 'try: walk left, true mirror'` (its parameters), 16 generations.
- Run 1 (`TILT 10` mm): balance margin went from -8 to about 0 mm, but the lean let the diagonal leg come up 0.5 to 1 cm
  in the plan (what failed on the robot before). It is the walk left in use now (section 6).
- Run 2 (`TILT 3` mm): see section 6.

Note: `set_training` stores the settings in `user-data/crab-config.json`; after a balance run, other trainer scripts keep
`balance_weight` / `mass_shift_g` until they are set back (1 / 0).

## 6. State at handoff

- Walk left in use (`gaits.bk` in `results/learned_gaits_noclaw.json`): **balance run 1**, also kept as
  'trained walk left, balance x4 + 30 g weight shift (17 Dec 23:10)'. Sim (flat loose sand, +30 g front-left): 1.4 cm/s,
  balance margin while each foot is up +10 to +19 mm (true mirror: -7 to -14 mm), all frames inside the firmware limits
  with the zeros. **But** with a 0.5 cm threshold the diagonal leg also "lifts" (it is shortened by the 10 mm lean) while
  the other foot is up: on the robot this may look like a diagonal pair lifting. Test it, and if it does, run 2 is the fix.
- Run 2 (`TILT 3`) was stopped after round 1 in Studio; not finished. **Next step: run `train_walk_left_balance.py`
  again (TILT 3) on a stronger PC with more crabs/generations**, then check `walk-left-lab/abs_windows.py` /
  `sent_windows.py` that no two feet are ever up, and test on sand.
- Walk right, spins, curves: unchanged on the robot (true angles, same bytes).
- Other walk-left candidates to test: 'try: walk left, true mirror', 'try: walk left, balance stamp'.

## 7. Analysis tools (`Simulator/walk-left-lab/`)

Scripts written during the experiments (run them from `Simulator/` with the Studio venv; they import
`app/crab_lab.py`, and some need Studio running on port 8775):
- `sent_windows.py`: which feet are up in the frames Studio actually sends (overlaps = two feet up).
- `abs_windows.py`: the same with absolute 0.5 / 1.0 cm thresholds.
- `bytes_check.py`: robot bytes of the converted gaits vs before the zeros.
- `zero_check.py`: every gait against the firmware limits with the zeros added.
- `stroke.py`, `fold.py`, `symmetry.py`: per-leg stroke (landing, pull, lower-leg angle, lift, knee fold, levels).
- `balance_walk.py`, `swing_stamp.py`, `true_mirror.py`: the builders of the "try:" walks above (foot paths -> IK).
- `after_train.py`: balance margin per lifted foot in the sim, per-leg ranges.
- `lb_cycles.py`, `lbw_worker.py`: low-memory worker pool used by the analysis.
- `com_explain.py`: example frame per servo (true vs sent) and where the model's weight is.

## 8. Firmware

Branch `claude/project-thread-lip65v` commit 33f46b4 has the OpenCat.h changes (front knees to 120 deg, crab stance at
boot); Milan flashed it. `knee_limit` must be 120 in `user-data/crab-config.json`. The instinct headers in this branch
are what the trainer wrote; **walks don't need a firmware upload**, Studio sends them over Bluetooth.
