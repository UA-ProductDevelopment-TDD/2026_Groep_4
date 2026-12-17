# Crab walk left: handoff (17 Dec 2026)

This is for the Claude that helps the teammate who is taking over training the **crab walk left** on the Petoi Bittle X
"crab". Paths are relative to the `2026_Groep_4` repo. Read this whole file before answering questions about the walk.

## 1. Goal and state in one paragraph

The Bittle X walks sideways like a crab on loose sand. **Walk right works well on the real robot.** **Walk left does
not.** It stalls and digs itself into the sand. Spins (tank turns) and a "sweep the sandbox" routine exist and work in
the simulator, but the sweep needs a working walk left. Your job is to get a walk left that steps cleanly out of the sand
on the real robot.

## 2. Words and directions (read carefully, this trips everyone up)

- Dog frame: head = front, tail = back. Legs are always listed **LF, RF, RB, LB** (left-front, right-front, right-back,
  left-back).
- **Crab walk right = command `wkF` = the robot moves toward its HEAD.** Front legs lead (pull), hind legs trail (push).
- **Crab walk left = command `bk` = the robot moves toward its TAIL.** Hind legs lead, **front legs trail**.
- "Leading" legs are on the side the crab walks toward, "trailing" legs are on the side it walks away from.
- Spins on the spot: `vtL`, `vtR`. Stop/stand: `balance`.
- Knees: front knees point toward the head, hind knees toward the tail (knees on the outside). The knee servos are
  mounted flipped on the robot. Studio negates knee angles when it sends to the robot, and the simulator is unaffected.

## 3. Crab Studio (the tool you work in)

- Folder: `Simulator/`. Start it with **`Simulator/Start Crab Studio.cmd`**. Do not use the old copy in `elektronica/`.
- It is a pybullet simulator of the robot on sand. Sand is a resistive-force model where feet sink about 1 cm, which
  matches the real sand. It also has a gait trainer (CMA-ES), a script panel, and a Bluetooth link to the robot.
- **Scripts** (`Simulator/scripts/`) are run from Studio's script panel with ▶ Run file. Edit the settings block at the
  top of a script, then run it. Studio picks up changed scripts after a restart.
  - `try_walk.py`: quick test (1 to 5 min). Change a few walk numbers (`CHANGE`) and rules (`RULES`), see per-leg
    results for each floor, and optionally learn a few rounds (`LEARN_ROUNDS`). The result is kept as a walk named
    "try: ...".
  - `train_crab.py`: real training (tens of minutes). It learns the gaits in `GAITS` for `GENERATIONS` rounds. It
    writes the gaits into Studio, `results/learned_gaits_noclaw.json`, and the firmware header. With `SWEEP = True` it
    also recalibrates the sandbox sweep. `START_FROM` picks a kept walk to start from ('' = the walk in use).
  - `pick_walk.py`: with `PICK = ''` it lists all kept walks. Put a name in `PICK` and run it to make that walk the one
    in use. The replaced walk is kept, so nothing is ever lost.
- **Results file**: `Simulator/results/learned_gaits_noclaw.json`. `gaits` holds what is in use now. `walks` holds
  every kept walk by name, with its params, frames, metrics, and the training rules (`rules` string).
- **Sending to the robot**: connect the robot in Studio (Robot control) over Bluetooth and press the walk buttons.
  Studio uploads the crab skill itself in a `K` packet, so **no Arduino upload is needed** to test a new walk. After a
  training run or `pick_walk`, **reload the Studio page** so it loads the new gaits.
- Limits that shape everything:
  - 24 ms per frame, and servos do at most 250 deg/s.
  - At most **62 frames per gait cycle**, because one BLE write must stay under 512 bytes. The knees often lag
    35 to 50° behind the plan because of this.
  - Knee range 100° (crab firmware).
- **Battery**: the firmware stops everything and prints "Low power: X V. The robot won't move." when the battery reads
  under 7.0 V twice. The high-lift walks draw more current, so charge fully before testing and check with P (battery
  voltage). A weak battery also makes the legs lift less.

## 4. Robot and firmware

- Firmware: `Firmware/OpenCatEsp32-Quadruped-Robot-main/.../OpenCatEsp32/`, built with `#define CRAB` (knees fold to
  100°, gyro self-balancing off). Arduino: esp32 by Espressif 2.0.12, ESP32 Dev Module, Huge APP partition. Answer
  n, n to the calibration prompts. **You only need to upload firmware if the firmware itself changes.** Walks go over
  Bluetooth.
- Feet: v3 lower legs with a 30 mm disc foot (`feet_kind='v3d4'`).

## 5. How the walks are built (the knobs)

The walk is a 4-beat wave (one leg at a time). Each foot follows a planned path. On the ground it slides back at an
even speed. In the air it follows the **swing** shape:

- `swing='kick'` (current): straight up, the lower leg swings past the landing point mid-air (`kick`, peak at 70% of the
  air time), then straight down. By default only the leading legs kick, and they kick outward
  (`KICK_TRAILING=False`).
- Main params: `height`, `reach` (feet out from the hips), `stride`, `lift`, `frames`, `duty` (share of the time on the
  ground), `trail` (trailing feet stand further out along the walk), `kick`, `pitch`/`trim` (body balance), and
  `lean`/`shift` (weight shift).
- Training settings (in `train_crab.py`):
  - `LIFT` (cm every foot must come out of the sand)
  - `OVERLAP` (the next leg lifts before the last one lands; it sets `duty = 1 - .25*(1+overlap)`)
  - minimums `MIN_STRIDE`, `MIN_REACH`, `MIN_KICK`
  - `TRAIL_LIFT` (cm extra for trailing legs)
  - `MIRROR` (True = walk left is the mirror image of walk right; False = each is trained on its own)
  - `TRAIL_WEIGHT`, `HIND_WEIGHT` (extra score weight on trailing or hind legs' lift)
  - `TRAIL_LIFT_X` (trailing legs physically lift this many times higher)
- **The trainer games the rules.** Without minimums it shrinks the stride, pulls reach to the floor, and so on. Always
  set the minimums.

## 6. Current walks (names as `pick_walk.py` lists them)

| Command | In use | Trained with | Notes |
|---|---|---|---|
| wkF (right) | learned 2026-12-17 10:24 | kick, LIFT 3, OVERLAP .08, MIN_STRIDE 3, MIN_REACH 2.5, MIN_KICK 1.5, MIRROR False, 40 gens | **Works on the robot.** The previous good one is 'learned 2026-12-16 09:27' |
| bk (left) | learned 2026-12-17 10:42 | same + OVERLAP .28, TRAIL_LIFT_X 1.4, 40 gens | **Fails on the robot** (stalls, digs in) |
| vtL / vtR | 09:57 / 10:04 (16 Dec) | SPIN_STYLE 'steps' (one leg at a time around the body), 4 deg/s | OK. A faster 10 deg/s set ('spin 10 deg/s') pivots on a stuck back-right foot |

Kept walk-left variants to test on the robot (made 17 Dec, from bk 10:42, not trained):

- 'try: walk left, trailing feet land 1 cm further out'
- 'try: walk left, trailing feet land 2 cm further out'
- 'try: walk left, trailing feet land 3 cm further out' (2 and 3 cm hit joint limits on some frames)

Other kept walk-left versions: 'learned 2026-12-16 11:21', 'bk trail weight 2 (11:49)', 'bk hind weight 2 (11:58)',
'learned 2026-12-17 09:39'. Backups of every step are in `Simulator/backup-2026-12-16-spin/`.

## 7. What worked and what didn't

What worked (walk right):
- Swing 'step' (foot goes straight up out of the sand before moving) beat the old arc.
- 'reach' (lower leg tucks in, then reaches out) beat 'step' on video.
- **'kick' with LIFT 3 is the walk that works now.** Feet clear 1.5 to 3 cm, about 2 cm/s.
- `SMOOTH`/`BLEND` killed the reach: don't use them.
- Overlap must stay small (.08) with a wide stance.

What didn't work for walk left (every one of these was tested on the real robot):
1. **Mirrored walk left** (exact mirror of walk right): bad on the robot.
2. **Walk left trained on its own** (MIRROR False, 11:21): it dragged.
3. **TRAIL_WEIGHT 2** (11:49): this lifts the trailing legs. Walking left those are the front legs, so the hind legs got
   worse.
4. **HIND_WEIGHT 2** (11:58): the hind legs lifted more, but the front legs dragged. On video, the hind legs were fine
   and the **front (trailing) legs stayed stuck in their sand mound**.
5. **TRAIL_LIFT_X 1.4 + OVERLAP .28** (09:39, then 40 gens = 10:42): the sim said all four feet clear 2.4 to 2.9 cm.
   On the robot it still stalls. Milan sees the **trailing front legs kick inward and plant into the sand**.

What the plan actually does (bk 10:42): each trailing front foot ends its push about 6.3 cm out toward the head, swings
back in, and lands only **1.2 to 1.5 cm from its shoulder, almost under the body**. That inward swing and plant is
what the robot shows. Walk right does the exact mirror of this with its hind legs, and that works.

**Key lesson: the simulator is optimistic for the trailing legs and does not reproduce the walk-left failure.** In the
sim, every walk left above looks fine. Changes to the score only move the lift between the front and hind legs (there
is a front/rear seesaw through the body's pitch). In the sim, moving the trailing feet to land further out makes it
*worse* (the hind legs stay in), which is the opposite of what the robot suggests. So **judge walk left on the real
sand**, not on sim numbers.

## 8. Open hypotheses (to check on the robot)

1. **Trailing feet land too far in.** Test the three "land 1/2/3 cm further out" walks (pick_walk, reload, send).
   If one is better, train from it with `START_FROM` and add a minimum trailing-landing distance so the trainer can't
   pull it back in. That would be a code change in `Simulator/app/crab_lab.py`, in `_foot_points` and `_apply_training`.
2. **Head-heavy robot.** Something real isn't front-back symmetric. Tape about 30 to 40 g to the tail end and run walk
   left. If it walks, add that mass in the sim (the link masses are in the model; `crab_lab.Lab`) and retrain.
3. **Foot disc angle.** Check whether the front and hind discs are mounted at mirrored angles. If a disc lands on its
   edge when walking one way, it plows.
4. **Fallback:** drop walk left and let the sweep turn 180° at each lane end and only walk right.

## 9. How to test and train (best practice)

1. **Charge the battery** and check P ≥ 7.2 V.
2. Quick idea test: `try_walk.py`. Set `START` to a kept walk and `CHANGE` to a few numbers. Set the `RULES` to match
   the walk (copy them from the walk's `rules` string in the results, e.g. `swing='kick'`, `lift_cm=3.0`,
   `overlap=.28`, `mirror=False`). Use `LEARN_ROUNDS` 0 to just look, or 8 to 12 for a short learn.
3. pick_walk the "try: ..." result, reload Studio, send walk left on real sand, and **film it from the side**.
4. Only then run a long `train_crab.py` (20 to 40 gens): `GAITS = ['bk']`, `MIRROR = False`, `START_FROM` = the walk
   that worked on the robot, and the same rules as that walk. Note: with MIRROR False and `GAITS = ['wkF']`, the
   script also adds bk automatically.
5. With `SWEEP = True` at the end, the sandbox sweep recalibrates. The sweep is open loop, so it drifts on slippery
   sand.
6. Don't touch walk right (wkF) or the spins unless you mean to. pick_walk can always put an old walk back.

Headless or cloud option: the repo is public, so `train_crab.py` and `try_walk.py` can run without Studio. Install
`pybullet==3.2.7 numpy trimesh xacro`, stub the `bittle_sim` module (context None), set `PREVIEW=False`, and copy the
results json in. Set `knee_limit` 100 in `Simulator/user-data/crab-config.json`, otherwise the sim uses the stock 80°
knees and the numbers won't match. A run of 12 learn rounds takes about 3 minutes on 4 cores.

## 10. Where the code is

The code changes from 15 to 17 Dec (swings 'kick'/'reach', the overlap and minimum settings, TRAIL_WEIGHT,
HIND_WEIGHT, TRAIL_LIFT_X, spin 'steps', the sweep settings) and the learned gaits are on GitHub `main` (commit
ad772a6, 17 Dec). That commit also has the three "try: walk left ... further out" walks. Pull before working.
