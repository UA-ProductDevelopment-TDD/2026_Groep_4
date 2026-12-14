# Crab Studio

Bittle Studio, but only for the crab: the crab model (claw arm + shell), the crab gaits, the claw animations and a
trainer that lets the crab learn its own gaits in the physics simulation.

## Start

On a new computer: double-click **Setup Crab Studio.cmd** once (needs internet; installs Python 3.12 if needed, the Python packages into `crab\.venv` and the 3D viewer library). Bittle_Studio-master is not needed.

Double-click **`Start Crab Studio.cmd`** in this folder. It opens http://127.0.0.1:8775 (Bittle Studio keeps 8765, so
both can run at the same time). It uses `crab\.venv` (made by Setup) or, if that is missing, the Python environment of
`..\Bittle_Studio-master`.

## Let the crab learn to walk

1. Click **Window → Python code** (top right). The Python panel opens under the 3D view.
2. Click **`train_crab.py`** in the file list on the left, then press **▶ Run file**.
3. Several training crabs, each in its own physics world (one per processor core, minus one), try the 12 gaits of a
   round at the same time. For every command it keeps the gait that uses the least energy per metre (or per turn)
   without wobbling or falling. Every gait is tested on a normal floor *and* on a slippery floor, so it also works on
   the real robot.
4. **Preview:** 12 crabs appear next to the robot (Stage: Try 1-12). They replay the 12 tries of the newest round,
   exactly as the training crabs walked them; the robot in the middle replays the best gait so far. Scroll to zoom
   out. They disappear when training stops.
5. All 9 commands take a few minutes (more cores = faster). Run it again to make the gaits even better (it continues
   from the last result). Settings (commands, rounds, gaits per round, number of crabs, preview on/off) are at the
   top of the file.

When it is finished:
- **Robot control → Move** and **Functions → "Crab: ..."** use the learned gaits
- `results/learned_gaits.json` has everything it learned (speed, energy, turn rate)
- the Arduino file is written to `firmware/InstinctBittleESP_crab.h` **and** straight into
  `..\OpenCatEsp32-Quadruped-Robot-main\OpenCatEsp32-Quadruped-Robot-main\src\InstinctBittleESP_crab.h`
  (the old one is kept as `.h.bak`)

**Claw fitted / Not fitted** (Robot control → Move → Claw): Crab Studio keeps two sets of everything. Switching
changes the 3D model (arm drawn and weighing, or gone), the learned gaits used by the Move pad, Functions and what is
sent to the robot, and the Arduino crab file (`InstinctBittleESP_crab.h`, with copies `_claw.h` / `_noclaw.h` in
`firmware/`). `train_crab.py` learns the gaits for the setting that is selected (`results/learned_gaits_claw.json` or
`learned_gaits_noclaw.json`); with the claw it also tests a heavier and lighter claw. Upload the firmware again after
switching if you want the robot to walk like that on its own too.

**Robot = simulator.** The robot keeps Petoi's own OpenCat firmware. Crab Studio sends every skill to it (K upload)
and the simulator plays exactly the same numbers with the firmware's timing:
- when it connects, the Studio turns gyro balancing off (`gb`: otherwise the firmware answers every bump with a dog
  move: wkL, a recovery roll, the "lifted" pose) and sets the firmware's slowest gait timing (`,` until runDelay = 20):
  one gait frame per 24 ms. It reads the battery too (`P`, shown in the log; below 7.2 V the servos get weak).
- before every gait it does both again (when the last time is more than 4 s ago). A power dip resets the robot's
  board: it beeps, jumps into a dog pose, plays gaits at 11 ms per frame (twice as fast) and turns its reactions back
  on. With this, the next gait is slow and calm again. Charge the battery when that happens.
- a gait starts with the firmware's ease into its first frame (1 degree per 4 ms).
- behaviours (pick up trash, dance): every frame eased in, (steps + 1) x 8 ms, steps = angle / (speed / 8).
- joint limits: Petoi's `angleLimit` (knees -80..200, shoulders -200..80 front, -80..200 back) after the knee
  angles are negated for the flipped knee servos. Nothing made here goes past them, so the firmware never clips.
- **servo speed limit**: no servo is ever asked to turn faster than 200 deg/s (`SERVO_LIMIT` in `app/crab_lab.py`;
  in whole degrees per 24 ms frame that is 4 degrees a frame, 167 deg/s): every gait frame is limited to it, in
  training, in the Studio and on the robot. The walking speed is not set; it is whatever the gait reaches with servos
  that never rush (at least `MIN_SPEED`). A P1S asked to go faster under load stalls, draws a current spike and can
  reset the board. Training also penalises "lag": how far the limit makes a joint fall behind the planned step.
- **stiff legs**: training uses servos a bit weaker than new (0.25 Nm, `LEG_EFFORT`) and penalises gaits that make
  the servos work hard (average and peak load). The learned stances ask less of the servos, so they hold the legs
  firmly and do not stall when the battery runs down.
- **still body**: training measures the body once per frame and penalises every motion that is not the glide
  itself (`STEADY` in `train_crab.py`): rocking (roll / pitch), going up and down, swaying sideways, surging (speeding
  up and slowing down within a step) and yawing. The training log shows them as rocks / up-down / sway / surge / yaw.
- **the real weight**: without the claw the model still carries Bittle's neck servo (about 10 g at the head end), as
  on the robot.
- with the claw fitted the arm is held in its walking position while training (claw up in front).
If 1 m takes T s on the robot where the Studio shows S s, set `"frame_ms": 24 * T / S` in `user-data/crab-config.json`,
restart and train again.

**Sand** (`app/terrain.py`). The crab trains on flat loose and flat packed dry sand (`UNEVEN = 0`) and is checked at
the end on a hard floor and on **uneven** loose sand: bumps and hollows 6-25 cm across with ripples on them, up to
+-`CHECK_UNEVEN` cm (1 cm, like raked playground sand). With `UNEVEN` above 0 it trains on uneven sand instead, two
different stretches, one loose (playground sand) and one packed. Every gait is checked on a hard floor and flat sand too. The sand follows resistive force theory (Li, Zhang & Goldman, Science 2013): the sand
pushes back on a foot with a stress that grows with depth, so a loaded foot sinks until the sand under it carries its
load, and stays there (sand does not spring back). A foot lifted a little and put down again stands on the packed bottom
of its hole; a foot that moves on while still in the sand ploughs through it and is held back; the deeper a foot
stands, the better it grips. Calibrated on the real playground sand with the sand feet v2: standing still, the point
is in (5 mm) and the disc sits on the surface (about 6 mm loose, 5.5 mm packed in the simulator).

**Feet** (`FEET` in `train_crab.py`): `'v3'` = the sand feet v3 from Crab parts (61.5 mm lower leg, point 13 mm under a
22 mm disc on a hinge), `'v2'` (53.5 mm, point 5 mm under the disc) or `'bittle'` (Petoi's own legs and round feet).
The simulator then uses that leg: its length for the leg geometry, its shape for touching the floor (models
`bittle_noclaw_feet3.urdf` etc.), and in sand the point goes in first and then the disc carries the foot. The disc is
on a hinge (axis parallel to the knee): it lies flat on the sand while the lower leg leans up to 15 degrees forward or
back. Leaning further, or sideways, tilts the disc: its low edge digs in and ploughs (`pivot` in `FEET`,
`app/terrain.py`). The 3D view draws the disc fixed to the leg; only the physics turns it. Crab Studio
shows and uses the same feet after a restart.
In the Studio: **World physics → Floor** (hard floor, loose or packed dry sand, flat or uneven; the 3D view always
shows a flat floor) and **Foot pads** (the disc size, 22), then Apply. If the
real feet sink more or less than the simulator's, change `alpha` for that floor in `FLOORS` in `app/terrain.py`
(N per m^3: higher = firmer sand).

**Real servos.** A P1S is not a perfect position servo: under load it gives way a little (about its full strength at
10 degrees off) and its gears have about a degree of play. The simulator does the same (`SERVO_STIFFNESS`,
`SERVO_PLAY` in `app/terrain.py`; World physics → Real servos), so a gait that only just balances tips over in the
simulator too, as on the real robot. The load is smoothed over 40 ms and the gears only move to the other side of their
play under a clear load (0.03 Nm), so a crab standing still stands still (before 13 Dec the servos chattered: the crab
shook and crept in the sand, and gaits trained then learned that too).

**How it walks** (settings at the top of `train_crab.py`): the straight crab walk only (`GAITS = ['wkF']`), slow
and steady. Like a crab, the body stays level, without rocking, bobbing or swaying; only the legs work underneath: the
leading legs reach out and pull, the trailing legs push.
- **balance**: with one leg in the air, the centre of mass must stay at least `MARGIN_MM` (10 mm, `app/crab_lab.py`)
  inside the triangle of the three standing feet, measured in the simulator ("balance ... mm" in the training log).
  `GLIDE` (mm) is how far the body may glide forward or back over the standing legs for that (`shift`, learned);
  0 = completely still, only the legs move. It always stays level (no leaning).
- `wkF` / `kbk` (crab walk right / left) are one gait learned for both directions at once. Walking left is the exact
  mirror image of walking right: front and back legs swap roles (every leg does what its mirror leg does walking
  right), so both directions are the same. Only the body trim (how the body sits over its feet, learned: `trim`,
  `pitch`, `roll`) is the same both ways, because it balances the robot itself (the neck servo, the claw).
- one leg steps at a time (`LEGS_IN_SYNC = 'wave'`), front and rear in turn: dog LF, RB, RF, LB. (`'pairs'`: both
  legs at the claw end, then both at the other end, with the body gliding between them; tried on 13 Dec: the body moved
  a lot and the walk hardly went forward.)
- high steps with the sand feet: the knee cannot fold further than the firmware allows (80 degrees), so where a foot
  must come up higher than that, the leg swings it up and outward in an arc (the way a crab steps) instead of stopping
  lower.
- on the ground every foot slides back at the same constant speed, so apart from the balance glide the body's speed
  stays even.
- `MIN_SPEED = 2` cm/s (1 m in 50 s or less).
- `LIFT = 1` cm: on every step, every foot's point must come fully out of the sand and 1 cm above the sand surface
  right under it, after sinking in (measured in the simulator, servo speed limit included; "feet up" in the training
  log: per leg the lowest of its steps). Every cm short on any leg costs 100 points. The planned step lifts at least
  that high too. Servos at most 250 deg/s (`SERVO_LIMIT`, 6 degrees per frame): at 200 deg/s the feet did not get out.
- `TILT = 6` mm: the body may lean a little away from each stepping leg (that corner up to 6 mm higher). With a level
  body the centre of mass sits right on the edge of the three standing feet, the lifted leg carries weight and drags
  through the sand instead of lifting.
- `SWING = 'elegant'`: the shoulder starts lifting the thigh first and the knee follows smoothly.
- the curves (`wkL` / `wkR` / `bkL` / `bkR`) and spins (`vtL` / `vtR`) are not trained any more and keep what they
  learned before. The sandbox sweep is off (`SWEEP = False`).

**Dance** (`kdance`, Robot control → Skills → Dance): the crab's back legs (dog's RF, RB) open wide and stand low,
the front legs (LF, LB) high, so the back sits low (about 16 degrees); then it bounces side to side: middle (low),
side (high), middle (low), other side (high), 0.3 s per move, 6 times. Sizes in `DANCE` in `app/crab_lab.py`; they are
the largest that stay inside the firmware's joint limits.

**Sandbox sweep** (Robot control → Skills → Sweep sandbox): covers a `SANDBOX` × `SANDBOX` m sandbox (1 × 1 m) lane
by lane, `LANE` cm apart (20 cm, about one crab width). It walks a lane to its end, spins 45 degrees, walks a short
diagonal (lane / sin 45 = 28 cm) that already goes the way of the next lane and moves it one lane toward its front,
spins 45 degrees back so it is parallel again, and walks the next lane the other way. At the other end the spins go the
other way round, so both lane changes are used. The diagonal goes back into the sandbox, not past its edge. At the end
of training, `train_crab.py` plays the whole sweep in physics, corrects the time of every move until each spin ends
parallel / at 45 degrees and each lane lands on its line, tries the same times on a sand-like slippery floor, and
replays it on the robot in the 3D view (four crabs mark the corners). The button plays those times (divided by the
speed dial's factor; speed 1 is the most accurate). `CRAB_FRONT` says which side of the robot is the crab's front.
On the real robot the sweep has no position sensing, so it drifts more than in the simulator; check the lanes on
the sand and change `LANE` or retrain if it wanders.

`play_crab.py` drives a tour with all the gaits and prints how far and how much it turned.

## Trying other training settings

All settings are at the top of `train_crab.py` (Window → Python code, click it in the file list, change, ▶ Run file).
Each training run replaces the walk in use, but the walk it replaces is kept: **`pick_walk.py`** lists all kept walks
(with what they did in the simulator) and switches to any of them (`PICK = 'name'`). `START_FROM = 'name'` in
`train_crab.py` trains further from a kept walk. Note: when a new version of a script arrives in `crab/scripts`, it
replaces the one in the Python panel, so note your own settings first.

| Setting | What it changes | Try |
|---|---|---|
| `MIN_SPEED` | the slowest it may walk (cm/s) | 3-5 for longer, quicker steps |
| `LIFT` | how far every foot must come out of the sand on every step (cm) | 0.5 for lower, quicker steps |
| `SLIP` | how much sliding feet count ("slips" in the log) | 2-3 when the real crab steps on the spot |
| `GLIDE` | how far the body may glide forward/back to get its weight off the stepping leg (mm) | 0, 5, 10 |
| `TILT` | how far the body may lean sideways away from the stepping leg (mm) | 0-6 |
| `HOLD` | the body keeps its weight shifted until the next step (True) or goes back to the middle (False) | |
| `MIN_DUTY` | each foot on the ground at least this share of the time; above 0.75 a pause with all feet down before each step | 0.82-0.86 for a clear weight shift |
| `LEGS_IN_SYNC` | the order of the legs: `'wave'` (front and rear in turn) or `'pairs'` (both front, then both rear) | |
| `SWING` | how the leg moves in the air: `'elegant'`, `'high'` (straight up and down), `'arc'` | `'high'` if the feet drag forward through the sand |
| `STEADY` | how much a still body counts | lower to let it move more freely |
| `UNEVEN` / `CHECK_UNEVEN` | train on flat sand (0) or on bumps (cm) | |
| `ROBUST` | train on six kinds of sand at once (soft, slippery, bumpy...), the worst counts | True for walks that cope with real sand; 3x slower |
| `FEET` | which lower legs are on: `'v2'`, `'v3'`, `'bittle'` | |
| `GENERATIONS`, `POPULATION` | how long it searches | more = better, slower |
| `SERVO_LIMIT` (`app/crab_lab.py`) | fastest a servo may turn (deg/s) | 200-300 |

Changing a setting starts the scores afresh (a walk learned under other rules is not compared). Watch in the log:
speed, "slips", "feet up" (every foot's worst step) and "surge"/"sway" (how much the body moves).

## Overnight training

`overnight.py` (▶ Run file before bed, leave Crab Studio open; it keeps the PC awake) trains a list of recipes one
after the other (still body, weight shift with a pause, feet straight up, quick low steps, ...; edit `RECIPES`), then
each again from its own result, for at most `HOURS`. It uses `ROBUST` sand: every walk is tried on six kinds of sand
(flat loose, flat packed, a very loose soft spot, slippery, and two stretches of uneven sand) and the worst one counts,
because the real sand differs from spot to spot. On the two flat ones two servos are calibrated 2 degrees off, as on a
real robot, so walks that then turn away lose points. After the first round of walks it also trains the tank turns
(`vtL` / `vtR`, spin on the spot, every foot out of the sand; `SPINS`). Every result is kept ("night ...") and nothing
in use is changed. In the morning `results/overnight_report.md` ranks the walks on the same test (speed, slip, feet out
of the sand, how far they turn per 50 cm) and lists the tank turns; pick one with `pick_walk.py` (a kept "tank turns"
switches only the spins).

## Leg names: as the crab

The crab's front is where its eyes are (Bittle's left side); its right is the claw side (Bittle's head end). Crab
Studio names the legs that way (sliders, console, servo setup); the servo numbers stay Petoi's, and so do the joint
names inside the 3D model (`left-front-shoulder-joint` ...), so saved motions keep working.

| Crab leg | Bittle leg | Shoulder servo | Knee servo |
|---|---|---|---|
| front right (eyes side, claw side) | left front | 8 | 12 |
| front left | left back | 11 | 15 |
| back right | right front | 9 | 13 |
| back left | right back | 10 | 14 |

## Commands (dog forward = crab walks to its right)

| Command | Crab does |
|---|---|
| `kwkF` | walk right, 1 m in 20 s |
| `kbk` / `kbkF` | walk left |
| `kwkL` / `kwkR` | walk right while turning left / right |
| `kbkL` / `kbkR` | walk left while turning left / right |
| `kvtL` / `kvtR` | spin left / right on the spot |
| `kpickup` | pick up trash and drop it over the shell |
| `kdance` | dance: the crab's back legs (dog's RF, RB) wide open and low, bouncing side to side; settings in `DANCE` in `app/crab_lab.py` |
| Sweep sandbox | lanes across the sandbox with 45 degree lane changes (Crab Studio sequence, not a firmware skill) |

The legs only swing in one plane, so the crab can't walk "forward" (toward its eyes); it turns and walks sideways,
like a real crab.

## Calibration: all legs straight down

Crab Studio uses its own leg calibration: with every servo at 0 (**Postures → Calibrate · all legs straight down**,
or `kcalib`) the upper **and** lower legs point straight down, in line. (Petoi's own calibration has the lower leg
at 90 degrees.) To set up the robot:

1. Send `kcalib` (or open Petoi's calibration). All servos go to 0.
2. Take each lower leg off its servo and put it back pointing straight down, in line with the upper leg; upper legs
   straight down too. The servo teeth only allow steps of several degrees: fine-tune the rest in Crab Studio (below).
3. Upload the firmware (`#define CRAB`): it has the straight-leg knee limits and every skill converted to it.

**Fine-tuning: Save as robot zero** (Robot control → Joint angles, robot connected). Move the leg sliders until the
real legs stand exactly straight down (the robot follows the sliders), then press **Save as robot zero**. Crab Studio
adds those angles to the robot's own calibration offsets (Petoi's incremental calibration, `c<servo> 1008` = +8
degrees, then `s` saves them on the robot) and puts the sliders back to 0. From then on angle 0 is straight down on the
robot as in the simulator, for everything the robot plays: Crab Studio's gaits and poses and the gaits in its own
firmware. Set it once; it stays on the robot (a normal firmware upload keeps it; if the robot's settings are ever reset, save it again). **Undo robot zero** takes the last saved
correction off again. Corrections larger than 30 degrees are refused (put that leg back on its servo one tooth over).

The knee servos are mounted flipped (output shafts pointing toward each other), so the lower legs stick out to the
sides and the knee servos turn the other way. The simulator model has the legs that way. Everything Crab Studio sends
to the robot has the knee angles (servos 12-15) negated, and so has the Arduino crab file; the firmware itself turns
the servos as Petoi does. Switch: **Robot control → Move → Knee servos on the robot: Normal / Reversed** (check:
`kcalib`, then `m 12 45` must swing the front right foot under the body). Under `#ifdef CRAB` in `src/OpenCat.h` the
knees' `middleShift` is 0, so they sit at their centre with the lower leg straight down.

The simulator model, the trainer, the learned gaits (converted automatically, same leg movements), the skills sent
to the robot and the Arduino file all use this calibration. The trainer may also place the feet further out than
before (wider, more stable stance).

## Pick up trash (`kpickup`)

Crab arm v6 (Crab parts: `arm_v6.py`, `claw_v5.py`). Servo 0 swings the arm (in Bittle's neck), servo **3** is the
elbow (Petoi's firmware lets slot 3 turn -120..120, slot 1 only -85..85), servo 2 the pincer. The elbow sits at the
crab's front-right corner. Walking, the claw is held up in front of that corner, pointing forward (kup, kbalance and
the dance all put it there): elbow +16. Elbow -112 = claw down in front; +108 = claw up over the shell.

kpickup picks a butt up straight in front of the crab (where the camera looks) and drops it on the shell. About 17 s.
In Studio: **Robot control → Skills → Pick up trash**, or **Functions → Crab: pick up trash**.

1. Stands tall, swings the arm 20 degrees toward the middle and puts the open claw down in front of its middle.
2. Lowers its body, the front legs most, until the jaws are around the butt (about 3 mm above the floor), closes.
3. Stands tall, brings the claw up over the top, opens it above the shell behind the eyes, back to the front.

- Checked against the 3D parts all along the movement (eyes, shell, legs, floor), and the arm against the legs in
  every gait and the dance. Every arm angle stays inside Petoi's limits.
- The grab height is set with physics (the legs give a little under the weight): `PICKUP_GRAB` in `app/crab_lab.py`.
  If the jaws touch or miss on the real robot, change its first number by a few mm (in metres).
- To check again after changing the move (`PICKUP` in `app/crab_lab.py`): `pip install scipy`, then
  `python dev-tools/check_pickup.py`.
- Plug the elbow servo into slot 3. Studio moves saved settings for the elbow from servo 1 to 3 by itself.

## Claw animations

In **Functions**: Claw wave, Claw snap snap, Claw raise high, Claw grab from the floor, Crab threat display. These are
for the simulator.

## Upload to the Bittle

Open `OpenCatEsp32-Quadruped-Robot-main\OpenCatEsp32-Quadruped-Robot-main\OpenCatEsp32.ino` (it has `#define CRAB`)
and upload as before. The crab firmware uses `src\InstinctBittleESP_crab.h` and `src\skill.h` (crab changes are
marked `#ifdef CRAB`: `kwkR`, `kbkR`, `kvtR` are their own learned gaits instead of mirrored left ones, because the
claw makes the crab lopsided). The file also has `kpickup`.

Before plugging the elbow servo into channel 1: check in **Servo setup** that a positive angle lifts the claw on
your robot. The old dog skills (`krest`, `ksit`, ...) still move channel 1, so the claw can swing during those.

`firmware/InstinctBittleESP.h` is the template the trainer starts from (the current crab skill file); don't upload it.
