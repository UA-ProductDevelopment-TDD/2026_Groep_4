# Crab Studio: first-time setup with the same settings as Milan (28 Dec 2026)

For a teammate, or a teammate's Claude, who installs Crab Studio (the simulator in `Simulator/`) for the first time. After
these steps the simulated crab has the same legs, feet, arm, walks and joint calibration as on Milan's computer.

The settings here were compared with Milan's own Studio on 28 December, and the steps were followed on a fresh copy of the
repository. The install was tested on Linux with the same installer; the Windows start files were not run for this check.

**For Claude:** you can do steps 1, 2 and 4 and run the check. Ask your user to do everything on the real robot. Never change a
joint zero to make something look right.

## 1. Get the files and install

1. Clone the repository, or `git pull` on `main`. Everything Crab Studio needs is in it. Nothing has to be loaded by hand: the
   3D model of the legs, feet, cover and arm loads by itself.
2. Run `Simulator/Setup Crab Studio.cmd` once. It needs internet. It installs Python 3.12 if there is no Python 3.10 to 3.12,
   the packages, and the 3D viewer.

**Drivers:** Crab Studio needs none, and neither does the Bluetooth connection. Only for a **USB cable** to the robot
(uploading firmware) do you need the WCH **CH343** driver on Windows, and a USB-C cable that carries data. See
[Petoi's page for the BiBoard V1](https://docs.petoi.com/upload-firmware/biboard-v1).

## 2. Load Milan's settings, before the first start

1. Make the folder `Simulator/user-data/` if it is not there.
2. Copy `Simulator/crab-config.milan.json` into it and name the copy `crab-config.json`.

If Crab Studio was used on this computer before: close it first, and rename the old `crab-config.json` to
`crab-config.old.json`. Old settings win over new ones, so with an old file the knees get wrong angles.

## 3. Start

Run `Simulator/Start Crab Studio.cmd`. It opens http://127.0.0.1:8775. Use Chrome or Edge, because Bluetooth does not work in
every browser. Keep the black window open.

The window can print `Could not update the crab scripts and functions: Keyframe angle exceeds limits`. That is known. The
walks, turns and arm commands work in the simulator in spite of it.

## 4. Set the sand and the foot size

These are the only settings that do not come with the file. A new Crab Studio starts on a hard floor with foot size 0.

On the left, open **World physics**:

| Setting | Value |
|---|---|
| Floor | **Dry sand, loose, uneven** |
| Foot pads | **25.75** mm |
| Real servos (give a little under load, gear play) | **on** |
| Gravity | -9.81 |
| Ground & robot friction | 0.8 |
| Physics Hz | 240 |
| Pin robot base for testing | off |

Press **Apply physics settings**. Crab Studio remembers them after a restart.

## 5. Check that everything matches

With Crab Studio running, from the repository folder:

```
Simulator\.venv\Scripts\python.exe Simulator\dev-tools\check_setup.py
```

Every line must say `OK`. Add `--set-floor` to let it do step 4 for you. It never sends anything to the robot.

## 6. What is set, and why

### Feet and legs

| Part | Value |
|---|---|
| Feet | `v3d4`: sand feet v3 with the round disc v4 |
| Disc | 30 mm across. The simulator uses **25.75 mm**, because the opening round the leg does not carry any sand |
| Point under the disc | 9 mm |
| Lower leg, knee to point | 61.5 mm |
| Upper leg | 49.2 mm |
| Sand | Dry and loose, with bumps up to 1 cm |

Print files: `hardware/Crab parts/print/feet3_leg_A_print.stl`, `feet3_leg_B_print.stl` and `feet4_disc.stl`.

### Arm

- Setting `arm_model` = `arm`: the moving arm, 77 g, as it is on the robot (long plate A, bent plate B, claw).
- `claw` = off is correct. That switch is for an **older** arm design, not for this one.
- Servos: shoulder 0, elbow 1, claw 2. Rest is shoulder 8, elbow 0, claw 0. Wiring:
  `hardware/Crab parts/ARM/arm_wiring_biboard.png`.
- Use Robot control > Move > **Claw arm**, or the `y` commands in [BELLY_CAMERA_HANDOFF.md](BELLY_CAMERA_HANDOFF.md). Do not
  use the claw buttons under Postures, "Pick up trash" or "Dance": they were made for the older arm.
- The new outside shape of the arm is still a draft. The arm in the simulator is the one that counts.

### Walks

There are two sets. **Which one you need depends on what is mounted on the crab:**

| On the crab | Walk right | Walk left | Tank turns |
|---|---|---|---|
| Arm, **no** new shell | `walk right UPRIGHT with arm (22 Dec)` | `walk left LONG with arm (21 Dec)` | in use, "16 Dec tuned for arm" |
| Arm **and** shell v4 **and** cover v2 with eyes, no nuts or washers | `walk right with shell (28 Dec)` | `walk left with shell (28 Dec)` | the same |

**The first set is in use** when you install. You do not have to choose or train anything for it.

The shell walks are saved, but not in use, and **not tested on the real crab yet**. Do not use them without the shell. In the
simulator they hold for a shell of 34 to 58 g and a cover of 32 to 105 g, magnets included, so weigh both first. The shell comes
within 7 mm of the legs at the crab's back: turn those legs by hand to check that nothing rubs.

To switch, once the shell and cover are on and Milan agrees:
1. In Crab Studio, open `pick_walk.py`. Set `WRITE_FIRMWARE = False` and `PICK = 'walk right with shell (28 Dec)'`, and run it.
2. Do the same with `PICK = 'walk left with shell (28 Dec)'`, and restart Crab Studio.
3. To go back, do the same with the two names from the first row.

The 3D picture and the normal simulation in Crab Studio show the crab **without** the shell, whichever walks you choose. The
model with shell and cover is `arm77longAshell48cover48`, used by `train_shell_walks_28dec.py`. Its weights (48 g each) are
estimates. The parts and their print files are in `Simulator/robot-models/shell-28dec/`.

## 7. Calibration of the joints

There are three layers. All three must be right, and none of them may be added twice.

### Layer 1: inside the robot

The robot remembers its own calibration. For knees 12 and 13 it also holds an extra 40 degrees, since those two lower legs were
put back on in another position on 20 December. **This is already done and must not be done again.**

- Do **not** press *Save as robot zero*, *Undo robot zero* or *Knee zero into robot*.
- Do **not** calibrate the robot in the Petoi app, and do not follow the calibration steps in `Simulator/README.md` for this robot.
- When uploading firmware, answer **n** to both calibration questions.

### Layer 2: the joint zeros in Crab Studio

Crab Studio adds these to every angle it sends. They belong to **this one physical crab**, not to the simulator.

| Crab leg | Shoulder servo | Zero | Knee servo | Zero |
|---|---|---|---|---|
| Front right | 8 | **8** | 12 | **-15** |
| Back right | 9 | **-12** | 13 | **10** |
| Back left | 10 | **6** | 14 | **-3** |
| Front left | 11 | **-4** | 15 | **3** |

Front is the side with the eyes. Right is the dog's head end. The numbers are degrees, as shown in the Joints panel. The settings
file has them already, so do not type them in anywhere, also not as "offset" in Servo setup. The offsets there stay 0.

### Layer 3: settings that every Crab Studio needs

| Setting | Value | Belongs to |
|---|---|---|
| Knee servos reversed | on | every crab built like this one |
| Knee limit | 140 degrees | every crab built like this one |
| Servo numbers and directions (Servo setup) | as they load | the simulator model |
| Joint zeros, switched on | table above | this one crab only |

### Check it on the real robot

Do this after the first connection, with the crab held up so the feet hang free. A person does this, not Claude.

1. Charge the battery. Below about 7.2 V the servos are weak.
2. Click **Bluetooth**, choose *Bluetooth BLE* and connect. Only one computer can be connected at a time.
3. Postures > **Calibrate · all legs straight down**. All upper and lower legs must point straight down.
4. Postures > **Check pose · shins vertical**: all four lower legs must point straight down, with the upper legs 45 degrees out.
   Then **Check pose · upper legs level**: the upper legs lie level and the lower legs again point straight down. These two only
   move the robot. The 3D picture does not follow, so look at the legs themselves.
5. Postures > **Balance**. The legs must stand as in the picture.
6. Send `yz`. The arm must be nearly level, as in the picture.
7. Only then put the crab on the sand and try walk right, walk left and both turns.

**If a leg is off:** stop, do not correct it, and send Milan a photo with the name of the leg. First run the check from step 5
again. If only 12 or 13 is off by about 40 degrees, the calibration in the robot was probably lost or added twice.

### If you build a second crab

The zeros above are wrong for another robot. Then:
1. Set `"servo_zero"` to `{}` in **your own** `user-data/crab-config.json` and restart Crab Studio.
2. Press *Calibrate · all legs straight down*. If a leg is more than about 10 degrees off, put it back on its servo a tooth over.
3. In the Joints panel, move each joint until the real leg is exactly straight down, and note the number.
4. Put those eight numbers in `"servo_zero"` in your own file and restart. Do not change the shared files.

## 8. Training: read before pressing Run

- **`train_crab.py` replaces the walk in use and writes the firmware file.** Its first lines still have settings from before the
  arm. Do not use it as a start for new walks.
- Start from `train_upright_right_22dec.py` (walk right) or `train_long_with_arm_21dec.py` (both). **Make a copy of the
  script and change the name in `KEEP` first**, or your result overwrites the kept copy of the present walk. They leave the walks
  in use alone. `pick_walk.py` with `PICK = ''` lists all kept walks. Putting a name there puts that
  walk in use, so ask Milan first.
- Train walk left and walk right separately, without mirroring, on loose sand and with the arm on.
- With the shell on: use a copy of `train_shell_walks_28dec.py` in the same way.
- The first two scripts use `arm77longA`: the same arm, but held still, which is faster. That is intended.
- One step cycle must take at least 56 frames (1.35 s). The real servos cannot follow faster ones.
- Training changes `Simulator/results/learned_gaits_noclaw.json`, which everybody shares. Do not push your version without
  agreeing on it, because Git cannot combine two of them sensibly.

## 9. Next: the Seeed board and the camera on the crab

**The camera module is not in the simulator yet:** no shape, no weight and no camera picture. To add it:

1. **Weigh** the printed holder with the Seeed board, camera, ribbon and wires. The walks react to weight: the arm alone moved the
   balance about 10 mm. Do not guess this number.
2. The newest holder is `hardware/Crab parts/belly cam/camera_spacer_v7_print.stl`. Measure your camera, ribbon and battery first,
   see section 6 of [BELLY_CAMERA_HANDOFF.md](BELLY_CAMERA_HANDOFF.md).
3. Where it sits, in mm from the middle of the body (minus x is the crab's front, plus z is up): the camera at x -30.5, z -8,
   tilted 35 degrees to the front. The Seeed board from about x 22 to 43, with its underside at z -13. These are design values
   of version 4. The camera clip has changed since, so check them on the real part.
4. Make **new** copies of the model files `Simulator/robot-models/bittle/bittle_noclaw_arm_feet3d4.urdf` and
   `crab_preview_noclaw_arm_feet3d4.urdf`. Add the module there as a fixed part of `base-frame-link` with the weight you measured,
   and add the new name to `ARM_MODELS` in `Simulator/app/crab_lab.py`. Do the same for the `arm77longA` files used in training,
   or for `arm77longAshell48cover48` if the shell is on.
   Leave the present files as they are.
5. Test the present walks with the extra weight. Retrain only if a foot stays in the sand or the crab tips. Then try it on the
   robot: the robot decides, not the simulator.
6. The simulator cannot show what the camera sees. Test recognising butts with the real camera.

Agree with Milan on the shell first: shell, camera and walks influence each other's balance.

## 10. Where everything is

| What | Where |
|---|---|
| Milan's complete settings | `Simulator/crab-config.milan.json` |
| Your own settings (not in Git) | `Simulator/user-data/crab-config.json` |
| Joint zeros used when you have no settings file | `Simulator/robot-calibration.json` |
| Walks in use and all kept walks | `Simulator/results/learned_gaits_noclaw.json` |
| Robot models: legs, feet, arm | `Simulator/robot-models/bittle/` |
| Shell v4 and cover v2 | `Simulator/robot-models/shell-28dec/` |
| Feet and sand in the simulator | `Simulator/app/terrain.py` |
| Arm in the simulator, arm in the firmware | `Simulator/app/crab_arm.py`, `src/crabArm.h` in the firmware |
| Training scripts | `Simulator/scripts/` |
| Firmware | `Firmware/OpenCatEsp32-Quadruped-Robot-main/OpenCatEsp32-Quadruped-Robot-main/OpenCatEsp32/` |
| Printed parts | `hardware/Crab parts/`: `print/` (feet), `ARM/V1` and `ARM/V3` (arm), `belly cam/` (camera) |

`Simulator/README.md` explains how the simulator works, but parts of it are from before 14 December. Where it differs from this
file, this file is right.
