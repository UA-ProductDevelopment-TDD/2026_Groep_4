# Crab robot (2026_Groep_4)

A Petoi Bittle X rebuilt into a crab. It walks sideways over dry sand, finds cigarette butts with cameras, grabs them with a
claw arm and drops them. Read this first, then the handoff for the job at hand.

## Which handoff

| Job | Read |
|---|---|
| Camera under the belly: recognise butts, lean, squat, grab | `handoff/BELLY_CAMERA_HANDOFF.md` |
| Camera above the sand: position, heading, walking straight | `handoff/CAMERA_FEEDBACK_HANDOFF.md` |
| Which walks are in use, what works on the robot, what to do next | `handoff/WALKS_HANDOFF_30DEC.md` |
| Installing Crab Studio, settings, joint calibration, training, adding the camera module | `handoff/STUDIO_SETUP.md` |
| How the walks were made (older background) | `CRAB_WALKING_HANDOFF.md`, `handoff/LEFT_WALK_HUSTLE_HANDOFF.md`, `handoff/CRAB_WALK_LEFT_HANDOFF.md` |

Where files differ, the newest date wins. For the arm, the firmware file `crabArm.h` wins over any text.

## State on 30 December 2026

- **Works on the robot (arm + shell v4, no nuts):** walk left v3 B (fast, about one foot disc per step), walk right
  "as before remount" (good but slow, about a quarter disc per step), tank turns of 16 Dec, grab in the middle and leaning right.
  Details: `handoff/WALKS_HANDOFF_30DEC.md`.
- **In use, no sand result noted yet:** leaning-left grab with the present sweep.
- **Next for the walks:** walk right as fast as walk left B. Speeds are not measured yet: the overhead camera should do it.
- **Designed, not printed:** belly camera holder `hardware/Crab parts/belly cam/camera_spacer_v7_print.stl`.
- **Not built:** images from the belly camera, butt recognition, choosing a grab, squat and stand-up as separate commands,
  and the feedback loop with the overhead camera.
- **Trained, not in use, not tested on the robot:** walks `... with shell (28 Dec)`, walk left v3 A and C (28 Dec).
- **Being redesigned:** arm frame (`ARM/blender_v4/frame`, v3 not reviewed by Milan yet) and counterweight claw (`COUNTERWEIGHT`). Drafts, do not print.

## Where things are

- `Simulator/`: Crab Studio (3D simulator, gait training, Bluetooth to the robot). Start: `Start Crab Studio.cmd`, then
  http://127.0.0.1:8775. The arm in the simulator: `app/crab_arm.py`. Bluetooth: `app/web/bittle-link/link.js`.
- `Simulator/robot-calibration.json`, `Simulator/crab-config.milan.json`: the zeros and settings of the real robot.
- `Firmware/OpenCatEsp32-Quadruped-Robot-main/OpenCatEsp32-Quadruped-Robot-main/OpenCatEsp32/`: the firmware.
  `src/crabArm.h` has all arm, lean and grab commands. Use this folder, not the second `src/` one level up.
- `hardware/Crab parts/`: 3D parts.

## Facts that are easy to get wrong

- Crab front (eyes, claw) = the dog's left. Crab right = the dog's head end. Crab left = the dog's tail end.
- The crab walks only left and right. It cannot walk forward or backward.
- The claw closes left-right and cannot rotate. The direction in which a butt lies decides how to grab it.
- `yq <mm>` sets the squat depth for the next grab. It does not make the crab squat.
- After `yl` or `yr`, send `ym` before walking.
- `POST /api/skill` moves only the simulated crab. The robot is reached through the open Crab Studio page.
- At start Crab Studio prints `Could not update the crab scripts and functions: Keyframe angle exceeds limits:
  arm-finger-joint`. Known and not solved. The walks, turns and arm commands work in the simulator in spite of it (checked 28 Dec).

## Rules

- Never run `train_crab.py` just to try it: it replaces the walk in use and rewrites the firmware file.
- The robot is the judge, not the simulator. The simulator once ranked the tank turns exactly the wrong way round. Say
  whether a result comes from the robot or from the simulator.
- Do not change the zeros, the joint calibration on the robot or the walks in use without Milan's agreement.
- Before new firmware or a new sequence goes on the robot, try it in Crab Studio. A person uploads it and stays near the robot.
- Firmware upload: board package esp32 by Espressif 2.0.12, ESP32 Dev Module, partition Huge APP. Answer `n` to both
  calibration questions.
- Several people share `main`: pull first and never force-push.
