# Crab arm V3: the parts in use (23 Dec 2026)

Use these files to model around the arm and claw. All sizes are in mm.

| Part | File | Notes |
|---|---|---|
| Plate A (upper plate) | `arm_plate_A.stl` / `.step` | 83 mm end to end, measured on the robot at about 79 mm with calipers. Shorter than the V1 plate (93 mm). |
| Plate B (curved plate) | `arm_plate_B.stl` / `.step` | Bends 10 mm inwards, towards the belly. |
| Claw frame with fixed finger | `claw16_frame_with_fixed_finger_pla.stl` / `.step` | Newest claw frame (17 Dec). |
| Claw pinion | `claw16_servo_pinion_pla.stl` | Newest pinion design (17 Dec). |
| Moving finger, strap, pivot cap, socks | `../V1/claw15_*.stl` / `.step` | Unchanged since claw 15, they fit the claw 16 frame. |
| Shoulder mount and clamp, battery spacer | `../V1/shoulder_*.stl`, `../V1/battery_spacer.*` | Also in the assembly below. |

**Whole arm in one file:** `../STEP/crab_arm_assembly.step` (straight rest pose, servos included as reference parts).

In `../STEP/parts`, `plate_A`, `plate_B` and `claw_frame` are the same parts as here. The other files there
are from 16 Dec and are saved in an older arm pose, so take positions from the assembly.

Do not use for new work: plates A and B in `V1`, the plates in `V2`, `claw15_frame_*`, and `_old_cadquery`.

The STEP of plate A was rebuilt from the print file `arm_plate_A.stl`, because the last CAD export had a version that is
10 mm shorter. Plate B, the elbow servo and the claw were moved with it.
