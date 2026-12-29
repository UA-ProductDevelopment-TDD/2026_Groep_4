# Arm redesign (crab-like frame), 29 Dec 2026

Work in progress. **Do not print yet.** For the arm that is on the robot now, use `../../V3/README.md`.

| File | What it is |
|---|---|
| `crab_arm_frame_v20.blend` | **Newest.** Upper arm, forearm and screw cover of v19, plus the new claw. |
| `FRAME_upper_arm_v19.stl`, `FRAME_forearm_v19.stl`, `FRAME_screw_cover_v19.stl` | Upper arm, forearm and screw cover, exported on 28 Dec. |
| `crab_arm_frame_v19.blend` | The arm before the new claw was added. |
| `crab_arm_frame_v12_MILAN_SCULPT_28dec.blend` | Milan's own sculpt. |
| `build_frame_v19.py`, `cages_v19.json`, `CUT19_*.ply` | Script and inputs for v19. |
| `claw_cage_v3.json`, `CLAWCUT*`, `CLAWADD*` | Shapes used for the claw in v20. |
| `renders_v19/` | Pictures. `claw7_*` shows the newest claw. |

The upper arm is built on the long plate A (83 mm), the same one as on the robot. The object `arm__Plate_A` in the Blender
files is a leftover reference of the 73 mm version and is not part of the design. `cut PlateA` is the right one.

Still open:

- The claw is solid inside: no servo pocket, elbow socket or screw holes yet. The TPU socks are not in either.
- Clearance to the legs has not been checked again since v18.
- The v19 STL files do not pass a watertight check, so repair or export them again before printing.

Files with `v1` or `v3` in the name, `renders/` and `renders_v3/` are older drafts.
