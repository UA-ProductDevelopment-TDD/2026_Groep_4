# Crab arm V1 - print list

| File | What | Print |
|---|---|---|
| shoulder_mount | holds the shoulder servo (old head servo) on the yellow plate's front tab, leg rests on the round rod. Servo slides in from the nose side (cable connector through the back hole first), 2 factory self-tapping screws through the ears into solid blocks | supports as needed |
| shoulder_clamp | 1.5 mm plate under the tab, 1x M2.5x7 from below into the mount's chamfered boss | flat |
| battery_spacer | lowers the battery 4.2 mm so it clears the clamp screw | flat, pegs up |
| arm_plate_A | shoulder plate: grips the shoulder servo's spline teeth directly (no white servo arm), stock M2x4 centre screw from the outside | flat, outer face on the bed, no supports |
| claw15_servo_pinion_pla (spline fit 0.0 = the tight one that holds; _tighter = 0.03 mm tighter still) | claw servo pinion for v15 | axis up |
| arm_plate_B | side plate, elbow servo through the cut-out | flat, ear side on the bed, no supports |
| claw15_frame_with_fixed_finger_pla | claw main body (claw v15 = v14 with the servo 1 mm closer to the pivot + socket on the elbow servo's spline teeth underneath, no white arm; stock M2x4 from the top) | flat on its underside, as before |

Hardware: 1x M2.5x7 clamp, 2x M2.5x7 A-B, 2x factory self-tapping screws shoulder servo ears, 2x M2 self-tapping elbow servo ears, stock M2x4 centre screws (shoulder + elbow), no white servo arms.
Other claw parts (fingers, socks, strap, cap): reuse from pincer only\v8.
Elbow angles: rest 0 (claw level), grab +90 (tip down), drop -90 (tip up over the body). Shoulder: grab -18, drop +80.
CAD scripts: in the ARM folder (arm_v6.py builds plates A/B; shoulder mount + clamp now live in Fusion (parametric, user parameters); shoulder_v6.py is the old CadQuery version; they import arm_v4, arm_v3, upper_arm, shoulder_v3 and the claw scripts in Crab parts).
