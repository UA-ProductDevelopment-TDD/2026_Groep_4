# Crab cover v2 and hermit crab shell v3

| Part | Print file (mm) | Simulation file (m) |
|---|---|---|
| Cover with eyes | `hardware/Crab parts/print/crab_cover_v2.stl` | `Simulator/robot-models/bittle/crab/crab_cover_v2.stl` |
| Shell | `hardware/Crab parts/print/hermit_shell_v3.stl` | `Simulator/robot-models/bittle/crab/hermit_shell_v3.stl` |

The print files are turned the way they should be printed. The simulation files are the same parts with fewer triangles, placed where they sit on the robot. They use the same origin as `crab_shell.stl`, so a link fixed to `cover-link` needs no offset.

## Use in a URDF

The cover replaces the old crab cover: take out the visuals and mass of `crab-shell-link` and use this instead. Nothing in the existing URDF files has been changed.

```xml
<link name="crab-cover-v2-link">
  <inertial><origin xyz="-0.00028 -0.00065 0.01016" rpy="0 0 0"/><mass value="0.1017"/><inertia ixx="0.0000476" iyy="0.0000721" izz="0.0001056" ixy="-0.0000001" iyz="0.0000001" ixz="0.0000062"/></inertial>
  <visual><origin xyz="0 0 0" rpy="0 0 0"/><geometry><mesh filename="crab/crab_cover_v2.stl" scale="1 1 1"/></geometry><material name="crab-yellow"><color rgba="0.96 0.72 0.05 1"/></material></visual>
</link>
<joint name="crab-cover-v2-joint" type="fixed">
  <origin xyz="0 0 0" rpy="0 0 0"/><parent link="cover-link"/><child link="crab-cover-v2-link"/>
</joint>
<link name="hermit-shell-v3-link">
  <inertial><origin xyz="0.05807 -0.00230 0.02331" rpy="0 0 0"/><mass value="0.0539"/><inertia ixx="0.0000838" iyy="0.0000625" izz="0.0000902" ixy="0.0000004" iyz="-0.0000002" ixz="0.0000050"/></inertial>
  <visual><origin xyz="0 0 0" rpy="0 0 0"/><geometry><mesh filename="crab/hermit_shell_v3.stl" scale="1 1 1"/></geometry><material name="hermit-brown"><color rgba="0.84 0.59 0.38 1"/></material></visual>
</link>
<joint name="hermit-shell-v3-joint" type="fixed">
  <origin xyz="0 0 0" rpy="0 0 0"/><parent link="cover-link"/><child link="hermit-shell-v3-link"/>
</joint>
```

- The masses are for solid PLA (1.24 g/cm3) without magnets, so they are the maximum. Weigh the printed parts and scale the mass and inertia to match. The cover will be clearly lighter with 15% infill.
- There is no collision shape in this example. A convex hull would close the opening of the shell.

## Magnets

Four magnets of 25 x 8 x 1 mm, two on each side: one in the cover and one in the shell. Glue them in after printing.

## Checked in CAD only

No overlap with the body, the arm or the legs, including the crab walks on main of 24 December. The legs stay at least 6.7 mm from the shell. Not tested on a real print yet: the clips, the magnet hold and walking with the extra weight.

## Shell v3 compared with v2

Made smaller because the walking retraining failed with v2 (27 December). The cover is unchanged, so v3 fits the same magnets.

| | v2 | v3 |
|---|---|---|
| Length x height | 121 x 103 mm | 94 x 79 mm |
| Weight in PLA | 79 g | 54 g |
| Centre of mass behind the body centre | 70 mm | 58 mm |
| Lowest point (body frame) | -16 mm | -2 mm |
| Hole seen from above | 9.1 cm2 | 11.6 cm2 |
| Room for butts behind the cover's tail | 75 cm3 | 26 cm3 |
