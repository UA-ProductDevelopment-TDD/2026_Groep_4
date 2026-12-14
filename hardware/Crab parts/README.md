# Crab parts for Bittle X

Printable parts that turn Bittle X into the crab: a claw arm with two servo joints and a crab shell with eyes.
The same parts are in Bittle Studio's simulator model (`Bittle_Studio-master/robot-models/bittle/bittle.urdf`).

![crab](crab_final.png)

## The parts (`print/`, STL to slice, STEP to open in CAD)

| Part | What it is | Print |
|---|---|---|
| `fit_test` | servo pocket ring + servo-arm pocket | **print this first**, takes ~10 min |
| `neck_yoke` | grips the head servo (joint 1, swings the arm like the head turned) and holds the elbow servo (joint 2) at the height of the front hips, outside the left front leg | as in the file (upright), tree supports |
| `forearm_claw` | bolts to the elbow servo arm; forearm + fixed jaw | flat (inner face) on the bed, no supports |
| `pincer` | moving jaw | flat on the bed, no supports |
| `crab_shell` | slips over the black back cover, eye stalks on top | flat skirt on the bed, supports only inside the cavity (build plate only) |
| `crab_eye` (print 2) | black eyes, push onto the stalk pegs | flat side down, black filament |

Suggested settings: PLA or PETG, 0.2 mm layers, 3 walls, 20 % infill (shell 10-15 %). Yellow for the arm and
shell matches Bittle; the eyes have two small dimples for a dot of white paint.

## Which side

The claw sits on the dog's **left front** (servo 8/12 leg). That is the crab's **right front** leg: the crab looks
toward the dog's left side (where the eyes face) and walks along the dog's length. The forearm sits outside that leg so
it can turn all the way round without hitting it.

## Hardware

- 1 extra Petoi servo (P1S/P1L) for the elbow, with its one-sided servo arm and screw
- servo-arm screw through the forearm: M2 x 8 (the counterbore takes the head)
- pincer pivot: 1 x M2 x 8 self-tapping screw (+ washer); don't tighten it so far that the pincer stops swinging
- 4 x M2 x 6 self-tapping screws: two per servo pocket, they pinch the servo (holes on one side of each pocket)
- closing: a small rubber band or extension spring between the two posts (palm post and pincer post)
- opening (later): 0.5-1 mm steel wire from the hole in the pincer tail, through the two guide holes under the forearm

## Assembly

1. Print `fit_test`. The servo should slide into the ring with a little play, and the servo arm should press into the
   round pocket. If not, change the numbers at the top of `crab_parts.py` (SERVO_L / SERVO_W / FIT, HORN_*) and run
   `build.py` again. The pockets have a slot for mounting ears; if your servo has none, the slot just stays empty.
2. Take off the dog head (keep the head servo on the neck mount). Slide `neck_yoke` over the head servo from above,
   cable through the slot at the far end, and tighten its two pinch screws gently.
3. Push the elbow servo into the pod (output facing outward), cable through the slot, pinch screws in.
4. Centre the elbow servo (angle 0), press its servo arm into the forearm pocket with the forearm pointing **back**
   along the body, screw it on.
5. Pincer: M2 x 8 through the pincer into the claw, band between the posts.
6. Shell: push it down over the black cover until it sits on the cover's sloped sides. A strip of double-sided tape
   holds it if it is loose. Glue the eyes on the pegs.

## Range of motion (checked in the simulator)

- Arm swing (servo 0): about **-10 to +25 degrees** is free at any elbow angle; up to +30 the claw comes within 2 mm
  of the left rear leg.
- Elbow (servo 1): rotates freely, +-135 degrees (positive lifts the claw). Pointing straight down the claw stays
  about 8 mm above the floor.
- Pincer: 0 (closed) to -40 degrees (open).
- The crab walk still works with the arm on (simulated with the arm 30 % lighter and heavier too).

## Before you plug the elbow servo in

The elbow uses servo channel 1 (the head-tilt channel). The current crab firmware still has the dog's skills, and some
of them move channel 1 (rest sets it to -80 degrees). Leave the elbow servo unplugged until the claw firmware is done,
or the claw will swing around on its own.

## Sand feet: disc v4 for the v3 legs, 30 mm, drafted (`feet_disc_v4.py`) - use this disc

![disc v4](feet4_views.png)

A new disc for the v3 legs (the legs stay as they are). In the sand the old disc jammed: sand got between the leg and
the disc and locked the hinge.

- **30 mm** across (was 22), 2 mm thick, the bottom edge rounded so it slides over the sand.
- **4 mm lower** on the leg: the hinge stays where it is, the ears are 4 mm longer. The point sticks out **9 mm** under
  the disc (was 13).
- **Drafted**: the opening round the leg is 1.5 mm each side at the hinge and widens steadily all the way down, through
  the ears and through the disc, to 4 mm at the bottom. Sand that gets in falls out underneath. The ears lean out with
  the draft and keep their thickness (2.5 mm).
- A 2.5 mm fillet all round the foot of each ear, where it stands on the disc (outside and at the ends; inside, the
  ear's face runs straight on into the hole through the disc). The ears are printed standing on the disc, so their
  foot is where the layers would break.
- A small ring round the screw hole on each ear (6 mm across) still comes to 0.3 mm from the leg: it keeps the disc
  square on the leg, and the screw stays the same.
- It turns freely about 35 degrees each way before the leg touches the edge of the opening.

Print `print/feet4_disc_print.stl` (4 x): flat bottom on the bed, ears up, no supports (the screw holes bridge). PLA or
PETG, 0.2 mm layers, 3 walls. Screw: as v3, 1 x M2.5 round head x 7 mm per foot, in from the counterbored ear; it cuts
its thread in the leg, the disc turns on it. `print/feet4_disc.stl` is the disc in place on the leg (for the
simulator). Sizes are at the top of `feet_disc_v4.py`; run it again to make new files (needs `feet_v3.py` and
`Bittle_shank.stl` next to it).

## Sand feet v3: longer point, stronger hinge (`feet_v3.py`) - use these legs

v2 (below) after printing and fitting one:
- **8 mm longer leg**: 61.5 mm from the knee axis to the point (was 53.5). The hinge and the disc stay where they
  were, so the point now sticks out 13 mm under the disc (was 5).
- **Stronger hinge**: the screw now cuts its thread into the **leg**, not into the disc. The leg prints flat, so the
  thread runs across the print layers and holds. In v1/v2 it cut into the disc's upright ear, along its layers, and
  that can split it (as happened). Both disc ears now turn freely on the screw (3.0 mm holes, 3.8 mm round).
- **Thicker leg at the hinge**: 3.5 x 8 mm (was 2.5 x 7), 2.9 mm of material on each side of the hole; the point is
  1.6 mm thick at the tip (was 1.0).
- Servo pocket: unchanged, Petoi's exact pocket (checked against the P1S model as v2). Disc: same 22 mm, same
  +-30 degrees (stops at about 33).

![feet v3](feet3_views.png)

| Part | Print | How many |
|---|---|---|
| `feet3_leg_A_print` | flat face on the bed (as in the file), no supports | 2: crab's front right + back left |
| `feet3_leg_B_print` | flat face on the bed (as in the file), no supports | 2: crab's front left + back right |
| `feet3_disc_print` | flat side on the bed, ears up, no supports | 4 (the v1 disc does not fit v3) |

Hinge: 1 x M2.5 round head x 7 mm per foot. Put the disc over the leg's point and line up the holes. Screw in from
the ear with the round recess (on the leg's flat side): through that ear, then it cuts its own thread through the
leg (3.5 mm), and its end carries the other ear. Stop when the head is in its recess and the disc still swings
freely; the thread in the leg holds the screw where it is. Suggested: 4 walls (the leg round the hole is then solid).

## Sand feet v2: pointed legs with a ski-pole disc (`feet_v2.py`) - previous version

v2 is v1 (below) made into one smooth part: Petoi's frame outline runs on into the leg in continuous curves, the
leg gets thinner in a smooth curve on its free face, and all edges are rounded like Petoi's. The servo pocket is
Petoi's own, exactly: it is cut out with Petoi's lower leg itself (opening, middle rib with cable notch, the two M2
holes for the servo's ears). Checked against the P1S model: the servo sits in v2 exactly as in Petoi's part (the same
slight press fit on the rib), and nothing of the new leg reaches the servo, its ears, screws or cable. The servo's
ears sit on the frame's free face (the face that is up when printing), its horn points that way too.
Everything at the hinge and the point is the same as v1, so the v1 disc fits.

![feet v2](feet2_views.png)

| Part | Print | How many |
|---|---|---|
| `feet2_leg_A_print` | flat face on the bed (as in the file), no supports | 2: crab's front right + back left |
| `feet2_leg_B_print` | flat face on the bed (as in the file), no supports | 2: crab's front left + back right |
| `feet1_disc_print` | flat side on the bed, ears up, no supports | 4 |

Hardware, assembly and the notes on symmetry, the disc and the hinge: as v1 below. Changing it: the shape of the leg
is set at the top of `feet_v2.py` (`BLEND`: where the frame turns into the leg, `THIN`: where it gets thinner,
`EDGE_R`); the hinge, disc and point sizes are in `feet_v1.py`. Run `python feet_v2.py` (needs trimesh, manifold3d,
triangle; uses `Bittle_shank.stl`), the files are written to `print/`.

## Sand feet v1: pointed legs with a ski-pole disc (`feet_v1.py`) - previous version

New lower legs for walking on sand. Each one is Petoi's own lower leg (`Bittle_shank.stl`, from PetoiCamp/NonCodeFiles)
up to the top of its servo frame, so the knee servo goes in exactly as before, then a new leg that narrows to a point
like a crab's leg. Just above the point hangs a disc on a hinge, like the basket of a ski pole: in sand the point goes
in and the disc carries the crab; on a hard floor only the point touches.

![feet](feet1_views.png)

| Part | Print | How many |
|---|---|---|
| `feet1_leg_A_print` | flat face on the bed (as in the file), no supports | 2: crab's front right + back left |
| `feet1_leg_B_print` | flat face on the bed (as in the file), no supports | 2: crab's front left + back right |
| `feet1_disc_print` | flat side on the bed, ears up, no supports | 4 |

- **Symmetric crab**: Petoi's lower leg is not symmetric (its cable notch is on one side), and Bittle has the same one
  on all four legs. Leg B is the mirror image of leg A. With A on two opposite corners and B on the other two, the
  crab is symmetric front to back and left to right. (If you like the cable side better the other way round, swap A
  and B on all four corners: it stays symmetric.) Crab names: front right = Bittle's left front (servos 8, 12), front
  left = left back (11, 15), back right = right front (9, 13), back left = right back (10, 14).
- **Same length as before**: the point is 53.5 mm from the knee axis, like Petoi's foot, so the walking does not
  change on a hard floor.
- **Disc**: 22 mm across, 1.6 mm thick, hangs 5 mm above the point. Its hinge runs across the leg, parallel to the
  knee: the legs only swing in that one plane, so one hinge is all the disc needs. It swings freely +-30 degrees (the
  slot around the point is the stop) and hangs level by its own weight.
- **Hinge**: 1 x M2.5 round head x 7 mm per foot (4 in total). It goes in from the side with the round recess: through
  the thin ear (head sunk into the recess), through the leg (which turns on the screw) and into the thick ear
  (self-tapping, 3 mm of thread). Tighten until it just stops; the disc must still swing by itself.
- **Assembly**: take the knee servo off the old lower leg (2 x M2 through its ears), screw it into the new one the
  same way, put the disc on with the screw, the servo stays on the upper leg as before. Check the calibration afterwards
  (Save as robot zero in Crab Studio).
- Suggested: PLA or PETG, 0.2 mm layers, 3-4 walls, 30 % infill (the point is thin: walls make it strong).

Changing it: the sizes are at the top of `feet_v1.py` (`DISC_D` disc diameter, `PROTRUDE` how far the point sticks out
below the disc, `SWING` freedom of the disc, `TIP_Z` leg length). Run `python feet_v1.py` (needs cadquery, trimesh,
manifold3d), then `python -c "import feet_v1; feet_v1.print_oriented()"`; the files are written to `print/`.
In Crab Studio, set the foot pad size to the disc diameter (World physics → Foot pads, and `FOOT_PADS` in
`train_crab.py`): the simulator models this foot (point first, then the disc).

## Claw v8: end-claw prototype, TPU fingers with a wavy skin (`claw_v8.py`, `build_claw_v8.py`)

![claw v8](claw8_views.png)

Only the end of the claw, to test the grip. Layout of v5/v6: the pincer servo lies flat in the PLA frame and turns the
moving finger through bevel gears (12 -> 15 teeth). Both fingers are TPU and work the same way: a solid back from the
root nearly to the tip, and on the gripping side a wavy skin 0.85 mm thick (2 walls) with a hollow behind it. The skin
runs around the round tip and joins the back there, so the last 8 mm of the finger is skin only and flexes where the
fingers close. Closed, the fingers meet along their whole length (crests 0.2 mm apart). Open 45 degrees.
(Claw v7 was a dead end: its files are still in `print/` but not used.)

| Part | Material | Print |
|---|---|---|
| `claw8_frame` | PLA/PETG | flat on its underside (as in the file), supports on build plate only |
| `claw8_servo_pinion` | PLA/PETG | servo-arm face down (as in the file); 0.12-0.16 mm layers |
| `claw8_servo_strap` | PLA/PETG | flat |
| `claw8_pivot_cap` | PLA/PETG | flat |
| `claw8_moving_finger_tpu` | Bambu TPU for AMS | finger + bevel gear in one: top face down, gear teeth up (as in the file), no supports |
| `claw8_fixed_finger_tpu` | Bambu TPU for AMS | flat (as in the file), no supports |

TPU: standard Bambu TPU-for-AMS profile, normal infill. Check the slice preview: the wavy skin and the tip loop must
come out as exactly 2 lines (Arachne wall generator); if not, set the line width to 0.42.

Hardware:

- Fixed finger: 2 x M2.5 round head x 7 mm from the frame's underside, heads sunk in (5.4 x 2.7 mm counterbores),
  threading 4.5 mm into the TPU. The mounting face covers the heads.
- Moving finger: turns on the frame's PLA sleeve; the cap goes on the sleeve and 1 x M2.5 round head x 7 mm through
  the cap into the sleeve holds it down (the finger stays free to turn).
- Pincer servo: slides into the frame from the top, ears in their slot, the strap over it with 2 x M2 x 8 (as v5).
  Its cross arm goes into the back of the pinion, centre screw through the pinion.
- Mounting: 2 x M3 through the tab at the back.

Calibration: servo at 0 with the fingers closed, then put the pinion on. Gear ratio 12/15: the finger turns 0.8 x the
servo angle, so 45 degrees open needs about 56 degrees on the servo.

## Crab arm v6: fiddler-crab claw at the front corner (`arm_v6.py`, `claw_v5.py`, `build_arm_v6.py`) - use this one

![arm v6](arm6_views.png)

![pick up](pickup_views6.png)

Everything is now built around the real Petoi P1S servo, measured from Petoi's own CAD model of Bittle's head
(github.com/PetoiCamp/NonCodeFiles, `Bittle_HeadGroup.step`). `p1s_servo.step` and `p1s_arm.step` are those two parts
on their own (servo and the cross-shaped servo arm); `p1s.py` has the measurements. What the old model had wrong:

- the body is 19.7 mm tall (not 23.7), with the ears 3.5-5.0 mm below the top face, with open slots for M2 screws;
- the cable leaves the **shaft end** of the servo, 12.4-13.9 mm below the top face (flat, 4.6 x 1.5 mm), not the far end.

How the arm works now (between v4, claw along the front, and v5, claw folded onto the body):

- The elbow sits at the crab's front-right corner, in front of the dog's left front leg, its shaft turned 20 degrees
  from the crab's middle plane. Like a fiddler crab's big claw.
- Walking: the claw is held up in front of that corner, pointing forward and away from the body. The front of the
  crab (where the camera looks) stays free.
- Picking up: the crab stands tall, the arm swings 20 degrees toward the middle and the open claw comes down in front
  of the crab's middle. The body lowers until the jaws are around the butt, the claw closes, the crab stands up.
- Dropping: the claw goes up over the top and opens above the shell, just behind the eyes, then returns to the front.

The elbow turns 224 degrees (claw down in front to over the shell), so the elbow servo goes into **servo slot 3**:
Petoi's firmware lets slot 3 turn -120..120 degrees, slot 1 only -85..85. No firmware change.

| Servo | Slot | What it does |
|---|---|---|
| arm swing (Bittle's head servo) | 0 | turns the whole arm; 0 = walking position, 20 = toward the middle (pick, drop) |
| elbow | **3** | 0 = forearm 60 degrees up; +16 = claw held up in front (rest); -112 = down in front; +108 = over the shell |
| pincer | 2 | in the claw; finger = 0.8 x servo through the bevel gears |

Calibration (Crab Studio, Servo setup): servo 3 at 0 with the forearm 60 degrees up from level (pointing forward);
check that `m 3 108` brings the claw up over the shell and `m 3 -112` puts it down in front. If the claw turns the other way, flip
the sign of the elbow in Servo setup. Pincer: `m 2 20` must open (otherwise flip `PINCER_GEAR` in `link.js`).

| Part | Material | Print |
|---|---|---|
| `arm6_yoke` | PLA/PETG | tree supports; holds the arm swing servo and the elbow servo |
| `arm6_claw_frame` | PLA/PETG | flat on its inner face (as in the file), supports on build plate only |
| `arm6_finger_hub` | PLA/PETG | gear side down; 0.12-0.16 mm layers |
| `arm6_servo_pinion` | PLA/PETG | on its flat servo-arm face (as in the file); 0.12-0.16 mm layers |
| `arm6_servo_strap` | PLA/PETG | flat |
| `arm6_finger_tpu` (**print 2**) | Bambu TPU for AMS | flat, no supports |

Hardware:

- All three servos use Petoi's **cross-shaped servo arm** (the one in Bittle's neck) and its centre screw.
- Arm swing and elbow servo: 2 x M2 x 6 self-tapping each, through the slots in the ears (as Petoi does in Bittle's
  head). They slide into the yoke sideways, the cable stub through its own slot.
- Forearm on the elbow servo: the cross arm presses into the hub; 2 x M2 x 8 self-tapping screws beside the arm hold it
  (heads over the ends of the arm, as in Bittle's neck); then the centre screw into the servo.
- Pincer servo: slides into the claw from the top, ears in their slot; the strap over it with 2 x M2 x 8.
  Its cross arm goes into the back of the pinion, centre screw through the pinion.
- Finger hinge: **M3 x 20 countersunk** from the underside (head flush), washer and M3 nut (nyloc best: then
  M3 x 22-25). The finger turns on the PLA sleeve, so tighten the nut firmly.

Cables:

- Every servo cable leaves the shaft end of its servo through a slot that is open to the side the servo slides in from.
- Pincer servo: out of the claw at the moving finger's side, along the forearm to the hub. The elbow turns 224 degrees:
  lay the cable once loosely around the hub (about 10 cm of slack) before it goes to the yoke.
- Elbow servo and pincer cable: along the yoke arm with 2.5 mm zip ties through the two slots, to the body.
- Arm swing servo: straight down into the body. Leave slack at the neck: the arm swings 0 to 20 degrees.

Checked in the simulator: the claw clears eyes, shell, legs and body along the whole pick-up (at least 4 mm; 7 mm from
the eyes when it passes over them), the yoke stays 3 mm from the shell, and the arm stays at least 13 mm from the legs
during every gait and the dance. With physics the open jaws stop about 3 mm above the floor (`PICKUP_GRAB` in
`crab_lab.py`). The walking gaits were learned with the old arm; with the claw held at the front corner the crab is
balanced differently, so train them again (`train_crab.py`, claw fitted) when the arm is built.

Camera: the front middle stays free; a camera there, low (about body height, looking forward and down), sees the
butt and the claw coming down onto it.

## Crab arm v5: claw in the middle plane, folds onto the body (`arm_v5.py`, `build_arm_v5.py`) - previous version

![arm v5](arm5_views.png)

![pick up](pickup_views5.png)

Everything is now built around the real Petoi P1S servo, measured from Petoi's own CAD model of Bittle's head
(github.com/PetoiCamp/NonCodeFiles, `Bittle_HeadGroup.step`). `p1s_servo.step` and `p1s_arm.step` are those two parts
on their own (servo and the cross-shaped servo arm); `p1s.py` has the measurements. What the old model had wrong:

- the body is 19.7 mm tall (not 23.7), with the ears 3.5-5.0 mm below the top face, with open slots for M2 screws;
- the cable leaves the **shaft end** of the servo, 12.4-13.9 mm below the top face (flat, 4.6 x 1.5 mm), not the far end.

How the arm works now (all in the crab's middle plane):

1. Walking: the claw is folded back over the eyes, onto the shell (the weight sits over the body).
2. Picking up: the crab stands tall, swings the claw up over the top and down in front of its middle, lowers its
   body until the open jaws are around the butt, closes and stands up again.
3. Dropping: it folds the claw back over the top and opens it above the shell, just behind the eyes.

The elbow sits in front of the crab. The elbow turns 226 degrees (claw down in front to folded on the back), so the
elbow servo goes into **servo slot 3**: Petoi's firmware lets slot 3 turn -120..120 degrees, slot 1 only -85..85.
No firmware change. Servo 0 (the arm swing) stays in Bittle's neck; with it the claw can aim about 20 degrees to
either side.

| Servo | Slot | What it does |
|---|---|---|
| arm swing (Bittle's head servo) | 0 | turns the whole arm; 0 = claw straight in front of the middle |
| elbow | **3** | 0 = forearm pointing up; +114 = folded on the back (rest); -112 = claw down in front |
| pincer | 2 | in the claw; finger = 0.8 x servo through the bevel gears |

Calibration (Crab Studio, Servo setup): servo 3 at 0 with the forearm pointing up (slightly forward); check that `m 3 114`
folds the claw back over the eyes and `m 3 -112` puts it down in front. If the claw turns the other way, flip
the sign of the elbow in Servo setup. Pincer: `m 2 20` must open (otherwise flip `PINCER_GEAR` in `link.js`).

| Part | Material | Print |
|---|---|---|
| `arm5_yoke` | PLA/PETG | tree supports; holds the arm swing servo and the elbow servo |
| `arm5_claw_frame` | PLA/PETG | flat on its inner face (as in the file), supports on build plate only |
| `arm5_finger_hub` | PLA/PETG | gear side down; 0.12-0.16 mm layers |
| `arm5_servo_pinion` | PLA/PETG | on its flat servo-arm face (as in the file); 0.12-0.16 mm layers |
| `arm5_servo_strap` | PLA/PETG | flat |
| `arm5_finger_tpu` (**print 2**) | Bambu TPU for AMS | flat, no supports |

Hardware:

- All three servos use Petoi's **cross-shaped servo arm** (the one in Bittle's neck) and its centre screw.
- Arm swing and elbow servo: 2 x M2 x 6 self-tapping each, through the slots in the ears (as Petoi does in Bittle's
  head). They slide into the yoke sideways, the cable stub through its own slot.
- Forearm on the elbow servo: the cross arm presses into the hub; 2 x M2 x 8 self-tapping screws beside the arm hold it
  (heads over the ends of the arm, as in Bittle's neck); then the centre screw into the servo.
- Pincer servo: slides into the claw from the top, ears in their slot; the strap over it with 2 x M2 x 8.
  Its cross arm goes into the back of the pinion, centre screw through the pinion.
- Finger hinge: **M3 x 20 countersunk** from the underside (head flush), washer and M3 nut (nyloc best: then
  M3 x 22-25). The finger turns on the PLA sleeve, so tighten the nut firmly.

Cables:

- Every servo cable leaves the shaft end of its servo through a slot that is open to the side the servo slides in from.
- Pincer servo: out of the claw at the moving finger's side, along the forearm to the hub. The elbow turns 226 degrees:
  lay the cable once loosely around the hub (about 10 cm of slack) before it goes to the yoke.
- Elbow servo and pincer cable: along the yoke arm with 2.5 mm zip ties through the two slots, to the body.
- Arm swing servo: straight down into the body. Leave slack at the neck: the arm swings about 20 degrees each way.

Checked in the simulator: the claw clears eyes, shell and legs along the whole pick-up (at least 10 mm from the legs,
12 mm from the eyes), the yoke stays 3 mm from the shell, and the arm stays at least 20 mm from the legs during every
gait and the dance. With physics the open jaws stop about 3 mm above the floor (`PICKUP_GRAB` in `crab_lab.py`).
The walking gaits were learned with the claw lying in front; with the claw folded on the back the crab is balanced
differently, so train them again (`train_crab.py`, claw fitted) when the arm is built.

Camera: a camera low at the front (under the elbow, about at body height, looking forward and down) sees the claw
come down onto the butt; higher up the claw blocks its view while it grabs.

## Claw v4: compact, bevel gears (`claw_v4.py`, `build_claw_v4.py`)

![claw v4](claw4_views.png)

The pincer servo lies flat inside the forearm, its 12 mm side across the claw, so it is no thicker than the fingers.
Its shaft points at the finger pivot and turns the moving finger through a pair of bevel gears. The claw is about
19 mm thick (v3: 31 mm, v2: 48 mm). The servo stays visible.

- Bevel gears, module 1: servo pinion 12 teeth, finger gear 15 teeth (part of the finger hub). Finger = 0.8 x servo:
  finger 0 (closed) ... -50 (open, about 36 mm between the tips) = servo 2: 0 ... 62. Crab Studio converts it.
- Direction check (once, claw in your hand, in Crab Studio's developer console): `m 2 20` must OPEN the claw. If it
  closes, flip the sign of `PINCER_GEAR` in `crab/app/web/bittle-link/link.js` (-1.25 -> 1.25).

| Part | Material | Print |
|---|---|---|
| `claw4_frame` | PLA/PETG | on its flat inner face (as in the file); supports on build plate only (servo pocket) |
| `claw4_finger_hub` | PLA/PETG | gear side down (as in the file); 0.12-0.16 mm layers for clean teeth |
| `claw4_servo_pinion` | PLA/PETG | standing on its flat servo-arm face (as in the file); 0.12-0.16 mm layers |
| `claw4_servo_strap` | PLA/PETG | flat |
| `claw4_finger_tpu` (**print 2**) | Bambu TPU for AMS | flat, no supports (same finger as v2/v3) |
| `neck_yoke` (new version) | PLA/PETG | as before, tree supports |

### Hinge: M3 countersunk bolt

The finger does not turn on the bolt but on a PLA sleeve that is part of the frame. The bolt only holds everything
together, so the finger turns freely however tight you make it.

- 1 x **M3 x 20 countersunk** bolt, 1 x M3 washer, 1 x M3 nut (a nyloc nut is best; with a nyloc an M3 x 22-25 bolt).
- Bolt from the underside (the inner side, toward the robot): the head sinks flush into the countersink.
- It goes up through the sleeve; the finger hub slides over the sleeve. Washer and nut on top: tighten firmly.
  The washer presses on the sleeve, which sticks out 0.2 mm above the hub.

### Servos: screwed in, cables out

- **Pincer servo** (in the claw): drop it into the forearm from the outer side, shaft toward the fingers, ears in their
  slot. The **strap** goes across it: 2 x M2 x 8 self-tapping screws into the bosses beside the servo.
  The cable leaves through the slot at the servo's far bottom corner (the slot fits a cable out of the end face or
  out of the bottom face). Fix it to the **zip-tie tab** next to it with a 2.5 mm zip tie.
- **Elbow servo and arm swing servo** (in the neck yoke): each has 2 holes for M2 x 6 self-tapping screws through
  its ears, into the shelf the ears rest on. Put them in from the output side, before the servo arm goes on. The
  holes sit 2 mm past the ends of the servo body; if your servo's ear holes are somewhere else, drill 1.7 mm. The two
  pinch-screw holes in the side wall stay as an extra.
- **Cables**: leave a loose loop of about 6 cm between the claw's zip-tie tab and the yoke (the elbow turns from -85
  to +75 degrees). Then along the yoke arm with 2.5 mm zip ties through the two slots in the arm, to the body. Leave
  some slack at the neck too: the arm swings 0 to 50 degrees.

Assembly:
1. Pincer servo into the forearm, strap on, cable to the tab.
2. Put servo 2 at 0. Press the servo arm into the back of the pinion and screw it on.
3. Countersunk bolt in from below. Finger hub over the sleeve: the moving finger closed against the fixed one, the
   bevel teeth meshing with the pinion. Washer, nut.
4. Stretch the TPU fingers over the tongues. At 0 the tips just touch. Then do the direction check above.

Checked: the gears mesh without touching through the whole opening, and nothing collides open or closed.

### Picking up trash (kpickup)

![pick up](pickup_views.png)

The butt is picked up straight in front of the crab, where the camera looks: about 7 cm in front of the front legs,
in the middle. The crab stands tall (legs stretched) and puts the open claw down in front of it, with the tips a few
cm above the floor. Then it lowers its body, the front legs most, until the jaws are around the butt. It closes,
stands tall again and drops the butt on its shell.

Checked along the whole movement: the claw stays at least 2 cm from legs and body. In the simulator with physics the
jaws stop about 3 mm above the floor. The elbow stays inside Petoi's limit (-85 to 85). Should the jaws touch or miss
on the real robot: in `crab/app/crab_lab.py`, change the first number of `PICKUP_GRAB` by a few mm (it is in metres:
.063 = 6.3 cm).

## Claw v3: slim, geared (`claw_v3.py`, `build_claw_v3.py`)

![claw v3](claw3_views.png)

Same soft TPU Fin Ray fingers as v2, but no bulky hand: an open PLA frame with the pincer servo standing next to the
finger hub, visible, driving the moving finger through two spur gears in a thin layer on the claw's inner side.
The claw is 31 mm thick instead of 48, and the frame is 11 cm3 of plastic instead of 45.

- Gears: module 1, servo gear 16 teeth, finger gear 20 teeth (on the finger hub). Finger = -0.8 x servo:
  finger 0 (closed) ... -50 (open, about 36 mm between the tips) = servo 2: 0 ... +62. Crab Studio does the
  conversion (its claw model moves the finger; the robot gets the servo angle).
- The gears sit 0.8-3.4 mm from the elbow servo's top face, outside the elbow cradle at every arm angle.

| Part | Material | Print |
|---|---|---|
| `claw3_frame` | PLA/PETG | on its flat inner face (as in the file); supports on build plate only |
| `claw3_finger_hub` | PLA/PETG | gear side down (as in the file); no supports |
| `claw3_servo_gear` | PLA/PETG | flat; 0.2 mm layers or finer for clean teeth |
| `claw3_finger_tpu` (**print 2**) | Bambu TPU for AMS | flat, no supports (same finger as v2) |

Hardware: the pincer servo with its one-sided servo arm and screw; 1 x M3 x 20 screw (finger pivot, head sunk in the
hub's gear, threads into the bridge); 2 x M2 x 6 (pinch the servo); optional 2 x M2 x 16 across the finger roots.

Assembly:
1. Drop the servo into the cradle from the outer side, output down (it pokes through to the gear layer). Two pinch
   screws through the lower wall.
2. Put servo 2 at 0. Press the servo arm into the servo gear (a tooth points at the finger pivot) and screw it on.
3. Finger hub: slide it in with the moving finger closed against the fixed one, gear meshing; M3 screw from the gear
   side through the hub into the bridge. It must turn freely: do not overtighten.
4. Stretch the TPU fingers over the tongues. At 0 the tips just touch.

Checked in the simulator: the whole pick-up-trash movement keeps the claw at least 17 mm from legs and body, the tips
reach the floor (3 mm), the gears mesh through the whole opening, nothing collides open or closed.

## Claw v2: soft Fin Ray fingers for cigarette butts (`claw_v2.py`, `build_claw_v2.py`)

![claw v2](claw2_views.png)

Replaces `forearm_claw` and `pincer`. The pincer now has its own Petoi servo (3 servos: arm swing 0, elbow 1, pincer 2),
inside a rounded crab-claw hand. The two fingers are **TPU** and not solid: two thin walls joined by slanted ribs (the
Fin Ray effect). Pushed by a butt, a finger bends *around* it instead of pushing it away, so it grips a butt lying
across, along or diagonal to the claw. Ridges on the contact faces, thin tips that slide under a butt on the floor.
Servo 2: 0 closed (tips touch), -50 open (about 36 mm between the tips).

| Part | Material | Print |
|---|---|---|
| `claw2_hand` | PLA/PETG | on the flat inner face (as in the file); supports **on build plate only** (servo pocket and mouth) |
| `claw2_finger_hub` | PLA/PETG | as in the file, no supports |
| `claw2_finger_tpu` (**print 2**) | Bambu TPU for AMS | flat as in the file, no supports; 2 walls, 0 % infill is fine (the walls *are* the finger) |

The two fingers are mirror images, which is the same part turned over. TPU settings: slow (about 3 mm3/s), no
retraction tricks needed for these simple walls. 0.4 mm nozzle (walls 0.9 mm, ribs 0.8 mm).

Hardware: 1 more Petoi servo (pincer) with its one-sided servo arm and screw; 2 x M2 x 6 self-tapping (pinch the pincer
servo, from the outside of the hand); optional 2 x M2 x 16 across the finger roots (the fingers already snap on).

Assembly:
1. Push the pincer servo into the hand from the flat inner side, output first (it faces the fingers); cable out the
   back of the hand. Two pinch screws through the lower wall.
2. Centre servo 2 (angle 0). Press its servo arm into the hub's pocket with the hub's tongue pointing to the fixed
   finger, screw from below (the head sinks into the hub).
3. Stretch a TPU finger over each tongue (dovetail: it snaps on). Check: at 0 the tips just touch.
4. The hand bolts to the elbow servo arm like the old forearm (same pocket and M2 x 8 screw).

Checked in the simulator: the whole pick-up-trash movement keeps the claw at least 20 mm from legs and body, 36 mm
from the eyes, and the tips reach the floor. Crab Studio's claw model (`bittle_claw.urdf`) uses these parts.
Everything is parametric at the top of `claw_v2.py` (finger length, rib count, wall thickness, opening).

## Changing the design

Everything is parametric:

```
pip install cadquery shapely trimesh
python build.py
```

`crab_parts.py` has the dimensions (servo, servo arm, screw holes, positions on the robot, claw shape, shell size);
`build.py` writes `print/` and updates the simulator model and its meshes in `Bittle_Studio-master/robot-models/bittle/`
(the original dog model is kept as `bittle_dog.urdf`).
