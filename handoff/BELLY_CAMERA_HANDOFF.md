# Belly camera: handoff for recognising and grabbing cigarette butts (28 Dec 2026)

Start here if you work on the camera **under the belly** of the crab. It has to find a cigarette butt in the sand, see how
it lies, and choose the right grab. This file says what the crab can do today, what is not built yet, and what to do next.

The camera **above the sand** (position, heading, walking straight) is a different job:
[CAMERA_FEEDBACK_HANDOFF.md](CAMERA_FEEDBACK_HANDOFF.md). You need its sections 1, 2, 3 and 5 too: installing Crab Studio
with Milan's settings, directions, walking and turning, and sending commands.
Installing for the first time: [STUDIO_SETUP.md](STUDIO_SETUP.md).

How sure each fact is: **[robot]** seen on the real crab, **[code]** read in the firmware, **[sim]** calculated in the
simulator model, not measured on the robot.

## 1. In short

| | Status |
|---|---|
| Grab, lean left, lean right, squat inside the grab | **Exists** in the firmware and in Crab Studio |
| Walk left / right, tank turn left / right | **Exists** |
| Holder for the camera and Seeed board | **Designed, not printed** (section 6) |
| Camera images to the PC | **To build.** No code in this repo |
| Recognising butts, their position and their direction | **To build.** No code in this repo |
| Choosing the grab from what the camera sees | **To build** |
| Squatting or standing up as a separate step | **To build** in the firmware (section 5) |

## 2. Directions

- Crab **front** = the side with the eyes, the arm and the camera view = the dog's left side.
- Crab **right** = the dog's head end. Crab **left** = the dog's tail end.
- The crab walks only left and right. **It cannot walk forward or backward**, so it cannot simply step closer to a butt.

## 3. Commands that exist

Text commands to the robot. Send them while the crab **stands still**: an arm command does not stop a walk **[code]**.
All of these are in `Firmware/.../OpenCatEsp32/src/crabArm.h`.

### Lean

| Command | What happens |
|---|---|
| `yl` | Body shifts 20 mm to the crab's **left** and stays there. Feet stay where they are. Takes 1.5 s |
| `yr` | The same to the crab's **right** |
| `yl 10`, `yr 35` | Another distance, 5 to 35 mm |
| `ym` | Back to the middle. **Always send this before walking or turning** |

The camera is fixed to the body, so it moves with the lean.

Use `ygl` / `ygr` to grab with a lean, not `yl` followed by a grab: from a held lean the legs stay leaned after the grab and
`ym` no longer works. If that happens, send `kbalance` **[code]**.

### Grab

| Command | What happens | Time |
|---|---|---|
| `yg` | Grab in the middle | 9.5 s |
| `ygl`, `ygl 15` | Lean left 20 mm (or 5 to 35), grab, back to the middle | 10.9 s |
| `ygr`, `ygr 15` | Lean right, grab, back to the middle | 10.6 s |
| `ygf` | Reach further out: the body tips toward the claw, about 11 mm further **[sim]** | 9.5 s |
| `ygb` | Closer in, about 5 mm **[sim]** | 9.5 s |
| `yglf`, `yglb`, `ygrf`, `ygrb` | The same with a lean | |

Every grab is one fixed sequence: claw turns down and opens, shoulder drops to 5, (lean), the crab **squats**, the claw
closes, the crab **stands up**, (back to the middle), the arm lifts, turns over and **drops the butt**, back to rest.
You cannot pause it halfway. `yx` stops it, and the legs then stay as they are until the next stance or walk.

- In `yg` and `ygl` the claw comes down tilted (elbow -70 and -60) and sweeps to straight down (-95) while it closes, to
  pull the butt in. `ygr` comes straight down.
- Squat depth: 30 mm, plus 3 mm per 20 mm of lean.

### Tuning and single joints

| Command | What it does |
|---|---|
| `yq 30` | Squat depth for the next grabs, 5 to 50. **It does not make the crab squat now** |
| `yql 3` | Extra squat per 20 mm of lean, 0 to 15 |
| `yj 70`, `yk 60` | Claw tilt while coming down, for `yg` and for `ygl` (30 to 110) |
| `ytf 40 0 20`, `ytb 25 0` | Settings of `ygf` (squat claw side, squat far side, shoulder) and `ygb` (squat, shoulder) |
| `ys 8`, `ye -95`, `yc 80` | One joint: shoulder (-90 to 80, + is up), elbow (-120 to 120, -95 is straight down), claw (-10 to 100, 0 is closed) |
| `ya 5 -95 80` | All three together |
| `yz`, `yx`, `y` | Arm to rest, stop, print the angles |
| `yn 3 1000` | Keeps the shoulder servo awake (see section 7) |

Tuning is forgotten when the robot restarts. The defaults are at the top of `crabArm.h`.

### Sending them

In Crab Studio: Robot control > Move > Claw arm has the buttons. From your own script in the open Studio page:

```js
const link = window.bittleHardware.link;
link.addEventListener('rx', e => console.log(e.detail.text));   // what the robot answers
await link.sendCommand('ygl 15');                               // at most 19 characters over Bluetooth
```

`sendCommand` returns when the command is **sent**, not when the grab is done. The robot prints `arm grab ...` at the start
and `arm shoulder ... elbow ... claw ...` at the end of a grab, and `arm lean 20 mm` at the end of a lean. Text can arrive in
pieces, so collect it per line, and use a time limit as well. In Studio's test mode the robot does not answer.

To try a command without the robot, use the Studio console or `POST /api/skill` with `{"command": "ygl"}`. That moves only
the simulated crab.

## 4. Where the claw lands, and which way it closes

**The claw closes in the left-right direction.** The fixed finger is on the crab's left, the moving finger on the right.
It opens about 40 mm. So:

- A butt that **points away from the crab** (front to back) is gripped across its thin side. This is the good case.
- A butt that lies **left to right** would be gripped from end to end. This is the hard case.
- The claw has no wrist, so it cannot rotate. Only the crab can.

Where the open claw is just before it closes **[sim]**. Measured from the middle of the body when it stands normally, right is plus:

| Command | Open claw covers, left-right | Closes at about |
|---|---|---|
| `ygl 35` | -61 to -23 mm | -38 mm |
| `ygl` (20) | -47 to -9 mm | -23 mm |
| `ygl 10` | -37 to +1 mm | -14 mm |
| `yg` | -21 to +19 mm | -4 mm |
| `ygr` (20) | +14 to +52 mm | +17 mm |
| `ygr 35` | +29 to +68 mm | +32 mm |

The distance in front is nearly the same every time: about **94 mm in front of the middle of the body**, 36 mm in front of
the front feet. A butt nearer or further than that is only reachable with `ygb` / `ygf`, or after moving the crab.

The designed camera position looks at almost the same spot: tilted 35 degrees to the front, its centre line meets the sand
about 89 mm in front of the body while the crab stands, and about 68 mm when it squats 30 mm **[sim]**. So the picture
shifts when the crab squats: measure position in the normal stance.

Do not use heights from the simulator. There the claw stops about 30 mm above the feet, while the real crab does pick up at
this squat depth.

### Results on the robot

| Grab | Result |
|---|---|
| `yg` | Milan tuned it on the robot on 21 Dec: squat 30, straight down is -95 |
| `ygr` | Works |
| `ygl` | The butt was hard to bring in. The sweep was added for that. No result noted for the present -60 |
| `ygf`, `ygb` | The first version did not really work. The present version has no test result |
| Flat squat of 50 mm | The battery touched the sand. Stay near 30 to 33 |

## 5. What to build next

### Step 1: camera and images
Fit the camera and get images to the PC over **Wi-Fi**. The pins of the Seeed board are only for power. This was Milan's choice.

### Step 2: link the picture to the claw
On the real crab, not from the table above:
1. Stand still on flat sand (`kbalance`, `ym`). Take a picture.
2. Send `yg` on empty sand. The claw leaves a mark. Take a picture: that pixel is "grab in the middle".
3. Smooth the sand and repeat for `ygl` and `ygr` with 10, 20 and 35.
4. Now you can translate a pixel into a command.

### Step 3: recognise the butt
For each butt: is it one, where is its middle, and in which **direction** does it lie. Direction is as important as position here.
Take training pictures with the real camera, at the real height, on the real sand, with shadows of the legs and claw.

### Step 4: choose the grab
A first version with only commands that exist:

| Camera sees | Do |
|---|---|
| Butt points away from the crab, in the middle | `yg` |
| The same, more to the left / right | `ygl <mm>` / `ygr <mm>` |
| Outside the reach of the leans | walk left or right a little, stop, look again |
| A bit too far / too close | `ygf` / `ygb`, test these first |
| Butt lies left to right | tank turn, stop, look again. See the warning below |

After every grab, take a new picture to check that the butt is gone. Try again at most two or three times.

**Warning about turning:** the butt is about 94 mm from the middle of the crab. A turn of 45 degrees moves it roughly
70 mm sideways in the picture, so it can leave the picture or the reach. Turn in small steps, and expect to walk sideways after.

### Step 5: stand up and squat down as separate steps (firmware)
Milan expects that some directions of the butt need **another sequence**, where the crab first stands up and then squats
down. **This does not exist yet.** Today the squat is only a part of the grab.

Still to decide with Milan: for which directions, in which order, and what the claw does in between.

A proposal for the building blocks (the names `yd` and `yu` are free, nothing is built):

| New command | Does |
|---|---|
| `yd [mm]` | Squat and **hold**, feet stay in place |
| `yu [mm]` | Stand higher than normal and hold. By calculation there is only about 10 mm of room before the legs are straight |
| `ym` | Back to the normal height and the middle |

With these and `ya`, `yl`, `yr`, the PC can put together its own sequences. Once one works, it can become a fixed grab in the
firmware, such as a second table next to `ARM_SEQ`.

For whoever builds it, in `crabArm.h`:
- `legSquatAngles()` already calculates the legs for any height and lean. `ARM_LEAN` is the example of a move that holds.
- `yl` / `yr` / `ym` now set the squat to 0, and a grab starts by setting squat and lean to 0. Both must learn about a held
  squat, otherwise the crab jumps or squats twice.
- A grab that starts from a held `yl` / `yr` leaves the legs leaned (section 3). A held squat would have the same problem.
- `Simulator/app/crab_arm.py` reads the numbers and the `ARM_SEQ` table from `crabArm.h` by itself, but the commands are
  written out there again. Add a new command in both, and a button in `Simulator/app/web/bittle-link/console.js`.
- Try it in Crab Studio first, then on the robot with a hand near it.

## 6. The camera holder

Files: `hardware/Crab parts/belly cam/`. The picture `fusion/camera_spacer_v4.png` shows version 4, the base of the present design.

- **Present design: `camera_spacer_v7_print.stl`** (28 Dec). It is version 4 with another camera clip and bigger snaps for the Seeed board. One print that replaces the battery spacer and holds the camera at the
  front and the Seeed board (XIAO ESP32S3 Sense) at the crab's back, so the battery slides out without touching the wiring.
  The file is already in print direction. **No fit on the crab noted yet.** In the model the top of the
  camera arm touches the side bar of the frame, so look at that spot before pushing it on.
- **Measure before printing.** These sizes were estimated from photos: camera base 8.2 x 8.2 x 2.6 mm, round part 7 mm,
  battery width 39.4 mm. The flat ribbon must be 68 mm long, or 64 mm with the Seeed board turned round. The numbers are at
  the top of `camera_spacer_v4.py`, a Fusion script.
- The earlier holder `Bittle_belly_cam_holder_v6_1.STL` runs 3.9 mm into the battery with the spacer that is on the crab now.
- `context/` and versions v1 to v6 are older steps. Do not print those.
- During a normal grab the belly comes low, so check that camera and board stay out of the sand.

## 7. Watch out for

- **Shoulder servo:** it lets go after a few seconds of holding. `yn 3 1000` prevents that **[robot]**. It is the default in this
  firmware, but the crab may still have an older upload: then send it after every restart.
- **Zeros:** use Milan's settings (section 1 of the other handoff). Do not reset the joint calibration on the robot and do not
  press "Knee zero into robot".
- **Battery:** below about 7.2 V the servos get weak.
- **One Bluetooth connection at a time.** The link lives in the Crab Studio page. Keep that tab visible, because it stops the
  robot when it is hidden.
- `kpickup` is an old pick-up move from before this arm. Use the `y` commands.
- **Being changed now:** the outside shape of the arm (`hardware/Crab parts/ARM/blender_v4/frame/`) and the counterweight claw
  (`hardware/Crab parts/COUNTERWEIGHT/`). Do not print from those folders without asking Milan. The newest arm frame, version 3, is a draft that Milan has not reviewed. Joints and servos stay the
  same, but a thicker arm or claw can cover more of the camera picture.
