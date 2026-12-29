// =====================================================================================
// CRAB_ARM: the claw arm on the Bittle X board itself (no Arduino Uno). Switched on by
// #define CRAB_ARM in OpenCatEsp32.ino. Port of elektronica/crab_arm_test/crab_arm_test.ino.
//
// Where the cables go (BiBoard V1 seen from above, old dog head / Grove plugs at the top, USB-C bottom right):
//   SHOULDER (joint 0, Bittle's old head servo) = BACK row of the back block beside USB-C (GPIO 14)
//   ELBOW    (joint 1)                          = FRONT row of the front block on the USB-C side (GPIO 5)
//   CLAW     (joint 2)                          = FRONT row of the front block on the ESP32 side (GPIO 18, where the head was)
//   The pins are set in PWM_pin[] in OpenCat.h. Dark (brown/black) wire = GND, the same way round as the
//   leg plug next to it.
//   Picture: hardware/Crab parts/ARM/arm_wiring_biboard.png
//
// Commands (Serial Monitor 115200 with newline, or the Bluetooth console), token 'y':
//   yg          grab and drop: claw down, shoulder to 5, the crab squats 30 mm (33 when leaning) to grab, stands up, lifts, drops (send it standing still)
//   ygl / ygr   the same grab, but the crab first leans 20 mm to its LEFT / RIGHT (feet stay put), so the claw comes
//               down beside the middle. ygl 15 / ygr 30: lean that many mm (5-35).
//               yg and ygl (not ygr): the claw comes down tilted (elbow -70 for yg, -60 for ygl) and turns to straight
//               down (-95) while it closes, so both fingers sweep the butt in. yj 70 / yk 60 set those angles live
//               (30-110, until restart).
//   Straight down = elbow -95 (ARM_ELBOW_DOWN), not -90 (Milan 21 Dec).
//   ygf / ygb   grab further out / closer in (21 Dec 11:5x, from a Crab Studio search over leg squats, body tilt and
//               shoulder): tilting the body barely moves the claw; what works is the shoulder angle, with the squat
//               changed so the claw still lands at sand height. Body stays level.
//               ygf: shoulder 20 during the grab, the CLAW-SIDE legs squat 40 mm, the far legs stay as they stand, so the
//               body tips ~20 deg toward the claw -> ~11 mm further out, belly as high as a 40 mm flat squat (Milan
//               21 Dec 11:52: the flat 50 mm squat put the battery in the sand).
//               ygb: squat 25 mm, shoulder 0 during the grab -> ~5 mm closer in (closer needs the shoulder lower).
//               Combine with left / right: yglf, yglb, ygrf, ygrb (a number then sets the lean).
//               ytf 40 0 20: claw-side squat (5-60), far-side squat (-20..60, - = stand taller), shoulder (-10..40)
//               for ygf; ytb 25 0: squat and shoulder for ygb. Live, until restart.
//   yl / yr     lean 20 mm to the crab's left / right and stay there (yl 15: 15 mm); ym back to the middle.
//               While leaning the arm owns the legs: send ym (or yx) before walking.
//               Crab's LEFT = the dog's tail end (where the claw points at rest), RIGHT = the dog's head end.
//   yq 30       squat depth in mm (5-50, default 30). Leaning squats deeper: +3 mm per 20 mm of lean (ygl: 33);
//               yql 4 changes that extra (0-15). Both until restart.
//   yz          back to rest: shoulder 8 up, elbow 0, claw 0 (the Uno's 3 taps)
//   ys 20       shoulder to +20     ye -45  elbow to -45     yc 30  claw to +30
//   ya 0 -90 80 shoulder, elbow and claw together
//   yx          stop where it is     y       print the angles
// Angles as on the Uno: degrees from the servo centre (1500 us), + = arm up (counterclockwise),
// + = claw tips up, + = claw opens. Flip an ARM_DIR sign if a servo turns the wrong way.
// The arm moves without blocking, so the crab can keep walking while the arm moves.
// The arm owns joints 0-2: postures, gaits, the gyro and 'm'/'i' joint commands no longer move
// them (the old kpickup / kdance claw moves are ignored).
// =====================================================================================

#define T_CRAB_ARM 'y'

enum { ARM_SHOULDER = 0, ARM_ELBOW = 1, ARM_CLAW = 2 };  // = joint index on the board
const int8_t ARM_DIR[3] = { 1, 1, 1 };                     // +1 or -1 per servo (21 Dec, tested on the robot: + = shoulder up)
const float ARM_MIN[3] = { -90, -120, -10 };               // shoulder, elbow, claw (deg)
const float ARM_MAX[3] = { 80, 120, 100 };                 // shoulder lifts to +80 at most (arm V3)
const float ARM_SPEED_DPS = 60;                            // single moves, deg/s (slow + smooth)
const float CLAW_SPEED_DPS = 90;

// Grab and drop as one smooth motion: a monotone cubic spline through these keyframes, as on the
// Uno. ms = time from the previous keyframe. The first row is replaced by where the arm is now.
// The arm itself does not go down to grab (Milan 21 Dec): the shoulder stays up and the whole crab squats
// ARM_SQUAT_MM lower on its legs (feet stay where they are), then stands up again with the butt.
// squat: 0 = standing as before the grab, 1 = squatted ARM_SQUAT_MM lower.
// leaning sideways lifts the claw a little: squat deeper by ARM_LEAN_EXTRA_MM per 20 mm of lean, on top of ARM_SQUAT_MM
// (Milan 21 Dec 11:25: 30 in the middle, 33 at a 20 mm lean). yql 4 sets it live.
float ARM_LEAN_EXTRA_MM = 3;
float ARM_SQUAT_MM = 30;  // Milan 21 Dec 11:25: 30 for the middle grab. Change live with yq <mm> (5-50), lost on restart
// lean (Milan 21 Dec): the body shifts sideways over its feet, 0 = middle, 1 = armLeanMM (+ = crab's left).
float ARM_LEAN_MM = 20;   // default lean for ygl / ygr / yl / yr without a number
// reach (21 Dec 11:5x, replaces the body tilt, which did not work on the robot): in Crab Studio (~500 poses of
// claw-side squat, far-side squat and shoulder) the claw reaches out mainly with the arm shoulder. Raising the shoulder
// lifts the claw, so the crab squats deeper to bring it back to sand height. Squat 50 + shoulder 20: ~12 mm further
// out, body level, belly ~33 mm above the feet. Squat 60 + shoulder 25: ~14 mm, but the knees fold ~139 deg.
// Tilting the body 30 deg adds only a few mm and nearly tips it over. Closer in only works with the shoulder lower:
// squat 25 + shoulder 0 is ~5 mm closer.
#define ARM_GRAB_SHOULDER 5   // shoulder during the normal grab (Milan 21 Dec)
// ygf (21 Dec 11:5x, Studio): claw-side 40 / far-side 0 / shoulder 20 = ~11 mm out, belly ~44 mm above the feet
// (normal yg ~54, flat 50 mm squat ~33 = battery in the sand). 40 / -20 / 25 = ~15 mm out but tips ~29 deg, far
// legs stand 20 mm taller. 30 / -20 / 15 = ~8 mm out, belly as high as yg.
float ARM_FAR_SQUAT_MM = 40, ARM_FAR_FARSIDE_MM = 0, ARM_FAR_SHOULDER = 20;   // ygf; ytf <claw mm> <far mm> <deg>
float ARM_NEAR_SQUAT_MM = 25, ARM_NEAR_SHOULDER = 0;  // ygb; ytb <mm> <deg> sets them live
// yg and ygl, not ygr (Milan 21 Dec 11:04 / 11:15): the claw comes down with the elbow at ARM_LEFT_ELBOW instead of straight down, and while the
// claw closes the elbow turns to ARM_ELBOW_DOWN (straight down), so the fixed finger sweeps the butt in too. yk 50 sets it live (-50).
float ARM_LEFT_ELBOW = -60;  // ygl (Milan 21 Dec 11:19: -50 was too much); yk <deg> sets it live
float ARM_MID_ELBOW = -70;   // yg in the middle (Milan 21 Dec 11:19); yj <deg> sets it live. ygr goes straight down
// elbow angle with the claw pointing straight down (Milan 21 Dec 11:15: -95; -90 was not quite down)
#define ARM_ELBOW_DOWN -95
const unsigned int ARM_LEFT_GRAB_MS = 700;  // ygl: the grab row (claw closes + elbow to straight down) takes this long
struct ArmKey {
  float a[5];     // shoulder, elbow, claw, squat 0..1, lean 0..1
  unsigned int ms;
  bool leanOnly;  // row only used when the grab leans (ygl / ygr); yg skips it
  uint8_t left;   // ygl: 1 = elbow at ARM_LEFT_ELBOW instead of straight down, 2 = the grab row (ARM_LEFT_GRAB_MS)
};
const ArmKey ARM_SEQ[] = {
  { { 8, 0, 0, 0, 0 }, 0, false, 0 },        // start (= current pose)
  { { 8, ARM_ELBOW_DOWN, 80, 0, 0 }, 900, false, 1 },   // elbow turns the claw down + claw opens, arm stays up
  { { ARM_GRAB_SHOULDER, ARM_ELBOW_DOWN, 80, 0, 0 }, 500, false, 1 },   // shoulder drops to 5 (absolute angle, never lower in the grab) (Milan 21 Dec), then the squat
  { { ARM_GRAB_SHOULDER, ARM_ELBOW_DOWN, 80, 0, 1 }, 700, true, 1 },    // ygl / ygr: the crab leans to the side
  { { ARM_GRAB_SHOULDER, ARM_ELBOW_DOWN, 80, 1, 1 }, 700, false, 1 },   // crab squats ARM_SQUAT_MM: the claw goes down onto the butt
  { { ARM_GRAB_SHOULDER, ARM_ELBOW_DOWN, 0, 1, 1 }, 450, false, 2 },    // grab (ygl: the elbow turns to straight down while the claw closes)
  { { ARM_GRAB_SHOULDER, ARM_ELBOW_DOWN, 0, 1, 1 }, 250, false, 0 },    // short hold so the grip settles
  { { ARM_GRAB_SHOULDER, ARM_ELBOW_DOWN, 0, 0, 1 }, 700, false, 0 },    // crab stands up again with the butt
  { { ARM_GRAB_SHOULDER, ARM_ELBOW_DOWN, 0, 0, 0 }, 700, true, 0 },     // ygl / ygr: back to the middle
  { { 40, -50, 0, 0, 0 }, 700, false, 0 },   // start lifting, claw begins to swing
  { { 80, 90, 0, 0, 0 }, 1100, false, 0 },   // up high (+80 max), claw turned over
  { { 80, 90, 0, 0, 0 }, 500, false, 0 },    // hold still
  { { 80, 90, 80, 0, 0 }, 900, false, 0 },   // open slowly: drop the butt
  { { 80, 90, 80, 0, 0 }, 1000, false, 0 },  // hold open 1 s
  { { 8, 0, 0, 0, 0 }, 1500, false, 0 },     // back to rest (shoulder 8 up, = ARM_START), claw closes on the way
};
const int ARM_NKEY = sizeof(ARM_SEQ) / sizeof(ARM_SEQ[0]);

// Power-on pose: shoulder 8 deg up (+ = up, the direction that lifts the arm above the crab), elbow and claw 0.
// The first posture at boot (rest, then up) sends the arm here.
const float ARM_START[3] = { 8, 0, 0 };  // Milan 21 Dec 10:52: rest 8 (tested with ys 8)
float armAng[3] = { ARM_START[0], ARM_START[1], ARM_START[2] };  // current arm angles (deg, Uno convention)

// ---- squat: the legs (joints 8-15) are taken over by the grab sequence while it runs ----
// Leg geometry as in Crab Studio (crab_lab.py): thigh L1, lower leg with the v3 sand feet L2 (mm), knee angle 0 =
// lower leg in line with the thigh, knee servos mounted flipped (robot knee = -model knee). Legs 8 9 10 11 = LF RF RB LB.
const float LEG_L1 = 49.2, LEG_L2 = 61.5;
bool armLegsQ = false;            // true while the grab sequence or a lean drives the legs
float legStart[8], legNow[8];     // joint angles 8-15: standing (when yg / yl was sent) and now
float armSquat = 0;               // 0..1 of ARM_SQUAT_MM
float armLean = 0;                // 0..1 of armLeanMM
float armLeanMM = 0;              // lean of the running grab / hold (mm, + = crab's left = dog's tail end)
float armTiltMM = 0;              // 0 = normal grab, + = ygf (further out), - = ygb (closer in)
float armSquatMM = 30;            // squat depth of the running grab (ARM_SQUAT_MM + the lean's extra)
float armFarSquatMM = 30;         // the same for the legs away from the claw (ygf: less, so the body tips toward the claw)

bool crabArmLegsQ() {
  return armLegsQ;
}
float crabArmLegAngle(byte i) {  // i = 8..15
  return legNow[i - 8];
}

// leg i (0-3) with shoulder s and robot knee kr: the same foot with the body dz mm lower and moved sideways
// (dy mm toward the dog's head in the leg plane = body toward the tail = crab's left) -> new angles
void legSquatAngles(byte i, float s, float kr, float dz, float &s2, float &kr2, float dy = 0) {
  float k = -kr;  // model knee
  float t = radians(s), sh = radians(k + s);
  float y = -LEG_L1 * sin(t) - LEG_L2 * sin(sh) + dy;
  float z = -LEG_L1 * cos(t) - LEG_L2 * cos(sh) + dz;
  float d = min(float(hypot(y, z)), LEG_L1 + LEG_L2 - 0.01f);
  float alpha = atan2(-y, -z);
  float beta = acos(max(-1.0f, min(1.0f, (LEG_L1 * LEG_L1 + d * d - LEG_L2 * LEG_L2) / (2 * LEG_L1 * d))));
  // two knee bends reach the same foot: keep the one the leg started with (28 Dec: picking the shoulder angle closest to
  // the start made the front right knee snap ~140 deg to the other side in the middle of ygl 30)
  float th = k >= 0 ? alpha - beta : alpha + beta;
  float ky = -LEG_L1 * sin(th), kz = -LEG_L1 * cos(th);
  float shin = atan2(-(y - ky), -(z - kz));
  s2 = degrees(th);
  kr2 = -(degrees(shin) - s2);
}

// joint angle that calibratedPWM() sends for joint i (0-2): the servo then sits at 1500 us + ARM_DIR * armAng
// shoulder wake-up nudge (Milan 22 Dec 21:36): the shoulder servo lets go after a few seconds holding the arm out
// (its own overload protection), and a NEW angle wakes it up again (ys 1 after a drop lifts it back). So while idle
// the shoulder alternates between its angle and ARM_NUDGE_DEG more, every ARM_NUDGE_MS. yn <deg> <ms> (0 = off).
float ARM_NUDGE_DEG = 3;  // Milan 22 Dec 23:00: 1 and 2 deg still dropped, 3 deg every 1000 ms holds
unsigned long ARM_NUDGE_MS = 1000;
float armNudge = 0;  // added to the shoulder while idle
float crabArmJointAngle(byte i) {
  return (armAng[i] + (i == 0 ? armNudge : 0)) * ARM_DIR[i] * rotationDirection[i];
}

enum { ARM_IDLE, ARM_MOVE, ARM_PLAY, ARM_LEAN } armMode = ARM_IDLE;
ArmKey armKeys[ARM_NKEY];  // the running sequence
int armNKey = ARM_NKEY;
float armFrom[3], armTo[3];
float leanFrom, leanTo;    // lean move (yl / yr / ym), mm
unsigned long armT0, armDur;
int armSeg;

// take the legs over from where they stand now (yg / yl): postures, gaits and the gyro no longer move them
void armTakeLegs() {
  if (armLegsQ)
    return;
  for (byte i = 0; i < 8; i++)
    legStart[i] = legNow[i] = currentAng[8 + i];
  armSquat = armLean = 0;
  armLegsQ = true;
}

void armWrite() {
  if (armLegsQ)
    for (byte i = 0; i < 4; i++) {
      // legs 0 LF, 3 LB = the dog's left = the claw side; 1 RF, 2 RB = the far side
      bool clawSide = (i == 0 || i == 3);  // legs 0 LF, 3 LB = the dog's left = the claw side
      legSquatAngles(i, legStart[i], legStart[4 + i], armSquat * (clawSide ? armSquatMM : armFarSquatMM), legNow[i], legNow[4 + i], armLean * armLeanMM);
    }
  for (byte i = 0; i < 3; i++)
    calibratedPWM(i, crabArmJointAngle(i));
  if (armLegsQ)
    for (byte i = 8; i < 16; i++)
      calibratedPWM(i, crabArmLegAngle(i));
}

void armPrint() {
  printToAllPorts("arm shoulder " + String(armAng[0], 1) + "  elbow " + String(armAng[1], 1) + "  claw " + String(armAng[2], 1));
}

void armMoveTo(float sh, float el, float cl) {
  float to[3] = { sh, el, cl };
  float dist = 0, speed = ARM_SPEED_DPS;
  for (byte i = 0; i < 3; i++) {
    armFrom[i] = armAng[i];
    armTo[i] = max(ARM_MIN[i], min(ARM_MAX[i], to[i]));
    dist = max(dist, float(fabs(armTo[i] - armFrom[i])));
  }
  if (armTo[0] == armFrom[0] && armTo[1] == armFrom[1])  // only the claw moves
    speed = CLAW_SPEED_DPS;
  armDur = max(20UL, (unsigned long)(1500.0 * dist / speed));  // smoothstep peaks at 1.5x the mean speed
  armT0 = millis();
  armMode = ARM_MOVE;
}

// grab sequence; leanMM = 0: in the middle (yg), + = lean to the crab's left (ygl), - = right (ygr);
// tiltMM + = reach further out (ygf), - = closer in (ygb), 0 = normal
void armPlay(float leanMM, float tiltMM) {
  if (armLegsQ && armLean * armLeanMM != 0) {  // still leaning from yl / yr: grab from that lean, in place
    for (byte i = 0; i < 8; i++)
      legStart[i] = legNow[i];
    armLean = 0;
  }
  armTakeLegs();
  armLeanMM = leanMM;
  armTiltMM = tiltMM;
  float base = tiltMM > 0 ? ARM_FAR_SQUAT_MM : (tiltMM < 0 ? ARM_NEAR_SQUAT_MM : ARM_SQUAT_MM);
  float grabSh = tiltMM > 0 ? ARM_FAR_SHOULDER : (tiltMM < 0 ? ARM_NEAR_SHOULDER : ARM_GRAB_SHOULDER);
  armSquatMM = base + ARM_LEAN_EXTRA_MM * fabs(leanMM) / 20;
  armFarSquatMM = (tiltMM > 0 ? ARM_FAR_FARSIDE_MM : base) + ARM_LEAN_EXTRA_MM * fabs(leanMM) / 20;
  armNKey = 0;
  for (int k = 0; k < ARM_NKEY; k++)
    if (leanMM != 0 || !ARM_SEQ[k].leanOnly) {
      armKeys[armNKey] = ARM_SEQ[k];
      if (ARM_SEQ[k].a[0] == ARM_GRAB_SHOULDER)  // ygf / ygb: other shoulder angle during the grab
        armKeys[armNKey].a[0] = grabSh;
      if (leanMM >= 0 && ARM_SEQ[k].left == 1)  // yg / ygl: claw comes down tilted, see ARM_LEFT_ELBOW / ARM_MID_ELBOW
        armKeys[armNKey].a[ARM_ELBOW] = leanMM > 0 ? ARM_LEFT_ELBOW : ARM_MID_ELBOW;
      if (leanMM >= 0 && ARM_SEQ[k].left == 2)
        armKeys[armNKey].ms = ARM_LEFT_GRAB_MS;
      armNKey++;
    }
  for (byte i = 0; i < 3; i++)
    armKeys[0].a[i] = armAng[i];
  armSquat = armLean = 0;
  armSeg = 1;
  armT0 = millis();
  armMode = ARM_PLAY;
}

// Monotone (Fritsch-Butland) tangent at keyframe k, as on the Uno: 0 at turning points and ends
float armTangent(int k, byte i) {
  if (k == 0 || k == armNKey - 1)
    return 0;
  float d0 = (armKeys[k].a[i] - armKeys[k - 1].a[i]) / armKeys[k].ms;
  float d1 = (armKeys[k + 1].a[i] - armKeys[k].a[i]) / armKeys[k + 1].ms;
  if (d0 * d1 <= 0)
    return 0;
  return 2 * d0 * d1 / (d0 + d1);
}

// called every pass of loop(): moves the arm a little, never waits
void crabArmUpdate() {
  static unsigned long lastWrite = 0;
  if (armMode == ARM_IDLE) {
    // hold (Milan 22 Dec: the arm drops after a few seconds): keep sending the arm's pulses while idle, so a rest /
    // pause / low-battery shutServos() (it writes 0 us to every servo) or a servo that let go gets its position back.
    static unsigned long lastNudge = 0;
    if (ARM_NUDGE_DEG != 0 && ARM_NUDGE_MS > 0 && millis() - lastNudge >= ARM_NUDGE_MS) {
      lastNudge = millis();
      armNudge = armNudge == 0 ? ARM_NUDGE_DEG : 0;
      lastWrite = 0;  // send it now
    }
    if (millis() - lastWrite >= 250) {
      lastWrite = millis();
      for (byte i = 0; i < 3; i++)
        calibratedPWM(i, armAng[i]);
    }
    return;
  }
  armNudge = 0;
  if (millis() - lastWrite < 10)
    return;
  lastWrite = millis();
  if (armMode == ARM_MOVE) {
    float t = min(1.0f, float(millis() - armT0) / armDur);
    float k = t * t * (3 - 2 * t);
    for (byte i = 0; i < 3; i++)
      armAng[i] = armFrom[i] + (armTo[i] - armFrom[i]) * k;
    armWrite();
    if (t >= 1) {
      armMode = ARM_IDLE;
      armPrint();
    }
    return;
  }
  if (armMode == ARM_LEAN) {
    float t = min(1.0f, float(millis() - armT0) / armDur);
    float k = t * t * (3 - 2 * t);
    armLeanMM = leanFrom + (leanTo - leanFrom) * k;
    armLean = 1;
    armWrite();
    if (t >= 1) {
      armMode = ARM_IDLE;
      if (leanTo == 0)
        armLegsQ = false;  // back in the middle: postures and gaits own the legs again
      printToAllPorts("arm lean " + String(leanTo, 0) + " mm");
    }
    return;
  }
  // ARM_PLAY
  float T = armKeys[armSeg].ms;
  float t = min(1.0f, float(millis() - armT0) / T);
  float t2 = t * t, t3 = t2 * t;
  float h00 = 2 * t3 - 3 * t2 + 1, h10 = t3 - 2 * t2 + t, h01 = -2 * t3 + 3 * t2, h11 = t3 - t2;
  for (byte i = 0; i < 5; i++) {
    float v = h00 * armKeys[armSeg - 1].a[i] + h10 * armTangent(armSeg - 1, i) * T
              + h01 * armKeys[armSeg].a[i] + h11 * armTangent(armSeg, i) * T;
    if (i < 3)
      armAng[i] = max(ARM_MIN[i], min(ARM_MAX[i], v));
    else if (i == 3)
      armSquat = max(0.0f, min(1.0f, v));
    else
      armLean = max(0.0f, min(1.0f, v));
  }
  armWrite();
  if (t >= 1) {
    armSeg++;
    armT0 = millis();
    if (armSeg >= armNKey) {
      armMode = ARM_IDLE;
      armLegsQ = false;  // legs are back where they stood: postures and gaits own them again
      armPrint();
    }
  }
}

// token 'y': newCmd holds what follows the y
void crabArmCommand(const char *cmd) {
  while (*cmd == ' ')  // "y g" works like "yg"
    cmd++;
  char c = cmd[0];
  float v[3] = { armAng[0], armAng[1], armAng[2] };
  switch (c) {
    case 'g': {  // yg, ygl, ygr, ygf, ygb, yglf, ygrb ... [mm]: number = lean if l/r is given, else tilt
        float lean = 0, tilt = 0;
        byte n = 1;
        for (; cmd[n] == 'l' || cmd[n] == 'r' || cmd[n] == 'f' || cmd[n] == 'b'; n++) {
          if (cmd[n] == 'l') lean = ARM_LEAN_MM;
          if (cmd[n] == 'r') lean = -ARM_LEAN_MM;
          if (cmd[n] == 'f') tilt = 1;
          if (cmd[n] == 'b') tilt = -1;
        }
        float v = atof(cmd + n);
        if (lean != 0 && v >= 5 && v <= 35)
          lean = lean > 0 ? v : -v;
        armPlay(lean, tilt);
        String msg = "arm grab";
        if (lean != 0) msg += ", leaning " + String(fabs(lean), 0) + " mm " + (lean > 0 ? "left" : "right");
        if (tilt != 0) msg += String(tilt > 0 ? ", further out" : ", closer in") + " (squat " + String(armSquatMM, 0) + " / " + String(armFarSquatMM, 0) + " mm, shoulder " + String(tilt > 0 ? ARM_FAR_SHOULDER : ARM_NEAR_SHOULDER, 0) + ")";
        printToAllPorts(msg);
        return;
      }
    case 'l':  // yl [mm], yr [mm]: lean and hold; ym: back to the middle
    case 'r':
    case 'm': {
        if (armMode == ARM_PLAY)
          return;  // not during the grab
        float v = atof(cmd + 1);
        float nowLean = armLegsQ ? armLean * armLeanMM : 0;
        float lean = c == 'm' ? 0 : ((v >= 5 && v <= 35) ? v : ARM_LEAN_MM) * (c == 'r' ? -1 : 1);
        if (!armLegsQ && lean == 0)
          return;
        armTakeLegs();
        armTiltMM = 0;
        armSquat = 0;
        leanFrom = nowLean;
        leanTo = lean;
        armDur = max(20UL, (unsigned long)(1500.0 * fabs(lean - nowLean) / 20.0));  // 20 mm/s mean
        armT0 = millis();
        armMode = ARM_LEAN;
        return;
      }
    case 't': {  // ytf 40 0 20: claw-side squat, far-side squat, shoulder for ygf; ytb 25 0: squat, shoulder for ygb
        bool far = cmd[1] != 'b';
        const char *p = cmd + 2;
        char *end;
        float mm = strtod(p, &end);
        if (end != p && mm >= 5 && mm <= 60)
          (far ? ARM_FAR_SQUAT_MM : ARM_NEAR_SQUAT_MM) = mm;
        p = end;
        if (far) {
          float fs = strtod(p, &end);
          if (end != p && fs >= -20 && fs <= 60)
            ARM_FAR_FARSIDE_MM = fs;
          p = end;
        }
        float sh = strtod(p, &end);
        if (end != p && sh >= -10 && sh <= 40)
          (far ? ARM_FAR_SHOULDER : ARM_NEAR_SHOULDER) = sh;
        printToAllPorts("arm reach: ygf squat claw side " + String(ARM_FAR_SQUAT_MM, 0) + " / far side " + String(ARM_FAR_FARSIDE_MM, 0) + " mm shoulder " + String(ARM_FAR_SHOULDER, 0)
                        + ", ygb squat " + String(ARM_NEAR_SQUAT_MM, 0) + " mm shoulder " + String(ARM_NEAR_SHOULDER, 0));
        return;
      }
    case 'z': armMoveTo(ARM_START[0], ARM_START[1], ARM_START[2]); printToAllPorts("arm rest"); return;
    case 'q': {  // yq 30: squat depth; yql 3: extra squat per 20 mm of lean (0-15)
        bool lean = cmd[1] == 'l';
        float mm = atof(cmd + (lean ? 2 : 1));
        if (lean && cmd[2] != '\0' && mm >= 0 && mm <= 15)
          ARM_LEAN_EXTRA_MM = mm;
        else if (!lean && mm >= 5 && mm <= 50)
          ARM_SQUAT_MM = mm;  // 50 mm: shoulders ~112, knees ~130, inside the limits
        char buf[64];
        snprintf(buf, sizeof(buf), "arm squat %d mm (+%.1f mm per 20 mm lean)", int(ARM_SQUAT_MM), ARM_LEAN_EXTRA_MM);
        printToAllPorts(buf);
        return;
      }
    case 'k':    // yk 60: ygl's elbow while coming down = -60 (30-110)
    case 'j': {  // yj 70: yg's elbow while coming down = -70 (30-110)
        float v = fabs(atof(cmd + 1));
        float &e = c == 'k' ? ARM_LEFT_ELBOW : ARM_MID_ELBOW;
        if (v >= 30 && v <= 110)
          e = -v;
        printToAllPorts(String(c == 'k' ? "arm ygl elbow " : "arm yg elbow ") + String(e, 0));
        return;
      }
    case 'n': {  // yn 1 1000: shoulder wake-up nudge of 1 deg every 1000 ms while idle; yn 0 = off
        char *end;
        float d = strtod(cmd + 1, &end);
        if (end != cmd + 1 && fabs(d) <= 5)
          ARM_NUDGE_DEG = d;
        const char *p = end;
        long ms = strtol(p, &end, 10);
        if (end != p && ms >= 200 && ms <= 10000)
          ARM_NUDGE_MS = ms;
        if (ARM_NUDGE_DEG == 0)
          armNudge = 0;
        printToAllPorts("arm shoulder nudge " + String(ARM_NUDGE_DEG, 1) + " deg every " + String(ARM_NUDGE_MS) + " ms");
        return;
      }
    case 'x':
      armMode = ARM_IDLE;
      armLegsQ = false;  // the legs stay where they are until the next posture or gait
      break;
    case 's': armMoveTo(atof(cmd + 1), v[1], v[2]); return;
    case 'e': armMoveTo(v[0], atof(cmd + 1), v[2]); return;
    case 'c': armMoveTo(v[0], v[1], atof(cmd + 1)); return;
    case 'a': {
        char *p = (char *)cmd + 1;
        for (byte i = 0; i < 3; i++) {
          char *end;
          float f = strtod(p, &end);
          if (end == p)
            break;  // fewer than 3 numbers: the rest keep their angle
          v[i] = f;
          p = end;
        }
        armMoveTo(v[0], v[1], v[2]);
        return;
      }
    case '\0': break;
    default: printToAllPorts("arm: use yg, ygl, ygr, ygf, ygb, yl, yr, ym, ytf <mm> <mm> <deg>, ytb <mm> <deg>, yql <mm>, yz, yx, yn <deg> <ms>, yq <mm>, yj <deg>, yk <deg>, ys/ye/yc <deg>, ya <s> <e> <c>"); return;
  }
  armPrint();
}
