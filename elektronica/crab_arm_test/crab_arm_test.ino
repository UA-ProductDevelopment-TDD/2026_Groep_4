/*
  crab_arm_test.ino  -  bench test for the 3 crab-arm servos
  Board: Arduino Uno R4 Minima        Servos: Petoi P2S (PWM)

  Wiring
    A0 = claw servo signal
    A1 = button  (other leg to GND, internal pull-up)
    A2 = shoulder servo signal
    A3 = elbow servo signal
    Servo power from a separate 5-8.4 V supply, GND shared with the Arduino.

  Button: 1 tap = full grab-and-drop sequence (from rest):
    1 elbow  -> -90 (claw points down, clockwise)
    2 claw   -> open 80
    3 shoulder -> -18 (lower, clockwise)
    4 claw   -> close (grab)
    5 shoulder -> +110 (128 deg up, above the head)
    6 elbow  -> +90 (180 deg back the way it came)
    7 claw   -> open (drop the butt)
    8 back to rest: claw closed, elbow 0, shoulder 0 (held)
  Servos stay attached and powered the whole time, so the arm never drops.

  Tuning from the Serial Monitor (115200, newline):
    s 20   -> shoulder to +20 deg      e -45 -> elbow to -45 deg
    c 30   -> claw to +30 deg          p     -> print current angles
    g -> run the full sequence   r -> back to rest
  Angles are degrees from the servo centre (1500 us = 0 deg), like Petoi's
  firmware. Negative = clockwise. Flip a DIR_ sign if a servo turns the wrong way.
*/

#include <Servo.h>

// ---------------- pins ----------------
const int PIN_CLAW     = A0;
const int PIN_BUTTON   = A1;
const int PIN_SHOULDER = A2;
const int PIN_ELBOW    = A3;

// Button: works wired to GND or to 5V. The idle level of A1 is read at
// startup (don't hold the button then) and "pressed" = the other level.
int buttonIdle = HIGH;

// ---------------- P2S servo model ----------------
// From OpenCatEsp32 espServo.h: P1S/P2S = 290 deg over 500..2500 us.
const int   PULSE_MIN    = 500;
const int   PULSE_MAX    = 2500;
const int   PULSE_CENTER = 1500;
const float US_PER_DEG   = 2000.0 / 290.0;   // ~6.9 us per degree

// Direction per servo: +1 or -1 so that "+" means the same thing on all.
const int DIR_SHOULDER = +1;   // + = arm up (counterclockwise)
const int DIR_ELBOW    = +1;   // + = claw tips up (counterclockwise)
const int DIR_CLAW     = +1;   // + = claw opens

// Safety limits (deg). Commands outside are clipped.
const float LIM_SHOULDER_MIN = -90, LIM_SHOULDER_MAX = 130;
const float LIM_ELBOW_MIN    = -120, LIM_ELBOW_MAX   = 120;
const float LIM_CLAW_MIN     = -10,  LIM_CLAW_MAX    = 100;

// ---------------- poses (TUNE THESE) ----------------
const float REST_SHOULDER  = 0;     // arm horizontal
const float REST_ELBOW     = 0;
const float GRAB_ELBOW     = -90;   // claw pointing at the ground
const float GRAB_SHOULDER  = -18;   // lower onto the butt
const float LIFT_SHOULDER  = 110;   // above the head
const float DROP_ELBOW     = 90;    // claw turned the other way
const float CLAW_CLOSED    = 0;
const float CLAW_OPEN      = 80;

// ---------------- timing ----------------
const float ARM_SPEED_DPS  = 60;    // arm move speed, deg/s (slow + smooth)
const float CLAW_SPEED_DPS = 90;    // claw move speed, deg/s
const unsigned long PAUSE_MS       = 400;  // pause between sequence steps
const unsigned long GRIP_HOLD_MS   = 800;  // time claw stays open before closing
const unsigned long DEBOUNCE_MS    = 40;
const unsigned long TAP_TIMEOUT_MS = 600;  // gap that ends a tap series

// ====================================================================
Servo sClaw, sShoulder, sElbow;
float curShoulder = REST_SHOULDER, curElbow = REST_ELBOW, curClaw = CLAW_CLOSED;

float clampf(float v, float lo, float hi) { return v < lo ? lo : (v > hi ? hi : v); }

void writeDeg(Servo &s, float deg, int dir) {
  int us = PULSE_CENTER + (int)(dir * deg * US_PER_DEG);
  s.writeMicroseconds(constrain(us, PULSE_MIN, PULSE_MAX));
}

void writeAll() {
  writeDeg(sShoulder, curShoulder, DIR_SHOULDER);
  writeDeg(sElbow,    curElbow,    DIR_ELBOW);
  writeDeg(sClaw,     curClaw,     DIR_CLAW);
}

// Move all three together, eased (smoothstep), at the given speed.
void moveTo(float sh, float el, float cl, float speedDps) {
  sh = clampf(sh, LIM_SHOULDER_MIN, LIM_SHOULDER_MAX);
  el = clampf(el, LIM_ELBOW_MIN, LIM_ELBOW_MAX);
  cl = clampf(cl, LIM_CLAW_MIN, LIM_CLAW_MAX);
  float s0 = curShoulder, e0 = curElbow, c0 = curClaw;
  float dist = max(max(fabs(sh - s0), fabs(el - e0)), fabs(cl - c0));
  // smoothstep peaks at 1.5x average speed, so stretch time to respect speed
  unsigned long dur = (unsigned long)(1500.0 * dist / speedDps);
  if (dur < 20) dur = 20;
  unsigned long t0 = millis();
  while (true) {
    float t = (millis() - t0) / (float)dur;
    if (t > 1) t = 1;
    float k = t * t * (3 - 2 * t);
    curShoulder = s0 + (sh - s0) * k;
    curElbow    = e0 + (el - e0) * k;
    curClaw     = c0 + (cl - c0) * k;
    writeAll();
    if (t >= 1) break;
    delay(10);
  }
}

void moveArm(float sh, float el) { moveTo(sh, el, curClaw, ARM_SPEED_DPS); }
void moveClaw(float cl)          { moveTo(curShoulder, curElbow, cl, CLAW_SPEED_DPS); }

// ---------------- sequences ----------------
void step(const __FlashStringHelper *name) { Serial.println(name); }

void doSequence() {
  step(F("1 elbow down"));      moveArm(curShoulder, GRAB_ELBOW);     delay(PAUSE_MS);
  step(F("2 claw open"));       moveClaw(CLAW_OPEN);                  delay(PAUSE_MS);
  step(F("3 shoulder down"));   moveArm(GRAB_SHOULDER, curElbow);     delay(PAUSE_MS);
  step(F("4 claw close"));      moveClaw(CLAW_CLOSED);                delay(GRIP_HOLD_MS);
  step(F("5 shoulder up"));     moveArm(LIFT_SHOULDER, curElbow);     delay(PAUSE_MS);
  step(F("6 elbow over"));      moveArm(curShoulder, DROP_ELBOW);     delay(PAUSE_MS);
  step(F("7 claw open"));       moveClaw(CLAW_OPEN);                  delay(GRIP_HOLD_MS);
  doRest();
}

void doRest() {
  step(F("8 rest"));
  moveClaw(CLAW_CLOSED);                    delay(PAUSE_MS);
  moveArm(curShoulder, REST_ELBOW);         delay(PAUSE_MS);
  moveArm(REST_SHOULDER, REST_ELBOW);
}

void runTaps(int n) {
  if (n == 1) doSequence();
  else { Serial.print(n); Serial.println(F(" taps ignored, use 1 tap")); }
}

// ---------------- button: debounced tap counter ----------------
bool rawPressed() { return digitalRead(PIN_BUTTON) != buttonIdle; }

bool stable = false, lastRaw = false;
unsigned long lastChange = 0, lastRelease = 0;
int taps = 0;

// Pin must read the same for DEBOUNCE_MS before it counts. A series ends
// when the button has been released for TAP_TIMEOUT_MS.
// Returns the tap count when a series is finished, else 0.
int pollButton() {
  bool r = rawPressed();
  unsigned long now = millis();
  if (r != lastRaw) { lastRaw = r; lastChange = now; }
  if (now - lastChange >= DEBOUNCE_MS && r != stable) {
    stable = r;
    if (stable) { taps++; Serial.print(F("press ")); Serial.println(taps); }
    else lastRelease = now;
  }
  if (taps > 0 && !stable && now - lastRelease >= TAP_TIMEOUT_MS) {
    int n = taps; taps = 0; return n;
  }
  return 0;
}

// clears taps pressed while a sequence was running
void flushButton() {
  taps = 0;
  stable = lastRaw = rawPressed();
  lastChange = millis();
}

// ---------------- serial tuning ----------------
void printAngles() {
  Serial.print(F("shoulder ")); Serial.print(curShoulder);
  Serial.print(F("  elbow "));  Serial.print(curElbow);
  Serial.print(F("  claw "));   Serial.println(curClaw);
}

void handleSerial() {
  if (!Serial.available()) return;
  String line = Serial.readStringUntil('\n');
  line.trim();
  if (line.length() == 0) return;
  char c = line.charAt(0);
  float v = line.substring(1).toFloat();
  switch (c) {
    case 's': moveArm(v, curElbow); break;
    case 'e': moveArm(curShoulder, v); break;
    case 'c': moveClaw(v); break;
    case 'g': doSequence(); break;
    case 'r': doRest(); break;
    case 'p': break;
    default: Serial.println(F("? use s/e/c <deg>, p, g, r")); return;
  }
  printAngles();
  flushButton();
}

// ====================================================================
void setup() {
  Serial.begin(115200);
  Serial.setTimeout(50);
  pinMode(PIN_BUTTON, INPUT_PULLUP);

  // Attach right away and hold rest pose; servos are never detached.
  sShoulder.attach(PIN_SHOULDER, PULSE_MIN, PULSE_MAX);
  sElbow.attach(PIN_ELBOW, PULSE_MIN, PULSE_MAX);
  sClaw.attach(PIN_CLAW, PULSE_MIN, PULSE_MAX);
  // Drive everything to rest and keep repeating it for a second so every
  // servo gets there even if it was left somewhere else.
  for (int i = 0; i < 50; i++) { writeAll(); delay(20); }

  buttonIdle = digitalRead(PIN_BUTTON);
  Serial.print(F("button idle = ")); Serial.println(buttonIdle == HIGH ? "HIGH" : "LOW");
  flushButton();
  Serial.println(F("crab arm ready at rest: 1 tap = grab sequence"));
  printAngles();
}

unsigned long lastRefresh = 0;

void loop() {
  // Keep re-sending the hold position so the servos never go limp.
  if (millis() - lastRefresh >= 20) { writeAll(); lastRefresh = millis(); }

  int n = pollButton();
  if (n) {
    Serial.print(n); Serial.println(F(" tap(s)"));
    runTaps(n);
    printAngles();
    flushButton();      // ignore presses made during the move
  }
  handleSerial();
}
