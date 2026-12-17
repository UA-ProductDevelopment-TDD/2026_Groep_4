/*
  servo_tap_test.ino  -  is each servo / the button alive?
  Board: Arduino Uno R4 Minima

  On power-up all servos go to 0 and hold.
  Then:  1 tap -> A0 (claw) smoothly to 80 deg and back to 0
         2 taps -> same for A2 (shoulder)
         3 taps -> same for A3 (elbow)
  Taps can be up to 0.6 s apart. The orange L LED blinks once per press the board sees, so you can tell
  whether the button works. Serial Monitor 115200 shows the same.
  Button: A1 to GND (or to 5V: the idle level is read at startup and
  "pressed" is whatever differs from it).
*/
#include <Servo.h>

const int PINS[3] = {A0, A2, A3};
const char *NAMES[3] = {"A0 claw", "A2 shoulder", "A3 elbow"};
const int PIN_BUTTON = A1;

// Angles in degrees from the servo centre (0 = 1500 us). P2S: 290 deg over 500-2500 us.
const float HOME_DEG   = 0;
const float TARGET_DEG = 80;
const float SPEED_DPS  = 90;     // move speed, deg/s
const unsigned long HOLD_MS = 500;   // pause at 80 deg before going back
const float US_PER_DEG = 2000.0 / 290.0;

Servo servos[3];
int idleLevel = HIGH;   // read in setup()

int degToUs(float d) { return constrain(1500 + (int)(d * US_PER_DEG), 500, 2500); }

// Smooth eased move from a to b. Only writes when the pulse actually changes.
void ramp(int i, float a, float b) {
  unsigned long dur = (unsigned long)(1500.0 * fabs(b - a) / SPEED_DPS);
  if (dur < 20) dur = 20;
  unsigned long t0 = millis();
  int lastUs = -1;
  while (true) {
    float t = (millis() - t0) / (float)dur;
    if (t > 1) t = 1;
    float k = t * t * (3 - 2 * t);
    int us = degToUs(a + (b - a) * k);
    if (us != lastUs) { servos[i].writeMicroseconds(us); lastUs = us; }
    if (t >= 1) break;
    delay(15);
  }
}

void wiggle(int i) {
  Serial.print(F("move ")); Serial.println(NAMES[i]);
  ramp(i, HOME_DEG, TARGET_DEG);
  delay(HOLD_MS);
  ramp(i, TARGET_DEG, HOME_DEG);
}

void setup() {
  Serial.begin(115200);
  pinMode(PIN_BUTTON, INPUT_PULLUP);
  pinMode(LED_BUILTIN, OUTPUT);
  // all servos to 0 and hold there
  for (int i = 0; i < 3; i++) {
    servos[i].attach(PINS[i], 500, 2500);
    servos[i].writeMicroseconds(degToUs(HOME_DEG));
  }
  delay(1000);
  idleLevel = digitalRead(PIN_BUTTON);
  Serial.println(F("servo tap test: all at 0. 1 tap = A0, 2 = A2, 3 = A3"));
}

// ---- tap detection ----
// The button state only counts once the pin has read the same for
// DEBOUNCE_MS in a row (kills contact bounce). A series ends when the
// button has been released for TAP_WINDOW_MS.
const unsigned long DEBOUNCE_MS   = 40;
const unsigned long TAP_WINDOW_MS = 600;

bool pressed = false;          // debounced state
bool lastRead = false;
unsigned long lastFlip = 0, lastRelease = 0, ledOff = 0;
int taps = 0;

void loop() {
  unsigned long now = millis();
  bool r = digitalRead(PIN_BUTTON) != idleLevel;
  if (r != lastRead) { lastRead = r; lastFlip = now; }

  if (now - lastFlip >= DEBOUNCE_MS && r != pressed) {
    pressed = r;
    if (pressed) {
      taps++;
      digitalWrite(LED_BUILTIN, HIGH); ledOff = now + 80;
      Serial.print(F("press ")); Serial.println(taps);
    } else {
      lastRelease = now;
    }
  }
  if (ledOff && now >= ledOff) { digitalWrite(LED_BUILTIN, LOW); ledOff = 0; }

  if (taps > 0 && !pressed && now - lastRelease >= TAP_WINDOW_MS) {
    int n = taps; taps = 0;
    Serial.print(F("=> ")); Serial.print(n); Serial.println(F(" tap(s)"));
    if (n >= 1 && n <= 3) wiggle(n - 1);
    else Serial.println(F("(ignored, use 1-3 taps)"));
    // forget anything pressed during the wiggle
    taps = 0;
    pressed = lastRead = (digitalRead(PIN_BUTTON) != idleLevel);
    lastFlip = millis();
  }
}
