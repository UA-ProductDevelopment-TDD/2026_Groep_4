// Crab pincer test: one button toggles the claw open / closed.
// Servo signal on A0, button on A1.

#include <Servo.h>

const int SERVO_PIN  =A0;
const int BUTTON_PIN = A1;

// --- angles (adjust after the first test) ---------------------------------
// Servo centre (1500 us) = claw closed. Assemble the pinion with the claw closed at centre.
const int   CLOSED_US       = 1500;
const float OPEN_SERVO_DEG  = 80.0;   // servo turns 45 deg when opening (the finger turns 0.8 x this through the gears)
const int   OPEN_DIRECTION  = -1;     // -1 or +1: flip if the claw closes harder instead of opening
const float US_PER_DEG      = 2000.0 / 270.0;  // Petoi P1S: 500-2500 us over ~270 deg
const int   SQUEEZE_US      = 20;      // extra microseconds past closed to squeeze the skins (try 20-40 later)

// --- motion ----------------------------------------------------------------
const int STEP_US    = 8;    // pulse change per step
const int STEP_DELAY = 10;   // ms between steps -> about 0.4 s to open fully
const unsigned long DEBOUNCE_MS = 40;

Servo pincer;
int currentUs;
int targetUs;
bool isOpen = false;

int idleLevel;                 // button level when not pressed (read at start-up)
int lastStableLevel;
int lastReading;
unsigned long lastChange = 0;

int openUs()   { return CLOSED_US + OPEN_DIRECTION * (int)(OPEN_SERVO_DEG * US_PER_DEG); }
int closedUs() { return CLOSED_US - OPEN_DIRECTION * SQUEEZE_US; }

void setup() {
  Serial.begin(115200);

  // Works with a plain button to GND (pull-up) and with a button module that gives HIGH when pressed:
  // whatever the pin reads at start-up counts as "not pressed".
  pinMode(BUTTON_PIN, INPUT_PULLUP);
  delay(50);
  idleLevel = digitalRead(BUTTON_PIN);
  lastStableLevel = idleLevel;
  lastReading = idleLevel;

  currentUs = closedUs();
  targetUs  = currentUs;
  pincer.attach(SERVO_PIN, 500, 2500);
  pincer.writeMicroseconds(currentUs);

  Serial.println("Pincer ready: claw closed. Press the button to open.");
}

void loop() {
  // --- button: debounce, act on the press (not on release) ---
  int reading = digitalRead(BUTTON_PIN);
  if (reading != lastReading) {
    lastChange = millis();
    lastReading = reading;
  }
  if (millis() - lastChange > DEBOUNCE_MS && reading != lastStableLevel) {
    lastStableLevel = reading;
    if (reading != idleLevel) {            // pressed
      isOpen = !isOpen;
      targetUs = isOpen ? openUs() : closedUs();
      Serial.println(isOpen ? "Open" : "Close");
    }
  }

  // --- servo: move a small step toward the target ---
  static unsigned long lastStep = 0;
  if (currentUs != targetUs && millis() - lastStep >= STEP_DELAY) {
    lastStep = millis();
    if (abs(targetUs - currentUs) <= STEP_US) currentUs = targetUs;
    else currentUs += (targetUs > currentUs) ? STEP_US : -STEP_US;
    pincer.writeMicroseconds(currentUs);
  }
}