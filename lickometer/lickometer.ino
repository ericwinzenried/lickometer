/*
  Simple lickometer + solenoid driver
  Reads a capacitive touch spout on A2 and dispenses one fixed-duration
  drop per lick (edge-triggered: the mouse must break contact to earn
  another drop).

  Originally created  24 Nov 2010   modified 9 Apr 2012   by Tom Igoe
  Modified by Lex Kravitz Feb 2020
  Modified by Justin Wang Jun 2024
  Edge-triggered dispensing added 2026

  This example code is in the public domain.
*/

//Include libraries
#include "Adafruit_FreeTouch.h"

//setup touch sensing
Adafruit_FreeTouch qt_4 = Adafruit_FreeTouch(A2, OVERSAMPLE_64, RESISTOR_0, FREQ_MODE_HOP);

// ---------------------------------------------------------------------------
// Tunable parameters
// ---------------------------------------------------------------------------

// How far above baseline the reading must rise to count as "spout touched".
// This is the original threshold from the level-triggered version.
const int TOUCH_ON_THRESHOLD = 100;

// How far the reading must fall back toward baseline before we call the spout
// "released". Making this LOWER than the on-threshold gives us hysteresis (a
// Schmitt trigger): a reading hovering right at 100 can't rattle back and
// forth across a single threshold and fake a string of licks.
const int TOUCH_OFF_THRESHOLD = 60;

// How long the solenoid stays open for one drop, in milliseconds.
// Set this to whatever open time your valve is calibrated to.
const unsigned long VALVE_OPEN_MS = 40;

// The spout must read "released" continuously for this long before another
// drop can be triggered. During a sustained hold, capacitive readings can dip
// momentarily; this keeps a brief dropout from re-arming the trigger.
// Set to 0 to re-arm the instant contact is lost.
const unsigned long RELEASE_DEBOUNCE_MS = 100;

// Digital pins (both driven together).
const int VALVE_PIN = 11;  //to valve relay
const int OUT_PIN = 13; //to bonsai

// ---------------------------------------------------------------------------
// State
// ---------------------------------------------------------------------------

int baseline;
int counter = 0, result = 0;

// True while we consider the mouse to be in contact with the spout. This is
// the flag that makes the dispense edge-triggered instead of level-triggered:
// a drop is only delivered on the false -> true transition.
bool spoutTouched = false;

// True while the solenoid is energized; used to close it without blocking.
bool valveOpen = false;
unsigned long valveOpenedAt = 0;

// When the reading first dropped below the release threshold, so we can
// require RELEASE_DEBOUNCE_MS of continuous release before re-arming.
unsigned long releasedAt = 0;

void setup() {
  Serial.begin(115200);                                         //Open serial communication

  //Set pinModes
  pinMode(LED_BUILTIN, OUTPUT);                                 //Red LED light for feedback
  pinMode(VALVE_PIN, OUTPUT);
  pinMode(OUT_PIN, OUTPUT);
  pinMode(A0,OUTPUT);

  //start touch sensor
  qt_4.begin();

  //baseline touch sensor
  baseline = qt_4.measure();
}

// Energize the solenoid and remember when, so loop() can close it on time.
void openValve() {
  digitalWrite(VALVE_PIN, HIGH);
  digitalWrite(OUT_PIN, HIGH);
  valveOpen = true;
  valveOpenedAt = millis();
}

void closeValve() {
  digitalWrite(VALVE_PIN, LOW);
  digitalWrite(OUT_PIN, LOW);
  valveOpen = false;
}

void loop() {
  counter++;
  result = qt_4.measure();
  analogWrite(A0, result);
  Serial.println(result);
  delay(10);

  // Signal strength above the rolling baseline; both thresholds compare to this.
  int delta = result - baseline;

  // The LED now mirrors contact (not the valve), so you can watch a sustained
  // hold on the spout and confirm that only the first moment dispenses.
  digitalWrite(LED_BUILTIN, delta > TOUCH_ON_THRESHOLD ? HIGH : LOW);

  if (!spoutTouched) {
    // Not currently in contact: look for the rising edge that starts a lick,
    // but only once the spout has been clear long enough to re-arm.
    if (delta > TOUCH_ON_THRESHOLD &&
        (millis() - releasedAt >= RELEASE_DEBOUNCE_MS)) {
      spoutTouched = true;
      openValve();                                              //one drop per contact onset
    }
  } else {
    // In contact: hold off on any further dispensing until the reading falls
    // back below the lower (release) threshold.
    if (delta < TOUCH_OFF_THRESHOLD) {
      spoutTouched = false;
      releasedAt = millis();                                    //start the re-arm timer
    }
  }

  // Close the valve once its open time has elapsed. Done here rather than with
  // a delay() so touch sampling and serial logging keep running during the drop.
  if (valveOpen && (millis() - valveOpenedAt >= VALVE_OPEN_MS)) {
    closeValve();
  }

  // Periodically re-baseline for sensor drift, but only while the spout is
  // clear, so a mouse resting on the spout can never be absorbed into the
  // baseline (which would silently disarm the lickometer).
  if ((counter > 20000) && !spoutTouched && (delta < 10)) {
    baseline = qt_4.measure();
    counter = 0;
  }
}
