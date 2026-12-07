/*
  Lick detector -- the "brain" M0 of the two-solenoid lickometer

  Reads a capacitive touch spout on A2 and, on each lick, sends a short
  trigger pulse to ONE of two solenoid-controller M0s, picked at random:

      lick (touch rising edge)
        -> wait LICK_TO_REWARD_DELAY_MS
        -> pick solenoid A with probability PROB_SOLENOID_A, otherwise B
        -> TRIGGER_PULSE_MS pulse on that board's trigger wire

  The solenoid boards decide how long their valve stays open (each has its own
  OLED and SET screen), so this board only says "now, you". That keeps
  calibration per-valve: each solenoid can be tuned to the same drop size even
  if the two valves are not identical.

  Dispensing is edge-triggered, exactly as in the single-board sketch: the
  mouse must break contact with the spout to earn another reward.

  ---------------------------------------------------------------------------
  Wiring (all three boards MUST share a ground)
  ---------------------------------------------------------------------------
    this board pin 10  ->  solenoid board A, pin 10
    this board pin 12  ->  solenoid board B, pin 10
    this board GND     ->  GND of both solenoid boards
    A2                 ->  spout

  ---------------------------------------------------------------------------
  Libraries to install (Arduino Library Manager)
  ---------------------------------------------------------------------------
    Adafruit FreeTouch Library

  Originally created  24 Nov 2010   modified 9 Apr 2012   by Tom Igoe
  Modified by Lex Kravitz Feb 2020
  Modified by Justin Wang Jun 2024
  Edge-triggered dispensing added 2026
  Split into lick detector + two solenoid controllers Dec 2026
*/

#include "Adafruit_FreeTouch.h"

// Capacitive touch on the spout.
Adafruit_FreeTouch qt_4 = Adafruit_FreeTouch(A2, OVERSAMPLE_64, RESISTOR_0, FREQ_MODE_HOP);

// ---------------------------------------------------------------------------
// Tunable parameters
// ---------------------------------------------------------------------------

// Probability that a given reward goes to solenoid A. Solenoid B gets the
// rest (1 - PROB_SOLENOID_A). 0.90 means a 90/10 split. Each reward is an
// independent draw, so over a short session the observed split will wander
// around this value rather than hit it exactly.
const float PROB_SOLENOID_A = 0.90;

// Delay between detecting a lick and sending the trigger to a solenoid board,
// in milliseconds. 0 = trigger immediately (the old single-board behaviour).
// While a reward is waiting out this delay, further licks are still counted
// but do not queue up extra rewards -- the same rule as the old "no new drop
// while the valve is open".
const unsigned long LICK_TO_REWARD_DELAY_MS = 0;

// Width of the trigger pulse sent to a solenoid board. The solenoid board
// fires on the rising edge, so this only needs to be long enough to survive
// the wire; it does NOT set the valve open time.
const unsigned long TRIGGER_PULSE_MS = 5;

// How far above baseline the reading must rise to count as "spout touched".
const int TOUCH_ON_THRESHOLD = 100;

// How far the reading must fall back toward baseline before we call the spout
// "released". Lower than the on-threshold for hysteresis (a Schmitt trigger),
// so a reading hovering near 100 can't fake a string of licks.
const int TOUCH_OFF_THRESHOLD = 60;

// How often the touch sensor is sampled.
const unsigned long SAMPLE_INTERVAL_MS = 10;

// The spout must read "released" continuously for this long before another
// lick can be counted. Set to 0 to re-arm the instant contact is lost.
const unsigned long RELEASE_DEBOUNCE_MS = 100;

// ---------------------------------------------------------------------------
// Pins
// ---------------------------------------------------------------------------

// Trigger outputs, one wire to each solenoid board.
const int TRIGGER_PIN_A = 10;
const int TRIGGER_PIN_B = 12;

// Contact indicator LED (the Feather's green LED). Mirrors touch, not reward.
const int LICK_LED_PIN = 8;

// An analog pin with nothing connected to it. Its electrical noise is used to
// seed the random number generator so every session gets a different A/B
// sequence. Leave it unconnected.
const int RANDOM_SEED_PIN = A1;

// ---------------------------------------------------------------------------
// State
// ---------------------------------------------------------------------------

int baseline;
int counter = 0, result = 0;

// True while we consider the mouse to be in contact with the spout. A lick is
// only counted on the false -> true transition.
bool spoutTouched = false;

// When the reading first dropped below the release threshold.
unsigned long releasedAt = 0;

// When the touch sensor was last sampled.
unsigned long lastSampleAt = 0;

// A reward that has been earned and is waiting out LICK_TO_REWARD_DELAY_MS.
bool rewardPending = false;
int pendingTriggerPin = TRIGGER_PIN_A;
unsigned long rewardEarnedAt = 0;

// The trigger pulse currently being sent, if any.
bool pulseActive = false;
int pulsePin = TRIGGER_PIN_A;
unsigned long pulseStartedAt = 0;

// The first lick's timing is set by the mouse, so it is a far better source
// of randomness than anything available at boot. We mix it in once.
bool seededFromLick = false;

// Session counters (handy when inspecting from the serial monitor/debugger).
unsigned long lickCount = 0;
unsigned long rewardsToA = 0;
unsigned long rewardsToB = 0;

// ---------------------------------------------------------------------------
// Random target selection
// ---------------------------------------------------------------------------

void seedRandom() {
  // Gather the least significant bit of many noisy analog reads, plus the
  // boot-time touch reading and the clock, into one 32-bit seed.
  uint32_t seed = 0;
  for (int i = 0; i < 32; i++) {
    seed = (seed << 1) ^ (uint32_t)(analogRead(RANDOM_SEED_PIN) & 1);
    delayMicroseconds(200);
  }
  seed ^= (uint32_t)baseline << 16;
  seed ^= micros();
  randomSeed(seed);
}

// Returns the trigger pin of the solenoid that gets this reward.
int pickTriggerPin() {
  // random(1000000) is uniform on 0..999999, so this is A with probability
  // PROB_SOLENOID_A to within one part in a million.
  long threshold = (long)(PROB_SOLENOID_A * 1000000.0f);
  return (random(1000000) < threshold) ? TRIGGER_PIN_A : TRIGGER_PIN_B;
}

// ---------------------------------------------------------------------------
// Trigger output
// ---------------------------------------------------------------------------

void startPulse(int pin) {
  // If a previous pulse is somehow still up, finish it first so the two
  // boards can never see overlapping triggers.
  if (pulseActive) digitalWrite(pulsePin, LOW);

  digitalWrite(pin, HIGH);
  pulseActive = true;
  pulsePin = pin;
  pulseStartedAt = millis();

  if (pin == TRIGGER_PIN_A) rewardsToA++;
  else rewardsToB++;
}

// Drop the trigger line once the pulse is long enough. Called every loop.
void servicePulse() {
  if (pulseActive && (millis() - pulseStartedAt >= TRIGGER_PULSE_MS)) {
    digitalWrite(pulsePin, LOW);
    pulseActive = false;
  }
}

// Send the pending reward once its delay has elapsed. Called every loop.
void serviceReward() {
  if (rewardPending && (millis() - rewardEarnedAt >= LICK_TO_REWARD_DELAY_MS)) {
    rewardPending = false;
    startPulse(pendingTriggerPin);
  }
}

// ---------------------------------------------------------------------------
// Setup
// ---------------------------------------------------------------------------

void setup() {
  Serial.begin(115200);

  pinMode(LICK_LED_PIN, OUTPUT);
  pinMode(TRIGGER_PIN_A, OUTPUT);
  pinMode(TRIGGER_PIN_B, OUTPUT);

  // Both solenoid boards must see a clean low before anything else runs.
  digitalWrite(TRIGGER_PIN_A, LOW);
  digitalWrite(TRIGGER_PIN_B, LOW);

  qt_4.begin();
  baseline = qt_4.measure();

  seedRandom();
}

// ---------------------------------------------------------------------------
// Touch sensing
// ---------------------------------------------------------------------------

// Sample the spout and run the edge-triggered lick state machine. Called on a
// fixed SAMPLE_INTERVAL_MS cadence.
void sampleTouch() {
  counter++;
  result = qt_4.measure();

  // The raw touch value still goes out over serial for tuning and offline
  // records, in the same format as the single-board sketch.
  Serial.println(result);

  int delta = result - baseline;

  digitalWrite(LICK_LED_PIN, delta > TOUCH_ON_THRESHOLD ? HIGH : LOW);

  if (!spoutTouched) {
    // Look for the rising edge that starts a lick, once re-armed.
    if (delta > TOUCH_ON_THRESHOLD &&
        (millis() - releasedAt >= RELEASE_DEBOUNCE_MS)) {
      spoutTouched = true;
      lickCount++;

      if (!seededFromLick) {
        randomSeed(random(0x7FFFFFFF) ^ micros());
        seededFromLick = true;
      }

      // Earn a reward, unless one is already waiting out the delay. The
      // target is chosen now, at lick time; the pulse goes out later.
      if (!rewardPending) {
        rewardPending = true;
        pendingTriggerPin = pickTriggerPin();
        rewardEarnedAt = millis();
      }
    }
  } else {
    // In contact: wait for the reading to fall below the release threshold.
    if (delta < TOUCH_OFF_THRESHOLD) {
      spoutTouched = false;
      releasedAt = millis();
    }
  }

  // Periodically re-baseline for sensor drift, but only while the spout is
  // clear. At a 10 ms sample interval, 20000 samples is about 200 seconds.
  if ((counter > 20000) && !spoutTouched && (delta < 10)) {
    baseline = qt_4.measure();
    counter = 0;
  }
}

// ---------------------------------------------------------------------------
// Main loop
// ---------------------------------------------------------------------------

void loop() {
  // Nothing here blocks (there is no display on this board), so the trigger
  // timing is accurate to well under a millisecond on top of the 10 ms
  // touch-sampling grid.
  servicePulse();
  serviceReward();

  if (millis() - lastSampleAt >= SAMPLE_INTERVAL_MS) {
    lastSampleAt = millis();
    sampleTouch();
    serviceReward();  // with zero delay, fire in the same pass as the lick
  }
}
