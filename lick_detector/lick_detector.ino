/*
  Lick detector -- the "brain" M0 of the two-solenoid lickometer

  Reads a capacitive touch spout on A2 and runs a simple trial structure:

      WAIT_LICK  first lick on the spout starts a trial
      DELAY      wait LICK_TO_REWARD_DELAY_MS (licks here don't affect the trial)
                   -> pick solenoid A with probability PROB_SOLENOID_A,
                      otherwise B
                   -> trigger that solenoid board
      TIMEOUT    the spout must go untouched for TIMEOUT_MS before the next
                 trial can start. Any contact restarts the countdown, so the
                 timeout ends TIMEOUT_MS after the LAST contact.
                   -> back to WAIT_LICK

  ---------------------------------------------------------------------------
  Bonsai: three separate lines, one from each M0
  ---------------------------------------------------------------------------
    lick detector pin 13   one LICK_PULSE_MS pulse on EVERY lick, in every
                           trial state (waiting, delay, timeout, valve open)
    solenoid board A, A3   high while valve A is open on a reward
    solenoid board B, A3   high while valve B is open on a reward

  The rising edge of each pulse is the event time.

  ---------------------------------------------------------------------------
  Wiring (all three boards MUST share a ground)
  ---------------------------------------------------------------------------
    this board pin 10  ->  solenoid board A, pin 10
    this board pin 12  ->  solenoid board B, pin 10
    this board pin 13  ->  Bonsai lick input (the Feather's red LED also flashes)
    this board GND     ->  GND of both solenoid boards and of Bonsai's input
    A2                 ->  spout
    A1                 ->  leave unconnected (random seed)

  ---------------------------------------------------------------------------
  Libraries to install (Arduino Library Manager)
  ---------------------------------------------------------------------------
    Adafruit FreeTouch Library

  Originally created  24 Nov 2010   modified 9 Apr 2012   by Tom Igoe
  Modified by Lex Kravitz Feb 2020
  Modified by Justin Wang Jun 2024
  Edge-triggered dispensing added 2026
  Split into lick detector + two solenoid controllers, trial structure Dec 2026
*/

#include "Adafruit_FreeTouch.h"

// Capacitive touch on the spout.
Adafruit_FreeTouch qt_4 = Adafruit_FreeTouch(A2, OVERSAMPLE_64, RESISTOR_0, FREQ_MODE_HOP);

// ---------------------------------------------------------------------------
// Trial parameters
// ---------------------------------------------------------------------------

// Probability that a given reward goes to solenoid A. Solenoid B gets the
// rest (1 - PROB_SOLENOID_A). 0.90 means a 90/10 split. Each trial is an
// independent draw, so over a short session the observed split will wander
// around this value rather than hit it exactly.
const float PROB_SOLENOID_A = 0.90;

// Delay between the trial-starting lick and the valve opening.
const unsigned long LICK_TO_REWARD_DELAY_MS = 2000;

// After the valve opens, the spout must go untouched for this long before a
// new trial can start. Any contact restarts the countdown -- including the
// licks that drink the reward, so in practice the timeout runs from the end
// of drinking.
const unsigned long TIMEOUT_MS = 10000;

// ---------------------------------------------------------------------------
// Output pulse widths
// ---------------------------------------------------------------------------

// Width of the pulse sent to Bonsai on every lick. Bonsai samples the line
// once per camera frame, so a pulse at least one frame long is always caught
// (50 ms covers cameras at 20 fps or faster). It also has to end before the
// next lick can start, or two licks merge into one pulse: a new lick needs
// at least RELEASE_DEBOUNCE_MS of release, so keep this comfortably below that.
const unsigned long LICK_PULSE_MS = 50;

// Trigger pulse to a solenoid board. The solenoid board fires on the rising
// edge, so this only needs to survive the wire; it does NOT set the valve
// open time (that is set on each solenoid board's own SET screen).
const unsigned long TRIGGER_PULSE_MS = 5;

// ---------------------------------------------------------------------------
// Touch sensing parameters
// ---------------------------------------------------------------------------

// How far above baseline the reading must rise to count as "spout touched".
const int TOUCH_ON_THRESHOLD = 100;

// How far the reading must fall back toward baseline before we call the spout
// "released". Lower than the on-threshold for hysteresis (a Schmitt trigger),
// so a reading hovering near 100 can't fake a string of licks.
const int TOUCH_OFF_THRESHOLD = 60;

// How often the touch sensor is sampled.
const unsigned long SAMPLE_INTERVAL_MS = 10;

// The spout must read "released" continuously for this long before a new
// touch counts as a new lick. Set to 0 to re-arm the instant contact is lost.
const unsigned long RELEASE_DEBOUNCE_MS = 100;

// Checked at compile time: a lick pulse must end before the next lick can
// start, so Bonsai never sees two licks merged into one pulse.
static_assert(LICK_PULSE_MS < RELEASE_DEBOUNCE_MS,
              "LICK_PULSE_MS must be shorter than RELEASE_DEBOUNCE_MS");

// ---------------------------------------------------------------------------
// Pins
// ---------------------------------------------------------------------------

// Trigger outputs, one wire to each solenoid board.
const int TRIGGER_PIN_A = 10;
const int TRIGGER_PIN_B = 12;

// Lick line to Bonsai. On the Feather M0 this is also the red LED, so you can
// watch the pulses.
const int BONSAI_TTL_PIN = 13;

// Contact indicator LED (the Feather's green LED). Mirrors touch at all times,
// including licks that are ignored during DELAY and TIMEOUT.
const int LICK_LED_PIN = 8;

// An analog pin with nothing connected to it. Its electrical noise is used to
// seed the random number generator so every session gets a different A/B
// sequence. Leave it unconnected.
const int RANDOM_SEED_PIN = A1;

// ---------------------------------------------------------------------------
// Non-blocking pulse outputs
// ---------------------------------------------------------------------------

struct Pulse {
  int pin;
  bool active;
  unsigned long startedAt;
  unsigned long widthMs;
};

Pulse lickPulse    = {BONSAI_TTL_PIN, false, 0, 0};
Pulse triggerPulse = {TRIGGER_PIN_A, false, 0, 0};

void startPulse(Pulse &p, int pin, unsigned long widthMs) {
  // If a previous pulse on this channel is somehow still up, finish it first.
  if (p.active) digitalWrite(p.pin, LOW);

  p.pin = pin;
  p.widthMs = widthMs;
  p.startedAt = millis();
  p.active = true;
  digitalWrite(pin, HIGH);
}

// Drop the line once the pulse is long enough. Called every loop.
void servicePulse(Pulse &p) {
  if (p.active && (millis() - p.startedAt >= p.widthMs)) {
    digitalWrite(p.pin, LOW);
    p.active = false;
  }
}

// ---------------------------------------------------------------------------
// State
// ---------------------------------------------------------------------------

int baseline;
int counter = 0, result = 0;

// True while we consider the mouse to be in contact with the spout.
bool spoutTouched = false;

// When the reading first dropped below the release threshold.
unsigned long releasedAt = 0;

// When the touch sensor was last sampled.
unsigned long lastSampleAt = 0;

// Trial state machine.
enum TrialState { STATE_WAIT_LICK, STATE_DELAY, STATE_TIMEOUT };
TrialState trialState = STATE_WAIT_LICK;
unsigned long delayStartedAt = 0;     // when the trial-starting lick happened
unsigned long lastContactAt = 0;      // TIMEOUT counts down from this

// The first lick's timing is set by the mouse, so it is a far better source
// of randomness than anything available at boot. We mix it in once.
bool seededFromLick = false;

// Session counters (handy when inspecting from a debugger).
unsigned long lickCount = 0;
unsigned long trialCount = 0;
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

// True if this trial's reward goes to solenoid A.
bool pickSolenoidA() {
  // random(1000000) is uniform on 0..999999, so this is A with probability
  // PROB_SOLENOID_A to within one part in a million.
  long threshold = (long)(PROB_SOLENOID_A * 1000000.0f);
  return random(1000000) < threshold;
}

// ---------------------------------------------------------------------------
// Trial state machine
// ---------------------------------------------------------------------------

// A new lick (touch onset) was detected on this sample.
void onLick() {
  if (!seededFromLick) {
    randomSeed(random(0x7FFFFFFF) ^ micros());
    seededFromLick = true;
  }

  // Every lick goes to Bonsai, whatever the trial is doing.
  lickCount++;
  startPulse(lickPulse, BONSAI_TTL_PIN, LICK_PULSE_MS);

  // Only a lick while waiting starts a trial. Licks during DELAY don't affect
  // the trial; contact during TIMEOUT is handled in serviceTrial().
  if (trialState == STATE_WAIT_LICK) {
    trialCount++;
    delayStartedAt = millis();
    trialState = STATE_DELAY;
  }
}

// Advance the trial on time. Called every loop pass so the 2 s delay is
// accurate to well under a millisecond, not rounded to the touch sampling.
void serviceTrial() {
  unsigned long now = millis();

  switch (trialState) {
    case STATE_WAIT_LICK:
      break;   // onLick() moves us on

    case STATE_DELAY:
      if (now - delayStartedAt >= LICK_TO_REWARD_DELAY_MS) {
        // Reward: trigger one solenoid board. That board reports the valve
        // opening to Bonsai on its own line.
        if (pickSolenoidA()) {
          startPulse(triggerPulse, TRIGGER_PIN_A, TRIGGER_PULSE_MS);
          rewardsToA++;
        } else {
          startPulse(triggerPulse, TRIGGER_PIN_B, TRIGGER_PULSE_MS);
          rewardsToB++;
        }
        lastContactAt = now;   // the timeout starts at valve opening
        trialState = STATE_TIMEOUT;
      }
      break;

    case STATE_TIMEOUT:
      // Any contact restarts the countdown. Checking spoutTouched (not just
      // new licks) means a mouse resting on the spout keeps the timeout
      // running too, instead of sitting out the 10 s while holding on.
      if (spoutTouched) lastContactAt = now;
      if (now - lastContactAt >= TIMEOUT_MS) {
        trialState = STATE_WAIT_LICK;
      }
      break;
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
  pinMode(BONSAI_TTL_PIN, OUTPUT);

  // Both solenoid boards and Bonsai must see a clean low before anything runs.
  digitalWrite(TRIGGER_PIN_A, LOW);
  digitalWrite(TRIGGER_PIN_B, LOW);
  digitalWrite(BONSAI_TTL_PIN, LOW);

  qt_4.begin();
  baseline = qt_4.measure();

  seedRandom();
}

// ---------------------------------------------------------------------------
// Touch sensing
// ---------------------------------------------------------------------------

// Sample the spout and run the edge-triggered lick detector. Called on a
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
      onLick();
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
  // Nothing here blocks (there is no display on this board), so every timed
  // event lands within well under a millisecond of when it is due.
  servicePulse(triggerPulse);
  servicePulse(lickPulse);
  serviceTrial();

  if (millis() - lastSampleAt >= SAMPLE_INTERVAL_MS) {
    lastSampleAt = millis();
    sampleTouch();
  }
}
