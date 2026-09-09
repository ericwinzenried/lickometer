/*
  Lickometer + solenoid driver, with 128x64 OLED FeatherWing UI

  Reads a capacitive touch spout on A2 and dispenses one fixed-duration
  drop per lick (edge-triggered: the mouse must break contact to earn
  another drop).

  The OLED FeatherWing adds four screens:
    RUN    - normal operation; lick/reward counters and the current open time
    SET    - adjust valve open time (B = down, C = up); saved to flash on exit
    CAL    - open the valve CAL_REPS times so you can weigh what was dispensed
    CLEAN  - latch the valve open/closed so the solenoid can be flushed

  Button A walks the main loop RUN -> CAL -> CLEAN -> RUN. SET sits off to the
  side of RUN: press C on the RUN screen to open it, and A to save and come
  straight back. That way editing the open time never dumps you somewhere else.

  Licks only dispense while on the RUN screen, so you cannot accidentally
  trigger a reward in the middle of a calibration or a cleaning run.

  Bonsai gets one wire, on pin 13: it goes high for exactly the valve open time
  on every reward delivered, and stays low during calibration and cleaning.

  Originally created  24 Nov 2010   modified 9 Apr 2012   by Tom Igoe
  Modified by Lex Kravitz Feb 2020
  Modified by Justin Wang Jun 2024
  Edge-triggered dispensing added 2026
  OLED UI, calibration and clean modes added 2026

  ---------------------------------------------------------------------------
  Libraries to install (Arduino Library Manager)
  ---------------------------------------------------------------------------
    Adafruit FreeTouch Library
    Adafruit SH110X          (driver for the 128x64 FeatherWing)
    Adafruit GFX Library     (pulled in by SH110X)
    FlashStorage_SAMD        (by Khoi Hoang - emulates EEPROM in SAMD flash)
*/

// ---------------------------------------------------------------------------
// Libraries
// ---------------------------------------------------------------------------
#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SH110X.h>
#include "Adafruit_FreeTouch.h"
#include <FlashStorage_SAMD.h>

// Capacitive touch on the spout.
Adafruit_FreeTouch qt_4 = Adafruit_FreeTouch(A2, OVERSAMPLE_64, RESISTOR_0, FREQ_MODE_HOP);

// The 128x64 FeatherWing is an SH1107 wired as a 64-wide x 128-tall panel;
// setRotation(1) in setup() turns it into the 128x64 landscape screen you see.
Adafruit_SH1107 display = Adafruit_SH1107(64, 128, &Wire);

// ---------------------------------------------------------------------------
// Tunable parameters
// ---------------------------------------------------------------------------

// How far above baseline the reading must rise to count as "spout touched".
const int TOUCH_ON_THRESHOLD = 100;

// How far the reading must fall back toward baseline before we call the spout
// "released". Making this LOWER than the on-threshold gives us hysteresis (a
// Schmitt trigger): a reading hovering right at 100 can't rattle back and
// forth across a single threshold and fake a string of licks.
const int TOUCH_OFF_THRESHOLD = 60;

// Default valve open time, in milliseconds. This is only the starting value:
// whatever you last set on the SET screen is restored from flash at boot.
const uint16_t DEFAULT_VALVE_OPEN_MS = 100;

// Limits and step sizes for the SET screen. A single button press nudges by
// one step; holding the button repeats, and holding longer jumps by the
// coarse step so you can cross a wide range without wearing out your thumb.
const uint16_t VALVE_OPEN_MIN_MS = 1;
const uint16_t VALVE_OPEN_MAX_MS = 2000;
const uint16_t VALVE_STEP_FINE = 1;
const uint16_t VALVE_STEP_COARSE = 5;

// How often the touch sensor is sampled. The old sketch used delay(10) for
// this, which also meant the valve could only be closed on a 10 ms grid --
// a 100 ms open time was really 100-110 ms. Sampling on a timer instead lets
// the main loop spin freely, so the valve close is accurate to well under a
// millisecond and the calibration below actually means something.
const unsigned long SAMPLE_INTERVAL_MS = 10;

// The spout must read "released" continuously for this long before another
// drop can be triggered. During a sustained hold, capacitive readings can dip
// momentarily; this keeps a brief dropout from re-arming the trigger.
// Set to 0 to re-arm the instant contact is lost.
const unsigned long RELEASE_DEBOUNCE_MS = 100;

// Calibration run: how many times to open the valve, and how long to wait
// between opens. The gap gives the solenoid time to fully reseat and lets the
// drop clear the spout, so open N+1 starts from the same state as open 1.
const uint16_t CAL_REPS = 100;
const unsigned long CAL_INTERVAL_MS = 500;

// ---------------------------------------------------------------------------
// Pins
// ---------------------------------------------------------------------------

// Solenoid drive pin.
const int VALVE_PIN = 11;

// Single TTL event output to Bonsai. It goes high for exactly as long as the
// solenoid is energized, so Bonsai's DigitalIn column is a direct record of
// reward delivery: one pulse per drop, the same width as the valve open time.
// Both edges are written in openValve()/closeValve() alongside the solenoid
// pin, so the two lines are coincident to within a few microseconds rather
// than being resampled on the 10 ms touch-sampling tick.
//
// Only real rewards are reported. Calibration and cleaning drive the valve
// too, but they pass signalBonsai = false so a calibration run doesn't dump
// 100 phantom rewards into your behavior file.
const int BONSAI_TTL_PIN = 13;

// Contact indicator LED. On the Feather M0, LED_BUILTIN *is* pin 13 -- the
// same pin as the TTL output -- so the old sketch had the LED and the TTL
// fighting over one pin. Pin 8 is the Feather's other (green) LED, so the
// indicator lives there and pin 13 is left as a clean TTL line.
const int LICK_LED_PIN = 8;

// FeatherWing buttons. All three are active LOW and need the internal pullup.
// Note: on a Feather M0, pin 9 is also the battery-voltage divider (A7). The
// button still works normally; you just can't read battery voltage as well.
const int BUTTON_A = 9;   // cycle screens
const int BUTTON_B = 6;   // down / cancel / no
const int BUTTON_C = 5;   // up / start / yes

// ---------------------------------------------------------------------------
// Settings stored in flash
// ---------------------------------------------------------------------------

// The signature marks the flash block as "written by this sketch". Fresh
// boards (or boards previously running something else) contain arbitrary
// bytes, and without this check we would happily load garbage as an open time.
const uint32_t SETTINGS_SIGNATURE = 0x4C49434BUL;  // "LICK"
const int SETTINGS_ADDR = 0;

struct Settings {
  uint32_t signature;
  uint16_t valveOpenMs;
};

// The live value used by the rest of the sketch. Loaded from flash in setup().
uint16_t valveOpenMs = DEFAULT_VALVE_OPEN_MS;

// What was last committed to flash, so we only spend a flash-write cycle when
// the value has actually changed. SAMD flash is good for roughly 10k writes;
// committing on every button press would burn through that in an afternoon.
uint16_t savedValveOpenMs = DEFAULT_VALVE_OPEN_MS;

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

// Set on the CLEAN screen: the valve is held open indefinitely and the timed
// close in serviceValve() is skipped until it is cleared.
bool valveLatched = false;

// When the reading first dropped below the release threshold, so we can
// require RELEASE_DEBOUNCE_MS of continuous release before re-arming.
unsigned long releasedAt = 0;

// When the touch sensor was last sampled (replaces the old delay(10)).
unsigned long lastSampleAt = 0;

// Session counters, shown on the RUN screen.
unsigned long lickCount = 0;
unsigned long rewardCount = 0;

// Screens, in the order button A cycles through them.
enum Mode { MODE_RUN, MODE_SET, MODE_CAL, MODE_CLEAN };
Mode mode = MODE_RUN;

// Calibration run state.
bool calRunning = false;
bool calFinished = false;         // true once a run completes, for the "done" message
uint16_t calCount = 0;            // opens completed so far
unsigned long calLastOpenAt = 0;  // start of the most recent open, for pacing

// Redraw bookkeeping. Pushing the framebuffer over I2C takes ~25 ms, which is
// long enough to distort a short valve pulse, so we redraw only when something
// has actually changed and never while the valve is timing out (the CLEAN
// screen is the exception -- there the valve is latched open on purpose and
// the display would otherwise freeze).
bool needsRedraw = true;
unsigned long lastDrawAt = 0;
const unsigned long MIN_REDRAW_INTERVAL_MS = 100;

// ---------------------------------------------------------------------------
// Buttons
// ---------------------------------------------------------------------------

// Timings for press detection and auto-repeat while a button is held.
const unsigned long BTN_DEBOUNCE_MS = 25;
const unsigned long BTN_REPEAT_DELAY_MS = 450;   // hold this long before repeating
const unsigned long BTN_REPEAT_RATE_MS = 90;     // then one repeat this often
const unsigned long BTN_ACCEL_AFTER_MS = 2000;   // held this long -> coarse steps

struct Button {
  uint8_t pin;
  bool stableState;           // debounced level: true = pressed
  bool lastReading;           // most recent raw read, for debouncing
  unsigned long lastChangeAt; // when lastReading last flipped
  unsigned long pressedAt;    // when the debounced press began
  unsigned long lastRepeatAt; // when the last auto-repeat fired
  bool pressedEvent;          // one-shot: set on the press edge
  bool repeatEvent;           // one-shot: set on each auto-repeat tick
};

Button btnA = {BUTTON_A, false, false, 0, 0, 0, false, false};
Button btnB = {BUTTON_B, false, false, 0, 0, 0, false, false};
Button btnC = {BUTTON_C, false, false, 0, 0, 0, false, false};

// Debounce one button and update its press/repeat events. Called every loop.
void updateButton(Button &b) {
  b.pressedEvent = false;
  b.repeatEvent = false;

  // Active LOW: the pin sits high via the internal pullup and is pulled to
  // ground when the button is down.
  bool reading = (digitalRead(b.pin) == LOW);
  unsigned long now = millis();

  // Any change restarts the debounce window; only a level that survives the
  // whole window is accepted as real.
  if (reading != b.lastReading) {
    b.lastReading = reading;
    b.lastChangeAt = now;
  }

  if ((now - b.lastChangeAt) >= BTN_DEBOUNCE_MS && reading != b.stableState) {
    b.stableState = reading;
    if (reading) {
      b.pressedEvent = true;
      b.pressedAt = now;
      b.lastRepeatAt = now + BTN_REPEAT_DELAY_MS;  // first repeat is delayed
    }
  }

  // Auto-repeat while held, so you can run the open time up without tapping.
  if (b.stableState && (now - b.pressedAt) >= BTN_REPEAT_DELAY_MS &&
      (now - b.lastRepeatAt) >= BTN_REPEAT_RATE_MS) {
    b.repeatEvent = true;
    b.lastRepeatAt = now;
  }
}

// True once a button has been held long enough to switch to coarse steps.
bool heldLongEnoughForCoarse(const Button &b) {
  return b.stableState && (millis() - b.pressedAt) >= BTN_ACCEL_AFTER_MS;
}

// ---------------------------------------------------------------------------
// Flash-backed settings
// ---------------------------------------------------------------------------

void loadSettings() {
  Settings s;
  EEPROM.get(SETTINGS_ADDR, s);

  // Only trust the stored value if this sketch wrote it and it is in range.
  if (s.signature == SETTINGS_SIGNATURE &&
      s.valveOpenMs >= VALVE_OPEN_MIN_MS && s.valveOpenMs <= VALVE_OPEN_MAX_MS) {
    valveOpenMs = s.valveOpenMs;
  } else {
    valveOpenMs = DEFAULT_VALVE_OPEN_MS;
  }
  savedValveOpenMs = valveOpenMs;
}

// Write the open time to flash, but only if it changed since the last commit.
void saveSettingsIfChanged() {
  if (valveOpenMs == savedValveOpenMs) return;

  Settings s = {SETTINGS_SIGNATURE, valveOpenMs};
  EEPROM.put(SETTINGS_ADDR, s);
  EEPROM.commit();          // FlashStorage_SAMD buffers writes; commit is what burns them
  savedValveOpenMs = valveOpenMs;
}

// ---------------------------------------------------------------------------
// Valve control
// ---------------------------------------------------------------------------

// Energize the solenoid and remember when, so serviceValve() can close it on
// time. signalBonsai raises the TTL line in the same breath as the valve pin,
// which is what makes the pulse Bonsai sees exactly as wide as the valve open.
// Pass false for valve opens that are not rewards (calibration, cleaning).
void openValve(bool signalBonsai) {
  digitalWrite(VALVE_PIN, HIGH);
  if (signalBonsai) digitalWrite(BONSAI_TTL_PIN, HIGH);
  valveOpen = true;
  valveOpenedAt = millis();
}

void closeValve() {
  digitalWrite(VALVE_PIN, LOW);
  // Unconditional: if the TTL was never raised this is a harmless no-op, and
  // it guarantees the line can't be left stranded high by any exit path.
  digitalWrite(BONSAI_TTL_PIN, LOW);
  valveOpen = false;
  valveLatched = false;
}

// Close the valve once its open time has elapsed. Called every loop rather
// than using delay(), so touch sampling and serial logging keep running during
// a drop -- and so the close happens within microseconds of the deadline.
void serviceValve() {
  if (valveOpen && !valveLatched && (millis() - valveOpenedAt >= valveOpenMs)) {
    closeValve();
  }
}

// ---------------------------------------------------------------------------
// Setup
// ---------------------------------------------------------------------------

void setup() {
  Serial.begin(115200);

  pinMode(LICK_LED_PIN, OUTPUT);
  pinMode(VALVE_PIN, OUTPUT);
  pinMode(BONSAI_TTL_PIN, OUTPUT);

  // Make sure the solenoid is de-energized and Bonsai sees a clean low before
  // anything else runs.
  digitalWrite(VALVE_PIN, LOW);
  digitalWrite(BONSAI_TTL_PIN, LOW);

  pinMode(BUTTON_A, INPUT_PULLUP);
  pinMode(BUTTON_B, INPUT_PULLUP);
  pinMode(BUTTON_C, INPUT_PULLUP);

  // 0x3C is the fixed I2C address of the 128x64 FeatherWing.
  display.begin(0x3C, true);
  display.setRotation(1);                 // landscape: 128 wide x 64 tall
  Wire.setClock(400000);                  // fast-mode I2C keeps refreshes short
  display.clearDisplay();
  display.setTextColor(SH110X_WHITE);
  display.display();

  loadSettings();

  qt_4.begin();
  baseline = qt_4.measure();
}

// ---------------------------------------------------------------------------
// Touch sensing and reward delivery
// ---------------------------------------------------------------------------

// Sample the spout, run the edge-triggered lick state machine, and dispense
// when appropriate. Called on a fixed SAMPLE_INTERVAL_MS cadence.
void sampleTouch() {
  counter++;
  result = qt_4.measure();

  // The raw touch value still goes out over serial for tuning and offline
  // records.
  Serial.println(result);

  // Signal strength above the rolling baseline; both thresholds compare to this.
  int delta = result - baseline;

  // The LED mirrors contact (not the valve), so you can watch a sustained hold
  // on the spout and confirm that only the first moment dispenses.
  digitalWrite(LICK_LED_PIN, delta > TOUCH_ON_THRESHOLD ? HIGH : LOW);

  if (!spoutTouched) {
    // Not currently in contact: look for the rising edge that starts a lick,
    // but only once the spout has been clear long enough to re-arm.
    if (delta > TOUCH_ON_THRESHOLD &&
        (millis() - releasedAt >= RELEASE_DEBOUNCE_MS)) {
      spoutTouched = true;
      lickCount++;
      needsRedraw = true;

      // Only the RUN screen dispenses. On the CAL and CLEAN screens the valve
      // is under manual control, and a stray touch there would either corrupt
      // a calibration count or fire the valve while you are handling it.
      if (mode == MODE_RUN && !valveOpen) {
        openValve(true);              // true: this one is a reward, tell Bonsai
        rewardCount++;
      }
    }
  } else {
    // In contact: hold off on any further dispensing until the reading falls
    // back below the lower (release) threshold.
    if (delta < TOUCH_OFF_THRESHOLD) {
      spoutTouched = false;
      releasedAt = millis();          // start the re-arm timer
      needsRedraw = true;
    }
  }

  // Nothing to do for the TTL line here: it is driven directly by
  // openValve()/closeValve(), so its pulse width matches the solenoid exactly
  // instead of being rounded to this 10 ms sampling tick.

  // Periodically re-baseline for sensor drift, but only while the spout is
  // clear, so a mouse resting on the spout can never be absorbed into the
  // baseline (which would silently disarm the lickometer). At a 10 ms sample
  // interval, 20000 samples is about 200 seconds.
  if ((counter > 20000) && !spoutTouched && (delta < 10)) {
    baseline = qt_4.measure();
    counter = 0;
  }
}

// ---------------------------------------------------------------------------
// Calibration run
// ---------------------------------------------------------------------------

void startCalibration() {
  calRunning = true;
  calFinished = false;
  calCount = 0;
  // Back-date the pacing timer so the first open happens immediately.
  calLastOpenAt = millis() - CAL_INTERVAL_MS;
  needsRedraw = true;
}

void stopCalibration(bool completed) {
  calRunning = false;
  calFinished = completed;
  if (valveOpen) closeValve();      // never leave the solenoid energized on abort
  needsRedraw = true;
}

// Non-blocking driver for the calibration run: one open every CAL_INTERVAL_MS
// until CAL_REPS opens have been delivered. Written as a state machine so the
// display, buttons and serial logging all keep working during the ~50 s run.
void serviceCalibration() {
  if (!calRunning) return;

  unsigned long now = millis();

  // Wait for the valve to close and the inter-trial gap to elapse, then fire
  // the next open. serviceValve() handles the close itself.
  if (!valveOpen && (now - calLastOpenAt >= CAL_INTERVAL_MS)) {
    if (calCount >= CAL_REPS) {
      stopCalibration(true);
      return;
    }
    openValve(false);               // false: calibration opens are not rewards
    calLastOpenAt = now;
    calCount++;
    needsRedraw = true;
  }
}

// ---------------------------------------------------------------------------
// Button handling per screen
// ---------------------------------------------------------------------------

// Leave the current screen, cleaning up whatever it was doing, and land on
// `next`. All screen changes go through here so no screen can be abandoned
// with a calibration half-run or the solenoid still energized.
void goToMode(Mode next) {
  switch (mode) {
    case MODE_SET:
      // Leaving the SET screen is what commits the new open time to flash.
      saveSettingsIfChanged();
      break;
    case MODE_CAL:
      if (calRunning) stopCalibration(false);
      calFinished = false;
      break;
    case MODE_CLEAN:
      // Never walk away from this screen with the solenoid still energized.
      if (valveOpen) closeValve();
      break;
    default:
      break;
  }

  mode = next;
  needsRedraw = true;
}

// Where button A goes from each screen. RUN, CAL and CLEAN form the main loop;
// SET is a detour off RUN, so A returns there rather than continuing onward.
Mode modeAfterButtonA() {
  switch (mode) {
    case MODE_RUN:   return MODE_CAL;
    case MODE_CAL:   return MODE_CLEAN;
    case MODE_CLEAN: return MODE_RUN;
    case MODE_SET:   return MODE_RUN;
  }
  return MODE_RUN;
}

// Nudge the open time, clamping to the configured range.
void adjustValveOpenMs(int32_t deltaMs) {
  int32_t next = (int32_t)valveOpenMs + deltaMs;
  if (next < VALVE_OPEN_MIN_MS) next = VALVE_OPEN_MIN_MS;
  if (next > VALVE_OPEN_MAX_MS) next = VALVE_OPEN_MAX_MS;
  valveOpenMs = (uint16_t)next;
  needsRedraw = true;
}

void handleButtons() {
  updateButton(btnA);
  updateButton(btnB);
  updateButton(btnC);

  // Button A always means "leave this screen", from every screen.
  if (btnA.pressedEvent) {
    goToMode(modeAfterButtonA());
    return;                 // don't let the same press act on the new screen
  }

  switch (mode) {
    case MODE_RUN:
      // B resets the session counters; C opens the open-time editor.
      if (btnB.pressedEvent) {
        lickCount = 0;
        rewardCount = 0;
        needsRedraw = true;
      }
      if (btnC.pressedEvent) {
        goToMode(MODE_SET);
        return;
      }
      break;

    case MODE_SET: {
      // A press moves one fine step; holding repeats, and a long hold switches
      // to coarse steps so a big change doesn't take forever.
      if (btnB.pressedEvent) adjustValveOpenMs(-(int32_t)VALVE_STEP_FINE);
      if (btnC.pressedEvent) adjustValveOpenMs(+(int32_t)VALVE_STEP_FINE);

      if (btnB.repeatEvent) {
        adjustValveOpenMs(-(int32_t)(heldLongEnoughForCoarse(btnB) ? VALVE_STEP_COARSE : VALVE_STEP_FINE));
      }
      if (btnC.repeatEvent) {
        adjustValveOpenMs(+(int32_t)(heldLongEnoughForCoarse(btnC) ? VALVE_STEP_COARSE : VALVE_STEP_FINE));
      }
      break;
    }

    case MODE_CAL:
      // C starts a run (or clears the "done" message); B cancels a run.
      if (btnC.pressedEvent) {
        if (calRunning) {
          // ignore: C during a run would otherwise restart the count
        } else {
          startCalibration();
        }
      }
      if (btnB.pressedEvent) {
        if (calRunning) {
          stopCalibration(false);
        } else if (calFinished) {
          calFinished = false;      // dismiss the summary
          needsRedraw = true;
        }
      }
      break;

    case MODE_CLEAN:
      // C latches the valve open, or releases it. The latch bypasses the timed
      // close so the valve stays open for as long as you need to flush it.
      if (btnC.pressedEvent) {
        if (valveOpen) {
          closeValve();
        } else {
          openValve(false);         // false: flushing is not a reward
          valveLatched = true;
        }
        needsRedraw = true;
      }
      break;
  }
}

// ---------------------------------------------------------------------------
// Display
// ---------------------------------------------------------------------------

// Shared header: screen name across the top with a rule under it.
void drawHeader(const char *title) {
  display.setTextSize(1);
  display.setCursor(0, 0);
  display.print(title);
  display.drawFastHLine(0, 10, 128, SH110X_WHITE);
}

// Shared footer: what the buttons do on this screen.
void drawFooter(const char *hint) {
  display.setTextSize(1);
  display.setCursor(0, 56);
  display.print(hint);
}

void drawRunScreen() {
  drawHeader("RUN");

  // Open time gets the large font -- it is the number you check at a glance.
  display.setTextSize(2);
  display.setCursor(0, 15);
  display.print(valveOpenMs);
  display.setTextSize(1);
  display.print(" ms");

  display.setTextSize(1);
  display.setCursor(0, 34);
  display.print("Licks:   ");
  display.print(lickCount);
  display.setCursor(0, 44);
  display.print("Rewards: ");
  display.print(rewardCount);

  // A filled marker in the corner while the spout is being touched.
  if (spoutTouched) display.fillCircle(120, 20, 5, SH110X_WHITE);

  drawFooter("A:mode B:zero C:time");
}

void drawSetScreen() {
  drawHeader("SET OPEN TIME");

  display.setTextSize(3);
  display.setCursor(0, 18);
  display.print(valveOpenMs);
  display.setTextSize(1);
  display.print(" ms");

  // Remind you that the value is not committed until you leave the screen.
  if (valveOpenMs != savedValveOpenMs) {
    display.setCursor(0, 45);
    display.print("unsaved");
  }

  drawFooter("A:save+run B:- C:+");
}

void drawCalScreen() {
  drawHeader("CALIBRATE");

  display.setTextSize(1);
  display.setCursor(0, 15);
  display.print(CAL_REPS);
  display.print(" opens @ ");
  display.print(valveOpenMs);
  display.print("ms");

  if (calRunning) {
    // Count plus a progress bar, so you can see it moving from across the rig.
    display.setTextSize(2);
    display.setCursor(0, 27);
    display.print(calCount);
    display.print("/");
    display.print(CAL_REPS);

    display.drawRect(0, 45, 128, 8, SH110X_WHITE);
    uint16_t fill = (uint32_t)calCount * 126 / CAL_REPS;
    display.fillRect(1, 46, fill, 6, SH110X_WHITE);

    drawFooter("B:cancel");
  } else if (calFinished) {
    display.setTextSize(1);
    display.setCursor(0, 28);
    display.print("Done: ");
    display.print(CAL_REPS);
    display.print(" opens");
    display.setCursor(0, 40);
    display.print("Weigh, divide by ");
    display.print(CAL_REPS);

    drawFooter("A:mode C:run again");
  } else {
    display.setTextSize(1);
    display.setCursor(0, 30);
    display.print("Ready. Place a tube");
    display.setCursor(0, 40);
    display.print("under the spout.");

    drawFooter("A:mode  C:start");
  }
}

void drawCleanScreen() {
  drawHeader("CLEAN");

  if (valveOpen) {
    // Inverted block: unmistakable from across the room that the valve is live.
    display.fillRect(0, 16, 128, 24, SH110X_WHITE);
    display.setTextColor(SH110X_BLACK);
    display.setTextSize(2);
    // "VALVE OPEN" is 10 characters, and size-2 text is 12 px wide per
    // character, so the string is 120 px of the 128 px width. x = 4 centers it
    // with 4 px to spare; anything larger runs off the right edge.
    display.setCursor(4, 20);
    display.print("VALVE OPEN");
    display.setTextColor(SH110X_WHITE);

    display.setTextSize(1);
    display.setCursor(0, 44);
    display.print("Held open until C");

    drawFooter("C:close");
  } else {
    display.setTextSize(1);
    display.setCursor(0, 20);
    display.print("Valve closed.");
    display.setCursor(0, 34);
    display.print("C holds it open for");
    display.setCursor(0, 44);
    display.print("flushing the line.");

    drawFooter("A:run  C:open");
  }
}

void updateDisplay() {
  if (!needsRedraw) return;

  unsigned long now = millis();
  if (now - lastDrawAt < MIN_REDRAW_INTERVAL_MS) return;

  // Pushing the buffer over I2C takes ~25 ms and would stretch a short pulse,
  // so a timed valve open always wins over a redraw. The CLEAN screen is
  // exempt: there the valve is latched open deliberately and has no deadline.
  if (valveOpen && mode != MODE_CLEAN) return;

  display.clearDisplay();
  switch (mode) {
    case MODE_RUN:   drawRunScreen();   break;
    case MODE_SET:   drawSetScreen();   break;
    case MODE_CAL:   drawCalScreen();   break;
    case MODE_CLEAN: drawCleanScreen(); break;
  }
  display.display();

  lastDrawAt = now;
  needsRedraw = false;
}

// ---------------------------------------------------------------------------
// Main loop
// ---------------------------------------------------------------------------

void loop() {
  // The loop now spins as fast as it can and each job decides when it is due.
  // Closing the valve on time is the most timing-critical job, so it runs
  // first and is never gated behind a sample interval or a screen refresh.
  serviceValve();

  handleButtons();
  serviceCalibration();

  // Touch sampling on a fixed cadence, replacing the old delay(10).
  if (millis() - lastSampleAt >= SAMPLE_INTERVAL_MS) {
    lastSampleAt = millis();
    sampleTouch();
  }

  // A periodic nudge so the RUN screen's touch indicator stays honest even if
  // nothing else marked the display dirty.
  if (mode == MODE_RUN && (millis() - lastDrawAt >= 500)) needsRedraw = true;

  updateDisplay();
}
