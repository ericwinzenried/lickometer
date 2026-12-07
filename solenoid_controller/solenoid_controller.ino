/*
  Solenoid controller -- one per valve in the two-solenoid lickometer

  Upload this same sketch to BOTH solenoid M0s. Each board drives one
  solenoid and has its own 128x64 OLED FeatherWing. It does no lick sensing:
  the lick detector M0 decides which valve gets each reward and sends this
  board a short trigger pulse on pin 10. On the rising edge of that pulse this
  board opens its valve for its own open time.

  Because the open time lives here, each valve is set and calibrated on its
  own screen, so two valves that aren't identical can still be tuned to the
  same drop size.

  The OLED FeatherWing has four screens:
    RUN    - normal operation; trigger/reward counters and the current open time
    SET    - adjust valve open time (B = down, C = up); saved to flash on exit
    CAL    - open the valve CAL_REPS times so you can weigh what was dispensed
    CLEAN  - latch the valve open/closed so the solenoid can be flushed

  Button A walks the main loop RUN -> CAL -> CLEAN -> RUN. SET sits off to the
  side of RUN: press C on the RUN screen to open it, and A to save and come
  straight back.

  Triggers only dispense while on the RUN screen, so a lick on the spout can't
  fire the valve in the middle of a calibration or a cleaning run.

  Bonsai gets one wire per solenoid board, on A3: it goes high when this valve
  opens on a reward and stays high for the valve open time (stretched to at
  least BONSAI_MIN_PULSE_MS so a camera-frame-sampled input can't miss it).
  It stays low during calibration and cleaning. Licks go to Bonsai on their
  own wire from the lick detector.

  ---------------------------------------------------------------------------
  Wiring (all three boards MUST share a ground)
  ---------------------------------------------------------------------------
    pin 10  <- trigger wire from the lick detector (its pin 10 for A, 12 for B)
    pin 11  -> solenoid driver
    A3      -> Bonsai input for this valve
    GND     -> lick detector GND

  ---------------------------------------------------------------------------
  Libraries to install (Arduino Library Manager)
  ---------------------------------------------------------------------------
    Adafruit SH110X          (driver for the 128x64 FeatherWing)
    Adafruit GFX Library     (pulled in by SH110X)
    FlashStorage_SAMD        (by Khoi Hoang - emulates EEPROM in SAMD flash)

  Originally created  24 Nov 2010   modified 9 Apr 2012   by Tom Igoe
  Modified by Lex Kravitz Feb 2020
  Modified by Justin Wang Jun 2024
  OLED UI, calibration and clean modes added 2026
  Split into lick detector + two solenoid controllers Dec 2026
*/

// ---------------------------------------------------------------------------
// Libraries
// ---------------------------------------------------------------------------
#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SH110X.h>
#include <FlashStorage_SAMD.h>

// The 128x64 FeatherWing is an SH1107 wired as a 64-wide x 128-tall panel;
// setRotation(1) in setup() turns it into the 128x64 landscape screen you see.
Adafruit_SH1107 display = Adafruit_SH1107(64, 128, &Wire);

// ---------------------------------------------------------------------------
// Which valve this is
// ---------------------------------------------------------------------------

// Shown in the screen headers so you can tell the two boards apart. This is
// the ONLY line that differs between the two boards: set it to "A" before
// uploading to the board wired to the lick detector's pin 10, and "B" for the
// one wired to pin 12. It is cosmetic -- leaving it wrong changes nothing
// about how the valve behaves.
const char SOLENOID_LABEL[] = "A";

// ---------------------------------------------------------------------------
// Tunable parameters
// ---------------------------------------------------------------------------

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

// Calibration run: how many times to open the valve, and how long to wait
// between opens. The gap gives the solenoid time to fully reseat and lets the
// drop clear the spout, so open N+1 starts from the same state as open 1.
const uint16_t CAL_REPS = 100;
const unsigned long CAL_INTERVAL_MS = 500;

// ---------------------------------------------------------------------------
// Pins
// ---------------------------------------------------------------------------

// Trigger input from the lick detector. Pin 10 has its own external
// interrupt line on the Feather M0, so a trigger is caught the instant it
// arrives even if the main loop is busy pushing a frame to the OLED.
const int TRIGGER_IN_PIN = 10;

// Solenoid drive pin.
const int VALVE_PIN = 11;

// Reward line to Bonsai. Rises in the same instant as the valve pin, so the
// rising edge is the moment the valve opened.
const int BONSAI_TTL_PIN = A3;

// Bonsai samples its inputs once per camera frame, so a valve open shorter
// than a frame could fall between two frames and be missed. The TTL is held
// high for at least this long (50 ms is one frame at 20 fps). For open times
// at or above this, the TTL width equals the valve open time exactly.
const unsigned long BONSAI_MIN_PULSE_MS = 50;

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
// the value has actually changed (SAMD flash is good for roughly 10k writes).
uint16_t savedValveOpenMs = DEFAULT_VALVE_OPEN_MS;

// ---------------------------------------------------------------------------
// State
// ---------------------------------------------------------------------------
//
// Anything touched by the trigger interrupt or the SysTick hook (see "Valve
// control") is volatile, so the compiler re-reads it every time instead of
// caching a stale copy in a register.

// Screens.
enum Mode { MODE_RUN, MODE_SET, MODE_CAL, MODE_CLEAN };
volatile Mode mode = MODE_RUN;

// Valve state. The open duration is captured at the moment of opening, so
// changing the open time can never stretch or cut short a drop in progress.
volatile bool valveOpen = false;
volatile bool valveLatched = false;       // CLEAN screen: held open, no timeout
volatile uint32_t valveOpenedAtUs = 0;
volatile uint32_t valveOpenDurationUs = 0;

// Bonsai TTL state. Timed separately from the valve because it may be
// stretched past the valve close (see BONSAI_MIN_PULSE_MS).
volatile bool ttlHigh = false;
volatile uint32_t ttlDurationUs = 0;

// Session counters, shown on the RUN screen. "Triggers" counts every pulse
// received on the RUN screen; "Rewards" counts the ones that actually opened
// the valve. They differ only if a trigger arrives while the valve is still
// open from the previous one.
volatile unsigned long triggerCount = 0;
volatile unsigned long rewardCount = 0;

// Calibration run state.
bool calRunning = false;
bool calFinished = false;         // true once a run completes, for the "done" message
uint16_t calCount = 0;            // opens completed so far
unsigned long calLastOpenAt = 0;  // start of the most recent open, for pacing

// Redraw bookkeeping. Pushing the framebuffer over I2C takes ~25 ms, so we
// redraw only when something has changed and never while a timed valve open
// is in progress.
volatile bool needsRedraw = true;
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

  bool reading = (digitalRead(b.pin) == LOW);
  unsigned long now = millis();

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

  if (s.signature == SETTINGS_SIGNATURE &&
      s.valveOpenMs >= VALVE_OPEN_MIN_MS && s.valveOpenMs <= VALVE_OPEN_MAX_MS) {
    valveOpenMs = s.valveOpenMs;
  } else {
    valveOpenMs = DEFAULT_VALVE_OPEN_MS;
  }
  savedValveOpenMs = valveOpenMs;
}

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
//
// The valve is touched from three places:
//   - the trigger interrupt (opens it the instant a trigger arrives),
//   - the main loop (closes it on time, runs calibration and cleaning),
//   - the SysTick hook below (a 1 ms backstop for closing it).
//
// The backstop exists because the main loop is blind for ~25 ms while a frame
// is pushed to the OLED. A trigger can land during that push; with a short
// open time (under ~25 ms) the main loop would only get round to closing the
// valve after the push finished, and the drop would come out too big. The
// SysTick interrupt fires every millisecond regardless, so it closes the valve
// within ~1 ms of its deadline even then. When the loop is free, the loop
// closes it first, to well under a millisecond.
//
// Every read-modify-write of the valve state happens with interrupts briefly
// disabled, so the three callers can never interleave. The PRIMASK save/
// restore makes these helpers safe to call from inside an interrupt, too.

// signalBonsai raises the Bonsai TTL in the same breath as the valve pin.
// Pass false for valve opens that are not rewards (calibration, cleaning).
void openValve(bool signalBonsai) {
  uint32_t primask = __get_PRIMASK();
  __disable_irq();
  digitalWrite(VALVE_PIN, HIGH);
  if (signalBonsai) digitalWrite(BONSAI_TTL_PIN, HIGH);
  valveOpen = true;
  valveOpenedAtUs = micros();
  valveOpenDurationUs = (uint32_t)valveOpenMs * 1000UL;
  if (signalBonsai) {
    ttlHigh = true;
    ttlDurationUs = max(valveOpenDurationUs, (uint32_t)(BONSAI_MIN_PULSE_MS * 1000UL));
  }
  __set_PRIMASK(primask);
}

void closeValve() {
  uint32_t primask = __get_PRIMASK();
  __disable_irq();
  digitalWrite(VALVE_PIN, LOW);
  valveOpen = false;
  valveLatched = false;
  __set_PRIMASK(primask);
}

// Close the valve once its open time has elapsed, and drop the Bonsai TTL once
// its (possibly stretched) width has elapsed.
void serviceValve() {
  uint32_t primask = __get_PRIMASK();
  __disable_irq();
  if ((valveOpen && !valveLatched) || ttlHigh) {
    // Signed comparison on purpose: inside the SysTick handler micros() can
    // read up to ~1 ms behind, which may put "now" slightly BEFORE a valve
    // that was just opened. Unsigned, that would wrap to a huge elapsed time
    // and close the valve instantly; signed, it is just a small negative.
    int32_t elapsedUs = (int32_t)(micros() - valveOpenedAtUs);
    if (valveOpen && !valveLatched && elapsedUs >= (int32_t)valveOpenDurationUs) {
      closeValve();
    }
    if (ttlHigh && elapsedUs >= (int32_t)ttlDurationUs) {
      digitalWrite(BONSAI_TTL_PIN, LOW);
      ttlHigh = false;
    }
  }
  __set_PRIMASK(primask);
}

// Called by the SAMD core from its SysTick interrupt, once per millisecond.
// Returning 0 tells the core to carry on with its normal tick handling (this
// is what keeps millis() running).
extern "C" int sysTickHook(void) {
  serviceValve();
  return 0;
}

// Trigger interrupt: the lick detector chose this valve for a reward.
void onTrigger() {
  // Only the RUN screen dispenses. On CAL and CLEAN the valve is under manual
  // control, and a trigger there would corrupt a calibration count or fire
  // the valve while you are handling it. On SET it would deliver a drop of a
  // size you are in the middle of changing.
  if (mode != MODE_RUN) return;

  triggerCount++;
  if (!valveOpen) {
    openValve(true);              // true: this one is a reward, tell Bonsai
    rewardCount++;
  }
  needsRedraw = true;
}

// ---------------------------------------------------------------------------
// Setup
// ---------------------------------------------------------------------------

void setup() {
  Serial.begin(115200);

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

  // Pulldown so an unplugged trigger wire (or the lick detector rebooting,
  // when its pins float) reads as a steady low instead of phantom triggers.
  // Attached last, so no trigger can arrive before the open time is loaded.
  pinMode(TRIGGER_IN_PIN, INPUT_PULLDOWN);
  attachInterrupt(digitalPinToInterrupt(TRIGGER_IN_PIN), onTrigger, RISING);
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
// until CAL_REPS opens have been delivered.
void serviceCalibration() {
  if (!calRunning) return;

  unsigned long now = millis();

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
// `next`. All screen changes go through here.
void goToMode(Mode next) {
  switch (mode) {
    case MODE_SET:
      saveSettingsIfChanged();
      break;
    case MODE_CAL:
      if (calRunning) stopCalibration(false);
      calFinished = false;
      break;
    case MODE_CLEAN:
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

  if (btnA.pressedEvent) {
    goToMode(modeAfterButtonA());
    return;                 // don't let the same press act on the new screen
  }

  switch (mode) {
    case MODE_RUN:
      // B resets the session counters; C opens the open-time editor.
      if (btnB.pressedEvent) {
        noInterrupts();     // the trigger interrupt also writes these
        triggerCount = 0;
        rewardCount = 0;
        interrupts();
        needsRedraw = true;
      }
      if (btnC.pressedEvent) {
        goToMode(MODE_SET);
        return;
      }
      break;

    case MODE_SET: {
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
      if (btnC.pressedEvent && !calRunning) startCalibration();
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
      // C latches the valve open, or releases it.
      if (btnC.pressedEvent) {
        if (valveOpen) {
          closeValve();
        } else {
          noInterrupts();           // set the latch before any timed close can run
          openValve(false);         // false: flushing is not a reward
          valveLatched = true;
          interrupts();
        }
        needsRedraw = true;
      }
      break;
  }
}

// ---------------------------------------------------------------------------
// Display
// ---------------------------------------------------------------------------

// Shared header: screen name plus which valve this is, with a rule under it.
void drawHeader(const char *title) {
  display.setTextSize(1);
  display.setCursor(0, 0);
  display.print(title);

  // Valve label right-aligned, so the two boards are easy to tell apart.
  display.setCursor(128 - 6 * (int)(strlen(SOLENOID_LABEL) + 6), 0);
  display.print("VALVE ");
  display.print(SOLENOID_LABEL);

  display.drawFastHLine(0, 10, 128, SH110X_WHITE);
}

void drawFooter(const char *hint) {
  display.setTextSize(1);
  display.setCursor(0, 56);
  display.print(hint);
}

void drawRunScreen() {
  drawHeader("RUN");

  display.setTextSize(2);
  display.setCursor(0, 15);
  display.print(valveOpenMs);
  display.setTextSize(1);
  display.print(" ms");

  display.setTextSize(1);
  display.setCursor(0, 34);
  display.print("Triggers: ");
  display.print(triggerCount);
  display.setCursor(0, 44);
  display.print("Rewards:  ");
  display.print(rewardCount);

  drawFooter("A:mode B:zero C:time");
}

void drawSetScreen() {
  drawHeader("SET TIME");

  display.setTextSize(3);
  display.setCursor(0, 18);
  display.print(valveOpenMs);
  display.setTextSize(1);
  display.print(" ms");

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
    display.setCursor(4, 20);   // "VALVE OPEN" = 120 px at size 2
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

  // Don't start a ~25 ms push while a timed open is in progress. (A trigger
  // can still arrive DURING a push; the SysTick backstop covers that case.)
  // The CLEAN screen is exempt: there the valve is latched open on purpose.
  if (valveOpen && mode != MODE_CLEAN) return;

  // Clear the flag before drawing, so a trigger that lands mid-draw leaves it
  // set and gets its own redraw next time round.
  needsRedraw = false;

  display.clearDisplay();
  switch (mode) {
    case MODE_RUN:   drawRunScreen();   break;
    case MODE_SET:   drawSetScreen();   break;
    case MODE_CAL:   drawCalScreen();   break;
    case MODE_CLEAN: drawCleanScreen(); break;
  }
  display.display();

  lastDrawAt = now;
}

// ---------------------------------------------------------------------------
// Main loop
// ---------------------------------------------------------------------------

void loop() {
  // Opening is handled by the trigger interrupt; closing on time is the most
  // timing-critical job left, so it runs first.
  serviceValve();

  handleButtons();
  serviceCalibration();
  updateDisplay();
}
