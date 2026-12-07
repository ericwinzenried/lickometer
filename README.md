# lickometer

A two-solenoid lickometer built from three Adafruit Feather M0 boards. One
board senses licks on a capacitive spout and runs the trials. On each trial it
picks one of two solenoid valves at random and triggers that valve's board.
All three boards send their own TTL line via BNC cable.

| Sketch | Upload to | Job |
|---|---|---|
| [`lick_detector/`](lick_detector/lick_detector.ino) | The spout board | Senses licks, runs the trials, triggers a solenoid board, reports every lick |
| [`solenoid_controller/`](solenoid_controller/solenoid_controller.ino) | **Both** valve boards | Opens its valve when triggered, holds the valve's open time and calibration, reports each reward |

## Parts list

### Electronics

| Qty | Part | Used for |
|---|---|---|
| 3 | [Adafruit Feather M0 Adalogger](https://www.adafruit.com/product/2796) | Lick detector and the two solenoid boards |
| 2 | [Adafruit FeatherWing OLED - 128x64 OLED Add-on For Feather - STEMMA QT / Qwiic](https://www.adafruit.com/product/4650) | Screen and buttons on each solenoid board |
| 2 | [Breakout board (OSH Park)](https://oshpark.com/shared_projects/LoxoiB0y) | One per solenoid board, carries the relay |
| 2 | [LCA715 solid-state relay](https://www.digikey.com/en/products/detail/ixys-integrated-circuits-division/LCA715/1973278) | Switches power to each solenoid |
| 2 | [6-pin chip socket](https://www.digikey.com/en/products/detail/te-connectivity-amp-connectors/1-2199298-1/5022037) | Holds each relay on its breakout board |
| 2 | [3-pin power switch (SK12D07VG3)](https://www.amazon.com/dp/B0FHQ4PT53) | Power switch on each breakout board |

### 3D-printed parts

| Qty | Part | Used for |
|---|---|---|
| 1 | [3D print design (Onshape)](https://cad.onshape.com/documents/2dba347d67691f8e1bcea292/w/1ed16729ecf5e04493496fe1/e/f608d586cdda793b70db6b57) | Printed parts for the rig |

### Fluidics

| Qty | Part | Used for |
|---|---|---|
| 2 | Solenoid valve | One per reward line |
| 2 | 10 mL syringe | Reservoir for each valve |
| — | Tubing (various) | Syringe to valve to spout |
| 2 | Tubing to luer lock adapter | Connects tubing to the needles |
| 2 | [Blunt 45° dispensing needle](https://www.amazon.com/dp/B0BZL39NPQ) | The spout outlets |

### Power

| Qty | Part | Used for |
|---|---|---|
| 1 | 1-cell battery with 2-pin JST connector | Lick detector |
| 2 | 2-cell battery with 2-pin JST connector | Solenoid boards |

### Cables and connectors

| Qty | Part | Used for |
|---|---|---|
| 2 | Right-angle 2-pin JST connector | Breakout boards |
| 2 | 2-pin JST connector | Breakout boards |
| 2 | Male-to-male 2-pin JST cable | Breakout board connections |
| 2 | Solenoid pin to JST pin board | Connects each solenoid to its JST cable |
| 3 | BNC pigtail | The three TTL outputs (lick, reward A, reward B) |
| — | Wire (various) | Connections between boards |

## How everything is connected

```mermaid
flowchart LR
    spout(["Lick spout"])
    LD["<b>Lick detector</b><br/>Feather M0"]
    SA["<b>Solenoid board A</b><br/>Feather M0 + OLED"]
    SB["<b>Solenoid board B</b><br/>Feather M0 + OLED"]
    DA["Solenoid driver A"]
    DB["Solenoid driver B"]
    VA[["Valve A"]]
    VB[["Valve B"]]
    BNC[("<b>Computer</b><br/>3 BNC inputs")]

    spout -- "capacitive touch → A2" --> LD
    LD -- "D10 → D10<br/>trigger A" --> SA
    LD -- "D12 → D10<br/>trigger B" --> SB
    SA -- "D11" --> DA --> VA
    SB -- "D11" --> DB --> VB
    VA -. "liquid" .-> spout
    VB -. "liquid" .-> spout
    LD -- "A5: every lick" --> BNC
    SA -- "A3: reward A" --> BNC
    SB -- "A3: reward B" --> BNC
```

**All three boards must share a common ground through the BNC cables.** The
trigger and TTL lines are 3.3 V logic and mean nothing without it.

### Pin-by-pin

| From | Pin | To | Signal |
|---|---|---|---|
| Spout | | Lick detector **A2** | Capacitive touch sensing |
| Lick detector | **D10** | Solenoid board A **D10** | 5 ms trigger pulse: "open valve A now" |
| Lick detector | **D12** | Solenoid board B **D10** | 5 ms trigger pulse: "open valve B now" |
| Lick detector | **A5** | BNC output 1 | 50 ms pulse on every lick |
| Solenoid board A | **D11** | Solenoid driver A | Valve A drive |
| Solenoid board A | **A3** | BNC output 2 | High while valve A is open on a reward |
| Solenoid board B | **D11** | Solenoid driver B | Valve B drive |
| Solenoid board B | **A3** | BNC output 3 | High while valve B is open on a reward |
| All boards | **GND** | BNC ground | Common reference |

Leave **A1** on the lick detector unconnected: its electrical noise seeds the
random A/B choice.

The Feather's D11 can't power a solenoid directly. It drives a relay that delivers 3V power to the solenoid.

## What a trial looks like

```mermaid
stateDiagram-v2
    direction LR
    [*] --> Waiting
    Waiting --> Delay: first lick
    Delay --> Timeout: after 2 s, trigger A (90%) or B (10%)
    Timeout --> Timeout: any spout contact restarts the 10 s
    Timeout --> Waiting: 10 s with no contact
```

1. **Waiting:** the first lick starts a trial.
2. **Delay (2 s):** licks here don't change anything. When the delay ends, the
   lick detector picks valve A or B at random and triggers that board.
3. **Timeout (10 s):** the spout must go untouched for 10 s before the next
   trial. Any contact restarts the countdown, including the licks that drink
   the reward. In practice the timeout runs from when the mouse stops drinking.

Licks are reported in every state, not just the trial-starting one.

## BNC pulses

| Line | Source | Pulse |
|---|---|---|
| Licks | Lick detector A5 | 50 ms on each lick |
| Reward A | Solenoid board A, A3 | High for the valve open time, at least 50 ms |
| Reward B | Solenoid board B, A3 | High for the valve open time, at least 50 ms |

The rising edge of each pulse is the time of the event. Software samples these
lines once per camera frame, so each pulse lasts at least 50 ms, one frame at
20 fps. A valve open time shorter than 50 ms still closes the valve on time;
only the pulse is stretched. If your camera runs slower than 20 fps,
raise `LICK_PULSE_MS` (lick detector) and `BONSAI_MIN_PULSE_MS` (solenoid
controller) to at least one frame.

Reward lines stay low during calibration and cleaning, so those valve opens
never show up as rewards.

## Settings

Lick detector, at the top of `lick_detector.ino`:

| Constant | Default | Meaning |
|---|---|---|
| `PROB_SOLENOID_A` | `0.90` | Chance a reward goes to valve A; B gets the rest |
| `LICK_TO_REWARD_DELAY_MS` | `2000` | First lick to valve opening |
| `TIMEOUT_MS` | `10000` | Contact-free time needed before the next trial |
| `LICK_PULSE_MS` | `50` | Width of each BNC pulse |
| `TOUCH_ON_THRESHOLD` / `TOUCH_OFF_THRESHOLD` | `100` / `60` | Touch sensitivity, with hysteresis |
| `RELEASE_DEBOUNCE_MS` | `100` | Release time before a new touch counts as a new lick |

Solenoid controller: the valve open time is set on the board itself (see below)
and saved to flash, so each valve can be tuned to the same drop size.

## Using a solenoid board

Each solenoid board has four screens on its OLED FeatherWing. Button **A**
cycles RUN → CAL → CLEAN → RUN.

| Screen | Buttons | What it does |
|---|---|---|
| **RUN** | B: zero counters · C: open SET | Normal operation. Shows the open time, triggers received and rewards delivered. Only this screen responds to triggers. |
| **SET** | B: − · C: + · A: save and return to RUN | Adjusts the valve open time (1–2000 ms). Hold a button to repeat; hold longer for 5 ms steps. |
| **CAL** | C: start · B: cancel | Opens the valve 100 times, 500 ms apart. Weigh what was dispensed and divide by 100 for the drop size. |
| **CLEAN** | C: open / close | Holds the valve open for flushing the line. |

## Uploading

1. Install these libraries from the Arduino Library Manager:
   - Adafruit FreeTouch Library (lick detector)
   - Adafruit SH110X and Adafruit GFX Library (solenoid controller)
   - FlashStorage_SAMD by Khoi Hoang (solenoid controller)
2. Select the **Adafruit Feather M0** board.
3. Upload `lick_detector` to the spout board.
4. Upload `solenoid_controller` to both valve boards. Before each upload, set
   `SOLENOID_LABEL` to `"A"` or `"B"` so the screen shows which valve it is.
   The label only changes what the screen shows.
5. On each solenoid board, set the open time on the SET screen and check the
   drop size on the CAL screen.

The lick detector also prints the raw touch reading over USB serial (115200
baud) every 10 ms, for tuning the touch thresholds.
