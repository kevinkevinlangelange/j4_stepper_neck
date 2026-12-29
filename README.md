# j4_stepper_neck

Neck stepper driver board for the Johnny 4 robot, and the middle node of the stepper daisy chain. Runs on a bare ESP32-D0WD board (LOLIN32-Lite style, see the pin diagram). It drives the three neck steppers via STEPPERONLINE DM556TE digital step/dir drivers, relays the eye-pop value down to [j4_stepper_eyes](https://github.com/kevinkevinlangelange/j4_stepper_eyes), and reports neck/eye health back up to the receiver. Step pulses run on the ESP32 RMT peripheral via FastAccelStepper, so the CPU never blocks.

The two stepper boards were briefly consolidated onto one ESP32 (the repo was named j4_stepper for that stretch). They are split again as of v0_12: with the eyes on their own board there are enough pins to give **every limit switch its own input**, so the firmware knows exactly which endpoint was hit.

## Daisy chain

```
  j4_controller --ESP-NOW--> j4_receiver (TTGO)
                                  |  UART1 (2-way, 250000)
                                  v
                          j4_stepper_neck   (3x DM556TE)   <-- this board
                                  |  UART2 (2-way, 250000)
                                  v
                          j4_stepper_eyes   (2x TMC2209)
```

The TTGO only has one free hardware UART, so the boards are chained rather than each wired to the TTGO. This board is the relay in the middle: it takes the full packet from the receiver, keeps the neck fields, and passes the eye field downstream; status flows back the other way.

## What this board does

- Receives `nL,nR,nP,eye` from j4_receiver over UART1 (2-way)
- Drives 3 neck steppers via STEPPERONLINE DM556TE drivers (neck left, neck right, neck pivot)
- Forwards the `eye` value to j4_stepper_eyes over UART2
- Monitors six limit switches -- one per axis endpoint -- so faults name the exact switch (`NL MIN`, `NP MAX`, ...)
- Merges its own limit status with the eyes board's status and a link-alive check, and reports a single status string back upstream
- Reports the eyes-board link state as a separate `EY:<0/1>` line so the connection screens can show j4_stepper_eyes
- Filters out tiny commanded changes (per-axis threshold) so the motors do not jitter at rest

The DM556TE is a standalone driver: motor current and microstep resolution are set by DIP switches on the driver itself, and there is no telemetry bus back to the ESP32. Neck faults therefore come from the limit switches.

## Hardware

| Component | Details |
|-----------|---------|
| Microcontroller | Bare ESP32-D0WD board, LOLIN32-Lite style (no 5V pin, no GPIO 21) |
| Neck drivers | 3x STEPPERONLINE DM556TE (digital step/dir, opto-isolated inputs) |
| Level shifters | 3x SN74AHCT125N quad buffers, one per driver (3.3V STEP/DIR up to 5V) |
| Neck motors | STEPPERONLINE 17HE24-2104S (2.1A) |
| Motor supply | 24-50VDC to each DM556TE +Vdc |
| Limit switches | 6x normally-closed, one per axis endpoint |

## Link protocol

**Upstream (UART1, to/from j4_receiver):**

| Direction | Message | Meaning |
|-----------|---------|---------|
| in | `nL,nR,nP,eye\n` | neck L/R/pivot + eye-pop, all 0-3200 |
| in | `CAL\n` | run a homing/calibration pass (also forwarded to the eyes board) |
| out | `ST:<text>\n` | merged status, e.g. `ST:OK`, `ST:NL MIN`, `ST:NP MAX`, `ST:EYES OFFLINE` |
| out | `EY:<0/1>\n` | eyes-board link state (1 = alive) |

**Downstream (UART2, to/from j4_stepper_eyes):**

| Direction | Message | Meaning |
|-----------|---------|---------|
| out | `<eye>\n` | the forwarded eye-pop value (0-3200) |
| out | `CAL\n` | tell the eyes board to calibrate too |
| in | `S:<text>\n` | the eyes board's status (`S:OK`, `S:EL MIN`, ...) |

The parsers use fixed char buffers (no Arduino `String`, so no heap fragmentation). A line that does not parse is ignored.

## Status reporting

Every 200 ms the board sends one status string upstream, chosen by priority:

1. `EYES OFFLINE` -- no status from the eyes board within 800 ms
2. a neck limit fault naming the exact switch -- `NL`/`NR`/`NP` + `MIN` (home end) or `MAX` (far end); a switch is engaged or its wire is broken
3. an eye fault relayed up from the eyes board (`EL`/`ER` + token)
4. `OK`

## Limit switches and calibration

Each axis has **one normally-closed (NC) switch per endpoint** -- six inputs total. Each switch shorts its input to GND while the axis is in range: LOW = in range, HIGH = that endpoint was hit **or** its wire broke (fail-safe). `MIN` is the home end that `CAL` drives toward; `MAX` is the far end.

- The three MIN inputs sit on the input-only pins 34/36/39, which have no internal pull-up: each needs an **external 10k to 3.3V**.
- The three MAX inputs sit on ordinary GPIOs 18/19/23 and use the **internal pull-up** -- no external resistor needed.

**In normal operation** the safety check is direction-aware: an axis is stopped only when it is moving *toward* a tripped endpoint, so a stopped axis can always drive itself back off a limit.

**On a `CAL` command** each axis homes toward its MIN switch. An axis already sitting on the switch is detected immediately (the switch reads pressed) and just backs off and zeros -- the per-endpoint inputs make stall detection unnecessary on this board. Hitting the MAX switch during homing stops the axis (wrong direction or a wiring fault). The homing speed, back-off, and timeout are `#define`s at the top of `main.cpp` and **need tuning on the real mechanism**.

## DM556TE driver wiring (three identical)

### Signal inputs (opto-isolated, via the 74AHCT125 buffers)

The DM556TE inputs are optically isolated. The driver's label rates the signal inputs at 5-24V, and each input draws 7-16mA (10mA typical). The manual asks for **4-5V for a high** and 0-0.5V for a low. The ESP32's 3.3V falls short of that 4-5V, so the six STEP/DIR signals pass through three **SN74AHCT125N** quad buffers, one per driver (next section), which shift them up to about 5V. The drivers are wired **common-cathode / active-high** (the manual's Figure 3 connection: the signal drives PUL+/DIR+, PUL-/DIR- go to ground), so the pulse/direction polarity is normal. At each driver, jumper PUL- to DIR- and run one ground wire back, so each driver's signal cable is 3 wires (PUL+, DIR+, GND). Keep these signal wires away from the motor wires, and don't bundle them together (manual, section 3.1 notes):

| DM556TE terminal | Connect to |
|------------------|------------|
| PUL+ | that axis's 74AHCT125, pins 3 + 6 (1Y + 2Y, tied together) |
| PUL- | ESP32 GND |
| DIR+ | that axis's 74AHCT125, pins 8 + 11 (3Y + 4Y, tied together) |
| DIR- | ESP32 GND |
| ENA+ / ENA- | leave unconnected (driver is enabled by default) |

**Timing:** the manual requires a step pulse of at least 2.5µs and at least 5µs between a DIR change and the next step, and accepts up to 200kHz. The firmware steps at most 3200 pulses/sec. FastAccelStepper's ESP32 RMT driver (0.30.15) holds each step high for half the step period, about 156µs at full speed. Reading the library source: before toggling DIR, it waits until the step pulses in flight have finished and inserts a pause of about 200µs. Both margins are many times the minimum.

## SN74AHCT125N level shifters (U1, U2, U3)

Quad bus buffer, non-inverting, DIP-14. The AHCT family has TTL input thresholds (a high is anything above 2.0V), so the ESP32's 3.3V logic drives the inputs directly, while the outputs swing up toward VCC = 5V. **One chip per DM556TE**, all three wired identically.

**Why three chips with paired buffers:** each DM556TE opto input draws 7-16mA (10mA typical), and the DIR lines can sit high indefinitely. TI's SN74AHCT125 datasheet recommends at most 8mA per output and allows an absolute maximum of 50mA through the chip's VCC or GND pin. So every signal drives **two buffers of the same chip in parallel** (inputs tied together, outputs tied together): each buffer carries 5-8mA, inside its rating. The datasheet only guarantees the output high stays at or above 3.8V at the full 8mA with a 4.5V supply (a minimum over temperature, not a typical value). With a 5V supply and about 5mA per buffer, it sits well above that, inside the driver's 4-5V high, and the opto gets its normal current. Even the 3.8V worst case is a clean high for inputs the DM556T manual calls TTL compatible. With one driver per chip, each chip carries two optos, 32mA worst case, under the 50mA limit. Only parallel buffers inside one chip, never across two chips. (The SN74ACT125N, rated 24mA per output and 200mA per chip, would do the job with two chips and one buffer per signal, but it is hard to buy; the AHCT125 is easy to find.)

- **VCC (pin 14)** -> the same 5V feed that powers the neck board (this board breaks out no 5V header pin; its 5V comes in through the USB port, see `johnny_4_docs/POWER.md`); **GND (pin 7)** -> common ground
- **Every `/OE` pin (1, 4, 10, 13)** -> GND, so all outputs are permanently enabled
- **100nF decoupling cap** across VCC/GND of each chip (pin 14 to pin 7). It must be **ceramic**, not electrolytic: an electrolytic's internal resistance and inductance are too high to supply the chip's fast switching current. TI recommends **0.1µF (100nF, marked `104`)**; up to 470nF (`474`) also works, **X7R** dielectric preferred (holds its value over temperature and voltage; avoid Y5V/Z5U, which can lose most of their capacitance), rated **10V or more**. Mount it as close to pins 14 and 7 as possible, with the shortest leads you can: placement matters more than the exact value. Optional: one 10uF electrolytic or ceramic across 5V/GND where the 5V enters the board (electrolytic stripe to GND)
- All four buffers on every chip are used, so there are no spare inputs to tie off
- **10k pull-down on every input pair** (pins 2 + 5 to GND, and pins 9 + 12 to GND), six resistors in all. From power-on until the firmware makes the STEP/DIR GPIOs outputs (boot, reset, flashing) those pins float, and a floating CMOS input can drift or oscillate: the DM556TE counts any edge on PUL+ as a step, so the neck could twitch. The pull-down holds each input low until the ESP32 drives it. 4.7k-47k all work. None of the six GPIOs is a strapping pin, so the pull-downs cannot affect boot
- **No series resistors**, in or out: the DM556TE label rates the inputs for 5-24V signals with no external resistor, so at 5V a resistor on PUL+/DIR+ would only starve the opto (the older DM556T manual calls for 1k at 12V and 2k at 24V; that does not apply at 5V either way), and the short ESP32-to-chip wires need none

Every pin of every chip is drawn out in [SN74AHCT125N pin diagrams](#sn74ahct125n-pin-diagrams) below.

### Buffer assignments

Every chip is wired the same way:

| Chip pins | Connect to |
|-----------|------------|
| 2 + 5 (1A + 2A, tied together) | that axis's ESP32 STEP pin, plus 10k to GND |
| 3 + 6 (1Y + 2Y, tied together) | that axis's DM556TE PUL+ |
| 9 + 12 (3A + 4A, tied together) | that axis's ESP32 DIR pin, plus 10k to GND |
| 8 + 11 (3Y + 4Y, tied together) | that axis's DM556TE DIR+ |
| 1, 4, 10, 13 (/OE) | GND |
| 14 (VCC) / 7 (GND) | 5V / common GND, 100nF ceramic cap across them (up to 470nF OK) |

| Chip | Axis | STEP pin | DIR pin | Drives |
|------|------|----------|---------|--------|
| U1 | neck-left | ESP32 26 | ESP32 25 | neck-left DM556TE |
| U2 | neck-right | ESP32 33 | ESP32 32 | neck-right DM556TE |
| U3 | neck-pivot | ESP32 27 | ESP32 14 | neck-pivot DM556TE |

### Power and motor

| DM556TE terminal | Connect to |
|------------------|------------|
| +Vdc / GND | 24-50VDC motor supply (its GND common with the ESP32 GND) |
| A+ / A- | stepper phase A |
| B+ / B- | stepper phase B |

If an axis runs the wrong direction, swap that motor's A+/A- pair (or invert its DIR mapping in firmware). All grounds -- ESP32, driver signal, and motor supply -- must be common.

### DIP switch settings

Current and microstepping are set on the driver, not in firmware.

- **Current (SW1-SW3) + SW4:** for the 2.1A neck motors use the **2.1A-peak / 1.5A-RMS** row: **SW1=on, SW2=off, SW3=off**, with **SW4=on** (full current). Move up one row if you need more holding torque and the motor stays cool.
- **Microstepping (SW5-SW8):** set **3200 pulse/rev** -> **SW5=on, SW6=on, SW7=off, SW8=on**. This makes one commanded unit in firmware equal one step pulse, matching the old 16-microstep scale so all the motion numbers carry over unchanged.

## Sources

Every electrical claim above was checked against these documents (page = the number printed on the page; PDF page in brackets where it differs):

**TI SN74AHCT125**, *SNx4AHCT125 Quadruple Bus Buffer Gates With 3-State Outputs*, SCLS264R, revised February 2024: https://www.ti.com/lit/ds/symlink/sn74ahct125.pdf

| Claim | Page | Section |
|---|---|---|
| DIP-14 (N package) pin numbers | 3 | 4 Pin Configuration and Functions, Figure 4-1 |
| /OE low = buffer on, high = output off | 9 | 7.4 Function Table |
| 25mA per output, 50mA through VCC or GND (absolute max) | 5 | 5.1 Absolute Maximum Ratings |
| 8mA per output recommended; 3.3V input = high (VIH 2V); VCC 4.5-5.5V | 5 | 5.2 Recommended Operating Conditions |
| Output high at least 3.8V at 8mA, 4.5V supply | 6 | 5.4 Electrical Characteristics |
| Inputs must never float; 10k pull-down for a default low | 5, 11, 12 | 5.2 note (1); 8.2.1.2 Input Considerations; 8.4.1 Layout Guidelines |
| Two buffers of one chip with the same input may be paralleled | 11 | 8.2.1.3 Output Considerations |
| 0.1µF bypass cap, as close to the power pin as possible | 11, 12 | 8.3 Power Supply Recommendations; Figure 8-3 |

**TI SN74ACT125**, SLVSKF7, November 2025: https://www.ti.com/lit/ds/symlink/sn74act125.pdf. Page 4: 24mA per output recommended, 200mA through VCC or GND.

**STEPPERONLINE DM556T User Manual, Version 1.0** (March 2017). STEPPERONLINE's own download server refuses automated downloads, so this was read from a copy at https://forum.linuxcnc.org/media/kunena/attachments/24532/DM556T.pdf. A separate DM556TE manual could not be retrieved. The DM556T is the same driver family with the same input stage, but treat these figures as DM556T figures:

| Claim | Page | Section |
|---|---|---|
| Logic signal current 7 / 10 / 16mA (min / typ / max); 200kHz max; 2.5µs min pulse; 5µs min DIR setup | 2 [PDF 4] | 2.1 Electrical Specifications |
| Inputs TTL compatible and optically isolated | 2 [PDF 4] | 1.1 Features |
| 4-5V = high, 0-0.5V = low; step on rising edge; ENA unconnected = enabled; 1k/2k resistor only for 12V/24V logic; keep signal and motor wires apart | 4 [PDF 6] | 3.1 Connector P1 Configurations |
| Signal on PUL+/DIR+, PUL-/DIR- to ground (common-cathode) | 5 [PDF 7] | 4, Figure 3 |

**DM556TE label** (on the driver itself): "Signal (5V~24V)", "VDC: +24V~+50V", and the SW1-SW8 tables used under DIP switch settings.

## Pin assignments

| GPIO | Function |
|------|----------|
| 26 / 25 | neck-left STEP / DIR -> 74AHCT125 U1 -> DM556TE PUL+ / DIR+ |
| 33 / 32 | neck-right STEP / DIR -> 74AHCT125 U2 -> DM556TE PUL+ / DIR+ |
| 27 / 14 | neck-pivot STEP / DIR -> 74AHCT125 U3 -> DM556TE PUL+ / DIR+ |
| 4 / 13 | Upstream UART1 RX / TX -- to j4_receiver: RX from TTGO GPIO 21, TX to TTGO GPIO 22 |
| 22 / 35 | Downstream UART2 TX / RX -- to j4_stepper_eyes: TX to eyes GPIO 4, RX from eyes GPIO 13 |
| 34 | neck-left MIN limit (input-only, external 10k pull-up) |
| 36 | neck-right MIN limit (input-only, external 10k pull-up) |
| 39 | neck-pivot MIN limit (input-only, external 10k pull-up) |
| 18 | neck-left MAX limit (internal pull-up) |
| 19 | neck-right MAX limit (internal pull-up) |
| 23 | neck-pivot MAX limit (internal pull-up) |

The board is a bare ESP32-D0WD (LOLIN32-Lite style). It does **not break out GPIO 21**, so the downstream UART TX is on **GPIO 22** (which also drives the onboard LED, giving a handy downstream-activity blink). The downstream RX is on the input-only **GPIO 35**; the board has **no battery-sense pin**, so 35 is safe to use. The step/dir lines use plain bidirectional GPIOs (strapping pins 0/2/5/12/15 and flash pins 6-11 avoided). GPIO 14 (neck-pivot DIR) wiggles briefly during boot, which is harmless: a DIR change moves nothing without STEP pulses.

**Spare pins:** 16 and 17 are the only fully free ones. 0, 2, 5, 12 and 15 are boot-strapping pins: anything added on them must not pull them during reset, and **GPIO 12 in particular must never be held high at power-on** (it switches the flash to 1.8V and the board will not boot).

Limit switches are not required for normal operation, so you can wire them whenever you add them.

## Pin diagram

This matches the real pin order on the board: hold it component-side up with the
USB-C connector at the bottom. The two header rails read top-to-bottom as shown.

```
          LEFT rail                                RIGHT rail
                          +--------------+
   limit NR MIN -- 36 |   |              |   | 3V3   3.3V (limit pull-ups)
   limit NP MIN -- 39 |   |              |   | 22    DN UART2 TX -> eyes 4   (LED)
          reset -- EN |   |  ESP32-D0WD  |   | 19    limit NR MAX
   limit NL MIN -- 34 |   |  (LOLIN32-   |   | 23    limit NP MAX
 DN RX <-eyes13 -- 35 |   |   Lite style)|   | 18    limit NL MAX
     DIR neck-R -- 32 |   |              |   | 5     (free)
    STEP neck-R -- 33 |   |              |   | 17    (free)
     DIR neck-L -- 25 |   |              |   | 16    (free)
    STEP neck-L -- 26 |   |              |   | 4     UART1 RX <- TTGO 21
    STEP neck-P -- 27 |   |              |   | 0     (free / BOOT)
     DIR neck-P -- 14 |   |              |   | 2     (free)
         (free) -- 12 |   |              |   | 15    (free)
         ground -- GND|   |              |   | 13    UART1 TX -> TTGO 22
                          +---[ USB-C ]--+

   GPIO 21 is NOT present on this board, which is why the downstream TX is on 22.
   Neck STEP/DIR pins go through the three SN74AHCT125N chips (3.3V -> 5V) to the
   DM556TE drivers: see the SN74AHCT125N pin diagrams for every wire.
   Limits: one NC switch per endpoint. MIN ends (34/36/39) need external 10k
   pull-ups to 3.3V; MAX ends (18/19/23) use the internal pull-ups.
```

## SN74AHCT125N pin diagrams

All three chips, DIP-14, top view, notch at the top. Every pin is labelled with where its wire goes.

```
                                   U1: neck-left

                                   +----U----+
                         to GND -- | 1    14 | -- to 5V
   to pin 26 of j4_stepper_neck -- | 2    13 | -- to GND
   to PUL+ of neck-left DM556TE -- | 3    12 | -- to pin 25 of j4_stepper_neck
                         to GND -- | 4    11 | -- to DIR+ of neck-left DM556TE
   to pin 26 of j4_stepper_neck -- | 5    10 | -- to GND
   to PUL+ of neck-left DM556TE -- | 6     9 | -- to pin 25 of j4_stepper_neck
                         to GND -- | 7     8 | -- to DIR+ of neck-left DM556TE
                                   +---------+


                                   U2: neck-right

                                   +----U----+
                         to GND -- | 1    14 | -- to 5V
   to pin 33 of j4_stepper_neck -- | 2    13 | -- to GND
  to PUL+ of neck-right DM556TE -- | 3    12 | -- to pin 32 of j4_stepper_neck
                         to GND -- | 4    11 | -- to DIR+ of neck-right DM556TE
   to pin 33 of j4_stepper_neck -- | 5    10 | -- to GND
  to PUL+ of neck-right DM556TE -- | 6     9 | -- to pin 32 of j4_stepper_neck
                         to GND -- | 7     8 | -- to DIR+ of neck-right DM556TE
                                   +---------+


                                   U3: neck-pivot

                                   +----U----+
                         to GND -- | 1    14 | -- to 5V
   to pin 27 of j4_stepper_neck -- | 2    13 | -- to GND
  to PUL+ of neck-pivot DM556TE -- | 3    12 | -- to pin 14 of j4_stepper_neck
                         to GND -- | 4    11 | -- to DIR+ of neck-pivot DM556TE
   to pin 27 of j4_stepper_neck -- | 5    10 | -- to GND
  to PUL+ of neck-pivot DM556TE -- | 6     9 | -- to pin 14 of j4_stepper_neck
                         to GND -- | 7     8 | -- to DIR+ of neck-pivot DM556TE
                                   +---------+


Two pins with the same label are tied together on purpose (two buffers share the load).
"pin X of j4_stepper_neck" is the GPIO number printed on the ESP32 board.
Each chip: 100nF CERAMIC cap (TI's value, up to 470nF OK; X7R, 10V+, not
electrolytic) between pin 14 and pin 7, as close to the chip as possible.
Each chip: 10k from pins 2+5 to GND, 10k from pins 9+12 to GND (pull-downs).
Each DM556TE: PUL- and DIR- to GND (jumper them, one ground wire back).
All grounds common.
```

## Motion settings

Neck values match the originals: `setSpeedInHz(3200)`, `setAcceleration(16000)`, and a per-axis change threshold of 20. With each DM556TE set to 3200 pulse/rev, one commanded unit equals one pulse, so these are the same numbers as the old 16-microstep setup. The neck-left axis is mapped inverted (`(3200 - nL) / 2`).

## Building and uploading

```bash
# Build
pio run

# Upload
pio run --target upload

# Monitor serial output
pio device monitor
```

## Related projects

- **[j4_receiver](https://github.com/kevinkevinlangelange/j4_receiver)** -- the TTGO that streams `nL,nR,nP,eye` to this board and relays its status to the controller
- **[j4_stepper_eyes](https://github.com/kevinkevinlangelange/j4_stepper_eyes)** -- the eye-pop stepper board downstream of this one
