# FC rev A: first power-up checklist

For the 2 assembled boards ordered from JLCPCB on 2026-12-18. Do board 1 up to the end of stage 4,
then board 2, then go on to the firmware stages with board 1. Design values are from
[FC_HARDWARE.md](FC_HARDWARE.md) and `hw/kicad/gen/design.py`. The pass limits are ours, set from the
design values; nothing here has been measured on a real board yet.

Derek does the handling, probing and plugging in. Claude guides each step in chat, fills in the results
and does the flashing and log reading.

## Rules for the whole checklist

1. **Nothing is ever plugged into the ESC connector (J5, "ESC", bottom side).** No ESC, no motors, no
   props anywhere in this checklist. That is stage D4 and needs Derek's explicit OK each time.
2. **The UBEC is not soldered to anything until it passes stage 3.**
3. **Stop and unplug at once** if: anything smells, smokes or is too hot to keep a finger on; the current
   is over 0.2 A with nothing plugged in; or a reading is outside its limit. Do not carry on to
   "see if it clears". Tell Claude the reading.
4. Always unplug all power before soldering, measuring resistance, or plugging and unplugging connectors.
5. Work on a non-conductive surface. Touch something grounded before handling the board.

## Where to measure

Hold the board with the "FRONT ^" arrow pointing away from you.

| Point | Where | Side |
|---|---|---|
| **GND** | Large square pad labelled GND, rear right. Second choice: hole 2 of the empty 9-hole row | top |
| **5V_IN** | Large square pad labelled +5V, rear right | top |
| **3V3** | Hole 1 (square pad, left end) of the empty 9-hole row near the rear | top |
| **5V_MAIN** | Round pad labelled BUZ+ | bottom |
| **3V3_IMU** | Small round pad labelled 3V3I | bottom |
| 5V to GPS and receiver | GPS connector pin 1 (left end seen from the top). RC pin 1 is the same supply | top |
| 5V to Remote ID and sync | RID connector pin 1 (end nearest the front) | top |
| 3V3 to sync | SYNC connector pin 2, second from the right. Pin 1 beside it is 5 V: **do not bridge them** | top |
| Battery sense | ESC connector pin 2, next to the pin marked 1 | bottom |

For connector pins, touch the solder joint behind the connector with a fine probe. Never push a probe
into the socket.

---

## Stage 0: while the boards are being made

- [x] **JLCPCB's placement drawing** arrives: give it to Claude before approving it. Check the connectors
  (J2, J4–J11), eFuse (U2), IMU (U6), USB protection parts (U3, U8–U11), MCU (U1), LEDs (D1, D2) and
  diodes (D3–D7), and have JLCPCB confirm the barometer (U7) pin 1.
  *Checked 2026-12-21, all correct.* JLCPCB confirmed in chat (order SMT026121863787): U7 pin 1 is at the
  upper right with SYNC/JETSON at the top, no rotation needed. Chat and placement pictures:
  `hw/kicad/fab/jlcpcb_confirmation/`.
- [ ] **Tools on hand:** multimeter with fine probes, USB-C data cable, USB power meter (strongly
  recommended: it shows the current at first power), magnifier or phone camera, soldering iron, 22 AWG wire.
- [ ] **A way to load firmware.** Two routes:
  - *USB (planned):* the MCU's built-in loader. Needs a loader program on the PC, which is not installed.
  - *SWD (backup):* a standalone ST-LINK or similar probe plus a TC2030-NL cable. The probe on our Nucleo
    board is not meant for programming other boards.
- [ ] **Check the USB route on the Nucleo first.** The built-in loader also listens on serial pins, and two
  of ours, PA10 and PB15, each drive an LED through 1 kΩ. There is a user report of a custom H743 board whose
  loader failed with PB15 held low. An LED does not hold it fully low, so it may be fine: copy it on the
  Nucleo (LED + 1 kΩ from the pin to GND) and see whether the USB loader still appears. If it does not, get
  the SWD probe before the boards arrive. Workaround on the board: lift R2 and R3.
- [x] **Bring-up firmware for rev A is written** (2026-12-18): `fc_bringup`, see `hal/stm32h7/README.md`.
  Its Nucleo version runs on the Nucleo (next line); the rev A version waits for the boards. (The Nucleo firmware `fc_d1` will
  not do: it reads the IMU over I2C, uses other LED pins and expects the Nucleo's clock signal.)
- [x] **Tried on the Nucleo** (2026-12-19, `fc_bringup_nucleo.bin`, second cable in CN13, plugged in only
  while the board has power): USB log and commands, 480 MHz, 3.3 V reading, barometer, compass and GPS fix
  work. Not testable there: IMU over SPI, crystal, SD card, buzzer, the other voltages. Receiver: not
  connected, so not tested. In the Nucleo's summary 5.10, 6.1 and 7.4 show FAIL, as expected.

## Stage 1: look, no power

| # | Check | Pass | Board 1 | Board 2 |
|---|---|---|---|---|
| 1.1 | Photo of both sides, sharp enough to read part markings | sent to Claude | | |
| 1.2 | Edge strips removed, no cracked edge or lifted part | yes | | |
| 1.3 | MCU pins: no solder bridges, all four sides | none | | |
| 1.4 | USB-C and the small connectors: no bridges, straight, shells soldered | none | | |
| 1.5 | Pin 1 of U1, U2, U6, U7 and direction of D1, D2, D4, D5 against the assembly drawing | match; U7: black dot upper right, two tiny holes lower right, with SYNC/JETSON at the top | | |
| 1.6 | Not fitted, as intended: J3 (9 holes), J1 (SWD pads), R15, R17 | empty | | |
| 1.7 | microSD card slides in, clicks and comes out again (then leave it out) | yes | | |

## Stage 2: resistance, no power

Nothing plugged in. Meter on ohms, **black probe on GND**, red on the point. Capacitors charge from the
meter, so wait until the reading settles. Write down the value even when it passes: the two boards should
be close to each other, and a large difference is a warning in itself.

| # | Red probe on | Expect | Stop if | Board 1 | Board 2 |
|---|---|---|---|---|---|
| 2.1 | 5V_IN | hundreds of kΩ (about 940 kΩ by design) | under 10 kΩ | | |
| 2.2 | 5V_MAIN | several kΩ, at most about 20 kΩ | under 1 kΩ | | |
| 2.3 | 3V3 | above 1 kΩ | under 200 Ω | | |
| 2.4 | 3V3_IMU | above 1 kΩ | under 200 Ω | | |
| 2.5 | 5V to GPS and receiver | above 1 kΩ | under 200 Ω | | |
| 2.6 | 5V to Remote ID and sync | above 1 kΩ | under 200 Ω | | |
| 2.7 | 3V3 to sync | above 1 kΩ | under 200 Ω | | |
| 2.8 | Battery sense | 110 kΩ ± 5 kΩ | anything else | | |
| 2.9 | Metal ring of each mounting hole | open | any reading | | |
| 2.10 | Red on 5V_IN, **black on 5V_MAIN** | above 10 kΩ | under 1 kΩ | | |

"Expect" for 2.3–2.7 is a judgement, because the chips' own leakage is not in the datasheets. A reading
between the two limits means compare with the other board before going on.

## Stage 3: the UBEC on its own

The UBEC has a 5 V and a 12 V setting. The board is designed to survive 12 V, but do not test that.
Nothing here is connected to the FC or the ESC.

- [ ] 3.1 Set the UBEC to **5 V**. Look at the jumper or switch, do not trust the packaging.
- [ ] 3.2 Power its input from a bench supply, or from a pack through the smoke stopper. Output wires apart
  and insulated.

| # | Check | Pass | Result |
|---|---|---|---|
| 3.3 | Output, no load | **4.9–5.2 V** | |
| 3.4 | Polarity: which wire is + | marked with tape | |
| 3.5 | Output with about 1 A load (4.7–5.1 Ω, 10 W resistor; it gets hot) | 4.8–5.2 V | |
| 3.6 | Off and on five times, no load, reading each time | 4.9–5.2 V every time | |

**Above 5.2 V: do not use it.** The board's input protection may start limiting from 5.25 V.

## Stage 4: first power

### 4A. From USB, nothing else plugged in

Use a plain USB charger or a powered hub with the USB meter in line, not the laptop. No SD card.
The MCU is blank, so no LED is expected.

- [ ] 4.1 Plug in and watch the meter and the board for 10 seconds. Feel U1, U2, U4, U5 and L1.

| # | Check | Pass | Board 1 | Board 2 |
|---|---|---|---|---|
| 4.2 | USB current | under 0.1 A expected, **unplug over 0.2 A** | | |
| 4.3 | 5V_MAIN | 4.4–5.0 V (USB less about 0.3 V in diode D4) | | |
| 4.4 | 3V3 | 3.20–3.43 V (3.31 V by design) | | |
| 4.5 | 3V3_IMU | 3.23–3.37 V | | |
| 4.6 | 5V to GPS and receiver | within 0.1 V of 4.3 | | |
| 4.7 | 5V to Remote ID and sync | within 0.1 V of 4.3 | | |
| 4.8 | 3V3 to sync | within 0.1 V of 4.4 | | |
| 4.9 | 5V_IN (must not be fed back from USB) | under 0.5 V | | |
| 4.10 | ESC connector pins 3, 4, 5, 6 (motor signals, idle) | each close to 3V3 | | |
| 4.11 | After 5 minutes: parts by touch | none hot | | |

### 4B. From the UBEC, USB unplugged

- [ ] 4.12 Unplug USB. Solder the UBEC output to the +5V and GND pads. **Check polarity twice**, then repeat
  2.1 and check there is no bridge between the pads.
- [ ] 4.13 Power the UBEC as in stage 3 (bench supply, or pack through the smoke stopper).

| # | Check | Pass | Board 1 | Board 2 |
|---|---|---|---|---|
| 4.14 | 5V_IN | 4.9–5.2 V | | |
| 4.15 | 5V_MAIN | within 0.1 V of 4.14 | | |
| 4.16 | 3V3 | 3.20–3.43 V | | |
| 4.17 | 3V3_IMU | 3.23–3.37 V | | |
| 4.18 | USB on as well: 5V_MAIN and 3V3 unchanged, nothing hot | yes | | |
| 4.19 | UBEC off, USB still on: 3V3 stays in range | yes | | |

For board 2 the UBEC can be skipped until it is needed: a bench supply at 5.0 V on the pads does the same.

## Stage 5: load the firmware

The firmware is `build/arm/hal/stm32h7/fc_bringup.bin`. It runs from the board's own crystal, logs over USB
(one cable does everything) and **leaves the four motor pins (PE9, PE11, PE13, PE14) as plain inputs: there
is no motor code in it**. `tools\fc_log.ps1` reads the log; `-Send c` prints which of the checks below have
passed so far. The same log comes out of the SYNC connector (pin 4, 3.3 V serial, 921600) if USB fails.

- [ ] 5.1 Everything unplugged, including GPS and receiver: the built-in loader listens on serial lines too.
- [ ] 5.2 **Hold BOOT while plugging in USB**, then let go. (Pressing RESET with BOOT held should also work,
  but users report it is less reliable on this chip.)
- [ ] 5.3 The PC shows a new USB device (the STM32 loader). If not: other cable, other port, then SWD.
- [ ] 5.4 Claude flashes and verifies the image, then presses on with a replug, BOOT not held.

| # | Check | Pass | Board 1 | Board 2 |
|---|---|---|---|---|
| 5.5 | Green LED blinks; red LED goes off once the IMU and barometer run | yes | | |
| 5.6 | Log appears over USB | yes | | |
| 5.7 | Clock line in the log | 480 MHz, **source HSE** (HSI means the crystal did not start) | | |
| 5.8 | RESET button restarts the log | yes | | |
| 5.9 | 4.10 again with firmware running | still close to 3V3, steady | | |
| 5.10 | 5 V sense in the log against the meter on 5V_MAIN | within 0.1 V | | |

## Stage 6: sensors and connectors, one at a time

Unplug power before each new connection. Do them in this order, so a fault points to one thing.

| # | Check | Pass | Board 1 | Board 2 |
|---|---|---|---|---|
| 6.1 | IMU answers | accel id 0x1E, gyro id 0x0F | | |
| 6.2 | IMU at rest, level | about 9.81 m/s² in total, gyro near 0 | | |
| 6.3 | Gyro data-ready | 2 kHz, 0 late, 0 bus errors for 1 minute | | |
| 6.4 | **IMU directions** | all rows of the table below right | | |
| 6.5 | Barometer answers and reads sensibly | id 0x50, 50 readings a second, drops when lifted 1 m (about 12 Pa) | | |
| 6.6 | SD card (over 2 GB): command `s` writes one block, reads it back, restores it | "write test: ok" | | |
| 6.7 | Buzzer on BUZ+ / BUZ−: command `b` | beeps | | |
| 6.8 | GPS + compass | module answers, compass id found, fix near a window | | |
| 6.9 | Receiver, **radio on, ESC not connected** | channels move, switches right | | |
| 6.10 | Radio off | log shows failsafe | | |

IMU directions. The chip is turned on this board: chip −Y is forward, −X is right, −Z is down. The
firmware must convert that, and these are the values **after** conversion:

| Do this | Log must show |
|---|---|
| Level, top side up | z about −9.81, x and y about 0 |
| Front edge pointing straight up | x about **+9.81** |
| Right edge pointing straight down | y about **−9.81** |
| Tip the front edge up | pitch rate (y) positive while moving |
| Roll the right edge down | roll rate (x) positive while moving |
| Turn clockwise seen from above | yaw rate (z) positive while moving |

A wrong sign here would make the quad flip on take-off, so a wrong row stops everything until the firmware
is fixed and the whole table is repeated.

## Stage 7: soak and sign-off

- [ ] 7.1 **10-minute log with everything plugged in** (GPS, receiver, SD): no missed gyro samples, no bus
  errors, no resets. This closes the D1 exit on the real board.
- [ ] 7.2 Noise of board 1 and board 2 side by side, and against the Grove sensor.
- [ ] 7.3 Temperature: IMU temperature in the log levels off; nothing too hot to touch.
- [ ] 7.4 Set the MCU's brown-out level 3 (2.7 V) and read it back.
- [ ] 7.5 Results and any board fixes written into FC_HARDWARE.md as the rev B list.

**Passing this does not clear the board for the ESC.** Before that, with both boards unpowered: beep ESC
connector pin 1 to the V50A's battery − pad and pin 2 to battery + through the harness (FC_HARDWARE.md 4.3),
then Derek's explicit OK, props off.

## If something is wrong

| Symptom | Look at first |
|---|---|
| High current at once, 5V_MAIN low | Short on 5V_MAIN: C17, C19, U4, solder bridges on the bottom, rear |
| 5V_MAIN right, 3V3 missing | U4 and L1; then a short on 3V3 (stage 2.3) |
| 3V3 right, 3V3_IMU missing | U5, R16. R17 can feed the IMU from 3V3 instead, **only after taking R16 off** |
| Works on USB, dead on the UBEC | U2 (the leadless protection chip), its solder joints |
| One connector's 5 V missing | Its switch: U12 (GPS, receiver), U13 (Remote ID, sync), U14 (sync 3V3) |
| USB loader never appears | Cable, BOOT held at plug-in, R2/R3 as in stage 0, then SWD |
| Clock source HSI | Crystal Y1, C13, C14 |
| IMU silent | 3V3_IMU, then the SCK/MISO/MOSI/CSA/CSG test pads on the bottom |
