# Sensor test rig and IMU test strategy (D0–D2)

Status: **design for review, 2026-12-07.** Nothing printed or wired yet. The NUCLEO-H753ZI
and the sensor breakouts are on order; board dimensions marked "measure" are checked when they
arrive, before anything is printed.

One printed plate carries the whole flight-controller sensor set: the Nucleo, the IMU, the
baro, the GPS and compass on a mast, and the receiver. It is used for three stages:

- **D0**: Nucleo bring-up (clocks, 2 kHz loop, timing).
- **D1**: sensors on the bench. Exit: a 10-minute log with no missed gyro samples.
- **D2**: the estimator checked on the PAROL6 arm. Exit: under 1° error held still, under 2°
  during arm moves.

The plate stands on the bench or bolts to the arm's wrist as one rigid unit, so calibration and
mounting checks carry from one to the other.

Safety: no ESC or motor is connected to this rig, and the D0–D2 firmware never configures the
motor pins. D4 motor tests are a separate set-up and need Derek's OK, props off (AGENTS.md).
Arm sessions follow the parol6 project's existing procedures: the PSU is switched by Derek,
the camera is referenced after homing, and J3 then J2 go back on their switches before power-off.

---

## 1. Key finding: the Grove BMI088 is I2C only, but its interrupt pins are on pads

Seeed's Grove 6-Axis Accelerometer & Gyroscope (BMI088) v1.0 uses **I2C** only (accel 0x19,
gyro 0x69, set by the AD0/AD1 jumpers on the back). It has a 3.0 V LDO (XC6206P30), MOSFET I2C
level shifters and 4.7k pull-ups to VCC. The photos of both sides show **INT1–INT4 on pads** on
the back, at the chip end, and no SPI chip-select pads.

The flight design runs the BMI088 on **SPI1, with the gyro data-ready interrupt (INT3) starting
each 2 kHz loop** (FC_HARDWARE.md, FC_FIRMWARE.md). The Grove board tests the interrupt part of
that, not the SPI part:

| | Grove board (I2C + INT pads) | What the flight board does |
|---|---|---|
| Bus | I2C, 400 kHz | SPI, 7.5 MHz |
| One gyro read (6 bytes) | ~0.2 ms | ~8 µs |
| Gyro at 2 kHz (DMA) + accel at 400 Hz | ~55 % of the bus: workable, to be confirmed in T2 | ~4 % |
| Sample timing | INT3 data-ready → EXTI7 (PE7): exact | the same |
| Tests the INT → EXTI → loop path | **yes**, on the same pins as rev A | yes |

So the Grove board covers:

- the register-level driver logic (it is the same chip);
- the data-ready → EXTI → loop path and missed-sample detection, at 1 kHz and probably 2 kHz;
- self-test, noise, bias and temperature drift;
- the arm calibration tests (T5–T8 below), which need only 100–500 Hz.

Left for the **rev A flight board** (no intermediate IMU board): the SPI bus layer at 7.5 MHz,
and the IMU's own LDO and layout. The SPI driver differs from the I2C one only in the bus layer,
and rev A carries safeguards for a first IMU bring-up: test pads, an LDO bypass link and a
fallback header (FC_HARDWARE.md section 5.2).

---

## 2. The plate

CAD: [`hw/rig/sensor_plate.scad`](../hw/rig/sensor_plate.scad) (OpenSCAD, parametric, same
style as the marker-cube mount and the stereo head). Previews:
[`sensor_plate_assembly.png`](../hw/rig/sensor_plate_assembly.png),
[`sensor_plate_top.png`](../hw/rig/sensor_plate_top.png),
[`imu_carrier.png`](../hw/rig/imu_carrier.png),
[`baro_carrier.png`](../hw/rig/baro_carrier.png),
[`arm_adapter.png`](../hw/rig/arm_adapter.png).

Board dimensions come from the vendor CAD in `C:\Projects\parol6\cad` (v0.2): the Nucleo STEP,
the Grove BMI088 Eagle board file, the Holybro Micro M10 STEP, the Adafruit BMP58x STEP, the
FS-iA6B STEP and the PAROL6 Pneumatic_gripper_holder STEP.

Make the STLs (they go to `build/rig/`, not into git):

```powershell
foreach ($p in "plate","imu_carrier","baro_carrier","gps_mast","arm_adapter") { & "C:\Program Files\OpenSCAD (Nightly)\openscad.com" -o "build\rig\$p.stl" -D "part=""$p""" hw\rig\sensor_plate.scad }
```

### 2.1 Layout (top view, X forward)

Each board has its name engraved beside it on the plate (v0.4, [sensor_plate_labels.png](../hw/rig/sensor_plate_labels.png));
[sensor_plate_top.png](../hw/rig/sensor_plate_top.png) shows the boards in place with their connector ends.

| Item | Where | How it's held |
|---|---|---|
| Plate | 152 x 194 x 5 mm | Origin = 1/4"-20 mount point |
| NUCLEO-H753ZI | Rear half, long side across the plate, ST-LINK USB end to the left (engraved) | 4 x 15 mm standoffs at its corner holes (2 mm in from each edge; parts and pin tails reach 8.4 mm under the board), M3 self-tapping. Sockets CN8/CN9 run along the rear edge, CN7/CN10 along the front |
| IMU (Grove BMI088) | Front, centre line: the **chip** is 36 mm ahead of the mount axis | Separate printed carrier with its origin at the chip. The board screws chip-up onto three 10 mm standoffs (3 x M2 through its tabs, X arrow forward), leaving 10 mm of open room under it for wires soldered to the back pads. Two cable-tie anchors in the base take the pull off the joints. Carrier held by 2 x M3 from below, engraved arrow to the front edge |
| BMP58x (Adafruit) | Front right | Printed `baro_carrier` (v0.4), 10 mm of room under the board: 2 x M2.5 down into its posts, 2 x M2.5 up from under the plate. Two rests support the header edge. Solder the header with its long pins **up**; pins pointing down with plugs on need about 20 mm. Open-cell foam over the sensor |
| Bus board | Between the Nucleo's front edge and the receiver, beside CN7's I2C pins | 2 x M3 on 5 mm standoffs |
| FS-iA6B receiver | Front left, pin-header end to the rear, antennas forward | Printed cradle (side walls only; both ends open for the plugs and the antennas) + a cable tie through two slots |
| GPS (Holybro Micro M10 + compass) | Front right corner, on a 60 mm mast | Mast spigot + M3 from below. The module sits on four 3 mm posts on a 42 x 34 mm pad, antenna arrow forward, connector to the rear; held by a nylon strap through the pad slots with thin foam tape on the posts (no screws: Derek, 2026-12-11; the two 1.1 mm pilots in the rear posts are optional), and a cable-tie slot behind the connector. Keeps the compass ~60 mm from the Nucleo and its USB cable |
| Cable-tie slots | Along both long edges and beside the sensors | Strain relief for every jumper bundle |
| Engraved arrow "X FWD" | Front edge | Defines the plate's +x = drone body +x |

Axes: plate +x forward, +y left, +z up. Body FRD is x_body = +x, y_body = −y, z_body = −z.
D2 calibrates the exact IMU-to-plate rotation anyway; the screw holes only make it start close (about 1°). Once calibrated, don't loosen the board: that needs a new calibration.
The chip sits 36 mm ahead of the mount axis and ~22 mm above the plate's bottom face; that is the
lever arm the arm tests start from.

### 2.2 Mounting

- **Bench:** a captive 1/4"-20 nut in a boss on top of the plate, the same interface as the
  stereo head. It fits any camera tripod or stand. Don't glue the nut in: it comes out for the
  arm. Stick 4 rubber feet (at least 5 mm tall, to clear the GPS mast's screw head) under the
  corners to use it flat on a table. A table is the steadier choice for noise tests.
- **Arm:** `arm_adapter` clamps over the PAROL6's Pneumatic_gripper_holder block exactly like the
  marker-cube cap (two M3 through-bolts in the block's existing lower holes; same block values,
  **measure the printed holder**). It carries a 70 mm disc with a captive 1/4"-20 hex bolt whose
  thread points away from the wrist. The plate is perpendicular to the tool axis, with the mount
  on the axis. The two M3 lock screws stop it turning and do most of the clamping; the centre bolt
  centres it, stops it rocking (both M3 are on the same side of the axis) and is the backup.
  Assembly:
  1. Put the 1/4"-20 bolt in the adapter's hex pocket **first**: the gripper block covers its head.
  2. Clamp the adapter onto the holder block with the two M3 through-bolts.
  3. Take the nut out of the plate's hex pocket. Slide the plate over the bolt and square it up.
  4. Fit the two M3 screws through the arc slots (±12° of turn) into the disc's inserts.
  5. Put the 1/4" washer on top of the plate's boss and tighten the nut down onto it.

  Don't thread the plate onto the bolt with the nut in its pocket: it would come tight at a random
  angle, usually outside the slots' ±12°.

- **IMU and baro carriers on the plate:** both are screwed from **under** the plate, so the plate
  comes off the tripod or arm first.
  1. Thread the two cable ties through the IMU carrier base. Arrow to the front edge, 2 x M3 up
     through the plate.
  2. Baro carrier with its two round posts to the rear, 2 x M2.5 x 10 up through the plate.
     **A v0.3 plate** has blind 2.1 mm pilots here: drill both through at 3 mm. No reprint needed.
  3. Solder the wires and the header, then screw the boards down from the top.
  4. Fit the GPS mast last: its pad overhangs one baro screw.

### 2.3 Printing

- PETG, 4 perimeters, 40 % gyroid infill, 0.2 mm layers.
- Every part prints as modelled, flat face down: the plate, the IMU and baro carriers and the arm adapter
  (disc down) need no supports.
- The GPS mast prints spigot down, so its 42 x 34 mm pad overhangs the top of the cone: use tree
  supports, touching the build plate only, under the pad.
- The plate fits the Creality K2 Plus bed with room to spare.
- Ream the M3 clearance holes to 3.2 mm.

### 2.4 Hardware

| Qty | Item | For |
|---|---|---|
| 1 | 1/4"-20 hex nut (7/16" AF) | Plate mount |
| 1 | 1/4"-20 x 1" hex-head bolt | Arm adapter stud |
| 1 | 1/4" washer, at least 5/8" (16 mm) OD | Arm mount: covers the plate's hex pocket, under the nut |
| 2 | M3 x 50 / M3 x 60 + 2 M3 nuts | Adapter clamp (as for the marker cube) |
| 2 | M3 x 10 + 2 M3 heat-set inserts | Rotation lock |
| 4 | M3 x 20 self-tapping (or M3 + inserts) | Nucleo standoffs |
| 3 | M3 x 6 | IMU carrier (2), mast (1) |
| 2 | M3 x 8 self-tapping | Bus board |
| 3 | M2 x 6 self-tapping | Grove board on its standoffs (M2 x 8 also fits) |
| 2 | M2.5 x 6 self-tapping | Baro board on its carrier |
| 2 | M2.5 x 10 self-tapping | Baro carrier, from under the plate |
| 1 | Nylon tie or hook-and-loop strap + thin double-sided foam tape | GPS module (M1.4 x 4 screws optional) |
| 1 | Stripboard ~25 x 30 mm + 20 male header pins | Bus board (3V3, 5V, GND, SCL, SDA) |
| ~25 | Male-female Dupont jumpers, 10–15 cm | Male into the Nucleo sockets, female on the bus board, baro and receiver pins |
| ~6 | Female-female Dupont jumpers, 10–15 cm | Bus board to baro, IMU and receiver |
| 1 | Grove 4-pin to female Dupont cable | Grove BMI088 |
| 1 | JST-GH 1.25 mm 6-pin to Dupont pigtail, 15 cm (ordered) | Holybro Micro M10 |
| — | 30 AWG wire | Grove INT3/INT1 pads (and the GPS PPS tap, optional) |
| — | Cable ties 3 mm, rubber feet, open-cell foam | |

### 2.5 Dimensions: from the vendor CAD, check before printing

Taken from the models (v0.2):

1. **Nucleo:** 133.34 x 70 x 1.6 mm, corner holes 2.0 mm in from each edge.
2. **Grove BMI088 v1.0** (Eagle file):
   - body 40 x 20 mm;
   - three 2.2 mm holes in round tabs (r 1.9): two on the long edges 10.0 mm from the connector
     end, one in the middle of the far end;
   - chip centre 7.7 mm from the body's far end;
   - INT1–INT4 pads on the back, 1.6 mm from the far end, at ±3.8 and ±6.35 mm from the centre
     line.
   - Axes: mounted chip up, long side across the plate and the silkscreen X arrow forward, the
     chip's X/Y/Z equal the plate's +x / +y / +z.
3. **Adafruit BMP58x:** 25.4 x 17.78 mm, two 2.5 mm holes on one long edge, 2.54 mm in. (The
   BMP581 is what's ordered; the model is the BMP585, which uses the same board.)
4. **FS-iA6B:** case 47.1 x 26.2 x 15.0 mm. The pin header sits in a well open at one end; the
   antennas leave the corners of the other end.
5. **Holybro Micro M10:** board 31 x 25 mm, 8.2 mm over the patch; two 1.5 mm holes 1.5 mm from
   the connector end, 22 mm apart.
6. **Gripper holder:** the STEP gives the same block (44.36 x 34.6 mm) and lower hole positions as
   the values already in the .scad, within 0.1 mm. It also has a second, upper hole in each
   direction, which the clamp doesn't use.

Still to do:

- **With calipers on the real parts:** the Nucleo hole diameter, and the printed gripper holder.
  The pockets have only 0.2–0.25 mm of play.

### 2.6 Mass and the arm

Estimate: plate ~90 g, Nucleo ~45 g, sensors ~25 g, mast + GPS ~25 g, receiver ~15 g, adapter
~25 g, jumpers ~20 g, so **~250 g** plus the USB cable's drag. Check this against the PAROL6's
payload, and the gravity-moment and J2-backlash notes in the parol6 docs, before the first arm
session. Run the USB cable along the arm with slack at every joint. Lower infill or a thinner
plate saves ~40 g if needed.

---

## 3. Wiring (Nucleo pins = the PCB pin map)

Every signal uses the same MCU pin as `hw/pinmap.csv`, so drivers and DMA set-up written on the
rig move to the PCB unchanged. All wires go into the Nucleo's black ST Zio
sockets CN7–CN10, so the Nucleo end needs a **male** Dupont. The two columns of bare plated holes
beside them are the morpho positions CN11/CN12; Derek's board has no pins there (checked
2026-12-12, although ST UM2407 calls them soldered), so they stay empty. Pins: UM2407 rev 6,
figure 16 and tables 18–21, pin 1 at the ST-LINK end.
Diagram: [`d1_rig_wiring.svg`](d1_rig_wiring.svg), generated by `tools/rig_wiring.py`.

![D1 rig wiring](d1_rig_wiring.svg)

**Wire it in two stages.** Stage 1 is the Grove BMI088 and the receiver, straight to the Nucleo
(no bus board yet), with the socket holes to count and a wire list: [d1_stage1_wiring.svg](d1_stage1_wiring.svg) (made by `tools/stage1_wiring.py`).
Receiver pins close up, with the meter check: [d1_receiver_pinout.svg](d1_receiver_pinout.svg) (made by
`tools/receiver_pinout.py`). Its S / + / − order in the i-BUS SERVO port was confirmed with a meter on 2026-12-13.
Stage 2 adds the bus board, BMP581 and GPS as in the full diagram above.

| Device | Pin | Goes to | MCU pin | Notes |
|---|---|---|---|---|
| Grove BMI088 | GND / VCC | bus GND / bus 3V3 | — | 3.3 V, not 5 V: its I2C pull-ups go to VCC |
| | SDA / SCL | bus SDA / bus SCL | PB9 / PB8 | I2C1; accel 0x19, gyro 0x69 |
| | INT3 pad (wire) | CN10-20 | PE7 | Gyro data-ready, EXTI7. Leave the Nucleo's PG7 USB over-current interrupt off (same EXTI line) |
| | INT1 pad (wire) | CN10-18 | PE8 | Accel data-ready, EXTI8 |
| Holybro Micro M10 | 5V / GND | bus 5V / CN9-23 | — | Needs 4.7–5.2 V; ≤ 0.2 A |
| (u-blox M10 + IST8308) | RX / TX | CN9-27 / CN9-25 | PD1 / PD0 | UART4; module default 115200 |
| | SCL / SDA | bus SCL / bus SDA | PB8 / PB9 | Compass at 0x0C (IST8308) or 0x0E (IST8310), on I2C1 with the Grove; the firmware finds which |
| | PPS (if tapped) | CN10-29 | PA0 | TIM5_CH1 capture. Not on the connector: a wire from the PPS LED's resistor, optional |
| Adafruit BMP581 | Vin / GND | bus 3V3 / CN9-12 | — | 3Vo not connected |
| | SCL/SCK, SDO, SDA/SDI | CN9-14, CN9-18, CN9-20 | PE2, PE5, PE6 | SPI4 |
| | CS / INT | CN9-16 / CN9-22 | PE4 / PE3 | CS idle high; INT = data-ready |
| FS-iA6B | i-BUS SERVO signal / + / − | CN7-11 / bus 5V / CN7-8 | PC7 | USART6 RX, 115200 |
| Bus board | SDA / SCL / 3V3 / 5V / GND in | CN7-4 / CN7-2 / CN8-7 / CN8-9 / CN8-11 | | Stripboard, 5 strips x 4 male pins: splits the shared lines |
| Log to PC | — | — | PD8 / PD9 | USART3 = the ST-LINK virtual COM port: no wires |

Power: everything runs from the ST-LINK USB (500 mA): the Nucleo ~0.25 A, GPS ≤ 0.2 A, receiver
~0.05 A, sensors < 0.01 A. Check that the 5V pin reads at least 4.75 V with the GPS running; if
not, feed the Nucleo's 5V_EXT (CN11-6, JP2 on EXT) from a 5 V supply. That one is a bare hole, so it needs a soldered pin.

Wiring rules:

- Jumpers to the IMU no longer than 10 cm. Solder all wires before the board goes
  onto its standoffs (the pads face down), and twist the INT wires along the others.
- Back pads of the Grove board (Eagle file). Chip end: INT1, INT2, INT3, INT4, labelled. Plug
  end, from the INT1 edge to the INT4 edge: GND, VCC, SDA, SCL. Check each plug-end pad against
  the matching plug pin with a meter before soldering.
- IMU carrier: thread both cable ties through the base before screwing it to the plate, screw the
  board down, then tighten the ties over the wires with a little slack up to the pads.
- The barometer's SCL/SDA holes are SCK/SDI here (SPI): they go to CN9, **not** to the SDA/SCL bus.
  Leave the `addr` pads on its back open.
- As built (2026-12-13), WAGO lever connectors stand in for the bus board: one for 3V3, one for GND
  (fed from CN8-11, replacing the separate ground sockets); 5V, SDA and SCL as needed.
- Every bundle tied down at the slots, so nothing moves when the arm turns.
- Start SPI4 at 1.9 MHz (/64) on flying leads and step up to 7.5 MHz only if the error counters
  stay at zero.
- Male Dupont into the Nucleo sockets, female on the bus-board pins. Tie each bundle close to the
  sockets: single male pins can work loose when the arm moves.
- Check 3V3, 5V and GND on the headers with a meter before plugging anything in.

---

## 4. Test strategy

Each test logs to a file and has a pass mark. Analysis tools (`tools/imu_*.py`) are written
alongside the tests. "Grove" = the Grove BMI088 on the Nucleo rig; "rev A" = the flight board.

| # | Test | Board | Set-up | Pass mark |
|---|---|---|---|---|
| T0 | D0 bring-up: 480 MHz clocks, 1 MHz timebase, 2 kHz timer loop, `FlightController::step()` timing, UART log | Nucleo only | Bench | Loop jitter < 5 µs over 10 min (D0 exit); CPU load reported |
| T1 | IMU comms: chip IDs (accel 0x1E, gyro 0x0F), soft reset, configuration read-back, BMI088 built-in self-tests | Grove, then rev A | Bench, still | IDs right, self-tests pass, 0 bus errors in 10⁶ reads |
| T2 | Sample timing: gyro DRDY (INT3) → EXTI7 → read → loop | Grove at 1 kHz, then 2 kHz if I2C keeps up. Rev A at 2 kHz on SPI | Bench | Grove: no missed or duplicate samples and no bus errors in 10 min. **Rev A: the same at 2 kHz, loop jitter < 5 µs (D1 exit, IMU part)** |
| T3 | Static noise and bias: Allan deviation from a 2 h still log | Grove, then rev A | Bench, on foam, room temperature | Gyro noise near the datasheet's 0.014 °/s/√Hz, accel near 175 µg/√Hz; rev A within 1.5x of the Grove (shows the IMU LDO and layout are clean) |
| T4 | Warm-up drift: cold start, 30 min; on-chip temperature logged with the gyro bias | Grove, then rev A | Bench | Bias-vs-temperature curve recorded (feeds the gyro calibration's start-up hold) |
| T5 | Accelerometer calibration: 20+ static poses over all orientations | Grove | **Arm**; gravity direction from FK | Bias, scale and misalignment fitted; residual < 0.01 g. Repeated per rev A board later (each chip has its own bias) |
| T6 | Gyro scale and cross-axis: constant-rate turns about J1 and J6, both directions | Grove | Arm; truth from the arm's steady-rate segments, or vision (Mode A) | Scale error < 0.5 % after calibration |
| T7 | Mounting alignment: IMU axes → plate → flange | Grove | Arm, static poses + turns | Rotation estimated with < 0.3° repeatability across two mountings |
| T8 | Estimator (**D2 exit**): scripted poses and moves | Grove | Arm; FK truth when still, vision during motion | < 1° still, < 2° during moves |
| T9 | Baro, GPS (fix, UBX set-up), compass, i-BUS frames and receiver failsafe setting; PPS capture jitter if PPS is tapped | Nucleo rig | Bench, GPS by a window | Baro noise < 10 cm RMS; i-BUS checksum errors 0; PPS (if fitted) captured every second |
| T10 | **D1 exit**: all sensors together, 10 min | Rev A | Bench, no ESC connected | No missed gyro samples; all sensors logging |

The estimator (D2) is proven on the Grove at up to 1 kHz. D1 formally closes on rev A, since
only rev A has the SPI + DRDY path. Everything except that path is proven on the Nucleo rig
before the board is ordered.

Notes:

- **Arm truth.** The parol6 docs record J2 gearbox backlash that jumps where the gravity moment
  changes sign. T5–T8 keep static poses away from that crossing, or use the vision (Mode A)
  measurement as truth instead of FK.
- **Lever arm.** The IMU sits 36 mm off the tool axis, so turns add a known centripetal term
  (0.1 m/s² at 90 °/s). The fits include it from the FK geometry.
- **Logging.**
  - Nucleo rig: a stats line per second plus decimated samples over the ST-LINK virtual COM port.
  - Full 2 kHz raw logs (~80 kB/s) need more than that: USB CDC (TinyUSB), the same USB the
    PCB has. Developed on the Nucleo's user USB port, used for T2 on rev A.
  - The microSD path waits for the PCB.

---

## 5. Order of work

1. Now: review this document; finish the D0 base code (startup, 480 MHz clocks, timebase,
   loop, UART log), which builds without the board.
2. Boards arrive: measure (2.5), adjust the .scad, print the plate, carrier, mast and adapter.
3. T0 on the bare Nucleo, then wire the Grove board for T1–T4 on the bench, and T9.
4. Arm sessions for T5–T8 (D2) with the Grove board. Rig mounted on the PAROL6 holder 2026-12-15 (centre
   bolt only, no lock screws; see parol6 docs/FOLLOW_UP.md). Tools, in the parol6 repo: `host/plan_rig_route.py`
   (20 wrist-only still poses chosen to spread the direction of gravity, first pose repeated last for plate
   slip), a `wrist_startup.py --tool drone_rig` session with `register rig_route`, which records this board's
   1 s log over COM5 at each pose (`host/rig_capture.py`, reads only, GPS position masked), and
   `host/rig_fit.py` for T5 (bias, scale, cross-axis), T7 (mount rotation) and T8 still (estimator vs the arm,
   leave-one-out). First reading on the homed arm: tilt 41.0 deg vs 40.2 predicted; the plate sits about
   13 deg round its bolt from the nominal drawing, which D2 fits.
   **Result, 2026-12-15: D2 passed (still figure limited by the arm).** `host/plan_rig_axes_route.py` / `host/rig_axes.py`
   add single-joint moves (J6, J5, J4 from one start pose) that fit the mount from the J5/J6 axes, the J5 zero from
   the J4 axes and the gyro scale, then `rig_fit.py --mount` checks the still poses against that mount. Combined
   session (both routes, one homing, 47 captures, none failed): mount -6.85 deg round the bolt from nominal, 1.0 deg
   other tilt (-7.41 in an earlier session); gyro 0.55-0.65 % high on all axes (0.69-0.83 earlier), cross-axis
   <= 1.2 %; T6/T8 moving: estimator attitude change per move max 0.75 deg (J6), 0.23 (J5), 0.39 (J4); T8 still
   0.84 deg rms, max 1.31 (worst at J4 90-105) against an arm model good to only about 1-1.5 deg with this payload
   (flex model on: 0.68 rms, max 1.46). T5 accel bias 0.04/0.06/0.13 m/s^2. Repeat of the first pose 0.41 deg.
   Open: stereo camera as independent truth (parol6 `docs/DRONE_RIG_CAMERA_PLAN.md`); on the arm the receiver
   showed 0 bytes and the GPS line counter stopped (wiring to check, both fine in D1); gyro scale into the IMU
   calibration.
5. Rev A flight board (after the FC_HARDWARE.md review and the KiCad work): T1–T4 on SPI,
   T2 with DRDY and T10 for the D1 exit, then T5 per board.

---

## 6. Open questions for Derek

None open.

Answered (2026-12-08): ~250 g at the PAROL6 wrist is fine, with current headroom to spare. The
bench mount is Derek's camera tripod, shared with the vision system's stereo head (same 1/4"-20
interface: swap them as needed); rubber feet for flat-on-the-table use.

Answered earlier: the Grove board has INT1–INT4 pads but no SPI pads (section 1); the GPS is the Holybro
Micro M10 (u-blox M10 + IST8308, confirmed by its chip id).
