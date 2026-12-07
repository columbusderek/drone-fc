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

## 1. Key finding: the Grove BMI088 board is I2C only

Seeed's page for the Grove 6-Axis Accelerometer & Gyroscope (BMI088) lists **I2C** as the only
interface (accel 0x19/0x18, gyro 0x69/0x68). It has a 3.0 V LDO (XC6206P30) and MOSFET I2C
level shifters, and it does not mention SPI or the interrupt pins INT1–INT4.

The flight design runs the BMI088 on **SPI1, with the gyro data-ready interrupt starting each
2 kHz loop** (FC_HARDWARE.md, FC_FIRMWARE.md). The Grove board cannot test either.

| | Grove board (I2C) | What the flight board does |
|---|---|---|
| Bus | I2C, 400 kHz | SPI, 7.5 MHz |
| One gyro read (6 bytes) | ~0.2 ms | ~8 µs |
| 2 kHz gyro + accel | ~80 % of the bus: not workable | ~4 % |
| Sample timing | timer-polled: aliasing and duplicate or missed samples | data-ready interrupt: exact |
| Tests the INT → EXTI → loop path | no | yes |

The Grove board **is** still useful for:

- the register-level driver logic (it is the same chip);
- self-test, noise and bias at up to ~1 kHz;
- temperature drift;
- the arm calibration tests (T5–T8 below), which need only 100–500 Hz.

Not on the Grove board: the D1 exit (2 kHz on SPI with no missed samples), loop jitter under
real interrupts, and the IMU LDO and layout. Those need an SPI-capable IMU board (section 4).

First check when it arrives: look at the Grove board for pads labelled CSB1/CSB2/SDO/INT. If
the BMI088's SPI and INT pins reach pads, fine wires can turn it into an SPI board. If not, it
stays I2C.

---

## 2. The plate

CAD: [`hw/rig/sensor_plate.scad`](../hw/rig/sensor_plate.scad) (OpenSCAD, parametric, same
style as the marker-cube mount and the stereo head). Previews:
[`sensor_plate_assembly.png`](../hw/rig/sensor_plate_assembly.png),
[`sensor_plate_top.png`](../hw/rig/sensor_plate_top.png),
[`arm_adapter.png`](../hw/rig/arm_adapter.png).

Make the STLs (they go to `build/rig/`, not into git):

```powershell
foreach ($p in "plate","imu_carrier","gps_mast","arm_adapter") { & "C:\Program Files\OpenSCAD (Nightly)\openscad.com" -o "build\rig\$p.stl" -D "part=""$p""" hw\rig\sensor_plate.scad }
```

### 2.1 Layout (top view, X forward)

| Item | Where | How it's held |
|---|---|---|
| Plate | 152 x 194 x 5 mm | Origin = 1/4"-20 mount point |
| NUCLEO-H753ZI | Rear half, long side across the plate | 4 x 15 mm standoffs (clear the morpho pin tails), M3 self-tapping |
| IMU (Grove BMI088, or the SPI board later) | Front, centre line, 36 mm ahead of the mount | Separate printed carrier: the board drops into a 1 mm pocket that sets its yaw to the plate edges; 2 x M2; carrier held by 2 x M3 from below |
| BMP581 | Front right | 2 x M2 on the plate; open-cell foam over it |
| FS-iA6B receiver | Front left | Printed cradle + cable tie |
| GPS M10 + compass | Front right corner, on a 60 mm mast | Mast spigot + M3 from below; GPS strapped to a 38 mm pad. Keeps the compass ~60 mm from the Nucleo and its USB cable |
| Cable-tie slots | Along both long edges and beside the sensors | Strain relief for every jumper bundle |
| Engraved arrow "X FWD" | Front edge | Defines the plate's +x = drone body +x |

Axes: plate +x forward, +y left, +z up. Body FRD is x_body = +x, y_body = −y, z_body = −z.
D2 calibrates the exact IMU-to-plate rotation anyway; the pocket only makes it start close (< 1°).

### 2.2 Mounting

- **Bench:** a captive 1/4"-20 nut in a boss on top of the plate, the same interface as the
  stereo head. It fits any camera tripod or stand. Stick 4 rubber feet under the corners to use
  it flat on a table.
- **Arm:** `arm_adapter` clamps over the PAROL6's Pneumatic_gripper_holder block exactly like the
  marker-cube cap (two M3 through-bolts in the block's existing lower holes; same block values,
  **measure the printed holder**). It carries a 70 mm disc with a captive 1/4"-20 hex bolt whose
  thread points away from the wrist. Thread the plate on, then fit two M3 screws through the
  plate's arc slots into heat-set inserts in the disc. The slots allow ±12° of turn so the plate
  can be squared up after threading. The plate is perpendicular to the tool axis, with the mount
  on the axis.

### 2.3 Printing

- PETG, 4 perimeters, 40 % gyroid infill, 0.2 mm layers.
- Every part prints as modelled, flat face down, no supports (the arm adapter prints disc-down).
- The plate fits the Creality K2 Plus bed with room to spare.
- Ream the M3 clearance holes to 3.2 mm.

### 2.4 Hardware

| Qty | Item | For |
|---|---|---|
| 1 | 1/4"-20 hex nut (7/16" AF) | Plate mount |
| 1 | 1/4"-20 x 1" hex-head bolt | Arm adapter stud |
| 2 | M3 x 50 / M3 x 60 + 2 M3 nuts | Adapter clamp (as for the marker cube) |
| 2 | M3 x 10 + 2 M3 heat-set inserts | Rotation lock |
| 4 | M3 x 20 self-tapping (or M3 + inserts) | Nucleo standoffs |
| 3 | M3 x 6 | IMU carrier (2), mast (1) |
| 4 | M2 x 6 self-tapping | IMU and baro boards |
| — | Cable ties 3 mm, rubber feet, open-cell foam | |

### 2.5 Measure before printing (values marked TBC in the .scad)

1. Nucleo-144: outline 133.34 x 70 mm (ST), **hole positions** (not published in what I found).
2. Grove BMI088: outline (assumed 20 x 40 Grove twin unit) and hole positions; parts on the underside (carrier relief).
3. Adafruit BMP581: outline and holes; check that its SPI pins are broken out.
4. FS-iA6B case size; M10 GPS module size.
5. The printed PAROL6 gripper holder block (as for the marker cube).

### 2.6 Mass and the arm

Estimate: plate ~90 g, Nucleo ~45 g, sensors ~25 g, mast + GPS ~25 g, receiver ~15 g, adapter
~25 g, jumpers ~20 g, so **~250 g** plus the USB cable's drag. Check this against the PAROL6's
payload, and the gravity-moment and J2-backlash notes in the parol6 docs, before the first arm
session. Run the USB cable along the arm with slack at every joint. Lower infill or a thinner
plate saves ~40 g if needed.

---

## 3. Wiring (Nucleo pins = the PCB pin map)

Every signal uses the same MCU pin as `hw/pinmap.csv`, so drivers and DMA set-up written on the
rig move to the PCB unchanged. Find the pins on the Nucleo's ST morpho headers (CN11/CN12) by
their silkscreen names.

| Sensor | Signal | Nucleo pin | Notes |
|---|---|---|---|
| BMI088, SPI board (phase B) | SCK / MISO / MOSI | PA5 / PA6 / PD7 | SPI1 |
| | CS accel / CS gyro | PB12 / PD11 | |
| | INT3 gyro DRDY / INT1 accel DRDY | PE7 / PE8 | EXTI7 / EXTI8; leave the Nucleo's PG7 USB over-current interrupt off |
| Grove BMI088 (phase A) | SCL / SDA | PB8 / PB9 | I2C1, shared with the GPS compass (addresses differ) |
| BMP581 | SCK / MISO / MOSI / CS / INT | PE2 / PE5 / PE6 / PE4 / PE3 | SPI4 (if the Adafruit board breaks SPI out; else I2C1) |
| M10 GPS | TX→RX / RX←TX / PPS | PD0 / PD1 / PA0 | UART4, TIM5_CH1 capture |
| Compass (on the GPS) | SCL / SDA | PB8 / PB9 | I2C1 |
| FS-iA6B | i-BUS | PC7 | USART6 RX |
| Log to PC | TX / RX | PD8 / PD9 | USART3 = the ST-LINK virtual COM port: no wires |
| Power | 3V3, 5V, GND | Nucleo headers | Powered from the ST-LINK USB; GPS and receiver on 5 V (~0.15 A total) |

Wiring rules:

- Jumpers to the IMU no longer than 10 cm, with a ground wire run alongside each signal group;
  every bundle tied down at the slots, so nothing moves when the arm turns.
- Start SPI at 1.9 MHz (/64) on flying leads and step up to 7.5 MHz only if the error counters
  stay at zero.
- Female Dupont housings on the Nucleo side; no loose single pins.

---

## 4. IMU board for the SPI path (phase B)

Two ways to test the real SPI + data-ready path before the FC PCB:

| Option | What | For | Against |
|---|---|---|---|
| **B1: off-the-shelf** | A BMI088 breakout that brings out SPI (CSB1, CSB2, SDO1/SDO2) and INT1/INT3 | Quick | Needs searching; many BMI088 breakouts are I2C-only like the Grove; its own regulator and layout differ from ours |
| **B2: our IMU test board** (recommended) | A ~25 x 30 mm 4-layer PCB with exactly the rev A IMU section: BMI088 + TPS7A2033 LDO + BMP581 on its own bus + decoupling, same footprints and layout rules, a 2.54 mm header and 2 mounting holes matching the IMU carrier | Rehearses the FC's IMU layout, LDO and noise before the full board; same parts as the BOM (BMI088 C194919, BMP581 C5362283, TPS7A2033 C2862740, all in stock) | A small KiCad job; JLC assembles at least 2 boards, so about 2 x $16 in sensor chips plus board and assembly fees |

B2 needs a small KiCad schematic and layout. You asked me not to start the FC schematic until
you've reviewed FC_HARDWARE.md, so B2 waits for your OK too (question 2 below).

---

## 5. Test strategy

Each test logs to a file and has a pass mark. Analysis tools (`tools/imu_*.py`) are written
alongside the tests.

| # | Test | Board | Set-up | Pass mark |
|---|---|---|---|---|
| T0 | D0 bring-up: 480 MHz clocks, 1 MHz timebase, 2 kHz timer loop, `FlightController::step()` timing, UART log | Nucleo only | Bench | Loop jitter < 5 µs over 10 min (D0 exit); CPU load reported |
| T1 | IMU comms: chip IDs (accel 0x1E, gyro 0x0F), soft reset, configuration read-back, BMI088 built-in self-tests | A then B | Bench, still | IDs right, self-tests pass, 0 bus errors in 10⁶ reads |
| T2 | Sample timing | A: timer-polled 1 kHz. B: gyro DRDY → EXTI → loop at 2 kHz | Bench | A: no read errors in 10 min. **B: no missed or duplicate samples in 10 min, loop jitter < 5 µs (D1 exit, IMU part)** |
| T3 | Static noise and bias: Allan deviation from a 2 h still log | A and B | Bench, on foam, room temperature | Gyro noise near the datasheet's 0.014 °/s/√Hz, accel near 175 µg/√Hz; B within 1.5x of A (shows the LDO and layout are clean) |
| T4 | Warm-up drift: cold start, 30 min; on-chip temperature logged with the gyro bias | A and B | Bench | Bias-vs-temperature curve recorded (feeds the gyro calibration's start-up hold) |
| T5 | Accelerometer calibration: 20+ static poses over all orientations | A (B later) | **Arm**; gravity direction from FK | Bias, scale and misalignment fitted; residual < 0.01 g |
| T6 | Gyro scale and cross-axis: constant-rate turns about J1 and J6, both directions | A | Arm; truth from the arm's steady-rate segments, or vision (Mode A) | Scale error < 0.5 % after calibration |
| T7 | Mounting alignment: IMU axes → plate → flange | A | Arm, static poses + turns | Rotation estimated with < 0.3° repeatability across two mountings |
| T8 | Estimator (**D2 exit**): scripted poses and moves | A | Arm; FK truth when still, vision during motion | < 1° still, < 2° during moves |
| T9 | Baro, GPS (fix, PPS capture jitter), compass, i-BUS frames and receiver failsafe setting | — | Bench, GPS by a window | Baro noise < 10 cm RMS; PPS captured every second; i-BUS checksum errors 0 |
| T10 | **D1 exit**: all sensors together, 10 min | B + all | Bench | No missed gyro samples; all sensors logging |

Notes:

- **Arm truth.** The parol6 docs record J2 gearbox backlash that jumps where the gravity moment
  changes sign. T5–T8 keep static poses away from that crossing, or use the vision (Mode A)
  measurement as truth instead of FK.
- **Lever arm.** The IMU sits 36 mm off the tool axis, so turns add a known centripetal term
  (0.1 m/s² at 90 °/s). The fits include it from the FK geometry.
- **Logging.**
  - Phase A: a stats line per second plus decimated samples over the ST-LINK virtual COM port.
  - Full 2 kHz raw logs (~80 kB/s) need more than that: USB CDC on the Nucleo's user USB port
    (TinyUSB), the same USB the PCB has. Added when T2-B starts.
  - The microSD path waits for the PCB.

---

## 6. Order of work

1. Now: review this document; finish the D0 base code (startup, 480 MHz clocks, timebase,
   loop, UART log), which builds without the board.
2. Boards arrive: measure (2.5), adjust the .scad, print the plate, carrier, mast and adapter.
3. T0 on the bare Nucleo, then wire the Grove board for T1–T4 on the bench.
4. Arm sessions for T5–T8 (D2) with the Grove board.
5. Phase B board (B1 or B2): T1–T3 again on SPI, then T2-B and T10 for the D1 exit.

---

## 7. Open questions for Derek

1. Does the Grove board have the BMI088's CSB/SDO/INT pins on pads? (Look when it arrives.)
2. Phase B: off-the-shelf SPI breakout (B1), or our own small IMU test board (B2, needs KiCad)?
3. Which M10 GPS module exactly (size, compass chip)?
4. PAROL6 payload: is ~250 g at the wrist OK in the poses T5–T8 need?
5. Tripod or stand on hand for the bench, or should the plate get printed feet instead?
