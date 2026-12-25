# Flight-controller firmware: architecture and plan

Source of truth for the design: "Drone design" tab of
https://claude.ai/artifact/K25BQRCGFXitFj7pCeSkas. This file is how the firmware implements it.
Safety rules: [../AGENTS.md](../AGENTS.md). Last updated 2026-12-20 (review findings from the vision side, end of file).

## Layers

```
            +---------------------------------------------------------------+
  board     |  main loop (hal/stm32h7 later, sim/ now)                      |
            |  IMU data-ready -> read sensors -> FlightController::step()    |
            |  -> MotorOutput::write() / stop() -> LogSink::write()          |
            +------------------------------+--------------------------------+
  hal/      |  Clock Imu Baro Gps RcReceiver MotorOutput PowerMonitor LogSink|  interfaces only
            +------------------------------+--------------------------------+
  core/     |  FlightController                                             |  no heap, no
            |   disarm path | gyro health/cal | RPM notch + LPF | scheduler |  exceptions, no
            |   Mahony estimator | angle loop | rate PIDs | quad mixer      |  hardware
            |   RC decode | arming | failsafe | motor health | log record   |
            +---------------------------------------------------------------+
```

`core/` is plain C++17, float maths, fixed-size state. The same `FlightController` object runs on
the H7, in `sim/` and in `tests/`. It is checked to build for Cortex-M7 hard-float and to link
bare-metal without a heap (`hal/stm32h7/link_check`).

## Loop rates

One `FlightController::step()` per BMI088 gyro sample (2 kHz). Inside it:

| Order | What | Rate | Notes |
|---|---|---|---|
| 1 | **Disarm path**: arm switch off (raw i-BUS channel) or not armed → all motors 0 | 2 kHz | First lines of `step()`. Nothing goes in front of it. |
| 2 | Gyro health (stale sample, clipping), at-rest gyro calibration, RPM notches (4 motors × 3 axes, Q 6), gyro biquad LPF 120 Hz, accel LPF 15 Hz | 2 kHz | Notches follow bidirectional-DShot RPM; off below 60 Hz |
| 2b | Decode a new i-BUS frame when one arrives | ~143 Hz | |
| 3 | Scheduler: Mahony estimator + angle loop (phase 0) | 500 Hz | |
| 3 | Scheduler: failsafe monitor + arming (phase 1) | 100 Hz | |
| 3 | Scheduler: battery filter (phase 3) | 10 Hz | |
| 4 | Rate PIDs → mixer → motor outputs (armed only); motor-health check | 2 kHz | Disarmed during the step → outputs zeroed in the same step |
| 5 | Log record (160 B) | 2 kHz | 320 kB/s to microSD |

Planned additions (D1/D9): baro/GPS/compass and position estimator at 10–50 Hz, MAVLink to the
Jetson (50 Hz in, 10–50 Hz out), all as scheduler tasks.

## Control

- **Rate loop** (2 kHz): PID per axis on filtered gyro, D on measurement through an 80 Hz biquad,
  integrator clamp plus conditional integration (frozen in the direction the mixer reports as
  saturated). Below 5 % throttle stick the PIDs are held at zero (on the ground).
- **Angle loop** (500 Hz): quaternion tilt error between the estimate and the stick target
  (max 35°, current heading), times `angle_kp`, gives the roll/pitch rate setpoints. Yaw stick is
  always a rate. Stick forward = nose down.
- **Mixer**: built from the real motor positions (`FcConfig::geometry`, measured from the centre of
  mass) by inverting the thrust/torque allocation matrix once at start-up, so each axis demand
  makes only that torque. The frame is a deadcat (front arms spread wide to keep the props out of
  the cameras' view); on it the yaw pattern moves the narrow rear pair more than the front pair
  (front 0.66, rear 1.0), and the collective share follows the centre of mass. Roll and pitch stay
  ±1 on a left/right-symmetric frame. `kDeadcatGeometry` holds the frame model's
  motor positions (2026-12-21) with the centre of mass midway between the front and rear motors;
  after the D6 weigh-in, put in the measured centre of mass. A geometry that cannot control every axis
  (motors in a line, wrong spins, centre of mass outside the motors) zeroes the mixer and blocks
  arming. Motors: M0 FR CCW, M1 RR CW, M2 RL CCW, M3 FL CW, top view. Priority: roll/pitch,
  then yaw with what headroom is left, then collective thrust shifted so all motors fit in
  [0, 1]. Armed idle 5 %. Per-axis saturation goes back to the PIDs.
- **Estimator**: Mahony complementary filter. Disarmed: kp 2, ki 0 (fast; the gyro bias comes from the at-rest
  calibration instead).
  Armed: kp 0.08, ki 0: in flight the accelerometer mostly measures thrust, not gravity, so its
  pull is kept weak. Accelerometer correction fades out beyond ±15–30 % of 1 g. Yaw is
  gyro-only until the compass is fused.

### Gains (from the simulator; start the real quad at about half on the tether)

| | kp | ki | kd | D LPF | I limit |
|---|---|---|---|---|---|
| Roll rate | 0.16 | 0.20 | 0.0029 | 80 Hz | 0.15 |
| Pitch rate | 0.42 | 0.50 | 0.0076 | 80 Hz | 0.15 |
| Yaw rate | 1.3 | 1.0 | 0 | — | 0.20 |
| Angle | 8 rad/s per rad | | | | |

Units: PID output is a normalised torque demand into the mixer (1.0 = full differential), input
in rad/s.

Retuned 2026-12-21 for the D6 frame (1.74 kg, pitch inertia about twice the roll inertia; before that
roll and pitch shared 0.25 / 0.30 / 0.0045, tuned on a 1.35 kg placeholder). In the simulator, 200 dps
steps: roll rise 38 ms with 5 % overshoot, pitch 41 ms with 4 %, yaw 76 ms with 2 %. All 11 scenarios
also pass with every rate gain at 0.5× (first tether flights) and 1.5× (`fc_sim --set gain_scale=0.5`).
The earlier trials also passed with the centre of mass 20 mm off, inertia ±20 %, thrust 30 % lower,
motors 50 % slower and 12 m/s wind. Not modelled: front prop wash on the rear props, arm flexing.
Before the first flight, tap-test the front arms: calculated first bending 237 Hz with stiff joints,
about 170 Hz with joints half as stiff, against a hover prop speed of about 150-180 Hz.

## Safety logic

- **Arming** (`arming.*`): only on an off→on edge of the arm switch, with throttle ≤ 5 %, RC valid,
  sensors healthy, IMU calibrated, no disarming failsafe. A refused attempt consumes the edge (no
  surprise arming when the throttle comes down later). A switch already on at boot never arms.
- **Take-off latch** (2026-12-25): after arming, the rate PIDs stay at zero (all motors at idle, whatever the
  sticks say) until the throttle has once been above 15 % (`airborne_throttle`; hover is about 39 %). From then
  until disarm they stay on, also at zero throttle, so a throttle chop in the air keeps attitude control. Below 5 %
  the integrators hold, so nothing winds up after landing. **After landing, at zero throttle, the motors still
  react to tilt: disarm before touching the drone.** Tests: `armed_path`; sim: `throttle_chop`.
- **Broken readings** (2026-12-25): a gyro or accelerometer sample that is not a number or is impossible never
  reaches the filters; the last good one is used and it counts as a missing sample (4 in a row disarm). If a motor
  command is ever not a number, the motors stop and a new calibration is needed before arming.
- **"Off" must be seen** (2026-12-13): the edge only counts if the switch was read at 1300 or below in
  a good, fresh frame. Anything else that is not "on" (the signal-loss value, a bad frame, no receiver
  yet, a dead link) disarms but does not prepare the next arming, so a link that comes back with the
  switch on and the throttle low cannot arm. Tests: `no_surprise_arming`.
- **Disarm switch always wins**: checked first in every step straight from the raw channel, and
  again in the 100 Hz arming update.
- **Failsafes** (`failsafe.*`), testing-stage policy:

| Condition | Detection | Action |
|---|---|---|
| RC loss | no valid i-BUS frame for 250 ms (or never) | disarm |
| Gyro fault | no new sample for 4 steps, or clipping for 20 samples | disarm |
| Loop overrun | 10 consecutive late 2 kHz ticks | disarm |
| Motor fault | commanded > 20 % but < 15 Hz, or Hz/cmd < 25 % of the other motors' median, for 80 ms | disarm |
| Low battery | filtered pack < 3.5 V/cell warn, < 3.3 V/cell critical | warn (land mode later) |
| Jetson heartbeat loss | (not yet) | drop vision from the estimator; never disarm |
| Vision running but wrong | (not yet, finding V5 below) | to be decided: GPS hold or pilot outdoors, land or pilot without GPS |

Gyro faults and loop overruns are counted every 2 kHz step and remembered until the 100 Hz failsafe check, so one
that is over before the check still disarms (2026-12-25).

After any failsafe disarm the arm switch must be cycled.

**Receiver note for D1:** the FS-iA6B keeps sending i-BUS frames after the radio link drops,
holding the last values, unless the transmitter's failsafe is set. Set the radio failsafe so the
arm channel (5) goes to the **middle, 1500** and the throttle (3) to low on signal loss. 1500 disarms,
and SWA can only send 1000 or 2000, so the firmware can tell signal loss from the pilot's switch.
Bench check 2026-12-13 (`fc_d1`, no motors), transmitter switched off while armed at 57 % throttle:
throttle 1577 -> 1006, arm 2000 -> 1502, controller disarmed within the same 1 s log line; the receiver
kept sending frames. Transmitter back on: stayed disarmed, then armed only on a real SWA off -> on.
The link returning directly with SWA on was not seen on the bench (the arm channel came back at
1000); that case is covered by the unit tests only. Radio: ch1 roll, 2 pitch, 3 throttle, 4 yaw,
5 arm (SWA), 6 mode (SWB). The 250 ms frame timeout covers a dead receiver or cable.

## Measured on the NUCLEO-H753ZI (D0, 2026-12-09)

`fc_d0`: 480 MHz from HSE 8 MHz (ST-LINK MCO), VOS0, silicon rev V (REV_ID 0x2003). 2 kHz TIM6
interrupt running `FlightController::step()` disarmed on still, level synthetic IMU data, timed with
the DWT cycle counter from interrupt entry. 630 one-second windows (10.5 min):

| Measure | Result | D0 limit |
|---|---|---|
| Period | 499.981 – 500.018 µs | — |
| Jitter (worst, interrupt entry) | 0.018 µs (0.193 µs in the first second, caches cold) | < 5 µs |
| Windows with jitter > 5 µs / missed ticks | 0 / 0 | 0 / 0 |
| Loop step time | 1.71 µs mean, 3.46 µs worst | — |
| CPU load at 2 kHz | 0.3 % | — |

The step is ~5× the PC time, better than the 10–40× guessed. Not yet included: the gyro SPI read
and its DMA (D1), and the armed path (rate PIDs, mixer, DShot); the disarmed step still runs the
estimator and the failsafe checks.

## Measured so far (PC, 2026-12-06)

- Before the 2026-12-21 retune (current step figures are under Gains). Unit tests: 97 cases in 13 groups, all pass. Simulator: 6 scenarios, all pass (deadcat geometry); 11 since 2026-12-15 (all failsafes, wind).
- `FlightController::step()` on the PC: 0.34 µs mean, p99 0.7 µs (`fc_sim --bench 120`). On the
  H7 expect something like 10–40× that; measure with the DWT cycle counter in D0.
- Cortex-M7 link check: 14.6 kB text, 1.9 kB data, no heap, no exception runtime.
- Sim (see plots from `tools/plot_log.py`): hover tilt RMS 0.47° (the simulated accelerometer
  bias; needs accel calibration), roll rate step rise 38 ms with 6 % overshoot, yaw rate step rise 59 ms with 5 % overshoot
  (yaw kp 1.3 after the deadcat mixer; 1.6 starts to ring), angle step rise
  ~0.2 s, RC loss → disarm 251 ms, motor failure → disarm 121 ms, switch off → disarm on the next
  frame.

Known limitation: in a sustained tilt (accelerating flight) the accelerometer cannot see the tilt,
so the angle-mode estimate lags truth by ~2° after 2 s at 20°, giving ~10 % angle overshoot in the
sim. The fix is velocity aiding (GPS / vision odometry, D9); until then angle mode is for
hover-and-gentle flying.

## D0–D9 plan (from the design tab)

| Stage | Content | Exit | Status |
|---|---|---|---|
| D0 Toolchain | NUCLEO-H753ZI project (CMake, arm-none-eabi GCC, ST HAL/LL), fixed-rate scheduler, logging, STLINK-V3 debugging; same core builds for the PC; track CPU load | 2 kHz loop, jitter < 5 µs, logged | **Done 2026-12-09** on the NUCLEO-H753ZI: `fc_d0` (hal/stm32h7/board, CMSIS registers, no ST HAL), 10-minute run, worst jitter 0.018 µs, no missed ticks (numbers below). Interrupt-driven logging and an SWD debug session still to try when needed |
| D1 Sensors on the bench | BMI088 2 kHz SPI, BMP581, M10 GPS + compass, i-BUS | 10-min log, no missed gyro samples | **Started 2026-12-09. IMU running on hardware 2026-12-13** (2 kHz data-ready, 0 bus errors, calibration and attitude OK; findings in `hal/stm32h7/README.md`). **Receiver and its failsafe checked the same day.** **Baro running the same day** (50 Hz, 0 errors, noise under 2 cm). **GPS and compass running the same day** (GPS fix by a window with 13 satellites, about 0.9 m reported accuracy; IST8308 at 50 Hz, axes checked, not calibrated). **10-min log with everything running passed the same day** (631 s, 1.26 million gyro samples): 0 late samples, every interval 448-547 us, 0 bus errors, 0 bad baro, compass, GPS or radio messages, yaw drift 0.0003 deg/s. Handling check (2026-12-15): rig picked up and turned for about 20 s, then set down still for 109 s: yaw drift 0.0007 deg/s, 0 late samples. (Transmitter off in that run, so the radio was sending its failsafe values; an earlier 641 s run had it on, 129-130 frames/s, 0 bad.) That earlier run found two faults, now fixed: the gyro zero was spoiled by handling the rig (yaw drifted 0.27 deg/s; now re-measured whenever still and disarmed, tests `gyro_zero`), and noise on the INT3 jumper mistimed about 6 samples (now rejected by checking the pin level). `drivers/` (portable, unit-tested): BMI088 init/decode/axis mapping, BMP581 init/decode/height, u-blox UBX set-up and decoding, IST8308/IST8310 compass, i-BUS parser. `fc_d1` bench firmware: BMI088 on I2C1 at 400 kHz with gyro data-ready on PE7 (TIM6 fallback when INT3 is not wired), interrupt-driven reads, gyro 2 kHz / accel 500 Hz, `FlightController::step()` per tick, i-BUS on USART6, noise/attitude/RC log. BMP581 on SPI4 at 50 Hz. GPS on UART4, compass on I2C1. Test rig and test plan: [IMU_TEST_RIG.md](IMU_TEST_RIG.md) (the Grove BMI088 is I2C-only: driver logic, noise and D2 run on it; the 2 kHz SPI + data-ready exit closes on the rev A flight board). Also: accelerometer calibration |
| D2 Estimator on the arm | estimator vs PAROL6 poses | < 1° still, < 2° moving | **Passed 2026-12-15 (still result limited by the arm as truth).** Three arm sessions on the Grove rig, 0 late samples, 0 bus errors. Moving: 22 single-joint moves of 30-180°, estimator attitude change vs truth max 0.84° (J6), 0.25° (J5), 0.39° (J4), measured between still poses. Still: 20 poses, 0.84° rms, max 1.31° vs the arm; the arm model with this payload is only good to about 1-1.5° (two J5 zero estimates differ by 1.5° in one session), the estimator agrees with its own accel to 0.06°, so what is left is a level trim. Gyro reads 0.55-0.83 % high on all axes (to go into the IMU calibration); IMU mount on the plate repeats within ~0.5°. Follow-ups: stereo camera as independent truth (plan in parol6 `docs/DRONE_RIG_CAMERA_PLAN.md`) for a strict still figure and tracking during motion, before D7; details in [IMU_TEST_RIG.md](IMU_TEST_RIG.md) step 4 |
| D3 Simulation (SITL) | core flying a quad model; rate and angle loops tuned | stable hover, clean steps, every failsafe triggered | **Every failsafe triggered in sim (2026-12-15):** model, 11 scenarios, gains tuned. RC loss 250 ms, motor failure 110 ms, disarm switch 0.5 ms, IMU stopped / gyro at full scale / loop overrun each 10.5 ms to disarm, low battery warns at 3.49 V/cell and goes critical at 3.29 V/cell while staying armed (testing-stage policy). Wind: position hold in 6 m/s with 5 m/s gusts and turbulence, tilt up to 16.6°, angle tracking 0.88° RMS, estimator error max 0.65°, no motor at full. To do: motor-model check against real thrust data (needs D4 or a thrust stand) |
| D4 Motors, props off | DShot600 + RPM, arming, disarm switch, failsafes on the real ESC | bench failsafe checklist passes twice | Not started. **Needs Derek's explicit OK, props off** |
| D5 FC PCB rev A | schematic, layout, JLCPCB, bring-up | D1 and D4 pass on the PCB | Design doc [FC_HARDWARE.md](FC_HARDWARE.md), pin map `hw/pinmap.csv` / `hw/fc_rev_a.ioc`; waiting for Derek's review. No schematic yet |
| D6 Frame | CAD, carbon, build, weigh | CoM within 10 mm, props out of camera view | Not started |
| D7 Tethered | stand/tether, rate then angle | 60 s stable tethered hover, no saturation/vibration issue | Not started. Props on only with Derek present |
| D8 First free flight | angle mode, open field, registered, Remote ID | three clean flights | Not started |
| D9 Autonomy | altitude hold, GPS position hold, Jetson VIO, obstacle stop | — | Position filter built and checked in the simulator 2026-12-22, not connected to anything yet ([NAV_FILTER.md](NAV_FILTER.md)) |

## Review from the vision side (2026-12-20)

Review of this repo against the VO tests in `parol6-generic` (its `docs/FOLLOW_UP.md`, 2026-12-20: room routes on the
arm, and four EuRoC drone flights). Checked at the time: PC build clean, `ctest` 25/25, `fc_sim all` 11/11. Nothing
here is implemented yet; each item needs Derek's decision before work starts. Findings V2 and V3 are hardware and
are also listed in FC_HARDWARE.md section 7.

| # | Finding | Proposed action | Blocks |
|---|---|---|---|
| V1 | **Done 2026-12-25 (take-off latch, see Arming).** **Below `throttle_low` (5 %) the rate PIDs are held at zero, also in the air.** A fast descent or a throttle chop in flight leaves the quad without attitude control and it can tumble. The rule is meant for the ground only. | Hold the PIDs at zero only until the first take-off of the arming (latch "airborne" once throttle has been above a take-off level), or keep control at low throttle ("air mode"). Touches the armed path: its own change, unit tests and sim scenario (throttle chop at height), reviewed on its own. | D7 tether |
| V2 | **The vision block is on dampers, apart from the stack, so the FC's BMI088 does not move rigidly with the cameras.** Camera + IMU fusion needs an IMU fixed to the camera beam. On EuRoC the IMU cut the error by about 40 % (cuVSLAM: 0.098 m without, 0.056 m with, mean of four flights). | Make the beam IMU a requirement for D9 (it is planned as Wave 2). Consider a BMI088 on the beam rather than the MPU-6050: same part and driver as the FC. **2026-12-20 (Derek): not on the first version; the FC fuses the camera result with its own IMU. Add it if blur or drift proves a problem.** | D9 |
| V3 | **Where the beam IMU's data goes is still open** (PROJECT_CONTEXT: "IMU sync method"). | Beam IMU and frame edges into the Pico, timestamped there, to the Jetson; not through the FC, so its 921600 link and loop carry no high-rate VO data. The FC keeps its own frame-sync capture (TIM5_CH4) to put the Jetson's results on its clock. J_SYNC's IMU lines stay as the fallback. | D9 |
| V4 | **Vision can be badly wrong without saying so.** Our VO and cuVSLAM both reported 0 lost frames while metres off (a covered view, and one room where cuVSLAM failed). | The planned position estimator gates each ODOMETRY update against its own prediction (innovation test) instead of trusting the sent quality; compensates the 20-30 ms delay (state buffer, measurement applied at its frame time); handles the reset counter. Add a sim scenario with a vision jump and a slow vision drift. | D9 |
| V5 | **No action is defined for vision that runs but is wrong** (heartbeat loss is covered: drop vision, never disarm). | Decide the action when V4 rejects vision for longer than a set time: GPS position hold or pilot outdoors; land or hand back to the pilot without GPS. Row added to the failsafe table above. | D9 |
| V6 | **The cameras tilt (down, forward, up) and their angle is not known well while they move.** | **Rule (Derek, 2026-12-20): the FC does not use camera input while the cameras are moving.** The Pico sends "moving" (proposed: on a J_SYNC GPIO) and the angle (through the Jetson). A downward flow + laser sensor (MicoAir MTF-01P, 5 V, 115200, proposed on the J_SYNC USART3) has a place under the nose, 117 mm ahead of the FC: its driver must remove the speed the drone's own turning adds there. Still to design: hold position on the other sensors for the 2-3 s, no travel meanwhile; accept vision again only after the tube has stopped and VO has re-anchored (ODOMETRY reset counter); a time limit if the tilt jams, then the V5 action. | D9 |

Smaller: the link budget is fine (ODOMETRY at 50 Hz and OBSTACLE_DISTANCE at 10 Hz use under a fifth of 921600 baud);
the deadcat frame and the stack mounting suit the cameras.

