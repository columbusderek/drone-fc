# sim/ — software-in-the-loop (stage D3)

`fc_sim` flies the unchanged `core/` flight code against a simple quad model on the PC. The loop in
`main.cpp` has the same shape as the board loop will: read IMU, RC and RPM through the `hal::`
interfaces (`SitlBoard`), call `FlightController::step()`, write the motors, write a log record.

## Model (`quad_model.*`)

| Part | Model | Values (estimates, refine with real data) |
|---|---|---|
| Body | rigid body, Euler's equations | 1.74 kg, I = (0.0093, 0.0192, 0.0240) kg m², xz term 0.0035 (cameras high in front, battery low behind: roll and yaw are coupled); summed from the frame model's parts list 2026-12-21 |
| Geometry | deadcat, same `fc::MixerGeometry` as the flight code (`kDeadcatGeometry`, provisional until D6) | front motors x +0.0925 m, y ±0.160 m; rear x −0.0925 m, y ±0.105 m (from the centre of mass) |
| Motors | first-order lag on speed, thrust = k ω², yaw torque = k_q ω² + rotor inertia × dω/dt | τ 30 ms up / 40 ms down, ω_max 2300 rad/s (2.5 kg thrust each), k_q/k = 0.015 m |
| Aero | linear + quadratic drag, angular damping | 0.25 N/(m/s), 0.03 N/(m/s)², acting 30 mm above the centre of mass |
| Gravity, ground | NED, flat ground at z = 0 (lands level, no bounce) | |
| IMU | gyro and accel noise and constant bias, plus motor vibration at each rotor's frequency (∝ ω²) | gyro 0.32 dps RMS, bias ≈ 0.5 dps; accel 0.03 m/s², bias 0.05 m/s² |
| RPM telemetry | true rotor speed + 0.5 Hz noise | |
| Receiver | i-BUS frame every 7 ms with the pilot's sticks | |
| Battery | 24.6 V with sag ∝ average command² | |

Physics runs at 8 kHz (4 substeps per 2 kHz control step).

## The pilot

`Pilot` in `main.cpp` stands in for a human: it holds altitude with the throttle stick (using
truth, as a person would by eye) and, in rate mode, keeps the quad upright by hand. It is not
flight code.

## Scenarios

| Scenario | What happens | Checked |
|---|---|---|
| `hover` | angle mode, arm at 1.5 s, climb to 2 m, hold to 20 s | max tilt < 3°, estimator error < 1°, still armed |
| `rate_step` | rate mode, ±200 dps roll and pitch doublets, 180 dps yaw step | rise < 60 ms, roll overshoot < 15 %, yaw rise < 250 ms |
| `angle_step` | 20° roll step, −15° pitch step, 2 s each | rise < 400 ms, overshoot < 15 %, estimator error < 3° |
| `rc_loss` | i-BUS frames stop at 8 s | disarmed within 270 ms, motors 0 |
| `motor_failure` | motor 1 stops at 8 s | motor fault detected, disarmed within 130 ms |
| `disarm_switch` | arm switch off at 8 s | motors 0 within one i-BUS frame |
| `low_battery` | pack drains 1 V/s from 8 s | warn flag, then critical; stays armed (testing-stage policy: low battery only warns) |
| `gyro_stale` | IMU stops delivering samples at 8 s | gyro fault, disarmed within 15 ms, motors 0 |
| `gyro_saturation` | gyro x stuck at full scale from 8 s | gyro fault, disarmed within 25 ms, motors 0 |
| `loop_overrun` | every loop tick overruns from 8 s | overrun fault, disarmed within 20 ms, motors 0 |
| `wind` | position hold at 2 m (pilot on truth): 6 m/s wind, 5 m/s gusts at 11 s (side) and 14 s (head-on), turbulence torque scaled with wind | still armed, estimator error < 3°, angle tracking RMS < 2°, motors at full < 1 % |

Fault injection and environment: `SitlBoard::imu_frozen / gyro_saturated / overrunning`,
`QuadModel::wind / disturbance_torque / battery_drop_v`.

## Logs

`<out>/<scenario>.bin` in the format of `core/include/fc/log_record.hpp`. In simulator logs
`debug[0..7]` hold truth: roll, pitch, yaw (rad), altitude (m, up), vel_down (m/s), body rates
p, q, r (rad/s). Plot with `tools/plot_log.py`.

## nav_sim

`nav_sim [flight|all] [--runs N] [--csv FILE]` flies past simulated sensors and checks the position filter's claimed uncertainty
against the real error, 30 runs per flight with fresh sensor errors. The filter only watches. See [docs/NAV_FILTER.md](../docs/NAV_FILTER.md).
