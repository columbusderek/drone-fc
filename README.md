# drone-fc: flight controller, frame and stereo vision

Our own flight-controller firmware (C++17) for the 7" 6S vision quad: STM32H7 (NUCLEO-H753ZI for
development, STM32H743VIT6 on the custom PCB), BMI088, BMP581, u-blox M10 + compass, FS-iA6B on
i-BUS, Velox V50A 4-in-1 on DShot600 with bidirectional RPM. Not Betaflight, PX4 or ArduPilot.

**Read [AGENTS.md](AGENTS.md) first (safety rules).** Goal, decisions, where things live: [docs/PROJECT_CONTEXT.md](docs/PROJECT_CONTEXT.md). Architecture, loop rates and the D0–D9 plan:
[docs/FC_FIRMWARE.md](docs/FC_FIRMWARE.md).

```
core/     hardware-free flight code, no heap: scheduler, maths, filters, PID, mixer, estimator,
          arming, failsafe, log format, FlightController (ties it together)
hal/      interfaces (IMU, baro, GPS, RC, motors, clock, power, log sink); hal/stm32h7/ = board
          support (stub + a bare-metal link check for now)
sim/      PC SITL: rigid-body quad model + scenarios, runs core/ headless, writes logs
tests/    unit tests (own tiny harness, no downloads)
tools/    plot_log.py (log plots), env.ps1 (puts the build tools on PATH)
cmake/    arm-none-eabi.cmake toolchain file
hw/       flight-controller board (KiCad), sensor rig, frame and camera tilt
vision/   stereo vision on the Jetson: capture, calibration, depth, odometry, landmark memory (own README)
run_*.sh  vision launchers for the Jetson; run_*.bat, make_*.bat, setup_vision_env.bat: for the PC
```

## Tools

| Tool | Where it comes from |
|---|---|
| MSVC (VS 2026 Build Tools), CMake 4.3, Ninja | Visual Studio Build Tools (already installed) |
| Arm GNU Toolchain 15.2.Rel1 (arm-none-eabi) | zip from developer.arm.com, SHA-256 checked, unpacked to `%USERPROFILE%\tools\arm-gnu-toolchain-15.2` |
| Python 3.12 + numpy + matplotlib | conda env `drone-fc` (`mamba create -n drone-fc -c conda-forge python=3.12 numpy matplotlib`) |

`tools\env.ps1` puts CMake, Ninja and the Arm toolchain on PATH for the current PowerShell.

## Build and test on the PC

```powershell
. .\tools\env.ps1
cmake --preset pc
cmake --build --preset pc
ctest --preset pc
```

`ctest` runs the unit-test groups (math, filters, pid, mixer, estimator, arming, failsafe,
disarm_path, scheduler, log) and the six simulator scenarios, which assert the D3 exit criteria.

## Simulator

```powershell
.\build\pc\sim\Release\fc_sim.exe all --out build\pc\logs     # all scenarios, logs + summary
.\build\pc\sim\Release\fc_sim.exe rate_step --set pitch_scale=0.8  # one scenario, override a gain
.\build\pc\sim\Release\fc_sim.exe --bench 120                  # CPU time of FlightController::step()
```

Scenarios: `hover`, `rate_step`, `angle_step`, `rc_loss`, `motor_failure`, `disarm_switch`.
See [sim/README.md](sim/README.md) for the model and what each scenario checks.

## Plot logs

```powershell
& "$env:USERPROFILE\miniforge3\envs\drone-fc\python.exe" tools\plot_log.py (Get-ChildItem build\pc\logs\*.bin).FullName
```

Writes a PNG next to each log: attitude (estimate vs truth), rate setpoint vs gyro, motor
commands, altitude/battery, step time, and the gyro spectrum before and after the RPM notches.

## Cross-compile for the STM32H7 (Cortex-M7, hard-float)

```powershell
. .\tools\env.ps1
cmake --preset arm
cmake --build --preset arm
```

Builds `core/` with `-mcpu=cortex-m7 -mfpu=fpv5-d16 -mfloat-abi=hard` and links
`hal/stm32h7/link_check` bare-metal **without `_sbrk`**, so any heap use in the flight code fails
the link. It also builds the board images (`fc_d0`, `fc_d1`, `fc_bringup`; see `hal/stm32h7/README.md`).
Nothing here drives an ESC.
