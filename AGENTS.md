# AGENTS.md — drone (flight controller, frame, stereo vision)

Read this before touching the repo, whichever agent or tool you are.

Our own flight-controller firmware in C++ for the 7" 6S quad (about 1.74 kg AUW).
Not Betaflight, PX4 or ArduPilot. Project-wide context: [docs/PROJECT_CONTEXT.md](docs/PROJECT_CONTEXT.md).
The stereo vision that runs on the Jetson is in `vision/` (since 2026-12-22). The arm that tests it is a separate repo,
`../parol6-generic`; it reads `vision/configs/`, so run its host tests after changing those files.
Design: "Drone design" tab of https://claude.ai/artifact/K25BQRCGFXitFj7pCeSkas.
Architecture, loop rates and the D0–D9 plan: [docs/FC_FIRMWARE.md](docs/FC_FIRMWARE.md).
Position filter (all sensors): [docs/NAV_FILTER.md](docs/NAV_FILTER.md).

## Safety rules (hard rules, no exceptions)

1. **Never connect or command an ESC or motors without Derek's explicit OK, and only with props off.**
   This includes flashing firmware that outputs DShot, running any motor test, or enabling motor
   output pins while an ESC is wired. Ask in chat every time; an earlier OK does not carry over.
2. **Props on only on a test stand or tether, with Derek present.** Never on the bench, never
   "just for a second".
3. **The disarm path must stay the simplest and fastest code path.** It is the first thing
   `FlightController::step()` checks, every 2 kHz step, before filters, estimator or PID.
   It must not depend on the estimator, the scheduler, logging, floating-point maths results
   or anything that can fail or block. Do not add work, branches or features in front of it.
   Any change that touches arming, disarming or failsafe needs its unit tests to pass and is
   reviewed on its own.

Also from the design: RC loss disarms while testing (it never holds the last throttle); the
disarm switch is tested before every session; first power-ups go through a smoke stopper.

## Code rules

- `core/` is hardware-free C++17. No heap use (`new`, `malloc`, `std::vector`, `std::string`,
  `std::function`) and no exceptions or RTTI in anything the flight path calls.
  It must build both for the PC and with `arm-none-eabi-g++` for Cortex-M7
  (`cmake/arm-none-eabi.cmake`). Keep both green.
- `hal/` holds interfaces only; boards implement them (`sim/` for the PC, `hal/stm32h7/` later).
- Units: SI inside the code (m, s, rad, rad/s, N). Body frame FRD, world frame NED,
  quaternion Hamilton `w,x,y,z` rotating body → world. Degrees only in UI/log plotting.
- Changing `core/include/fc/log_record.hpp` means bumping `kLogVersion` and updating
  `tools/plot_log.py` to match.
- Run `ctest` and the sim scenarios after every change to `core/`.

## Vision and the Jetson

- After a change in `vision/`: `python -m unittest discover -s tests -t .` from `vision/`, in the `parol6-vision` env.
- Jetson (Orin Nano Super, `derek-jetson`, 192.168.1.98; clone at `~/parol6/drone-fc`): read docs/JETSON_HANDOFF.md first.
- Never unhold, upgrade or reinstall the kernel packages (nvidia-l4t-kernel, -dtbs, -headers), never change the apt source
  from r36.4, never `do-release-upgrade`, never flash firmware/QSPI: the Arducam camera driver is prebuilt for this exact
  kernel (L4T 36.4.4). Ask Derek before any apt-mark, bootloader, extlinux, device-tree or nvpmodel change.
- One user of the camera at a time.
- Large data (recordings, calibration sets) goes under `~/parol6/data`, not into git.

## Commits

Commit as `Derek Columbus <columbusderek181@gmail.com>`. Remote: private GitHub repo `drone-fc`.
