# hal/stm32h7 — STM32H7 board support

## D0 bring-up (`board/`, target `fc_d0`)

Written against the CMSIS register headers in `third_party/` (no ST HAL). Builds with
`cmake --preset arm; cmake --build --preset arm` into `build/arm/hal/stm32h7/fc_d0.{elf,bin,hex}`.

| File | What it does |
|---|---|
| `startup_h7.c` | Vector table, reset (FPU on in assembly first, then .data/.bss, C++ constructors), fault handlers |
| `stm32h743.ld` | Flash for code; DTCM for data, bss and a 16 KB stack; `.axi_bss` in AXI SRAM for later DMA buffers; no heap |
| `sysclk_h7.cpp` | LDO, VOS0, HSE 8 MHz (bypass on the Nucleo), PLL1 to 480 MHz, flash 4 WS, buses /2. Rev Y silicon: 400 MHz. HSE missing: same PLL from HSI |
| `periph_h7.cpp` | TIM5 1 MHz time base (`hal::Clock`), USART3 log, LEDs, `board_fault()` |
| `d0_main.cpp` | 2 kHz TIM6 interrupt runs `FlightController::step()` on still, level synthetic IMU data (disarmed, motor commands go to a variable); `fc::LoopStats` from the DWT cycle counter; one log line a second |

On the Nucleo:

1. Flash: copy `fc_d0.bin` onto the USB drive the Nucleo's ST-LINK shows, or
   `STM32_Programmer_CLI -c port=SWD -w fc_d0.elf -v -rst`.
2. Open the ST-LINK virtual COM port at 115200 8N1. The boot banner gives the CPU clock, the clock
   source (HSE expected), the silicon revision and the reset cause; then one line a second:
   `t=12 period=499.998..500.002us jit=0.020us(>5us:0) ovr=0 step=3.120/3.400us load=0.6%`
3. Green LD1 blinks at 0.5 Hz while the loop runs. Red LD3 on: that second had jitter over 5 µs or
   a missed tick; red LD3 on and green stopped: a fault (`g_fault_code` in the debugger).
4. D0 passes with a 10-minute run where `jit` stays under 5 µs and `ovr` stays 0. Record the
   step time: it is the first real number for the flight code on the H7.

First run (2026-12-09): passed, worst jitter 0.018 µs over 10.5 min, step 1.71 µs mean; see
`docs/FC_FIRMWARE.md`. Flashing by copying the .bin works; the drive stays empty afterwards (no
FAIL.TXT means success).

Jitter is measured at interrupt entry, so it includes interrupt latency; it does not yet include
the SPI read the real loop will add in D1.

## D1 sensor bench (`board/d1_main.cpp`, target `fc_d1`)

Wiring: `docs/IMU_TEST_RIG.md` §3. Flash `fc_d1.bin` the same way as D0.

- **BMI088 (Grove, I2C1 PB8/PB9, 400 kHz, accel 0x19, gyro 0x69).** Init is retried every 2 s
  until it answers, so the board can be wired while running. Each tick reads the gyro with
  interrupts (`i2c_h7.cpp`), every 4th tick the accel too (I2C at 400 kHz takes ~0.2 ms per
  6-byte read, so gyro 2 kHz + accel 500 Hz fits in 500 µs), then runs `FlightController::step()`.
- **Tick:** gyro data-ready on INT3 → PE7 (EXTI7). If no edges arrive within 50 ms of init
  (INT3 not soldered yet) TIM6 ticks at 2 kHz instead; the log says which.
- **BMP581 (Adafruit, SPI4 PE2/PE4/PE5/PE6, 1.875 MHz):** 50 Hz, 16x oversampling. Data-ready on
  INT → PE3 (EXTI3) reads it in an interrupt one level below the IMU's, so it cannot delay a gyro
  read. Init is retried every 2 s until it answers, and again if the sensor is lost. Not connected:
  `bmp581: no answer (retrying) spi_err=0`. Connected, one more line a second: samples, pressure
  mean~standard deviation (Pa; 12 Pa is about 1 m), height since start, temperature. "no pulses on
  PE3" there means SPI works but the INT wire does not. Logged only; the controller does not use it.
- **GPS (u-blox M10, UART4 PD0/PD1):** `drv::Ublox` tries 115200 first, then the other usual
  rates, sets up UBX NAV-PVT at 5 Hz (RAM only) and starts over if the fixes stop for 3 s.
  `gps: silent` = nothing arrives; `bytes arrive but no answer` = its TX works, its RX wire does not.
- **Compass (IST8308 at 0x0C or IST8310 at 0x0E, I2C1):** identified by chip id. Looked for only
  until the IMU runs (up to 5 tries), so connect it and then reset. Derek's module has the IST8308; its axes were
  checked on the bench (see `ist83xx.hpp`). Not calibrated: headings can be off by 30 deg.
  Bus time with the GPS cable on the bus: gyro + compass 483 us, gyro + accel 457 us. Neither fits
  the gyro's short 452 us interval, so both wait for the next tick there (before that change the
  accel read made 100 samples a second late; after it, 3 in 8 minutes, cause not known).
- **i-BUS** on USART6 RX (PC7), 115200, parsed byte by byte in the interrupt (`drv::IbusParser`).
- **No motors:** the controller's motor commands go to a variable. A real radio can arm the
  controller logic, but no pin drives an ESC.

Log, every second (`lat` = data-ready to step done, including the I2C reads):

    t=14 imu drdy period=452.675/501.058/549.658us lat=282.3/450.8us late=0 extra=95@0-354us i2c_err=0 edges=32196
      gyro dps 0.002~0.441 0.238~0.519 0.039~0.632 acc -0.495~0.038 0.204~0.053 -9.728~0.053 T=20.250 rpy=-1.204,-2.920,-0.115 cal
      rc 0/s ch 0 0 0 0 0 0 bytes=0 bad=0 ovr=0 ferr=0

(Real log, 2026-12-13, board about 3 deg off level, receiver not sending.) `gyro` and `acc` give
mean~standard deviation per axis in body FRD (level and still: z = -9.81). `late` counts samples
that became ready while the previous read was running (they run straight after it). `extra` counts
false edges on the data-ready wire, with when they came after the real one; they are ignored.
`spikes` (newer than the log above) counts edges whose pulse was already over when the interrupt
looked at the pin: noise, also ignored.
`burst` prints 1024 consecutive raw samples once, ~3 s after start. `rc pin` at start: "high 100%"
means the receiver is powered and connected.

Found on the first hardware run (2026-12-13):

- **Gyro filter:** at 532 Hz (bandwidth 0x00) the chip's own noise is 3-5.5 dps rms, over 90 % of
  it above 400 Hz, and the at-rest calibration rejects it. `fc_d1` uses 0x01 (still 2 kHz, 230 Hz
  filter): 0.45-0.63 dps. The driver default is still 532 Hz; the flight setting is open, because
  230 Hz adds delay to the rate loop.
- **Sample spacing:** the gyro's data-ready is not even: every 5th interval is ~548 us and the next
  ~452 us. A gyro + accel read over I2C takes 451 us, so it only just fits. SPI removes this.
- **I2C bus clear** at start (`I2c1::unstick()`): once, the IMU did not answer for ~4 s after a
  reset, most likely because the reset landed mid-read. 6 of 6 resets fine since.

Barometer, first run (2026-12-13):

- **Pin speed matters on jumper wires.** With OSPEEDR 01 on SCK/CS/MOSI every BMP581 read failed at
  any clock (468 kHz to 7.5 MHz); with 00 all reads were right up to 3.75 MHz. Most likely ringing;
  not checked with a scope. The I2C pins also use 00 now: late IMU samples went from 7 to 0 in 67 s.
- **Readings:** 50/s, 0 errors, noise 0.15-0.20 Pa (under 2 cm). Room pressure itself drifts by
  several Pa a minute, which shows as tens of cm of height.
- **No answer?** The firmware then checks the wires once: `baro wires` shows each line read with a
  pull-down/pull-up (SCK, CS, SDO and SDI should be 1/1), then it reads the chip id by hand on
  every assignment of PE2-PE6, which names swapped wires.

## Rev A bring-up (`board/bringup_main.cpp`, target `fc_bringup`)

First firmware for the FC rev A board: stages 5 to 7 of `docs/FC_BRINGUP.md`. Written 2026-12-18; the Nucleo
version ran on the Nucleo on 2026-12-19, the rev A version has **not yet run on its board**. No motor output: the four motor pins are inputs, TIM1 is never clocked, and both are
checked every second.

| File | What it does |
|---|---|
| `spi1_h7` | BMI088 on SPI1 at 7.5 MHz, polled from the 2 kHz data-ready interrupt (gyro and accel every tick) |
| `usb_h7` + `drivers/usb_cdc` | USB serial port; the protocol half is unit-tested on the PC |
| `adc_h7` | 5 V, 3.3 V (from the internal reference), battery, Jetson supply, ESC current pin |
| `sd_h7` | Card set-up and a one-block write test that puts the old contents back |

- Log: `tools\fc_log.ps1` (finds the board by itself), or USART3 on J_SYNC pin 4 at 921600. While nobody is
  reading, the newest 16 KB are kept, so the boot messages are still there afterwards.
- Commands: `c` checklist summary with PASS/FAIL, `b` buzzer, `s` SD write test, `?` help.
- GPS coordinates are never printed, only fix type, satellites and accuracy.
- IMU directions use `drv::kFcRevA`, worked out from the drawings: the tilt and turn tests must confirm it.
- USB on the Nucleo: 4 restarts and 25 reopenings without a missing line; 307 summaries in 10 s all complete.
  About every second start used to hang in the USB core reset until `usb_h7` reset the block from the RCC
  first; then 1500 restarts without a hang. If USB stays silent, the UART log shows its state and registers.
- `fc_bringup_nucleo` is the same program with the Nucleo's clock input and LED pins. Its log also comes out
  of the ST-LINK port (921600); the USB port to test is the Nucleo's second one.

## Planned contents

| File | Implements | Hardware |
|---|---|---|
| `clock_h7.cpp` | `hal::Clock` | TIM5 free-running 1 MHz (32-bit) + DWT cycle counter for profiling (done in `board/`) |
| `imu_bmi088.cpp` | `hal::Imu` | BMI088 on SPI1 + DMA, gyro data-ready EXTI drives the 2 kHz loop |
| `baro_bmp581.cpp` | `hal::Baro` | BMP581 on SPI4 (driver: `drv::Bmp581`) |
| `gps_ublox.cpp` | `hal::Gps` | u-blox M10 (driver: `drv::Ublox`, 115200), compass on I2C (`drv::Ist83xx`) |
| `rc_ibus.cpp` | `hal::RcReceiver` | FS-iA6B i-BUS, UART RX + DMA, checksum check |
| `dshot.cpp` | `hal::MotorOutput` | DShot600 from timer + DMA bursts, bidirectional (GCR telemetry → RPM) |
| `power_adc.cpp` | `hal::PowerMonitor` | ADC on the battery divider (+ ESC current pad if fitted) |
| `log_sdmmc.cpp` | `hal::LogSink` | SDMMC1 + FatFs, double-buffered from a low-priority context |
| `main_h7.cpp` | — | clock tree (480 MHz), MPU/caches, the loop: EXTI → `FlightController::step()` → DShot |

Rules for this folder:

- Motor output pins stay disabled (or driven DShot 0) until `MotorOutput::init()` is
  deliberately called. Never wire or command an ESC without Derek's explicit OK, props off
  (see `AGENTS.md`).
- The HardFault / watchdog handlers call `MotorOutput::stop()` first.
- CMSIS files are vendored unmodified in `third_party/`: CMSIS_5 5.9.0 Core and ST's
  cmsis_device_h7 headers. Drivers so far use registers directly; add ST LL the same way if needed.
- Cortex-M7 flags: `-mcpu=cortex-m7 -mfpu=fpv5-d16 -mfloat-abi=hard` (see
  `cmake/arm-none-eabi.cmake`). Run the flight code from ITCM/AXI SRAM with the D-cache on;
  keep DMA buffers in non-cacheable SRAM (MPU region) or clean/invalidate explicitly.
