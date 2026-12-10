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

## Planned contents

| File | Implements | Hardware |
|---|---|---|
| `clock_h7.cpp` | `hal::Clock` | TIM5 free-running 1 MHz (32-bit) + DWT cycle counter for profiling (done in `board/`) |
| `imu_bmi088.cpp` | `hal::Imu` | BMI088 on SPI1 + DMA, gyro data-ready EXTI drives the 2 kHz loop |
| `baro_bmp581.cpp` | `hal::Baro` | BMP581 on SPI2 |
| `gps_ublox.cpp` | `hal::Gps` | u-blox M10, UBX on a UART (230400), compass on I2C |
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
