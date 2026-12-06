# hal/stm32h7 — STM32H7 board support (stub)

Empty until the NUCLEO-H753ZI arrives (stage D0). Planned contents:

| File | Implements | Hardware |
|---|---|---|
| `clock_h7.cpp` | `hal::Clock` | TIM2 free-running 1 MHz (32-bit) + DWT cycle counter for profiling |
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
- The ST HAL/LL and CMSIS device files come from ST's STM32CubeH7 package (pinned version,
  vendored or fetched by CMake), not copied by hand.
- Cortex-M7 flags: `-mcpu=cortex-m7 -mfpu=fpv5-d16 -mfloat-abi=hard` (see
  `cmake/arm-none-eabi.cmake`). Run the flight code from ITCM/AXI SRAM with the D-cache on;
  keep DMA buffers in non-cacheable SRAM (MPU region) or clean/invalidate explicitly.
