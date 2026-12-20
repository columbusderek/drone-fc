# FC PCB rev A: hardware design (D5)

Status: **reviewed by Derek 2026-12-15; KiCad schematic captured the same day** (`hw/kicad/`, generated
from `hw/kicad/gen/design.py`; ERC clean, netlist checked against `hw/pinmap.csv`, all footprints drawn). Laid out and routed 2026-12-17;
reviewed by two outside reviewers, and the changes below made 2026-12-18 (section 10).

Goal: one 30.5 mm board that flies the 7" 6S quad now, and already carries every connection the
vision system (Jetson, stereo beam, Pico sync board) will need, so adding them needs no respin.

Sources: [FC_FIRMWARE.md](FC_FIRMWARE.md), [AGENTS.md](../AGENTS.md), and the "Drone design" tab
of the PAROL6 → Drone Vision doc. Parts and stock were looked up on 2026-12-06.

Safety: nothing in this document powers an ESC or motors. The ESC connector's signal order is
from T-Motor's V50A drawing and silkscreen, and the supplied harness is straight through
(section 4.3). Before the board is first connected to the V50A, both unpowered, beep J_ESC's GND pin
to the V50A's battery − pad through the harness. Before the board is ever connected to the V50A, Derek checks it
against the real ESC with a meter, ESC unpowered. AGENTS.md rules apply to every later bring-up step.

Files:

| File | What it is |
|---|---|
| `hw/pinmap.csv` | The pin map. Single source; edit this, not the .ioc |
| `tools/pinmap.py` | Checks the CSV against ST's pin database and writes the .ioc and the table in 2.2 |
| `hw/fc_rev_a.ioc` | STM32CubeMX project (generated): pins, labels, 480 MHz clock tree |
| `docs/fc_drone_layout.svg` | Top view of the drone electronics (section 6) |

---

## 1. Interfaces

### 1.1 Flight (populated and used from day one)

| Interface | Purpose | Peripheral | Rate | Connector |
|---|---|---|---|---|
| BMI088 IMU | Gyro 2 kHz + accel, drives the control loop | SPI1 (alone on the bus), CS_ACC + CS_GYRO, INT3 (gyro DRDY) → EXTI7, INT1 (accel DRDY) → EXTI8 | 7.5 MHz SCK; gyro 2 kHz, accel 1.6 kHz | on board |
| BMP581 baro | Altitude | SPI4 (own bus), CS, INT → EXTI3 | 7.5 MHz SCK; 50 Hz | on board, foam over port |
| M10 GPS | Position, time | UART4 | 230400 (Holybro M10 boots at 115200; driver tries 115200 then 38400, then UBX set-up) | J_GPS, JST-GH 6 |
| Compass on GPS mast | Heading | I2C1 | 400 kHz | J_GPS |
| GPS PPS | Time base sync | TIM5_CH1 input capture | 1 Hz | pad next to J_GPS (the Micro M10 has no PPS output) |
| FS-iA6B i-BUS | RC input | USART6 RX | 115200, 7 ms frames | J_RC, JST-GH 4 |
| i-BUS sensor (optional) | Telemetry to the transmitter | USART6 TX | 115200 | J_RC. Shares USART6 with the receiver input: sensor replies must never delay or disturb i-BUS reception, so it stays off until that is proven |
| 4 x bidirectional DShot600 | Motor commands out, eRPM in on the same pin | TIM1 CH1–CH4, one DMA stream per channel | 600 kbit/s, every 2 kHz loop | J_ESC, JST-SH 8 |
| ESC telemetry (optional) | KISS/BLHeli telemetry wire | UART8 RX | 115200 | J_ESC pin TLM |
| Battery voltage | Pack monitoring | ADC1_INP10 via 100k/10k divider | 1 kHz sampled, 50 Hz used | J_ESC pin VBAT |
| ESC current | Pack current | ADC1_INP5 | same | J_ESC pin CURR |
| microSD | Full-rate logs | SDMMC1, 4-bit | 25 MHz first, 50 MHz later | on board |
| USB-C | Config, log download, DFU | OTG_FS device, VBUS sense on PA9 | Full speed | J_USB |
| SWD + SWO | Programming, debugging | SYS | — | TC2030-NL pads |
| Buzzer | Arming/failsafe/lost-model beeps | TIM4_CH3 PWM → AO3400A | ~4 kHz | 2 pads |
| 2 LEDs | Status (green), warning (red) | GPIO | — | on board |
| Remote ID module | MAVLink OpenDroneID | USART1 | 57600 | J_RID, JST-GH 4 |

### 1.2 Vision (fitted now, used later)

| Interface | Purpose | Peripheral | Rate | Connector |
|---|---|---|---|---|
| Jetson link | MAVLink 2 | USART2 with RTS/CTS | 921600 8N1 | J_JET, JST-GH 6 |
| Camera frame sync | Exposure timestamps on the FC clock | TIM5_CH4 input capture (same 32-bit timer as PPS) | 30–60 Hz | J_SYNC |
| Sync board / beam IMU UART | Pico sync board or a beam IMU | USART3 | up to 921600 | J_SYNC, JST-GH 10 |
| Sync board / beam IMU I2C | Alternative to the UART | I2C4 | 400 kHz | J_SYNC |
| 2 GPIOs | Trigger out / spare | PA15 (TIM2_CH1), PB4 (TIM3_CH1) | — | J_SYNC |
| Jetson 12 V monitor | Sees the Jetson supply sag or drop | ADC1_INP9 (PB0) via 100k/12k divider | 50 Hz | J_VJET, JST-GH 2 |

Change from the design tab: the tab puts the baro on SPI2. On the LQFP100, SPI2's free pins are
PB13–PB15 or PC2_C/PC3_C; PB13 is the Nucleo's Ethernet pin and the _C pads are analog-switch pins.
SPI4 (PE2/PE5/PE6) is free on both boards, so the baro goes there.

---

## 2. Pin map (STM32H743VIT6, LQFP100)

### 2.1 How it was made and checked

There is no CubeMX on this PC, so the map was built from ST's own pin database (the XML files
CubeMX reads, from github.com/STMicroelectronics/STM32_open_pin_data) and checked by
`tools/pinmap.py`:

- every pin exists on the STM32H743VITx LQFP100 and can carry its signal; AF numbers from ST's GPIO data;
- no pin or signal is used twice; each EXTI line is used once;
- each SPI/UART/I2C/SDMMC/USB has the pins it needs;
- every pin also exists on the NUCLEO-H753ZI, and pins the Nucleo wires to its own parts are flagged.

Result: 60 pins, 0 errors. `hw/fc_rev_a.ioc` is generated from the same CSV.
**Action for Derek:** open it once in STM32CubeMX (any 6.x) and let it re-save; CubeMX fills in the
derived clock values and will flag anything it reads differently from this hand-written file.

To re-run (ST's XML is copyrighted, so it is fetched, not committed):

```powershell
python tools/pinmap.py --md
```

(the curl lines to fetch the three XML files are at the top of `tools/pinmap.py`).

### 2.2 Pin table

| Pin | LQFP100 # | Signal | AF | Net | Group | Connector | Notes |
|---|---|---|---|---|---|---|---|
| PD14 | 61 | TIM4_CH3 | AF2 | BUZZER | flight | J_BUZ | PWM into AO3400A low-side switch |
| PB1 | 35 | ADC1_INP5 |  | CURR_SENSE | flight | J_ESC | ESC current output; scale not published, measured in D4 |
| PC0 | 15 | ADC1_INP10 |  | VBAT_SENSE | flight | J_ESC | 100k/10k divider; 36.3 V full scale |
| PE0 | 97 | UART8_RX | AF8 | ESC_TLM | flight | J_ESC | optional ESC serial telemetry 115200 |
| PE11 | 41 | TIM1_CH2 | AF1 | DSHOT_M1 | flight | J_ESC | bidir DShot600; DMA request TIM1_CH2; M1 rear-right |
| PE13 | 43 | TIM1_CH3 | AF1 | DSHOT_M2 | flight | J_ESC | bidir DShot600; DMA request TIM1_CH3; M2 rear-left |
| PE14 | 44 | TIM1_CH4 | AF1 | DSHOT_M3 | flight | J_ESC | bidir DShot600; DMA request TIM1_CH4; M3 front-left |
| PE9 | 39 | TIM1_CH1 | AF1 | DSHOT_M0 | flight | J_ESC | bidir DShot600; DMA request TIM1_CH1; M0 front-right |
| PB8 | 95 | I2C1_SCL | AF4 | MAG_SCL | flight | J_GPS | compass on GPS mast; 400 kHz; 2.2k pull-ups on board |
| PB9 | 96 | I2C1_SDA | AF4 | MAG_SDA | flight | J_GPS |  |
| PD0 | 81 | UART4_RX | AF8 | GPS_RX | flight | J_GPS | GPS TX to FC RX |
| PD1 | 82 | UART4_TX | AF8 | GPS_TX | flight | J_GPS | FC TX to GPS RX; 230400 after UBX config (Holybro M10 boots at 115200) |
| PC6 | 63 | USART6_TX | AF7 | RC_SENS | flight | J_RC | optional i-BUS sensor port (half-duplex telemetry) |
| PC7 | 64 | USART6_RX | AF7 | RC_IBUS | flight | J_RC | FS-iA6B i-BUS servo port; 115200 8N1 not inverted |
| PB6 | 92 | USART1_TX | AF7 | RID_TX | flight | J_RID | Remote ID module MAVLink OpenDroneID 57600 |
| PB7 | 93 | USART1_RX | AF7 | RID_RX | flight | J_RID |  |
| PA13 | 72 | SYS_JTMS-SWDIO | AF0 | SWDIO | flight | J_SWD | TC2030 pads |
| PA14 | 76 | SYS_JTCK-SWCLK | AF0 | SWCLK | flight | J_SWD |  |
| PB3 | 89 | SYS_JTDO-SWO | AF0 | SWO | flight | J_SWD | trace output |
| PA11 | 70 | USB_OTG_FS_DM | AF10 | USB_DM | flight | J_USB | USB-C device; DFU via BOOT0 button |
| PA12 | 71 | USB_OTG_FS_DP | AF10 | USB_DP | flight | J_USB |  |
| PA9 | 68 | GPIO_Input |  | USB_VBUS | flight | J_USB | VBUS via 22k/33k divider (5.25 V -> 3.15 V) so the pin stays in range when the MCU is unpowered |
| PA10 | 69 | GPIO_Output |  | LED_WARN | flight | internal | red; PA10 (right side) for the same reason (was PB2) |
| PA5 | 29 | SPI1_SCK | AF5 | IMU_SCK | flight | internal | BMI088 SPI1; kernel PLL1Q 120 MHz /16 = 7.5 MHz |
| PA6 | 30 | SPI1_MISO | AF5 | IMU_MISO | flight | internal | BMI088 SDO1+SDO2 tied |
| PB12 | 51 | GPIO_Output |  | IMU_CS_ACC | flight | internal | BMI088 CSB1; idle high; pulse once after power-up to select SPI |
| PB15 | 54 | GPIO_Output |  | LED_STATUS | flight | internal | green; PB15 (right side) so it escapes away from the IMU (layout 2026-12-16; was PE15) |
| PC10 | 78 | SDMMC1_D2 | AF12 | SD_D2 | flight | internal |  |
| PC11 | 79 | SDMMC1_D3 | AF12 | SD_D3 | flight | internal |  |
| PC12 | 80 | SDMMC1_CK | AF12 | SD_CK | flight | internal | kernel PLL1Q 120 MHz; run at 50 MHz max (25 MHz first) |
| PC3_C | 18 | ADC3_INP1 |  | V5_SENSE | flight | internal | 10k/10k divider; ADC3 analog watchdog for brown-out |
| PC8 | 65 | SDMMC1_D0 | AF12 | SD_D0 | flight | internal | microSD 4-bit |
| PC9 | 66 | SDMMC1_D1 | AF12 | SD_D1 | flight | internal |  |
| PD11 | 58 | GPIO_Output |  | IMU_CS_GYRO | flight | internal | BMI088 CSB2; idle high |
| PD15 | 62 | GPIO_Input |  | SD_DETECT | flight | internal | card-detect switch; pull-up |
| PD2 | 83 | SDMMC1_CMD | AF12 | SD_CMD | flight | internal |  |
| PD7 | 88 | SPI1_MOSI | AF5 | IMU_MOSI | flight | internal | BMI088 SDA |
| PE2 | 1 | SPI4_SCK | AF5 | BARO_SCK | flight | internal | BMP581 SPI4; kernel PCLK2 120 MHz /16 = 7.5 MHz |
| PE3 | 2 | GPXTI3 |  | BARO_INT | flight | internal | BMP581 INT data-ready |
| PE4 | 3 | GPIO_Output |  | BARO_CS | flight | internal | BMP581 CSB; idle high |
| PE5 | 4 | SPI4_MISO | AF5 | BARO_MISO | flight | internal | BMP581 SDO |
| PE6 | 5 | SPI4_MOSI | AF5 | BARO_MOSI | flight | internal | BMP581 SDI |
| PE7 | 37 | GPXTI7 |  | IMU_INT_GYRO | flight | internal | BMI088 INT3 gyro data-ready 2 kHz; Nucleo PG7 OVCR also uses EXTI7 |
| PE8 | 38 | GPXTI8 |  | IMU_INT_ACC | flight | internal | BMI088 INT1 accel data-ready |
| PH0 | 12 | RCC_OSC_IN |  | HSE_IN | flight | internal | 8 MHz crystal (same frequency as the Nucleo ST-LINK MCO) |
| PH1 | 13 | RCC_OSC_OUT |  | HSE_OUT | flight | internal |  |
| PA0 | 22 | TIM5_CH1 | AF2 | GPS_PPS | flight | pad | input capture on 32-bit TIM5 (1 MHz system timebase) |
| PE1 | 98 | UART8_TX | AF8 | ESC_TLM_TX | flight | testpad | unused by ESCs; test pad only (CubeMX async mode needs a TX pin) |
| PD3 | 84 | USART2_CTS | AF7 | JET_CTS | vision | J_JET |  |
| PD4 | 85 | USART2_RTS | AF7 | JET_RTS | vision | J_JET |  |
| PD5 | 86 | USART2_TX | AF7 | JET_TX | vision | J_JET | Jetson MAVLink 921600 8N1 with RTS/CTS |
| PD6 | 87 | USART2_RX | AF7 | JET_RX | vision | J_JET |  |
| PA15 | 77 | GPIO_Input |  | SYNC_GPIO1 | vision | J_SYNC | also TIM2_CH1 if a second capture/trigger is needed |
| PA3 | 25 | TIM5_CH4 | AF2 | CAM_FSYNC | vision | J_SYNC | frame-sync input capture from B0266 or Pico sync board |
| PB4 | 90 | GPIO_Input |  | SYNC_GPIO2 | vision | J_SYNC | also TIM3_CH1 |
| PD12 | 59 | I2C4_SCL | AF4 | SYNC_SCL | vision | J_SYNC | beam IMU or sync board I2C; 2.2k pull-ups on board |
| PD13 | 60 | I2C4_SDA | AF4 | SYNC_SDA | vision | J_SYNC |  |
| PD8 | 55 | USART3_TX | AF7 | SYNC_TX | vision | J_SYNC | sync board / beam IMU UART; on the Nucleo this is the ST-LINK VCP |
| PD9 | 56 | USART3_RX | AF7 | SYNC_RX | vision | J_SYNC |  |
| PB0 | 34 | ADC1_INP9 |  | VJET12_SENSE | vision | J_VJET | 100k/12k divider; 30.8 V full scale (survives an accidental 6S connection) |

Free pins kept for rework (bring out to test pads where routing allows): PA1, PA2, PA4, PA7, PA8,
PB5, PB10, PB11, PB13, PB14, PC1, PC2_C, PC4, PC5, PC13, PD10, PE10, PE12.
PC14/PC15 (LSE) are unused: no 32 kHz crystal, the RTC isn't needed (GPS gives time).

### 2.3 Clocks

| Clock | Setting | Value |
|---|---|---|
| HSE | 8 MHz crystal (Nucleo gets 8 MHz from the ST-LINK MCO, so the same code runs on both) | 8 MHz |
| PLL1 | M=1, N=120, P=2, Q=8, R=2 | VCO 960 MHz; P 480 MHz; Q 120 MHz |
| SYSCLK / CPU | PLL1P, VOS0 (needed above 400 MHz) | 480 MHz |
| HCLK (AXI/AHB) | /2 | 240 MHz |
| APB1/2/3/4 | /2 each | 120 MHz |
| Timers (TIM1/4/5) | 2 x APB | 240 MHz |
| SPI1 kernel | PLL1Q (default spi123sel) | 120 MHz → /16 = **7.5 MHz** |
| SPI4 kernel | PCLK2 (default spi45sel) | 120 MHz → /16 = **7.5 MHz** |
| SDMMC1 kernel | PLL1Q | 120 MHz → CLKDIV=2 gives 30 MHz to start; for 50 MHz, move SDMMC to PLL2R = 100 MHz with CLKDIV=1 |
| USART/UART kernel | PCLK1/PCLK2 | 120 MHz: 921600 baud has +0.16 % error, 230400 and 115200 below 0.1 % |
| USB | HSI48 with CRS synced to USB SOF | 48 MHz |
| ADC | per_ck or PLL2P, chosen in CubeMX | ≤ 36 MHz for 16-bit |

SPI clock check: BMI088 allows 10 MHz, BMP581 12 MHz. 7.5 MHz leaves margin for the 3 cm traces.
A BMI088 gyro burst (7 bytes) takes about 8 µs; an accel burst (8 bytes with the dummy byte) about 9 µs.
Firmware notes: the accel wakes in I2C mode until it sees one rising edge on CSB1, and every accel
read returns a dummy byte first.

### 2.4 Timers and DMA (bidirectional DShot check)

| Timer | Use |
|---|---|
| TIM1 CH1–CH4 | 4 x DShot600 on PE9/PE11/PE13/PE14. One advanced timer for all four motors, so all four frames start on the same update |
| TIM4 CH3 | Buzzer PWM |
| TIM5 (32-bit) | Free-running 1 MHz system time base (`hal::Clock`, wraps after 71 min). CH1 = GPS PPS capture, CH4 = camera frame-sync capture: both on the same clock as every sensor sample |
| TIM2 CH1 / TIM3 CH1 | Optional on SYNC_GPIO1/2 |
| TIM6/TIM7 | Scheduler ticks (no pins) |

Bidirectional DShot: each motor pin sends a 16-bit frame (timer at 240 MHz, period 400 counts = 1.667 µs
per bit, duty 150 for 0 and 300 for 1, inverted for bidir), then the firmware switches that channel to
input capture and records edges of the ESC's 5/4-speed GCR reply on the same pin. That needs one DMA
request per channel, not TIM1 burst DMA, because the four channels switch direction separately.
The H743's DMAMUX routes TIM1_CH1..CH4 requests to any stream, so this is a firmware choice, not a pin
choice, and it is the same method Betaflight uses on H7. Each motor line gets a 10 kΩ pull-up to 3.3 V
(idle-high bus for bidir) and a 47 Ω series resistor.

DMA plan (14 of 16 streams; BDMA for ADC3):

| Stream | DMA1 | DMA2 |
|---|---|---|
| 0 | TIM1_CH1 | USART2_RX (Jetson) |
| 1 | TIM1_CH2 | USART2_TX (Jetson) |
| 2 | TIM1_CH3 | UART4_RX (GPS) |
| 3 | TIM1_CH4 | USART6_RX (i-BUS) |
| 4 | SPI1_RX (IMU) | UART8_RX (ESC TLM) |
| 5 | SPI1_TX | ADC1 (VBAT, CURR, VJET12) |
| 6 | SPI4_RX (baro) | spare (SDMMC1 has its own IDMA) |
| 7 | SPI4_TX | spare |

USART1 (Remote ID), USART3 (sync), UART4 TX, the I2C buses and USB use interrupts/FIFO or their own
DMA. DMA1/2 cannot reach DTCM: DMA buffers live in AXI SRAM or SRAM1–3 with cache maintenance or an
MPU non-cacheable region. BDMA (ADC3) only reaches SRAM4.

### 2.5 What the Nucleo can and cannot test before the board is ordered

Every pin in the map is on the NUCLEO-H753ZI's ST morpho headers, and the H753 is the H743 plus crypto,
so D1 and D4 on the Nucleo exercise the same peripherals, pins, AFs, DMA streams and clock tree.

Things the Nucleo **can** test, with care:

- EXTI7: the Nucleo's USB over-current input PG7 also uses EXTI7. Leave that interrupt off in Nucleo builds.
- USART3 on PD8/PD9 is the ST-LINK virtual COM port on the Nucleo: test the sync UART against the PC.
- PE1 (UART8 TX test pad) is the Nucleo's yellow LED: harmless.
- USB on PA9/PA11/PA12 matches the Nucleo's user USB port, so DFU and USB CDC test as-is.

Things the Nucleo **cannot** test (first checked on the rev A board):

1. The power tree: reverse-polarity FET, TVS, buck, IMU LDO, USB/UBEC ORing, brown-out behaviour on a real UBEC.
2. The 8 MHz crystal and its load capacitors (the Nucleo feeds HSE from the ST-LINK MCO in bypass mode).
3. BMI088 noise on its own LDO and the board's layout; the Grove/breakout boards on flying wires are worse, so bench numbers are pessimistic.
4. The real connectors, harness lengths, ESD parts, and the ESC connector pin order.
5. The PC3_C analog-switch pad for V5_SENSE (the Nucleo has PC3_C too, on the Arduino A2 header, so this can be tested partly).
6. microSD socket, card detect and SDMMC signal quality at 50 MHz on short traces.
7. Thermal: the MCU next to the IMU (about 7 mm between their courtyards on the 40 x 60 mm board).

---

## 3. Power tree

```
 UBEC 5 V (own 6S lead) ──J_PWR──► TVS SMAJ13CA ─► TPS259472A eFuse (5.7 V clamp, 2 A) ─┐
                                                                                        ├─► 5V_MAIN ──┬─► TLV62569 buck ─► 3V3 (MCU, SD, baro, LEDs, I/O)
 USB-C VBUS ──► USBLC6 ─► B5819W Schottky ─────────────────────────────────────────────┘             ├─► TPS7A2033 LDO ─► 3V3_IMU (BMI088 VDD + VDDIO only)
                                                                                                      ├─► TPS2553 switch, 0.23 A ─► 5V to J_GPS, J_RC
                                                                                                      ├─► TPS2553 switch, 0.72 A ─► 5V to J_RID, J_SYNC
                                                                                                      └─► buzzer
 3V3 ──► TPS2553 switch, 0.15 A ─► 3V3 to J_SYNC
 6S pack ──XT60── ESC (motors) ──J_ESC VBAT pin──► 100k/10k divider ─► ADC (sense only, no power)
 6S pack ──XT60── Pololu D36V50F12 12 V ─► Jetson (own lead; the FC only senses it via J_VJET)
```

### 3.1 Rails

| Rail | Source | Protection | Notes |
|---|---|---|---|
| 5V_IN | External UBEC (on hand), own lead from the pack | SMAJ13CA two-way TVS at the pads (idle up to 13 V, clamps 21.5 V), 22 µF + 100 nF | The V50A has no BEC. UBEC set to 5 V (5.2 V at most: the eFuse may start clamping at 5.25 V) |
| 5V_MAIN | 5V_IN through a TPS259472A eFuse, or USB VBUS through a B5819W | The eFuse holds its output at 5.25 / 5.74 / 6.2 V (min / typ / max) if the input goes higher (UBEC set to 12 V or failed: it heats up, shuts down and retries, so the board is protected but does not run), limits current to about 2.0 A (1.8–2.2 A), blocks a reversed lead to −15 V and any current back into J_PWR. 28 mΩ | 47 µF bulk + 22 µF at the buck. The 6.2 V worst case is 0.2 V over the buck's 6 V absolute maximum; typical is 0.26 V under it |
| 3V3 | TLV62569DBVR 2 A buck, 2.2 µH, 1.5 MHz | Input 22 µF + 100 nF, output 22 µF | Feeds the MCU (VDD, VDDA via ferrite + 1 µF/100 nF, VBAT pin), microSD, BMP581, LEDs, pull-ups, 3V3 on J_SYNC (through its own current-limited switch) |
| 3V3_IMU | TPS7A2033 LDO from 5V_MAIN (not from the buck: the buck's ripple never reaches it) | — | Only the BMI088 (VDD and VDDIO). 7 µVrms noise, 300 mA, ~5 mA load |
| VBAT sense | J_ESC VBAT pin | 100k (0805, 150 V) / 10k + 100 nF; 36.3 V full scale | Rated for 6S (25.2 V) plus 10 V spikes; even at 35 V the pin sees 3.2 V, and the 100k limits any fault current to < 0.35 mA |
| VJET12 sense | J_VJET | 100k / 12k + 100 nF; 30.8 V full scale | Survives a 6S lead plugged in by mistake |
| V5 sense | 5V_MAIN | 10k / 10k + 10 nF into PC3_C | Brown-out detector (3.3) |

Back-feed and reversed input: the eFuse blocks current in both directions when it should, so with only USB
connected nothing reaches J_PWR or the UBEC (it replaced the LM66100 ideal diode on 2026-12-18, whose 6 V rating
gave no overvoltage margin). A lead soldered on backwards does no damage at 5 V.

Supplies that leave the board each have a TPS2553 current-limited switch (2026-12-18, replacing two polyfuses): a
short on one connector folds that supply back within microseconds and the rest of the board keeps running.

| Switch | Feeds | Limit, min–max | R_ILIM |
|---|---|---|---|
| U12 | 5V_EXT1: J_GPS, J_RC | 234–303 mA | 100k |
| U13 | 5V_EXT2: J_RID, J_SYNC | 723–859 mA | 33k |
| U14 | 3V3_SYNC: J_SYNC pin 2 | 155–207 mA | 150k |

### 3.2 Current budget

5V_MAIN (UBEC must supply at least 1.5 A; a 3 A UBEC gives 2x margin):

| Load | Typical | Peak | Notes |
|---|---|---|---|
| 3V3 buck input (table below at 90 %) | 0.18 A | 0.40 A | |
| IMU LDO | 0.01 A | 0.01 A | |
| GPS M10 + compass | 0.05 A | 0.10 A | |
| FS-iA6B | 0.05 A | 0.07 A | |
| Remote ID module | 0.10 A | 0.30 A | ESP32-class module with Wi-Fi beacon + BLE |
| Sync board (Pico) or beam IMU on J_SYNC | 0.03 A | 0.25 A | 0.72 A switch shared with J_RID |
| Buzzer | 0 | 0.03 A | |
| **Total** | **0.42 A** | **1.16 A** | |

3V3 (TLV62569, 2 A rated):

| Load | Typical | Peak |
|---|---|---|
| STM32H743 at 480 MHz, VOS0, peripherals on | 0.20 A | 0.30 A |
| microSD writing | 0.05 A | 0.20 A |
| BMP581, pull-ups, misc | 0.01 A | 0.01 A |
| LEDs | 0.004 A | 0.01 A |
| 3V3 on J_SYNC (beam IMU) | 0.01 A | 0.10 A |
| **Total** | **0.27 A** | **0.62 A** |

### 3.3 Brown-out behaviour

1. **MCU reset level:** option bytes set BOR level 3 (2.7 V), so the MCU resets cleanly before the
   SD card (2.7 V minimum) or the flash misbehave. Set once at bring-up with STM32CubeProgrammer.
2. **Early warning:** ADC3 samples V5_SENSE continuously with its analog watchdog set at 4.4 V. Below
   that, an interrupt sets a flag, stops new SD writes and marks the log. 5V_MAIN bulk (47 µF + 22 µF,
   roughly half that at 5 V) gives a fraction of a millisecond between 4.4 V and the 3V3 rail falling. That is
   not enough to count on any SD write finishing: a card may be busy for many milliseconds and may lose
   data it had already accepted. So the log is a pre-allocated contiguous file with no FAT update in flight,
   every record has a sequence number and CRC, and the reader accepts a damaged or missing tail. How much a
   power cut really costs is measured on the bench with the card used for flying.
3. **In flight, losing 5 V = losing the FC.** The DShot frames stop and the ESC stops the motors on
   signal loss (BLHeli_32 default, to be confirmed on this ESC in D4 with props off). There is no
   way for the FC to keep the quad flying without 5 V, so the UBEC and its lead are flight-critical
   parts: solder the UBEC input to the ESC's battery pads, not to a separate pigtail.
4. **Dips:** the watchdog event is logged with a timestamp even when the rail recovers, so UBEC dips
   during motor transients show up in the log.
5. **Jetson brown-out** is seen on VJET12_SENSE; the firmware treats it like a heartbeat loss (drop
   vision, keep flying), per FC_FIRMWARE.md.

---

## 4. Parts

Stock checked on 2026-12-06 from LCSC's product API and the JLCPCB parts database (via jlcsearch).
"JLC basic" parts carry no extended-part fee. Stock moves daily: recheck at order time.

### 4.1 Main parts

| Function | Part | LCSC # | LCSC stock | JLC stock | Notes |
|---|---|---|---|---|---|
| MCU | **STM32H743VGT6**, LQFP100 (1 MB flash) | C730183 | 1,562 | 1,881 | **Decided 2026-12-15**; same die and pinout as the VIT6, half the flash |
| MCU alt. | STM32H743VIT6, LQFP100 (2 MB) | C114409 | **0** | **0 (not listed)** | Drop-in for a later run when stock returns (as is STM32H753VIT6) |
| IMU | Bosch BMI088, LGA-16 3x4.5 | C194919 | 12,763 | 14,508 | ~$12.66 each; the most expensive part after the MCU |
| Baro | Bosch BMP581, LGA-10 2x2 | C5362283 | 23,272 | 23,992 | |
| 3V3 buck | TI TLV62569DBVR, SOT-23-5, 2 A | C141836 | 297,090 | 368,339 | |
| Buck inductor | Taiyo Yuden MAMK2520T2R2M, 2.2 µH 1008 | C92925 | 6,510 | 6,966 | Saturation 2.0 A max / 2.3 A typ; the 0.62 A peak plus ripple is far below it |
| IMU LDO | TI TPS7A2033PDBVR, SOT-23-5 | C2862740 | 164,880 | 189,812 | Alt: LP5907MFX-3.3 C5370990 (TP clone, 167k) |
| Input eFuse | TI TPS259472ARPWR, VQFN-HR-10 2x2 | C3662789 | 5,720 | — | 2026-12-18, replaces the LM66100 (C2869734). Leadless: only JLCPCB should place it |
| Supply switches | TI TPS2553DBVR, SOT-23-6 | C55266 | 10,264 | — | 3 pcs, replace the polyfuses |
| Current input clamp | BAT54S, SOT-23 | C47546 | 448,820 | — | ESC current signal to 3V3 / GND |
| Buzzer FET | AO3400A, SOT-23 | C20917 | 446,510 | 1,059,771 | JLC basic |
| Buzzer flyback | 1N4148WS, SOD-323 | C2128 | 2,576,650 | 4,547,818 | JLC basic |
| USB ORing diode | B5819W, SOD-123 | C8598 | 1,207,640 | — | |
| Input TVS | Ruilon SMAJ13CA, SMA, two-way | C34418 | 4,190 | — | Low stock. Replaces SMAJ5.0A, which conducted from 6.4 V |
| Crystal | Jiangsu HD-Crystal, 8 MHz 3225, 8 pF | C648984 | 2,355 | 2,360 | Low stock. Alt: X50328MSB2GI C115962 (5032, 20 pF, 436,020), needs a bigger footprint |
| USB ESD | USBLC6-2SC6 (ST), SOT-23-6 | C7519 | 18,825 | — | Alt: UMW USBLC6-2SC6 C2687116 (155,280) |
| Signal ESD | USBLC6-2SC6 (ST), SOT-23-6 | C7519 | 18,825 | — | Same part as USB: 4 more (GPS ×2, receiver, Remote ID), rail pin on that connector's 5 V |
| PPS ESD | TPESD9B5.0ST5G, SOD-923 | C2682268 | 55,760 | 57,032 | One, on the GPS PPS wire pad |
| Buttons (BOOT0, RESET) | TS-1187A-B-A-B, 5.1 mm | C318884 | 195,000 | 458,225 | JLC basic |
| LED green | KT-0603G | C12624 | 46,850 | 70,315 | |
| LED red | KT-0603R | C2286 | 7,707,100 | — | JLC basic |
| Passives | 0402/0603 resistors and MLCCs, 0805 for the VBAT divider | JLC basic | — | — | Chosen during schematic capture |

### 4.2 MCU out of stock

The STM32H743VIT6 has no stock at LCSC or JLCPCB today. Options, best first:

1. **STM32H743VGT6 (C730183)** — the same chip with 1 MB flash instead of 2 MB. Same footprint, pins,
   peripherals and RAM; the .ioc only changes `Mcu.CPN`. Our firmware is far below 1 MB (the D0 link
   check uses 2 MB in `hal/stm32h7/link_check/stm32h743_check.ld`; it would change to 1024K).
2. Buy VIT6 parts from DigiKey/Mouser and send them to JLCPCB as consigned parts (global sourcing).
3. STM32H750VBT6 (C404010, 6,258 in stock): same pinout but only 128 KB flash. Code would have to run
   from external QSPI flash, which brings back the cache-miss jitter the design tab avoids. Not recommended.

**Decided 2026-12-15 (Derek): STM32H743VGT6.** Draw the LQFP100 footprint, order VGT6; VIT6 or H753VIT6
stay drop-ins for a later run.

### 4.3 Connectors

| Ref | Connector | LCSC # | LCSC / JLC stock | Pins (1 → n) |
|---|---|---|---|---|
| J_ESC | JST SM08B-SRSS-TB, SH 1.0 mm 8-pin | C160407 | 143,805 / 146,231 | **Decided 2026-12-15:** GND, VBAT (BAT+), M1, M2, M3, M4, CURR, TLM, as the V50A (straight-through harness) |
| J_GPS | JST SM06B-GHS-TB, GH 6 | C133065 | 28,245 / 29,262 | **Decided 2026-12-15**, Holybro Micro M10 order for its 1:1 cable: 5V, GPS_TX (FC→module RX), GPS_RX (module TX→FC), SCL, SDA, GND. PPS on its own pad |
| J_RC | JST SM04B-GHS-TB, GH 4 | C189895 | 44,885 / 47,523 | 5V, GND, IBUS (RX), SENS (TX) |
| J_RID | JST SM04B-GHS-TB, GH 4 | C189895 | as above | 5V, GND, TX, RX |
| J_JET | JST SM06B-GHS-TB, GH 6 | C133065 | 28,245 / 29,262 | GND, TX, RX, CTS, RTS, GND |
| J_SYNC | JST SM10B-GHS-TB, GH 10 | C2683602 | 36,640 / 36,721 | 5V, 3V3, GND, TX, RX, SCL, SDA, FSYNC, GPIO1, GPIO2 |
| J_VJET | JST-GH 2 (XY-SM02B-GHS-TB clone) | C54582897 | 6,000 / 6,070 | VJET12, GND. **Genuine SM02B-GHS-TB (C189893) is out of stock** |
| J_PWR | **Solder pads** (decided 2026-12-15): 5V and GND, each sized for 20 AWG | — | — | Lighter and vibration-proof; UBEC leads soldered on |
| J_USB | USB-C TYPE-C-31-M-12, 16-pin | C165948 | 332,375 / 358,540 | 5.1k CC pull-downs on CC1 and CC2 |
| microSD | HRO TF-01A push-push with detect | C91145 | 95,510 / 95,558 | |
| SWD | Tag-Connect TC2030-NL footprint | — | — | no part; pogo cable |
| Buzzer | 2 pads | — | — | 5V, BUZ− |

Notes:

- The GH-2 pick is a clone because the genuine JST part is not stocked; it mates with genuine GH
  housings. (J_GPS is now a genuine GH-6, so the GH-8 clone is no longer used.)
- **ESC connector order.** T-Motor's V50A drawing (bottom view, sent by Derek 2026-12-15) labels the
  8-pin connector in this order along its length: **−(GND), +(BAT+), 1, 2, 3, 4, CURR, TELE**.
  This is not the order earlier assumed (VBAT, GND, CURR, TLM, M1–M4), so J_ESC follows the V50A.
  The board's own silkscreen beside the socket (close-up of the same drawing) puts CURR and TELE at
  the end nearer corner ②, so **GND is at the end nearer corner ④**. T-Motor's list is in pin order, so GND is pin 1.
  Derek: the supplied 8P/8P harness is straight through (2026-12-15), so J_ESC copies the V50A:
  pin 1 GND ... pin 8 TLM. Before the first connection (both boards unpowered): beep J_ESC pin 1 to
  the V50A's battery − pad through the harness, and pin 2 to its battery + pad. BAT+ on this connector is the full pack voltage: it only feeds
  the VBAT divider, which sits right at J_ESC.
- Motor numbers on the ESC connector (M1–M4) are ESC channels, not arm positions. The firmware's
  motor order (M0 front-right, M1 rear-right, M2 rear-left, M3 front-left) is mapped to ESC channels
  by a table in the firmware, set in D4 with props off.

---

## 5. Board outline and layout rules

### 5.1 Outline

- **40 x 60 mm, long side front to back** (decided by Derek 2026-12-15, replacing 36 x 36 mm), holes on a
  **30.5 mm square centred on the board**, so it stacks on the V50A. Why: the parts' courtyards total about
  1,800 mm², 79% of both sides of a 36 mm square once the grommet rings are removed; at 40 x 60 they are
  about 40%. The two 12 mm ends beyond the hole square take connectors clear of the grommet rings, the IMU
  sits at the centre of the hole square (the middle of the soft mount), and the board follows the
  body's long axis towards the vision block and the rear. The hole square stays centred along the length
  so the board's mass sits evenly on the four grommets. No standard frame plate fits it; the frame is
  built around it. Placement plan: `hw/kicad/fc_rev_a_placement.svg`, from `hw/kicad/gen/placement.py`,
  which checks every part against the edge, chamfers, grommet rings and the other parts.
- Holes **4.0 mm drilled for standard M3 soft grommets**
  (decided 2026-12-15: the M3 grommets supplied with the V50A, 3 mm bore, 4 mm waist measured by
  Derek, so the same grommets fit both boards). 7 mm ring around each hole for the grommet flange, free of copper on both
  outer layers (except the hole's own chassis connection); the inner layers run through.
- Corner chamfers 3 mm. Arrow on the silkscreen pointing forward.
- 4 layers, 1.6 mm, 1 oz outer / 0.5 oz inner, JLCPCB standard stack-up (JLC04161H-7628):
  - L1: parts, signals.
  - L2: **solid GND, no splits, no traces.**
  - L3: signals with a 3V3 pour around them (5 V runs as 0.5 mm tracks).
  - L4: signals, power parts on the bottom.
- Two-sided assembly: top = MCU, IMU and its LDO, baro, crystal, LEDs, buttons, all connectors except
  J_ESC; bottom = J_ESC, power section (TVS, eFuse, buck, inductor, supply switches), microSD, ESD diodes. This keeps the buck on the other
  side of the ground plane from the IMU.

### 5.2 Rules

1. **IMU** (BMI088) at the centre of the hole square (= board centre), its axes along the board's X (forward) and Y, on
   the top side. Keep-out around it (4.4 x 5 mm: 0.7 mm past the package beside its pad rows, 0.25 mm past its ends) with no vias
   and no L4 traces, and no L1 traces under the package; stitched
   GND ring. Its LDO directly next to it with 1 µF + 100 nF at the pins.
2. **Buck** (inductor and switch node) on the bottom, in the rear-right corner under the J_PWR pads, at least 10 mm
   from the IMU. Small switch-node copper; input cap loop as tight as the footprint allows: 22 µF + 100 nF
   beside VIN, their GND joined to the buck's GND pin by one 0.7 mm track under the chip (`power.py`, locked copper).
3. **ESC connector and VBAT divider** on the left edge, **J_ESC on the bottom side**, at least 10 mm from the IMU.
   The V50A's SH-8 socket is on its underside, contacts offset away from its board (down). The supplied
   harness, folded into a U for board-to-board, presents both plugs the same way (same insertion
   direction, contacts on the same side, pin 1 on the same side), so the FC's socket must be mounted the same way
   up: on the FC's underside, facing out of the left edge, pin 1 (GND) at the rear end like the
   V50A's (nearer corner ④). On the FC's top side the plug would arrive upside down (Derek, 2026-12-16).
   J_ESC is about 3 mm tall and hangs into the gap between the boards: **the FC underside to the
   tallest V50A part under it needs at least 3.5 mm**; if the grommets leave less, taller spacers go in
   when the boards arrive (Derek, 2026-12-16: no design change). Harness checked by Derek 2026-12-16:
   folded into a U, both plugs face the same way. The VBAT net runs
   only from J_ESC's BAT+ pin to the 100k resistor, which sits right at the connector, so 6S never travels
   across the board.
4. **DShot lines** from TIM1 pins straight to J_ESC, 47 Ω at the MCU, over unbroken GND.
5. **Crystal** within 5 mm of PH0/PH1 with a GND guard; no traces under it.
6. **SDMMC** traces under 40 mm, 22 Ω series on CK. Lengths within 30 mm of each other: at the 50 MHz bus clock that is under 0.2 ns of skew, about 1% of a clock period, so tight matching buys nothing (the first plan said ±2 mm; relaxed in layout 2026-12-16).
7. **USB** D+/D− as a 90 Ω pair, USBLC6 at the connector.
8. **ESD** at the connectors that get plugged in the field (GPS, receiver, Remote ID, USB): one two-line array per connector, under it, with its own via to GND 1 mm from the ground pin. The stack harnesses (J_ESC, J_JET, J_SYNC) are wired once to boards that share this ground and have none; DShot keeps its 47 Ω series resistors. (The first plan had a diode on every pin, 26 in all; they crowded the bottom so the board could not be routed.)
9. **Decoupling** 100 nF at each MCU VDD pin, 4.7 µF bulk, 2 x 2.2 µF on VCAP (H743 LDO mode). VDDA
   through a ferrite bead.
10. **Mounting holes** connected to GND through a 0 Ω/RC option, default not fitted (no ground loop
    through the frame carbon).
11. **Baro** away from the airflow under the props and from lit LEDs (BMP581 is light-sensitive);
    open-cell foam over it in the build.
12. Silkscreen: every connector's name and pin 1, the board name/rev, and the forward arrow. Signal names do
    not fit beside the connectors at JLCPCB's 0.8 mm minimum text (tried 2026-12-17), so use this table. Pin 1
    is marked "1" at J_ESC, J_JET and J_SYNC, and by the outline's longer corner tick (square pad on J3) elsewhere:

    | Board label | Pins, from pin 1 |
    |---|---|
    | ESC (J5) | GND, VBAT, M1, M2, M3, M4, current, telemetry |
    | GPS (J6) | 5V, GPS_TX, GPS_RX, MAG_SCL, MAG_SDA, GND |
    | RC (J7) | 5V, GND, iBUS, SENS |
    | RID (J8) | 5V, GND, RID_TX, RID_RX |
    | JETSON (J9) | GND, JET_TX, JET_RX, JET_CTS, JET_RTS, GND |
    | SYNC (J10) | 5V, 3V3, GND, SYNC_TX, SYNC_RX, SYNC_SCL, SYNC_SDA, CAM_FSYNC, SYNC_GPIO1, SYNC_GPIO2 |
    | VJET (J11) | 12 V, GND |
    | J3 (IMU header, not fitted) | 3V3, GND, SCK, MISO, MOSI, CS_ACC, CS_GYRO, INT_GYRO, INT_ACC |
13. **IMU bring-up safeguards (rev A only).** There is no separate IMU test board: the Grove BMI088
    on the Nucleo proves the driver logic, noise and estimator (IMU_TEST_RIG.md), and the SPI +
    data-ready path is first tested on rev A. So rev A carries:
    - **Test pads** (1 mm, bottom side, just outside the IMU keep-out) on SCK, MISO, MOSI, CS_ACC,
      CS_GYRO, INT3, INT1, 3V3_IMU and GND, for a scope or logic analyser.
    - **IMU supply links:** a 0 Ω (0402) from the TPS7A2033 output to 3V3_IMU, fitted, and a second
      0 Ω footprint from 3V3 to 3V3_IMU, not fitted. If the LDO misbehaves, move the link and the
      IMU runs from the main 3V3. Removing both also unpowers the IMU to rule it out.
    - **Fallback header:** an unpopulated 2.54 mm 1 x 9 footprint across the rear, behind the rear grommets, with 3V3, GND,
      SCK, MISO, MOSI, CS_ACC, CS_GYRO, INT3, INT1, in the order of a common breakout. If the
      on-board IMU or its layout fails, a bought SPI BMI088 breakout plugs in here for the bench.
      **Take the on-board BMI088 off the board first:** unpowered, it would be fed through its signal pins and load the bus.
    - Nothing fitted on the header in flight, so it adds no mass or vibration path.

### 5.3 Connector placement on the board (top view, arrow = forward)

| Edge | Connectors | Why |
|---|---|---|
| Front | J_SYNC, J_JET | Vision block is in front of the stack on its dampers |
| Rear | J_RC (left), J_VJET, J_GPS (right); J_PWR pads just inside the rear-right corner | Receiver on the left rear arm; GPS mast at the rear; UBEC and Jetson-regulator sense come from the battery side at the rear |
| Left, between the grommets | J_RID (front, top side) over J_ESC (front, **bottom side**, see 5.2 rule 3); USB-C (rear) | V50A connector is on its left edge (see below); USB reachable from the side of the frame |
| Right, between the grommets | microSD only (bottom side, card out of the right edge) | The TF-01A's two locating holes go through the board about 4 mm in from its edge, where a top-side edge connector would sit, so this edge holds nothing else (found in layout 2026-12-16) |
| Bottom side | buzzer pads | Buzzer taped under the stack |

Layout: `hw/kicad/gen/pcb.py` builds `fc_rev_a.kicad_pcb` from the netlist with this placement (major parts from `placement.py`, small parts next to the pins they serve by `passives.py`), planes, keep-outs and JLCPCB rules (`rules.py`). Routing is staged Freerouting (`route.py`), ground pours and stitching (`finish.py`), then `ripup.py`, a local rip-up router for the connections Freerouting leaves open. Freerouting gives a different result each run, so the routed board file is the master: do not regenerate it to make a small change. `power.py` made the 2026-12-18 change on it in place: swapped parts, hand-set power corner with locked copper, then `ripup.py` for the rest. `ripup.py` also keeps via holes out of every pad that is soldered, so no filled vias are needed.

Manufacturing files: `fab.py` adds part numbers and labels and writes `hw/kicad/fab/` (Gerber and drill zip, BOM, CPL, assembly drawings); it stops if DRC finds an error or an open connection. `check_fab.py` compares those files with the board and netlist, `check_route.py` checks line lengths and `check_supply.py` the 3V3 track resistance. Part rotations in the CPL were checked part by part in JLCPCB's placement preview on 2026-12-18 (16 of 124 parts had been turned wrongly); check again after any part change. JLCPCB's placement check should confirm U7 (barometer), whose library drawing shows marks at two corners.

The exact position along each edge is set in layout.

**V50A orientation (decided 2026-12-15).** From T-Motor's top and bottom views (corner marks ①–④; the
bottom view is the top view flipped front-to-back): the 8-pin connector is on the edge between ② and ④,
opposite the battery pads (between ① and ③), and the motor pads are on the other two edges. The V50A sits
with its battery pads to the right (the power side) and ① front-right, so its connector faces **left**
and each motor's pads point at their own arm: ESC 1 front-right, 2 front-left, 3 rear-right, 4 rear-left.
Firmware motor order (M0 front-right, M1 rear-right, M2 rear-left, M3 front-left) to ESC channel is then
M0→1, M1→3, M2→4, M3→2 (checked with props off in D4).

---

## 6. Drone electronics layout

See [fc_drone_layout.svg](fc_drone_layout.svg) (top view, front up).

- Centre: avionics stack, V50A at the bottom, FC on top, both on soft grommets, 30.5 mm M3.
- Front: vision block (Jetson dev kit + B0266 HAT + stereo beam) on 4 dampers, separate from the stack.
- Underneath, towards the rear: 6S battery; XT60 lead out the rear.
- Rear top: GPS mast. Rear left: receiver, antennas at 90°. Rear right: Remote ID module.
- Right side (power side): battery lead, ESC power, UBEC, Jetson regulator (D36V50F12) near the XT60.
- Left side (signal side): receiver, FC ↔ Jetson, sync leads.

### 6.1 Stack mounting

Both boards on the same four M3 bolts on the 30.5 mm square, soft grommets at each board (the type supplied
with the V50A: 3 mm bore, 4 mm waist), from the frame up:

1. Frame plate: four M3 bolts on a 30.5 mm square, centred (bolts from below, or pressed-in standoffs).
2. V50A on its four grommets; the board sits in the grommet groove and touches only rubber.
3. Nylon spacer or nut on each bolt: sets the FC-to-V50A gap, **at least 3.5 mm under J_ESC** (5.2 rule 3);
   taller spacers if needed when the boards arrive.
4. FC on four grommets of the same type.
5. Nylon lock nuts, snug only: squashed grommets stiffen and pass vibration to the IMU.

Bolt length is about M3 x 20–25 mm (plate + V50A stack + spacer + FC stack + nut). The bolts touch only
rubber and the holes are on net CHASSIS with the 0 Ω to GND not fitted, so the carbon frame is not
part of any ground path.

Frame requirements from the stack:

- Clear space around the 40 x 60 mm FC; it overhangs the hole square about 12 mm front and back.
  Top plate or cover clear of the connectors on all four edges.
- About 10 mm free outside the FC's left edge for the folded J_ESC harness.
- USB-C (left edge) and the microSD slot (right edge, bottom side) reachable with the stack built.
- FC forward arrow along the frame's front, so the board's forward is the frame's forward.
- **The IMU is not aligned with the body axes.** Seen from above, the chip's −Y points forward and its −X right, so in
  firmware (forward, right, down) = (−sensor Y, −sensor X, −sensor Z), for gyro and accelerometer alike (worked out
  from the Bosch axis drawing and the footprint, 2026-12-18). Before any motor is connected, tilt and turn tests on
  the finished board must confirm the sign of every axis.

### 6.2 Harness

Power runs (right side of the frame):

| Run | From → to | Wire | Connector | Length (est.) |
|---|---|---|---|---|
| P1 Main | Battery XT60 → ESC pads | 12 AWG silicone | XT60 + solder | 120 mm |
| P2 ESC bulk cap | ESC pads | 35 V 1000 µF low-ESR (or 2 x 470 µF) | solder | short |
| P3 UBEC in | ESC battery pads → UBEC | 22 AWG | solder | 60 mm |
| P4 FC 5 V | UBEC out → FC J_PWR | 22 AWG pair | soldered to pads | 80 mm |
| P5 Jetson supply in | XT60 pigtail → D36V50F12, 220 µF 50 V at its input | 18 AWG | solder / XT30 | 100 mm |
| P6 Jetson supply out | D36V50F12 → Jetson barrel jack | 18 AWG | 5.5 x 2.5 mm PP3-002B | 150 mm |
| P7 Motors | ESC → motors | motor leads | solder | per arm |

Signal runs (left side of the frame; twisted with their ground):

| Run | From → to | Wires | FC connector | Length (est.) |
|---|---|---|---|---|
| S1 ESC | FC J_ESC → V50A | 8, 1 mm SH harness supplied with the ESC | JST-SH 8 | 30 mm |
| S2 GPS | FC J_GPS → M10 on mast | 6 | JST-GH 6 (Holybro cable) | 150 mm |
| S3 Receiver | FC J_RC → FS-iA6B i-BUS servo port | 4 (or 3) | JST-GH 4 | 100 mm |
| S4 Remote ID | FC J_RID → RID module | 4 | JST-GH 4 | 100 mm |
| S5 Jetson | FC J_JET → Jetson 40-pin header UART (Orin Nano: TX 8, RX 10, RTS 11, CTS 36; check for the module used) | 6 | JST-GH 6 | 150 mm |
| S6 Sync | FC J_SYNC → Pico sync board / B0266 sync / beam IMU | up to 10 | JST-GH 10 | 150 mm |
| S7 Jetson 12 V sense | D36V50F12 output → FC J_VJET | 2 | JST-GH 2 | 150 mm |
| S8 Buzzer | FC pads → buzzer | 2 | solder | 30 mm |

Rules: power and signal runs on opposite sides of the frame; where they must cross, cross at 90°.
The S5/S6 runs reach the damped vision block, so they get a service loop and never pull on the block.

---

## 7. Open questions for Derek

1. ~~**ESC 8-pin order on your V50A**~~ **Decided 2026-12-15:** J_ESC pin 1–8 = GND, VBAT, M1, M2,
   M3, M4, CURR, TLM (T-Motor drawing and silkscreen; harness straight through). Still open from this
   question: settled 2026-12-15 from T-Motor's spec sheet: **V50A** (not SE), 50 A / 55 A peak,
   10–27 V (3–6S), 18.5 g, 30.5 mm M3, BLHeli_32 (TMOTOR T4 02). The CURR scale is not published:
   measured in D4 (props off) against a clamp meter or a known load.
2. ~~**MCU:** OK to order the **STM32H743VGT6** (1 MB) instead of the out-of-stock VIT6?~~
   **Decided 2026-12-15: STM32H743VGT6** (Derek). Stock is confirmed when the BOM is loaded for the order;
   if it has gone, the fallback is the H723/H725 with a new pin map.
3. ~~**Where is the V50A's connector** (which edge)?~~ **Decided 2026-12-15:** left edge of the stack
   (V50A battery pads to the right); J_ESC moves to the FC's left edge (section 5.3).
4. **Remote ID module:** none yet (Derek, 2026-12-15); needed only for D8 free flight (FAA, > 250 g),
   or fly at a FRIA. Plan: a standalone FAA-accepted broadcast module with its own GPS (e.g. BlueMark
   db120, Dronetag Beacon), 5 V powered, bought before D8: no firmware dependency. J_RID keeps 5 V, GND
   and UART so an FC-fed module still fits; with a standalone one only 5 V/GND are used. Not blocking the schematic.
5. ~~**UBEC:**~~ **Decided 2026-12-15:** Derek's micro UBEC, 2-6S in, 5 V 3 A / 12 V 2 A selectable,
   used at **5 V** (3 A = 2.6x the 1.16 A worst case). Before it is ever connected to the FC: set 5 V,
   power it alone from a bench supply or pack, and meter the output (no load, then with a ~1 A load).
   Input soldered to the V50A's battery pads (section 3).
6. ~~**J_PWR:**~~ **Decided 2026-12-15: solder pads.**
7. ~~**USB back-feed:**~~ **Decided 2026-12-15: LM66100 ideal diode**, replaced 2026-12-18 by the TPS259472A eFuse (3.1).
8. ~~**Grommets:**~~ **Decided 2026-12-15:** the V50A's M3 grommets (3 mm bore, 4 mm waist);
   board holes 4.0 mm. Derek's isolation pads suit the GPS / Remote ID
   modules or the vision block, not the bolted stack.
9. **Sync board:** the Pico (RP2040) sync board at 3.3 V logic — is the 10-pin J_SYNC set right, or does
   the B0266 HAT sync come in on a separate wire? **Not blocking (Derek, 2026-12-15):** J_SYNC stays as
   designed (generic 3.3 V lines); the sync wiring is settled when the vision block is built.
10. ~~**Two-sided assembly**~~ **Decided 2026-12-15: two-sided** (power parts on the bottom, away from the IMU).
11. **J_GPS and the Holybro Micro M10** (the GPS now ordered for the rig). It has a JST-GH **6**-pin
    in the order 5V, RX, TX, SCL, SDA, GND, with no PPS pin, and its UART defaults to 115200 (the
    driver tries 115200 and 38400 before UBX set-up). **Decided 2026-12-15: J_GPS is a GH-6 in the
    module's order** (plugs straight in), PPS on its own pad.
12. **Beam IMU for vision (from the vision review, 2026-12-20, FC_FIRMWARE.md V2/V3).** The vision block is on
    dampers, so the FC's IMU cannot serve camera + IMU fusion: an IMU fixed to the camera beam is needed for D9
    (EuRoC: the IMU cut the VO error by about 40 %). Proposed: a BMI088 on the beam instead of the MPU-6050, read by the Pico with
    the frame edges and sent to the Jetson; J_SYNC (USART3/I2C4, FSYNC) stays as designed and as the fallback.
    No change to rev A. Not blocking.

---

## 8. Schematic capture (2026-12-15)

`hw/kicad/fc_rev_a/`, four sheets (MCU, Power, Sensors, Connectors), 153 symbols, 98 nets. Built by
`hw/kicad/gen/build.py` from `design.py`; see `hw/kicad/README.md`. Checks: KiCad ERC 0 errors, 0 warnings;
every pin of the parts on project footprints has a pad; KiCad's netlist matches all 60 MCU pins in `pinmap.csv`, no
single-node nets, connector pinouts as decided. PDF: `hw/kicad/fc_rev_a_schematic.pdf`.

Values chosen during capture (not in the sections above):

| Item | Choice | Why |
|---|---|---|
| 3V3 buck feedback | 100k / 22.1k (0.6 V ref) | 3.31 V |
| HSE load caps | 2 x 10 pF | 8 pF crystal, ~3 pF stray |
| VCAP | 2.2 µF on each of the two pins, separate nets | H743 LDO mode |
| VDDA, VREF+ | from 3V3 through a 0402 ferrite (BLM15AG121), 1 µF + 2 x 100 nF | |
| BOOT0 | 10k to GND, button to 3V3; NRST 100 nF + button to GND, also on TC2030 | DFU and reset |
| IMU / baro chip selects | 10k pull-ups (IMU to 3V3_IMU, baro to 3V3) | deselected while the MCU boots |
| microSD | 10k pull-ups on CMD, D0–D3 and card detect; 22 Ω on CK; 10 µF + 100 nF | SD spec |
| DShot | 47 Ω at the MCU, 10k pull-up to 3V3; no ESD (stack harness, see 5.2 rule 8) | as 2.4 |
| DShot → ESC channel | wired in hardware: M0 (PE9) → ESC 1, M1 (PE11) → 3, M2 (PE13) → 4, M3 (PE14) → 2 | the 5.3 mapping, so firmware motor index = timer channel; firmware can still remap |
| ESC current input | 10k series + 10 nF + BAT54S clamp to 3V3 and GND | the ESC's signal level is not published; 10k keeps the clamp current small if it goes out of range |
| I2C pull-ups | 2.2k to 3V3 on MAG and SYNC buses | 400 kHz |
| ESD | USBLC6-2SC6 arrays on GPS (TX/RX, SCL/SDA), receiver and Remote ID; TPESD9B5.0ST5G on GPS PPS; none on the stack harnesses (J_ESC, J_JET, J_SYNC) or on VBAT_ESC/VJET12 (the 100k dividers protect those pins) | Changed in layout 2026-12-16 |
| TPS259472A | OVCSEL open (5.7 V clamp), R_ILM 1.65k, EN by 470k / 470k from 5V_IN, 10 nF on dVdt, ITIMER, PG and PGTH open | SLVSFC9C: pins pulled up to an input that can be reversed need 350k or more; 10 nF gives about a 25 ms rise, so the bulk capacitors draw no more than 50 mA. The lockout version (TPS259474) was rejected: it only comes back on below about 5.1 V |
| LDO input | 2.2 µF 0603 | 1 µF or more left at 5 V |
| Mounting holes | 4.0 mm plated, 5 mm pad, all on net CHASSIS; 0 Ω to GND not fitted | 5.2 rule 10 |
| BMP581 footprint | drawn from BST-BMP581-DS004-13 fig. 32: pads 0.325 x 0.3, pitch 0.5, rows 1.525 apart, no mask under the part | project library |
| TF-01A footprint | from HRO drawing TF-01A rev A (LCSC C91145), read from the PDF's vector data: 9 contacts 0.70 x 1.30 at 1.10 pitch, shell pads 2.00 x 1.20 and 1.40 x 1.20, two 1.0 mm NPTH locating holes 8.00 apart | the drawing's dimensions run to pad centres, and ours match it within 0.02 mm, the lower right shell pad included (13.58 from the card-detect pad; checked again 2026-12-18). Card detect closes to the shell with a card in, so SD_DETECT reads low = card present |

## 9. Next steps (after review)

1. Derek answers section 7; this document is updated.
2. Open `hw/fc_rev_a.ioc` in CubeMX once and commit its re-saved version.
3. ~~KiCad schematic, with ERC, and the project footprints~~ (done, section 8); then placement and routing per section 5; DRC with
   JLCPCB's rules; BOM and CPL with the LCSC numbers above.
4. Order 5 bare boards and have 2–3 assembled: a spare if one is damaged in bring-up, and a
   second board to compare IMU noise against (IMU_TEST_RIG.md T3).
5. Meanwhile, D1 and D4 on the Nucleo use exactly this pin map (D4 only with Derek's OK, props off).
   The D1 exit (2 kHz SPI with data-ready, no missed samples) closes on rev A.

---

## 10. Changes after the outside reviews (2026-12-18)

Two outside reviews of the routed board (Codex, Gemini); every finding was checked against the datasheets and the board file.

| Change | Why |
|---|---|
| TPS259472A eFuse and SMAJ13CA TVS at the 5 V input | The old TVS clamped at 9.2 V while the parts behind it take 6 V, and the UBEC has a 12 V setting |
| Buck input capacitor beside VIN, one ground copper from it to the buck, 22 µF instead of 10 µF | The loop ran 4.4 mm and its two grounds met only through the inner plane |
| TPS2553 switches on all three supplies that leave the board | J_SYNC's 3V3 had no protection at all; 0.5 A polyfuses trip slowly |
| Clamp and 10k on the ESC current signal; VJET sense from PA4 to PB0 | Out-of-range signals could reach the MCU; PA4 is not a 5 V-tolerant pin |
| Several vias instead of one on 5V_IN, 5V_MAIN and 3V3; a ground via at each ESD array | Single points of failure; long ground paths |
| USB-C front shell slots 1.4 mm | The connector's drawing |
| IMU axis mapping, SD power-loss claim, crystal maker, inductor rating, free pins | Notes were wrong |

Left as they are, with reasons: BMP581 solder mask (Bosch wants none under it), the inductor, the USB-C position (about
0.8 mm further out than its drawing, harmless to the plug).
