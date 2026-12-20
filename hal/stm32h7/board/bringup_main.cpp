// Bring-up firmware for the FC rev A board: stages 5 to 7 of docs/FC_BRINGUP.md.
//
// THERE IS NO MOTOR OUTPUT HERE. The four motor pins (PE9, PE11, PE13, PE14) are plain inputs, TIM1
// is never clocked, and the controller's motor commands go to a variable, whatever the radio's arm
// switch says. Both are checked every second and shown in the log ("motors").
//
//   IMU    BMI088 on SPI1; gyro data-ready on PE7 starts every 2 kHz tick, which reads gyro and
//          accel and runs FlightController::step(). Without data-ready edges TIM6 ticks instead.
//   Baro   BMP581 on SPI4, 50 Hz, data-ready on PE3.
//   GPS    u-blox M10 on UART4, its compass on I2C1. Coordinates are never printed.
//   RC     i-BUS on USART6 RX (PC7).
//   Power  5 V, 3.3 V, battery and Jetson supply, once a second.
//   SD     read once at start; the write test only on command.
//
// Log: USB serial port (any baud rate), and the same text on J_SYNC's UART (USART3) at 921600.
// One-letter commands over USB: ? help, c checklist summary, b buzzer, s SD write test.
//
// The same source builds for the Nucleo (fc_bringup_nucleo) to try USB, GPS, baro and receiver
// before the boards arrive; only the clock input and the LED pins differ.
#include <cmath>
#include <cstdint>
#include <initializer_list>

#include "adc_h7.hpp"
#include "board_h7.hpp"
#include "drv/bmi088.hpp"
#include "drv/bmp581.hpp"
#include "drv/ibus.hpp"
#include "drv/ist83xx.hpp"
#include "drv/ublox.hpp"
#include "fc/flight_controller.hpp"
#include "fc/loop_stats.hpp"
#include "fc/text.hpp"
#include "i2c_h7.hpp"
#include "sd_h7.hpp"
#include "spi1_h7.hpp"
#include "spi_h7.hpp"
#include "stm32h7xx.h"
#include "uart_gps_h7.hpp"
#include "usb_h7.hpp"

namespace {

#if defined(FC_BOARD_REV_A)
constexpr bool kRevA = true;
#else
constexpr bool kRevA = false;
#endif

constexpr uint32_t kLoopHz = 2000;
constexpr uint32_t kTempDiv = 2000;  // IMU temperature once a second
constexpr uint8_t kImuPrio = 1;      // IMU tick and i-BUS: no preemption between them
constexpr uint8_t kSlowPrio = 2;     // baro, GPS
constexpr uint8_t kUsbPrio = 3;
constexpr uint32_t kMotorPins[4] = {9, 11, 13, 14};  // port E, M0..M3

board::ClockInfo g_clk;
board::Tim5Clock g_time;

uint32_t now_us() { return board::tim5_now_us(); }
uint32_t ns(uint64_t cycles) { return static_cast<uint32_t>(cycles * 1000u / (g_clk.sysclk_hz / 1000000u)); }
double deg(double rad) { return rad * 180.0 / 3.141592653589793; }

void say(const char* s) {
    board::usb_write(s);
    board::log_write(s);
}

struct IrqsOff {
    IrqsOff() { __disable_irq(); }
    ~IrqsOff() { __enable_irq(); }
};

// --- motor pins: inputs, always ---------------------------------------------------------------

void motor_pins_input() {
    RCC->AHB4ENR |= RCC_AHB4ENR_GPIOEEN;
    (void)RCC->AHB4ENR;
    for (uint32_t pin : kMotorPins) board::pin_input(GPIOE, pin, board::Pull::None);
}

bool motor_pins_safe() {
    for (uint32_t pin : kMotorPins) {
        if ((GPIOE->MODER >> (2u * pin)) & 3u) return false;
    }
    return (RCC->APB2ENR & RCC_APB2ENR_TIM1EN) == 0u;
}

// --- IMU tick (interrupt context once running) ------------------------------------------------

board::Spi1Device g_acc_bus(GPIOB_BASE, 12u, true);
board::Spi1Device g_gyro_bus(GPIOD_BASE, 11u, false);
drv::Bmi088 g_imu;
drv::IbusParser g_ibus;
fc::FlightController g_fc;
fc::FcInputs g_in;
fc::FcOutputs g_out;
fc::LoopStats g_stats;
volatile float g_motor_sink[4];  // motor commands end here: no motor output exists

enum class TickSource : uint8_t { None, DataReady, Timer };
volatile TickSource g_source = TickSource::None;
volatile uint32_t g_edges = 0, g_accel_edges = 0, g_missed = 0;
uint32_t g_tick = 0, g_last_start = 0;

struct Sums {
    double g[3] = {}, gg[3] = {}, a[3] = {}, aa[3] = {};
    uint32_t n = 0;
    void add(const fc::Vec3& w, const fc::Vec3& f) {
        const double gv[3] = {w.x, w.y, w.z}, av[3] = {f.x, f.y, f.z};
        for (int i = 0; i < 3; ++i) {
            g[i] += gv[i];
            gg[i] += gv[i] * gv[i];
            a[i] += av[i];
            aa[i] += av[i] * av[i];
        }
        ++n;
    }
};
Sums g_sums;

struct Snapshot {
    fc::LoopStats::Window w;
    Sums s;
    fc::Euler att;
    float temp_c = 0.0f;
    bool cal = false;
    uint32_t missed = 0;
};
Snapshot g_pub;
volatile uint32_t g_pub_seq = 0;
float g_temp_c = 0.0f;

void tick() {
    const uint32_t start = board::cycles();
    // The gyro's sample spacing is uneven (about 452 to 548 us). Over 750 us: one went missing.
    if (g_tick != 0u && start - g_last_start > g_clk.sysclk_hz / 1000000u * 750u) g_missed = g_missed + 1u;
    g_last_start = start;
    ++g_tick;
    uint8_t g[drv::Bmi088::kDataLen], a[drv::Bmi088::kDataLen];
    const bool ok = g_gyro_bus.read(drv::Bmi088::Gyro::kData, g, sizeof g) &&
                    g_acc_bus.read(drv::Bmi088::Acc::kData, a, sizeof a);
    if (ok) {
        g_in.gyro = g_imu.gyro(g);
        g_in.accel = g_imu.accel(a);
        g_in.imu_seq = g_tick;  // stands still after a failed read: the controller sees a stale IMU
        g_sums.add(g_in.gyro, g_in.accel);
    }
    if (g_tick % kTempDiv == 1u) {
        uint8_t t[2];
        if (g_acc_bus.read(drv::Bmi088::Acc::kTemp, t, sizeof t)) g_temp_c = drv::Bmi088::temp_c(t);
    }
    g_in.t_us = now_us();
    g_in.rc = g_ibus.latest();
    g_fc.step(g_in, g_out);
    for (int m = 0; m < 4; ++m) g_motor_sink[m] = g_out.motor[m];
    const uint32_t end = board::cycles();
    g_stats.on_step(start, end);
    g_in.last_step_us = static_cast<float>(ns(end - start)) * 0.001f;
    if (g_stats.window().steps >= kLoopHz) {
        g_pub.w = g_stats.take_window();
        g_pub.s = g_sums;
        g_sums = Sums{};
        g_pub.att = g_fc.estimator().euler();
        g_pub.temp_c = g_temp_c;
        g_pub.cal = g_fc.imu_calibrated();
        g_pub.missed = g_missed;
        g_pub_seq = g_pub_seq + 1u;
    }
}

// PE7 gyro data-ready starts the tick. PE8 accel data-ready is only counted, to prove the wire.
void data_ready_init() {
    RCC->APB4ENR |= RCC_APB4ENR_SYSCFGEN;
    (void)RCC->APB4ENR;
    board::pin_input(GPIOE, 7u, board::Pull::Down);
    board::pin_input(GPIOE, 8u, board::Pull::Down);
    SYSCFG->EXTICR[1] = (SYSCFG->EXTICR[1] & ~SYSCFG_EXTICR2_EXTI7) | SYSCFG_EXTICR2_EXTI7_PE;
    SYSCFG->EXTICR[2] = (SYSCFG->EXTICR[2] & ~SYSCFG_EXTICR3_EXTI8) | SYSCFG_EXTICR3_EXTI8_PE;
    EXTI->RTSR1 |= EXTI_RTSR1_TR7 | EXTI_RTSR1_TR8;
    EXTI_D1->PR1 = EXTI_PR1_PR7 | EXTI_PR1_PR8;
    EXTI_D1->IMR1 |= EXTI_IMR1_IM7 | EXTI_IMR1_IM8;
    NVIC_SetPriority(EXTI9_5_IRQn, kImuPrio);
    NVIC_EnableIRQ(EXTI9_5_IRQn);
}

void timer_tick_start() {
    RCC->APB1LENR |= RCC_APB1LENR_TIM6EN;
    (void)RCC->APB1LENR;
    TIM6->PSC = 1u;
    TIM6->ARR = g_clk.pclk1_hz / kLoopHz - 1u;  // timer clock is 2 x pclk1, halved by the prescaler
    TIM6->EGR = TIM_EGR_UG;
    TIM6->SR = 0u;
    TIM6->DIER = TIM_DIER_UIE;
    NVIC_SetPriority(TIM6_DAC_IRQn, kImuPrio);
    NVIC_EnableIRQ(TIM6_DAC_IRQn);
    TIM6->CR1 = TIM_CR1_CEN;
}

bool imu_start() {  // background; the tick is not running yet
    static int last = -1;
    drv::Bmi088Config cfg;
    cfg.gyro_bw = 0x01;  // 2 kHz, 230 Hz filter, as on the Nucleo rig: the numbers stay comparable
    cfg.axes = drv::kFcRevA;
    const drv::Bmi088Status st = g_imu.init(g_acc_bus, g_gyro_bus, &board::delay_ms, cfg);
    if (static_cast<int>(st) != last) {
        last = static_cast<int>(st);
        uint8_t ga = 0, aa = 0;
        (void)g_gyro_bus.read(drv::Bmi088::Gyro::kChipId, &ga, 1);
        (void)g_acc_bus.read(drv::Bmi088::Acc::kChipId, &aa, 1);
        fc::Text<120> t;
        t.str("imu: ").str(drv::to_string(st)).str(", accel id 0x").hex(aa, 2).str(" (0x1E) gyro id 0x");
        t.hex(ga, 2).str(" (0x0F)\n");
        say(t.c_str());
    }
    if (st != drv::Bmi088Status::Ok) return false;
    const uint32_t e0 = g_edges, a0 = g_accel_edges;
    board::delay_ms(50);
    const uint32_t gyro = g_edges - e0, accel = g_accel_edges - a0;
    const bool data_ready = gyro > 80u;
    fc::Text<200> t;
    t.str("imu data-ready in 50 ms: gyro ").u32(gyro).str(" (about 100), accel ").u32(accel).str(" (about 80)\n");
    if (!data_ready) t.str("no gyro data-ready on PE7: using the timer instead\n");
    say(t.c_str());
    g_source = data_ready ? TickSource::DataReady : TickSource::Timer;
    if (!data_ready) timer_tick_start();
    return true;
}

// --- barometer ----------------------------------------------------------------------------------

board::Spi4Bus g_baro_bus;  // the background's until baro_irq(true), then the interrupt's
struct BaroSums {
    uint32_t n = 0, bad = 0;
    double p = 0, pp = 0, t = 0;  // p relative to kRef, to keep the variance exact
    static constexpr double kRef = 100000.0;
};
BaroSums g_baro;
bool g_baro_ok = false;
bool g_baro_skip = false;  // the first data-ready after a start comes before the first measurement

bool baro_read() {
    uint8_t raw[drv::Bmp581::kDataLen];
    hal::BaroSample s;
    if (!g_baro_bus.read(drv::Bmp581::Reg::kData, raw, sizeof raw) || !drv::Bmp581::decode(raw, s)) {
        ++g_baro.bad;
        return false;
    }
    const double p = static_cast<double>(s.pressure_pa) - BaroSums::kRef;
    ++g_baro.n;
    g_baro.p += p;
    g_baro.pp += p * p;
    g_baro.t += static_cast<double>(s.temp_c);
    return true;
}

void baro_int_init() {
    board::pin_input(GPIOE, 3u, board::Pull::Down);
    SYSCFG->EXTICR[0] = (SYSCFG->EXTICR[0] & ~SYSCFG_EXTICR1_EXTI3) | SYSCFG_EXTICR1_EXTI3_PE;
    EXTI->RTSR1 |= EXTI_RTSR1_TR3;
    EXTI_D1->IMR1 |= EXTI_IMR1_IM3;
    NVIC_SetPriority(EXTI3_IRQn, kSlowPrio);
}

void baro_irq(bool on) {
    if (on) {
        EXTI_D1->PR1 = EXTI_PR1_PR3;
        NVIC_ClearPendingIRQ(EXTI3_IRQn);
        NVIC_EnableIRQ(EXTI3_IRQn);
    } else {
        NVIC_DisableIRQ(EXTI3_IRQn);
        __DSB();
        __ISB();
    }
}

void baro_start() {
    static int last = -1;
    baro_irq(false);
    const drv::Bmp581Status st = drv::Bmp581::init(g_baro_bus, &board::delay_ms);
    g_baro_ok = st == drv::Bmp581Status::Ok;
    if (static_cast<int>(st) != last) {
        last = static_cast<int>(st);
        uint8_t id = 0;
        (void)g_baro_bus.read(drv::Bmp581::Reg::kChipId, &id, 1);
        fc::Text<96> t;
        t.str("baro: ").str(drv::to_string(st)).str(", id 0x").hex(id, 2).str(" (0x50)\n");
        say(t.c_str());
    }
    if (g_baro_ok) {
        g_baro = BaroSums{};
        g_baro_skip = true;
        baro_irq(true);
    }
}

// --- compass: I2C1 is its own bus here, so the background reads it directly ---------------------

drv::Ist83xx g_mag;
uint8_t g_mag_addr = 0;
bool g_mag_ok = false, g_mag_triggered = false;
struct MagSums {
    uint32_t n = 0, bad = 0;
    double b[3] = {};
};
MagSums g_mag_sums;

void mag_start() {
    board::g_i2c1.unstick();
    for (uint8_t addr : {drv::Ist83xx::kAddr8308, drv::Ist83xx::kAddr8310}) {
        board::I2cRegBus bus(board::g_i2c1, addr);
        const drv::Ist83xx::Model m = drv::Ist83xx::identify(bus);
        if (m == drv::Ist83xx::Model::None) continue;
        g_mag_ok = g_mag.init(bus, m, &board::delay_ms) == drv::Ist83xx::Status::Ok;
        g_mag_addr = addr;
        g_mag_triggered = false;
        g_mag_sums = MagSums{};
        fc::Text<96> t;
        t.str("compass: ").str(drv::to_string(m)).str(g_mag_ok ? " ok\n" : " found, set-up failed\n");
        say(t.c_str());
        return;
    }
}

void mag_poll(uint32_t now) {
    static uint32_t next = 0;
    if (!g_mag_ok || static_cast<int32_t>(now - next) < 0) return;
    next = now + 15000u;
    if (g_mag.needs_trigger() && !g_mag_triggered) {
        g_mag_triggered = board::g_i2c1.write(g_mag_addr, drv::Ist83xx::kTriggerReg, drv::Ist83xx::kTrigger);
        if (!g_mag_triggered) ++g_mag_sums.bad;
        return;
    }
    g_mag_triggered = false;
    uint8_t raw[drv::Ist83xx::kDataLen];
    fc::Vec3 b;
    if (!board::g_i2c1.read(g_mag_addr, g_mag.data_reg(), raw, sizeof raw)) {
        ++g_mag_sums.bad;
    } else if (g_mag.decode(raw, b)) {
        ++g_mag_sums.n;
        g_mag_sums.b[0] += b.x;
        g_mag_sums.b[1] += b.y;
        g_mag_sums.b[2] += b.z;
    }
}

// --- GPS and receiver ---------------------------------------------------------------------------

board::GpsUart g_gps_uart;
drv::Ublox g_gps(g_gps_uart);
volatile uint32_t g_gps_bytes = 0, g_gps_line_errors = 0;
volatile uint32_t g_rc_bytes = 0, g_rc_line_errors = 0;

void ibus_init() {
    RCC->AHB4ENR |= RCC_AHB4ENR_GPIOCEN;
    RCC->APB2ENR |= RCC_APB2ENR_USART6EN;
    (void)RCC->APB2ENR;
    board::pin_af(GPIOC, 7u, 7u, false, board::Pull::Up);  // idle high
    USART6->CR1 = 0u;
    USART6->BRR = (g_clk.pclk1_hz + 115200u / 2u) / 115200u;  // rcc_pclk2, the same 120 MHz
    USART6->CR1 = USART_CR1_RE | USART_CR1_RXNEIE_RXFNEIE | USART_CR1_UE;
    NVIC_SetPriority(USART6_IRQn, kImuPrio);
    NVIC_EnableIRQ(USART6_IRQn);
}

// --- buzzer: TIM4 channel 3 on PD14, 4 kHz ------------------------------------------------------

uint32_t g_beep_until = 0;
bool g_beeping = false;

void beep(uint32_t ms) {
    RCC->AHB4ENR |= RCC_AHB4ENR_GPIODEN;
    RCC->APB1LENR |= RCC_APB1LENR_TIM4EN;
    (void)RCC->APB1LENR;
    TIM4->CR1 = 0u;
    TIM4->PSC = 2u * g_clk.pclk1_hz / 1000000u - 1u;  // 1 MHz
    TIM4->ARR = 249u;
    TIM4->CCR3 = 125u;
    TIM4->CCMR2 = (6u << TIM_CCMR2_OC3M_Pos) | TIM_CCMR2_OC3PE;  // PWM mode 1
    TIM4->CCER = TIM_CCER_CC3E;
    TIM4->EGR = TIM_EGR_UG;
    TIM4->CR1 = TIM_CR1_CEN;
    board::pin_af(GPIOD, 14u, 2u);
    g_beep_until = now_us() + ms * 1000u;
    g_beeping = true;
}

void beep_poll(uint32_t now) {
    if (!g_beeping || static_cast<int32_t>(now - g_beep_until) < 0) return;
    g_beeping = false;
    board::pin_output(GPIOD, 14u);  // low: the transistor is off
    TIM4->CR1 = 0u;
}

// --- log ----------------------------------------------------------------------------------------

struct Totals {  // since start, for the checklist summary
    uint32_t seconds = 0, imu_seconds = 0, baro_seconds = 0, baro_bad = 0;
    uint32_t mag_seconds = 0, gps_fix = 0, rc_seconds = 0;
    bool motors_always_safe = true;
    board::Volts v;
    board::SdStatus sd = board::SdStatus::NoCard;
    bool sd_tested = false;
};
Totals g_tot;

template <size_t N>
void mean_std(fc::Text<N>& t, double sum, double sq, double n, double scale) {
    const double mean = sum / n;
    const double var = sq / n - mean * mean;
    t.ch(' ').fixed(static_cast<int32_t>(mean * scale * 1000.0), 3);
    t.ch('~').fixed(static_cast<int32_t>(std::sqrt(var > 0.0 ? var : 0.0) * scale * 1000.0), 3);
}

void log_imu(const Snapshot& p) {
    fc::Text<320> t;
    t.str("  imu ").str(g_source == TickSource::DataReady ? "data-ready " : "TIMER ");
    t.fixed(static_cast<int32_t>(ns(p.w.period_min) / 100u), 1).ch('-');
    t.fixed(static_cast<int32_t>(ns(p.w.period_max) / 100u), 1).str("us step=");
    t.fixed(static_cast<int32_t>(ns(p.w.exec_mean()) / 100u), 1).ch('/');
    t.fixed(static_cast<int32_t>(ns(p.w.exec_max) / 100u), 1).str("us missed=").u32(p.missed);
    t.str(" spi_err=").u32(board::spi1_errors()).str(" T=").fixed(static_cast<int32_t>(p.temp_c * 10.0f), 1);
    t.ch('\n');
    say(t.c_str());
    const double n = p.s.n ? static_cast<double>(p.s.n) : 1.0;
    t.clear().str("  gyro dps");
    for (int i = 0; i < 3; ++i) mean_std(t, p.s.g[i], p.s.gg[i], n, deg(1.0));
    t.str(" acc");
    for (int i = 0; i < 3; ++i) mean_std(t, p.s.a[i], p.s.aa[i], n, 1.0);
    t.str(" rpy ").fixed(static_cast<int32_t>(deg(static_cast<double>(p.att.roll)) * 10.0), 1);
    t.ch(' ').fixed(static_cast<int32_t>(deg(static_cast<double>(p.att.pitch)) * 10.0), 1);
    t.ch(' ').fixed(static_cast<int32_t>(deg(static_cast<double>(p.att.yaw)) * 10.0), 1);
    t.str(p.cal ? " zeroed\n" : " (zeroing: keep still)\n");
    say(t.c_str());
}

void log_baro() {
    if (!g_baro_ok) return;
    static float ref_pa = 0.0f;
    baro_irq(false);
    const bool polled = g_baro.n == 0u;
    if (polled && !baro_read()) {
        g_baro_ok = false;
        ++g_tot.baro_bad;
        say("  baro lost, starting it again\n");
        return;
    }
    const BaroSums b = g_baro;
    g_baro = BaroSums{};
    baro_irq(true);
    const double n = static_cast<double>(b.n), mean = b.p / n;
    const double var = b.pp / n - mean * mean, pa = mean + BaroSums::kRef;
    if (ref_pa <= 0.0f) ref_pa = static_cast<float>(pa);
    if (!polled) ++g_tot.baro_seconds;
    g_tot.baro_bad += b.bad;
    fc::Text<160> t;
    t.str("  baro ").u32(b.n).str("/s Pa ").fixed(static_cast<int32_t>(pa * 10.0), 1);
    t.ch('~').fixed(static_cast<int32_t>(std::sqrt(var > 0.0 ? var : 0.0) * 100.0), 2);
    t.str(" h=").fixed(static_cast<int32_t>(drv::baro_height_m(static_cast<float>(pa), ref_pa) * 100.0f), 2);
    t.str("m T=").fixed(static_cast<int32_t>(b.t / n * 10.0), 1);
    t.str(" spi_err=").u32(g_baro_bus.errors()).str(" bad=").u32(b.bad);
    if (polled) t.str(" NO DATA-READY on PE3");
    t.ch('\n');
    say(t.c_str());
}

void log_mag() {
    if (!g_mag_ok) return;
    const MagSums m = g_mag_sums;
    g_mag_sums = MagSums{};
    if (m.n == 0u) {
        g_mag_ok = false;
        say("  compass lost, looking for it again\n");
        return;
    }
    ++g_tot.mag_seconds;
    fc::Text<160> t;
    t.str("  mag ").u32(m.n).str("/s uT");
    double sq = 0;
    for (double b : m.b) {
        const double ut = b / m.n * 100.0;
        sq += ut * ut;
        t.ch(' ').fixed(static_cast<int32_t>(ut * 10.0), 1);
    }
    t.str(" |B|=").fixed(static_cast<int32_t>(std::sqrt(sq) * 10.0), 1).str(" bad=").u32(m.bad).ch('\n');
    say(t.c_str());
}

void log_gps() {
    static uint32_t last = 0;
    fc::Text<160> t;
    if (g_gps.state() != drv::Ublox::State::Running) {
        if (g_gps_bytes == 0u) return;
        t.str("  gps bytes=").u32(g_gps_bytes).str(", no answer to our set-up yet\n");
        say(t.c_str());
        return;
    }
    NVIC_DisableIRQ(UART4_IRQn);
    __DSB();
    __ISB();
    const hal::GpsFix f = g_gps.fix();
    const uint32_t n = g_gps.fixes();
    NVIC_EnableIRQ(UART4_IRQn);
    if (f.fix_type >= 3) ++g_tot.gps_fix;
    t.str("  gps ").u32(n - last).str("/s fix=").u32(f.fix_type).str(" sats=").u32(f.num_sv);
    if (f.fix_type >= 2) t.str(" accuracy=").fixed(static_cast<int32_t>(f.h_acc_m * 10.0f), 1).ch('m');
    t.str(" bad=").u32(g_gps.checksum_errors()).str(" line=").u32(g_gps_line_errors).ch('\n');
    last = n;
    say(t.c_str());
}

void log_rc() {
    static uint32_t last = 0;
    if (g_rc_bytes == 0u) return;
    fc::RcFrame f;
    uint32_t frames = 0, bad = 0;
    {
        IrqsOff guard;
        f = g_ibus.latest();
        frames = g_ibus.frames();
        bad = g_ibus.checksum_errors();
    }
    if (frames != last) ++g_tot.rc_seconds;
    fc::Text<240> t;
    t.str("  rc ").u32(frames - last).str("/s ch");
    last = frames;
    for (int c = 0; c < f.count && c < fc::kRcMaxChannels; ++c) t.ch(' ').u32(f.ch[c]);
    t.str(g_fc.armed() ? " ARMED (no motor output exists)" : " disarmed");
    t.str(" failsafe=0x").hex(g_fc.failsafe_flags(), 4);
    t.str(" bad=").u32(bad).str(" line=").u32(g_rc_line_errors).ch('\n');
    say(t.c_str());
}

void log_power_and_motors(uint32_t seconds) {
    const board::Volts v = board::adc_read();
    g_tot.v = v;
    const bool safe = motor_pins_safe();
    if (!safe) {
        motor_pins_input();  // must never happen; put them back, and the summary keeps the FAIL
        g_tot.motors_always_safe = false;
    }
    fc::Text<240> t;
    t.str("t=").u32(seconds);
    if (v.ok) {
        t.str(" 5V=").fixed(static_cast<int32_t>(v.v5 * 1000.0f), 3);
        t.str(" 3V3=").fixed(static_cast<int32_t>(v.v3v3 * 1000.0f), 3);
        t.str(" batt=").fixed(static_cast<int32_t>(v.battery * 100.0f), 2);
        t.str(" jetson=").fixed(static_cast<int32_t>(v.jetson * 100.0f), 2);
        t.str(" curr_pin=").fixed(static_cast<int32_t>(v.current_pin * 1000.0f), 3);
    } else {
        t.str(" ADC FAILED");
    }
    t.str(" motors ").str(safe ? "inputs " : "NOT INPUTS ");
    for (uint32_t pin : kMotorPins) t.ch((GPIOE->IDR & (1u << pin)) ? '1' : '0');
    t.str(" usb ").str(board::usb_state()).str(" resets=").u32(board::usb_resets());
    t.str(" lost=").u32(board::usb_dropped()).ch('\n');
    say(t.c_str());
    if (!board::usb_open() && seconds % 5u == 0u) {  // USB silent: its registers, for the UART log
        static const char* const kNames[8] = {"GCCFG", "GOTGCTL", "GINTSTS", "DCTL", "DSTS", "DCFG", "GUSBCFG", "PA"};
        uint32_t r[8];
        board::usb_regs(r);
        t.clear().str("  usb");
        for (int i = 0; i < 8; ++i) t.ch(' ').str(kNames[i]).ch('=').hex(r[i], 8);
        t.ch('\n');
        board::log_write(t.c_str());
    }
}

uint32_t brown_out_level() { return (FLASH->OPTSR_CUR & FLASH_OPTSR_BOR_LEV) >> FLASH_OPTSR_BOR_LEV_Pos; }

void check_line(const char* step, const char* what, bool seen, bool pass) {
    fc::Text<140> t;
    t.str(!seen ? "  ----  " : pass ? "  PASS  " : "  FAIL  ").str(step).ch(' ').str(what).ch('\n');
    say(t.c_str());
}

void summary() {
    const Totals& s = g_tot;
    say("checklist so far (---- = not seen yet):\n");
    check_line("5.7 ", "480 MHz from the crystal", true, g_clk.hse && g_clk.sysclk_hz == 480000000u);
    check_line("5.9 ", "motor pins stayed inputs", true, s.motors_always_safe);
    check_line("5.10", "5 V in 4.4-5.25, 3.3 V in 3.20-3.43 (compare with the meter)", s.v.ok,
               s.v.v5 > 4.4f && s.v.v5 < 5.25f && s.v.v3v3 > 3.20f && s.v.v3v3 < 3.43f);
    check_line("6.1 ", "IMU answers", true, s.imu_seconds > 0u);
    check_line("6.3 ", "gyro data-ready, none missed, no SPI errors, 60 s or more", s.imu_seconds >= 60u,
               g_source == TickSource::DataReady && g_missed == 0u && board::spi1_errors() == 0u);
    check_line("6.5 ", "barometer, no errors, 10 s or more", s.baro_seconds >= 10u,
               s.baro_bad == 0u && g_baro_bus.errors() == 0u);
    check_line("6.6 ", "SD write, read back, restore (command s)", s.sd_tested, s.sd == board::SdStatus::Ok);
    check_line("6.8 ", "compass", s.mag_seconds > 0u, true);
    check_line("6.8 ", "GPS 3D fix", s.gps_fix > 0u, true);
    check_line("6.9 ", "receiver frames", s.rc_seconds > 0u, true);
    check_line("7.4 ", "brown-out level 3", true, brown_out_level() == 3u);
    say("by eye: 6.2 and 6.4 IMU directions, 6.7 buzzer, 6.9 channels, 6.10 failsafe\n");
}

void sd_report(const char* what, board::SdStatus st) {
    fc::Text<160> t;
    t.str("sd ").str(what).str(": ").str(board::to_string(st));
    if (st == board::SdStatus::Ok) t.str(", ").u32(board::sd_size_mb()).str(" MB");
    else if (st != board::SdStatus::NoCard) t.str(", status 0x").hex(board::sd_last_error(), 8);
    t.ch('\n');
    say(t.c_str());
}

void command(int c) {
    switch (c) {
        case '?':
        case 'h': say("commands: c checklist summary, b buzzer, s SD write test (puts the old contents back)\n"); break;
        case 'c': summary(); break;
        case 'b':
            say("beep\n");
            beep(300);
            break;
        case 's': {
            board::SdStatus st = board::sd_start();
            if (st == board::SdStatus::Ok) st = board::sd_write_test();
            g_tot.sd = st;
            g_tot.sd_tested = st != board::SdStatus::NoCard;
            sd_report("write test", st);
            break;
        }
        default: break;
    }
}

void banner() {
    fc::Text<260> t;
    t.str("\ndrone-fc bring-up, ").str(kRevA ? "FC rev A" : "NUCLEO-H753ZI");
    t.str(". No motor output in this firmware.\n");
    t.str("clock ").u32(g_clk.sysclk_hz / 1000000u).str(" MHz, source ");
    t.str(g_clk.hse ? "HSE" : "HSI (crystal did not start)");
    t.str(", chip rev 0x").hex(g_clk.rev_id, 4).str(", reset 0x").hex(RCC->RSR, 8);
    t.str(", brown-out level ").u32(brown_out_level()).ch('\n');
    RCC->RSR |= RCC_RSR_RMVF;
    say(t.c_str());
    say("type ? for commands\n");
}

}  // namespace

extern "C" void EXTI9_5_IRQHandler() {
    const uint32_t p = EXTI_D1->PR1 & (EXTI_PR1_PR7 | EXTI_PR1_PR8);
    EXTI_D1->PR1 = p;
    if (p & EXTI_PR1_PR8) g_accel_edges = g_accel_edges + 1u;
    if (p & EXTI_PR1_PR7) {
        g_edges = g_edges + 1u;
        if (g_source == TickSource::DataReady) tick();
    }
    __DSB();
}

extern "C" void TIM6_DAC_IRQHandler() {
    TIM6->SR = 0u;
    if (g_source == TickSource::Timer) tick();
    __DSB();
}

extern "C" void EXTI3_IRQHandler() {
    EXTI_D1->PR1 = EXTI_PR1_PR3;
    if (g_baro_skip) g_baro_skip = false;
    else (void)baro_read();
    __DSB();
}

extern "C" void UART4_IRQHandler() {
    if (UART4->ISR & (USART_ISR_ORE | USART_ISR_FE | USART_ISR_NE)) {
        UART4->ICR = USART_ICR_ORECF | USART_ICR_FECF | USART_ICR_NECF;
        g_gps_line_errors = g_gps_line_errors + 1u;
    }
    while (UART4->ISR & USART_ISR_RXNE_RXFNE) {
        g_gps_bytes = g_gps_bytes + 1u;
        g_gps.feed(static_cast<uint8_t>(UART4->RDR), now_us());
    }
    __DSB();
}

extern "C" void USART6_IRQHandler() {
    const uint32_t isr = USART6->ISR;
    if (isr & (USART_ISR_ORE | USART_ISR_FE | USART_ISR_NE)) {
        USART6->ICR = USART_ICR_ORECF | USART_ICR_FECF | USART_ICR_NECF;
        g_rc_line_errors = g_rc_line_errors + 1u;
    }
    if (isr & USART_ISR_RXNE_RXFNE) {
        g_rc_bytes = g_rc_bytes + 1u;
        g_ibus.feed(static_cast<uint8_t>(USART6->RDR), now_us());
    }
    __DSB();
}

int main() {
    motor_pins_input();  // first of all
    board::caches_init();
    g_clk = board::sysclk_init(/*hse_bypass=*/!kRevA);
    board::cycles_init();
    board::leds_init();
    g_time.init(g_clk);
    board::log_init(g_clk, 921600u);
    const bool pc_on_usb = board::usb_wires();
    board::usb_init(kUsbPrio);
    banner();
    say(pc_on_usb ? "usb data wires: a PC is connected\n" : "usb data wires: no PC (no cable, or a charge-only one)\n");

    g_fc.init(fc::FcConfig{}, &now_us);
    const uint32_t cyc = g_clk.sysclk_hz / kLoopHz;
    g_stats.configure(cyc, cyc / 100u);

    if (!board::adc_init()) say("adc: start-up FAILED\n");
    board::spi1_init();
    g_baro_bus.init();
    board::g_i2c1.init(board::I2c1::kFast400k, kSlowPrio);
    data_ready_init();
    baro_int_init();
    ibus_init();
    g_gps_uart.init(g_clk.pclk1_hz, kSlowPrio);
    board::usb_poll();
    sd_report("read", board::sd_start());

    bool imu_ok = false;
    uint32_t next_retry = now_us(), next_log = now_us() + 1000000u;
    uint32_t seen = 0, seen_at = 0;
    for (;;) {
        const uint32_t now = now_us();
        board::usb_poll();
        g_gps.poll(now);
        mag_poll(now);
        beep_poll(now);
        const int c = board::usb_read();
        if (c >= 0) command(c);

        if (static_cast<int32_t>(now - next_retry) >= 0) {
            next_retry = now + 2000000u;
            if (!imu_ok) {
                imu_ok = imu_start();
                seen_at = now_us();
            }
            if (!g_baro_ok) baro_start();
            if (!g_mag_ok) mag_start();
        }
        if (static_cast<int32_t>(now - next_log) < 0) continue;
        next_log += 1000000u;
        log_power_and_motors(++g_tot.seconds);
        bool trouble = !g_tot.motors_always_safe || !imu_ok || !g_baro_ok || !g_clk.hse;
        if (imu_ok) {
            Snapshot p;
            uint32_t seq = 0;
            {
                IrqsOff guard;
                p = g_pub;
                seq = g_pub_seq;
            }
            // The gyro's clock is its own, so now and then a second passes without a new block.
            if (seq != seen) {
                seen = seq;
                seen_at = now;
                ++g_tot.imu_seconds;
                log_imu(p);
            } else if (now - seen_at > 2500000u) {
                say("  imu: NO NEW SAMPLES\n");
                trouble = true;
            }
            trouble = trouble || g_missed != 0u || board::spi1_errors() != 0u;
        }
        log_baro();
        log_mag();
        log_gps();
        log_rc();
        board::led_green(g_tot.seconds & 1u);
        board::led_red(trouble);
    }
}
