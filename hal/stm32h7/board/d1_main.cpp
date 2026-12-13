// D1 bench firmware for the NUCLEO-H753ZI sensor rig (docs/IMU_TEST_RIG.md).
//
// IMU: Grove BMI088 on I2C1 (accel 0x19, gyro 0x69). The gyro's data-ready pin INT3 (PE7,
// EXTI7) starts each loop tick: read the gyro (and every 4th tick the accel) over I2C with
// interrupts, then run FlightController::step(). If no data-ready edge arrives (INT3 not wired
// yet), TIM6 ticks the loop at the same 2 kHz instead and the banner says so. If the BMI088 does
// not answer, init is retried every 2 s, so it can be plugged in with the board running.
//
// Baro: BMP581 on SPI4, 50 Hz. Its data-ready INT (PE3, EXTI3) reads the sample in an interrupt
// below the IMU's priority, so it never delays a gyro read. Init is retried every 2 s, and after
// the sensor stops giving valid samples. It is logged only: the controller does not use it yet.
//
// GPS: u-blox M10 on UART4 (PD0/PD1), found and configured by drv::Ublox: 5 fixes a second.
//
// Compass: the GPS module's IST8308 or IST8310, on I2C1 with the IMU, ~50 Hz. Its read goes into
// ticks that have neither an accel nor a temperature read and are followed by a full-length gyro
// interval. It is looked for only until the IMU runs: connect it, then reset the board.
//
// RC: FS-iA6B i-BUS on USART6 RX (PC7), 115200.
//
// Output: the controller's motor commands go to a variable. There is no motor or ESC output in
// this firmware, whatever the radio's arm switch says.
//
// Log (ST-LINK virtual COM port, 115200), every second:
//   imu  tick, period, latency (data-ready to step done), I2C errors, late ticks
//   gyro mean and standard deviation per axis (deg/s), accel mean (m/s^2), temperature,
//        estimator roll / pitch / yaw (deg), gyro calibration done
//   baro samples, mean~standard deviation of pressure (Pa), height since the first second (m),
//        temperature, SPI errors, rejected samples
//   mag  samples, mean field (uT, body FRD), its size, heading if level (not calibrated)
//   gps  messages, fix type (0 none, 3 = 3D), satellites, position, accuracy, errors
//   rc   frames per second, channels, errors
#include <cmath>
#include <cstdint>
#include <initializer_list>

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
#include "spi_h7.hpp"
#include "stm32h7xx.h"
#include "uart_gps_h7.hpp"

namespace {

constexpr uint32_t kLoopHz = 2000;
constexpr uint32_t kAccelDiv = 4;     // accel every 4th tick: 500 Hz (I2C time budget)
constexpr uint32_t kTempDiv = 2000;   // temperature once a second, on a tick without an accel read
constexpr uint32_t kTempPhase = 2;
constexpr uint8_t kAccAddr = 0x19, kGyroAddr = 0x69;
constexpr uint8_t kSlowIrqPrio = 2;   // baro and GPS: below the IMU
constexpr uint8_t kIrqPrio = 1;       // EXTI, I2C and USART6 share one level: no preemption

board::ClockInfo g_clk;
board::Tim5Clock g_time;
board::I2cRegBus g_acc_bus(board::g_i2c1, kAccAddr);
board::I2cRegBus g_gyro_bus(board::g_i2c1, kGyroAddr);
drv::Bmi088 g_imu;
drv::IbusParser g_ibus;
fc::FlightController g_fc;
fc::FcInputs g_in;
fc::FcOutputs g_out;
fc::LoopStats g_stats;
volatile float g_motor_sink[4];  // motor commands end here: no motor output exists

enum class TickSource : uint8_t { None, Drdy, Timer };
volatile TickSource g_source = TickSource::None;

// Per-tick state (interrupt context only).
uint8_t g_gyro_raw[6], g_acc_raw[6], g_temp_raw[2];
uint32_t g_tick_start = 0;  // cycles at the tick
uint32_t g_interval = 0;    // cycles from the previous tick to this one
uint32_t g_tick = 0;
uint32_t g_late = 0;        // tick arrived while the previous one was still reading
uint32_t g_extra = 0;       // edges too soon after a tick to be a new sample: ignored
uint32_t g_extra_min = ~0u, g_extra_max = 0;  // when they came, cycles after the tick
uint32_t g_spikes = 0;      // edges whose pulse was already over: noise, ignored
bool g_pending = false;     // a sample became ready during the previous read: run it next
uint32_t g_drdy_edges = 0;
float g_temp_c = 0.0f;
fc::Vec3 g_accel{0.0f, 0.0f, -fc::kGravity};

struct Sums {
    double g[3] = {0, 0, 0}, gg[3] = {0, 0, 0}, a[3] = {0, 0, 0}, aa[3] = {0, 0, 0};
    uint32_t ng = 0, na = 0;
};
Sums g_sums;

// One burst of consecutive raw samples, captured a few seconds after start and then printed by
// the background loop: shows whether gyro noise is vibration, spikes or bad reads.
struct Burst {
    static constexpr uint32_t kN = 1024, kStartTick = 6000;
    int16_t g[kN][3];
    int16_t a[kN][3];
    uint16_t dt_us[kN];
    volatile uint32_t n = 0;
    uint32_t last = 0;
};
Burst g_burst;

// Published once a second from interrupt context, read by the background loop.
struct Snapshot {
    fc::LoopStats::Window w;
    Sums s;
    float temp_c = 0.0f;
    fc::Euler att;
    bool gyro_cal = false;
    uint32_t late = 0, spikes = 0, extra = 0, extra_min = 0, extra_max = 0, i2c_errors = 0, edges = 0;
};
Snapshot g_pub;
volatile uint32_t g_pub_seq = 0;

uint32_t now_us() { return board::tim5_now_us(); }

// --- compass (interrupt context once g_mag_ok is set) ----------------------------------------

drv::Ist83xx g_mag;
uint8_t g_mag_addr = 0;
volatile bool g_mag_ok = false;
bool g_mag_triggered = false;
uint32_t g_mag_next_us = 0;
uint8_t g_mag_raw[drv::Ist83xx::kDataLen];
struct MagSums {
    uint32_t n = 0, bad = 0;
    double b[3] = {0, 0, 0};
};
MagSums g_mag_sums;
uint32_t g_i2c_err_base = 0;  // errors from looking for devices that are not there

uint32_t ns(uint64_t cycles) {
    return static_cast<uint32_t>(cycles * 1000u / (g_clk.sysclk_hz / 1000000u));
}

// --- the loop tick (interrupt context) ------------------------------------------------------

void start_tick(uint32_t start);

void run_step(bool ok) {
    if (ok) {
        const fc::Vec3 w = g_imu.gyro(g_gyro_raw);
        g_in.gyro = w;
        g_in.imu_seq = g_tick;
        const double gv[3] = {w.x, w.y, w.z};
        for (int i = 0; i < 3; ++i) {
            g_sums.g[i] += gv[i];
            g_sums.gg[i] += gv[i] * gv[i];
        }
        ++g_sums.ng;
        if (g_tick >= Burst::kStartTick && g_burst.n < Burst::kN) {
            const uint32_t k = g_burst.n;
            for (int i = 0; i < 3; ++i) {
                g_burst.g[k][i] = static_cast<int16_t>(g_gyro_raw[2 * i] | (g_gyro_raw[2 * i + 1] << 8));
                g_burst.a[k][i] = static_cast<int16_t>(g_acc_raw[2 * i] | (g_acc_raw[2 * i + 1] << 8));
            }
            g_burst.dt_us[k] = static_cast<uint16_t>(ns(g_tick_start - g_burst.last) / 1000u);
            g_burst.n = k + 1u;
        }
        g_burst.last = g_tick_start;
    }
    g_in.accel = g_accel;
    g_in.t_us = now_us();
    g_in.rc = g_ibus.latest();
    g_fc.step(g_in, g_out);
    for (int m = 0; m < 4; ++m) g_motor_sink[m] = g_out.motor[m];

    const uint32_t end = board::cycles();
    g_stats.on_step(g_tick_start, end);
    g_in.last_step_us = static_cast<float>(ns(end - g_tick_start)) * 0.001f;
    if (g_stats.window().steps >= kLoopHz) {
        g_pub.w = g_stats.take_window();
        g_pub.s = g_sums;
        g_sums = Sums{};
        g_pub.temp_c = g_temp_c;
        g_pub.att = g_fc.estimator().euler();
        g_pub.gyro_cal = g_fc.imu_calibrated();
        g_pub.late = g_late;
        g_pub.spikes = g_spikes;
        g_pub.extra = g_extra;
        g_pub.extra_min = g_extra_min;
        g_pub.extra_max = g_extra_max;
        g_pub.i2c_errors = board::g_i2c1.errors() - g_i2c_err_base;
        g_pub.edges = g_drdy_edges;
        g_pub_seq = g_pub_seq + 1u;
    }
    if (g_pending) start_tick(board::cycles());
}

bool g_gyro_ok = false;  // this tick's gyro read succeeded
bool g_accel_due = false;

void on_temp(bool ok) {
    if (ok) g_temp_c = drv::Bmi088::temp_c(g_temp_raw);
    run_step(g_gyro_ok);
}

void on_mag(bool ok) {
    fc::Vec3 b;
    if (!ok) ++g_mag_sums.bad;
    else if (g_mag.decode(g_mag_raw, b)) {
        ++g_mag_sums.n;
        g_mag_sums.b[0] += b.x;
        g_mag_sums.b[1] += b.y;
        g_mag_sums.b[2] += b.z;
    }
    run_step(g_gyro_ok);
}

void on_mag_trigger(bool ok) {
    if (!ok) ++g_mag_sums.bad;
    run_step(g_gyro_ok);
}

// The gyro's only short interval (~452 us) follows its long one (~548 us). A gyro read plus an accel
// (~457 us) or compass (~483 us) read does not fit in it, so those wait for the next tick.
bool short_tick() { return g_interval > g_clk.sysclk_hz / 1000000u * 520u; }

// Starts the compass's next transfer if one is due and fits.
bool start_mag() {
    const uint32_t now = now_us();
    if (!g_mag_ok || static_cast<int32_t>(now - g_mag_next_us) < 0) return false;
    if (short_tick()) return false;
    if (g_mag.needs_trigger() && !g_mag_triggered) {
        g_mag_triggered = true;
        g_mag_next_us = now + 10000u;  // a measurement takes 6 ms
        return board::g_i2c1.start_write(g_mag_addr, drv::Ist83xx::kTriggerReg, drv::Ist83xx::kTrigger, &on_mag_trigger);
    }
    g_mag_triggered = false;
    g_mag_next_us = now + (g_mag.needs_trigger() ? 10000u : 15000u);  // free-running: look at 67 Hz for 50 Hz data
    return board::g_i2c1.start_read(g_mag_addr, g_mag.data_reg(), g_mag_raw, sizeof g_mag_raw, &on_mag);
}

void on_accel(bool ok) {
    if (ok) {
        g_accel = g_imu.accel(g_acc_raw);
        g_sums.a[0] += g_accel.x;
        g_sums.a[1] += g_accel.y;
        g_sums.a[2] += g_accel.z;
        const double av[3] = {g_accel.x, g_accel.y, g_accel.z};
        for (int i = 0; i < 3; ++i) g_sums.aa[i] += av[i] * av[i];
        ++g_sums.na;
    }
    run_step(g_gyro_ok);
}

void on_gyro(bool ok) {
    g_gyro_ok = ok;
    if (g_tick % kAccelDiv == 0) g_accel_due = true;
    if (g_accel_due && !short_tick() &&
        board::g_i2c1.start_read(kAccAddr, drv::Bmi088::Acc::kData, g_acc_raw, 6, &on_accel)) {
        g_accel_due = false;
        return;
    }
    if (g_tick % kTempDiv == kTempPhase &&
        board::g_i2c1.start_read(kAccAddr, drv::Bmi088::Acc::kTemp, g_temp_raw, 2, &on_temp)) {
        return;
    }
    if (start_mag()) return;
    run_step(ok);
}

void tick() {
    const uint32_t start = board::cycles();
    // The gyro's own sample spacing varies: every 5th interval is ~548 us, the next ~452 us.
    // Anything much shorter is a false edge on the wire, not a sample.
    const uint32_t since = start - g_tick_start;
    if (g_tick != 0 && since < g_clk.sysclk_hz / 1000000u * 400u) {
        ++g_extra;
        if (since < g_extra_min) g_extra_min = since;
        if (since > g_extra_max) g_extra_max = since;
        return;
    }
    if (board::g_i2c1.busy()) {  // run it as soon as the current read is done
        ++g_late;
        g_pending = true;
        return;
    }
    start_tick(start);
}

void start_tick(uint32_t start) {
    g_pending = false;
    g_interval = start - g_tick_start;
    g_tick_start = start;
    ++g_tick;
    if (!board::g_i2c1.start_read(kGyroAddr, drv::Bmi088::Gyro::kData, g_gyro_raw, 6, &on_gyro)) {
        run_step(false);
    }
}

// --- barometer ------------------------------------------------------------------------------
//
// SPI4 belongs to the background loop until baro_irq(true), then to the EXTI3 interrupt.

board::Spi4Bus g_baro_bus;

struct BaroSums {
    uint32_t n = 0, bad = 0;
    double p = 0, pp = 0, t = 0;  // p relative to kPRef, to keep the variance exact
    static constexpr double kPRef = 100000.0;
};
BaroSums g_baro;

bool baro_read() {
    uint8_t raw[drv::Bmp581::kDataLen];
    hal::BaroSample s;
    if (!g_baro_bus.read(drv::Bmp581::Reg::kData, raw, sizeof raw) || !drv::Bmp581::decode(raw, s)) {
        ++g_baro.bad;
        return false;
    }
    const double p = static_cast<double>(s.pressure_pa) - BaroSums::kPRef;
    ++g_baro.n;
    g_baro.p += p;
    g_baro.pp += p * p;
    g_baro.t += static_cast<double>(s.temp_c);
    return true;
}

void baro_int_init() {  // PE3 = BMP581 INT, rising edge, EXTI3 (GPIOE and SYSCFG clocks are on)
    board::pin_input(GPIOE, 3u, board::Pull::Down);
    SYSCFG->EXTICR[0] = (SYSCFG->EXTICR[0] & ~SYSCFG_EXTICR1_EXTI3) | SYSCFG_EXTICR1_EXTI3_PE;
    EXTI->RTSR1 |= EXTI_RTSR1_TR3;
    EXTI_D1->IMR1 |= EXTI_IMR1_IM3;
    NVIC_SetPriority(EXTI3_IRQn, kSlowIrqPrio);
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

// --- peripherals ----------------------------------------------------------------------------

void drdy_init() {  // PE7 = BMI088 INT3, rising edge, EXTI7
    RCC->AHB4ENR |= RCC_AHB4ENR_GPIOEEN;
    RCC->APB4ENR |= RCC_APB4ENR_SYSCFGEN;
    (void)RCC->APB4ENR;
    board::pin_input(GPIOE, 7u, board::Pull::Down);  // pulled low while the wire is missing
    SYSCFG->EXTICR[1] = (SYSCFG->EXTICR[1] & ~SYSCFG_EXTICR2_EXTI7) | SYSCFG_EXTICR2_EXTI7_PE;
    EXTI->RTSR1 |= EXTI_RTSR1_TR7;
    EXTI_D1->PR1 = EXTI_PR1_PR7;
    EXTI_D1->IMR1 |= EXTI_IMR1_IM7;
    NVIC_SetPriority(EXTI9_5_IRQn, kIrqPrio);
    NVIC_EnableIRQ(EXTI9_5_IRQn);
}

uint32_t tim_hz() { return g_clk.sysclk_hz == g_clk.pclk1_hz ? g_clk.pclk1_hz : 2u * g_clk.pclk1_hz; }

void tim6_start() {
    RCC->APB1LENR |= RCC_APB1LENR_TIM6EN;
    (void)RCC->APB1LENR;
    TIM6->CR1 = 0u;
    TIM6->PSC = 1u;
    TIM6->ARR = tim_hz() / 2u / kLoopHz - 1u;
    TIM6->EGR = TIM_EGR_UG;
    TIM6->SR = 0u;
    TIM6->DIER = TIM_DIER_UIE;
    NVIC_SetPriority(TIM6_DAC_IRQn, kIrqPrio);
    NVIC_EnableIRQ(TIM6_DAC_IRQn);
    TIM6->CR1 = TIM_CR1_CEN;
}

uint32_t g_rc_overruns = 0, g_rc_line_errors = 0, g_rc_bytes = 0;
// Lowest and highest value of every channel since the last log line: catches quick stick moves.
uint16_t g_rc_min[fc::kRcMaxChannels], g_rc_max[fc::kRcMaxChannels];
void rc_range_reset() {
    for (int c = 0; c < fc::kRcMaxChannels; ++c) {
        g_rc_min[c] = 0xFFFFu;
        g_rc_max[c] = 0u;
    }
}

// Before USART6 takes the pin: with a weak pull-down, only a connected and powered receiver can
// hold the (idle-high) line up.
void rc_pin_check() {
    RCC->AHB4ENR |= RCC_AHB4ENR_GPIOCEN;
    (void)RCC->AHB4ENR;
    board::pin_input(GPIOC, 7u, board::Pull::Down);
    uint32_t high = 0, changes = 0;
    uint32_t prev = 0;
    for (int i = 0; i < 2500; ++i) {  // 50 ms: about seven i-BUS frames
        const uint32_t t0 = now_us();
        while (now_us() - t0 < 20u) {}
        const uint32_t v = (GPIOC->IDR >> 7) & 1u;
        high += v;
        changes += (v != prev);
        prev = v;
    }
    fc::Text<96> t;
    t.str("rc pin PC7: high ").u32(high / 25u).str("%, ").u32(changes).str(" changes in 50 ms\n");
    board::log_write(t.c_str());
}

void ibus_init() {  // USART6 RX on PC7
    RCC->AHB4ENR |= RCC_AHB4ENR_GPIOCEN;
    RCC->APB2ENR |= RCC_APB2ENR_USART6EN;
    (void)RCC->APB2ENR;
    board::pin_af(GPIOC, 7u, 7u, false, board::Pull::Up);  // idle high
    USART6->CR1 = 0u;
    // Kernel clock rcc_pclk2 (USART16SEL reset value), same 120 MHz as PCLK1 here.
    USART6->BRR = (g_clk.pclk1_hz + 115200u / 2u) / 115200u;
    USART6->CR1 = USART_CR1_RE | USART_CR1_RXNEIE_RXFNEIE | USART_CR1_UE;
    NVIC_SetPriority(USART6_IRQn, kIrqPrio);
    NVIC_EnableIRQ(USART6_IRQn);
}

// --- background -----------------------------------------------------------------------------

int32_t mdeg(float rad) { return static_cast<int32_t>(rad * (180000.0f / fc::kPi)); }

void log_line(const char* s) { board::log_write(s); }

void log_snapshot(const Snapshot& p, uint32_t seconds, uint32_t rc_frames) {
    fc::Text<420> t;
    const auto& w = p.w;
    t.str("t=").u32(seconds).str(" imu ");
    t.str(g_source == TickSource::Drdy ? "drdy" : "tim6");
    if (w.periods) {
        const uint32_t mean = static_cast<uint32_t>(w.period_sum / w.periods);
        t.str(" period=").fixed(static_cast<int32_t>(ns(w.period_min)), 3);
        t.ch('/').fixed(static_cast<int32_t>(ns(mean)), 3);
        t.ch('/').fixed(static_cast<int32_t>(ns(w.period_max)), 3).str("us");
    }
    t.str(" lat=").fixed(static_cast<int32_t>(ns(w.exec_mean()) / 100u), 1);
    t.ch('/').fixed(static_cast<int32_t>(ns(w.exec_max) / 100u), 1).str("us");
    t.str(" late=").u32(p.late).str(" spikes=").u32(p.spikes).str(" extra=").u32(p.extra);
    if (p.extra) t.ch('@').u32(ns(p.extra_min) / 1000u).ch('-').u32(ns(p.extra_max) / 1000u).str("us");
    t.str(" i2c_err=").u32(p.i2c_errors);
    t.str(" edges=").u32(p.edges).ch('\n');
    log_line(t.c_str());

    t.clear().str("  gyro dps");
    const double n = p.s.ng ? static_cast<double>(p.s.ng) : 1.0;
    for (int i = 0; i < 3; ++i) {
        const double mean = p.s.g[i] / n;
        double var = p.s.gg[i] / n - mean * mean;
        if (var < 0.0) var = 0.0;
        t.ch(' ').fixed(static_cast<int32_t>(mean * 180000.0 / 3.141592653589793), 3);
        t.str("~").fixed(static_cast<int32_t>(std::sqrt(var) * 180000.0 / 3.141592653589793), 3);
    }
    t.str(" acc");
    const double na = p.s.na ? static_cast<double>(p.s.na) : 1.0;
    for (int i = 0; i < 3; ++i) {
        const double mean = p.s.a[i] / na;
        double var = p.s.aa[i] / na - mean * mean;
        if (var < 0.0) var = 0.0;
        t.ch(' ').fixed(static_cast<int32_t>(mean * 1000.0), 3);
        t.ch('~').fixed(static_cast<int32_t>(std::sqrt(var) * 1000.0), 3);
    }
    t.str(" T=").fixed(static_cast<int32_t>(p.temp_c * 1000.0f), 3);
    t.str(" rpy=").fixed(mdeg(p.att.roll), 3).ch(',').fixed(mdeg(p.att.pitch), 3);
    t.ch(',').fixed(mdeg(p.att.yaw), 3).str(p.gyro_cal ? " cal" : " (cal...)").ch('\n');
    log_line(t.c_str());

    fc::RcFrame f;
    __disable_irq();
    f = g_ibus.latest();
    const uint32_t bad = g_ibus.checksum_errors();
    uint16_t lo[fc::kRcMaxChannels], hi[fc::kRcMaxChannels];
    for (int c = 0; c < fc::kRcMaxChannels; ++c) {
        lo[c] = g_rc_min[c];
        hi[c] = g_rc_max[c];
    }
    rc_range_reset();
    __enable_irq();
    t.clear().str("  rc ").u32(rc_frames).str("/s ch");
    for (int c = 0; c < f.count && c < fc::kRcMaxChannels; ++c) t.ch(' ').u32(f.ch[c]);
    for (int c = 0; c < f.count && c < fc::kRcMaxChannels; ++c) {
        if (hi[c] > lo[c] + 20u) t.str(" [ch").u32(c + 1).ch(' ').u32(lo[c]).ch('-').u32(hi[c]).ch(']');
    }
    // Controller arm state (no motor output exists here); refusal = fc::ArmRefusal.
    t.str(g_fc.armed() ? " ARMED" : " disarmed");
    if (!g_fc.armed()) t.str(" refusal=").u32(static_cast<uint32_t>(g_fc.arming().last_refusal()));
    t.str(" bytes=").u32(g_rc_bytes).str(" bad=").u32(bad).str(" ovr=").u32(g_rc_overruns).str(" ferr=").u32(g_rc_line_errors);
    t.ch('\n');
    log_line(t.c_str());
}

void dump_burst() {
    log_line("burst: dt_us gx gy gz ax ay az (raw counts, chip axes)\n");
    for (uint32_t k = 0; k < Burst::kN; ++k) {
        fc::Text<80> t;
        t.str("b ").u32(g_burst.dt_us[k]);
        for (int i = 0; i < 3; ++i) t.ch(' ').i32(g_burst.g[k][i]);
        for (int i = 0; i < 3; ++i) t.ch(' ').i32(g_burst.a[k][i]);
        t.ch('\n');
        log_line(t.c_str());
    }
    log_line("burst: end\n");
}

bool imu_try_init() {
    drv::Bmi088Config cfg;
    cfg.gyro_bw = 0x01;  // 2 kHz, 230 Hz filter: at 532 Hz the chip's own noise above 400 Hz is 3-5 dps
    const uint32_t stuck = board::g_i2c1.unstick();
    const drv::Bmi088Status st = g_imu.init(g_acc_bus, g_gyro_bus, &board::delay_ms, cfg);
    fc::Text<96> t;
    t.str("bmi088: ").str(drv::to_string(st));
    if (stuck) t.str(" (I2C bus was stuck, clocks: ").u32(stuck).ch(')');
    t.ch('\n');
    log_line(t.c_str());
    return st == drv::Bmi088Status::Ok;
}

// --- compass and GPS, background side ---------------------------------------------------------

void mag_try_init() {  // blocking I2C: only while the IMU loop is not running
    static bool told = false;
    drv::Ist83xx::Model m = drv::Ist83xx::Model::None;
    drv::Ist83xx::Status st = drv::Ist83xx::Status::NoAnswer;
    // Several tries: it sometimes misses the first one after a reset, and once the IMU runs there
    // is no other chance.
    int tries = 0;
    while (st != drv::Ist83xx::Status::Ok && tries < 5) {
        if (tries++ > 0) board::delay_ms(20);
        board::g_i2c1.unstick();
        for (uint8_t addr : {drv::Ist83xx::kAddr8308, drv::Ist83xx::kAddr8310}) {
            board::I2cRegBus bus(board::g_i2c1, addr);
            m = drv::Ist83xx::identify(bus);
            if (m == drv::Ist83xx::Model::None) continue;
            st = g_mag.init(bus, m, &board::delay_ms);
            g_mag_addr = addr;
            break;
        }
    }
    if (st == drv::Ist83xx::Status::Ok) {
        g_mag_next_us = now_us() + 20000u;
        g_mag_ok = true;
    }
    if (told && !g_mag_ok) return;
    told = true;
    fc::Text<96> t;
    t.str("compass: ").str(drv::to_string(st));
    if (m != drv::Ist83xx::Model::None) t.str(", ").str(drv::to_string(m)).str(" at 0x").hex(g_mag_addr, 2);
    if (tries > 1) t.str(" tries=").u32(static_cast<uint32_t>(tries));
    t.ch('\n');
    board::log_write(t.c_str());
}

void log_mag() {
    if (!g_mag_ok) return;
    __disable_irq();
    const MagSums m = g_mag_sums;
    g_mag_sums = MagSums{};
    __enable_irq();
    fc::Text<160> t;
    t.str("  mag ").u32(m.n).str("/s uT");
    if (m.n) {
        double sq = 0;
        for (double b : m.b) {
            const double ut = b / m.n * 100.0;
            sq += ut * ut;
            t.ch(' ').fixed(static_cast<int32_t>(ut * 100.0), 2);
        }
        double hdg = std::atan2(-m.b[1], m.b[0]) * 180.0 / 3.141592653589793;
        if (hdg < 0.0) hdg += 360.0;
        t.str(" |B|=").fixed(static_cast<int32_t>(std::sqrt(sq) * 100.0), 2);
        t.str(" hdg=").fixed(static_cast<int32_t>(hdg * 10.0), 1);
    }
    t.str(" bad=").u32(m.bad).ch('\n');
    board::log_write(t.c_str());
}

board::GpsUart g_gps_uart;
drv::Ublox g_gps(g_gps_uart);
uint32_t g_gps_line_errors = 0, g_gps_bytes = 0;

void log_gps() {
    static uint32_t last_fixes = 0;
    static int last_state = -1;
    const auto st = g_gps.state();
    if (st != drv::Ublox::State::Running) {
        if (last_state != static_cast<int>(st)) {
            board::log_write(g_gps_bytes ? "  gps: bytes arrive but no answer to our set-up yet\n"
                                         : "  gps: silent (searching)\n");
        }
        last_state = static_cast<int>(st);
        return;
    }
    NVIC_DisableIRQ(UART4_IRQn);
    __DSB();
    __ISB();
    const hal::GpsFix f = g_gps.fix();
    const uint32_t n = g_gps.fixes();
    NVIC_EnableIRQ(UART4_IRQn);
    fc::Text<220> t;
    if (last_state != static_cast<int>(st)) t.str("  gps: found at ").u32(g_gps.found_baud()).str(" baud\n");
    last_state = static_cast<int>(st);
    t.str("  gps ").u32(n - last_fixes).str("/s fix=").u32(f.fix_type).str(" sv=").u32(f.num_sv);
    last_fixes = n;
    if (f.fix_type >= 2) {
        t.str(" lat=").fixed(static_cast<int32_t>(f.lat_deg * 1e7), 7);
        t.str(" lon=").fixed(static_cast<int32_t>(f.lon_deg * 1e7), 7);
        t.str(" alt=").fixed(static_cast<int32_t>(f.alt_msl_m * 100.0f), 2);
        t.str("m acc=").fixed(static_cast<int32_t>(f.h_acc_m * 100.0f), 2);
        t.ch('/').fixed(static_cast<int32_t>(f.v_acc_m * 100.0f), 2).str("m vel=");
        for (int i = 0; i < 3; ++i) t.ch(i ? ',' : ' ').fixed(static_cast<int32_t>(f.vel_ned[i] * 100.0f), 2);
    }
    t.str(" bad=").u32(g_gps.checksum_errors()).str(" line=").u32(g_gps_line_errors);
    t.str(" restarts=").u32(g_gps.restarts()).ch('\n');
    board::log_write(t.c_str());
}

bool g_baro_ok = false;

// Wiring check, run once when the barometer does not answer. The Adafruit board pulls SCK, SDI,
// CS and SDO up with ~10k, so a connected and powered wire reads high against our weak pull-down.
// Then read the chip id slowly by hand with every assignment of the five pins PE2-PE6, which
// finds swapped wires. Open-drain with pull-ups: two outputs meeting cannot hurt each other.
void pe_release(uint32_t pin, board::Pull pull) {
    GPIOE->BSRR = 1u << pin;
    GPIOE->OTYPER |= 1u << pin;
    board::pin_input(GPIOE, pin, pull);
}
void pe_set(uint32_t pin, uint32_t v) { GPIOE->BSRR = v ? 1u << pin : 1u << (pin + 16u); }

uint8_t baro_bitbang_id(uint32_t sck, uint32_t cs, uint32_t miso, uint32_t mosi) {
    for (uint32_t pin = 2; pin <= 6; ++pin) pe_release(pin, board::Pull::Up);
    for (uint32_t pin : {sck, cs, mosi}) GPIOE->MODER |= 1u << (2u * pin);  // output, now high
    uint8_t v = 0;
    for (int pass = 0; pass < 2; ++pass) {  // the first read only selects SPI
        pe_set(sck, 0u);
        board::delay_us(5);
        pe_set(cs, 0u);
        board::delay_us(5);
        const uint32_t out = 0x8100u;  // read register 0x01
        uint32_t in = 0;
        for (int b = 15; b >= 0; --b) {
            pe_set(mosi, (out >> b) & 1u);
            board::delay_us(5);
            pe_set(sck, 1u);
            board::delay_us(5);
            in = (in << 1) | ((GPIOE->IDR >> miso) & 1u);
            pe_set(sck, 0u);
        }
        board::delay_us(5);
        pe_set(cs, 1u);
        board::delay_us(20);
        v = static_cast<uint8_t>(in);
    }
    return v;
}

void baro_wire_check() {
    fc::Text<200> t;
    static const char* const kNames[5] = {"SCK", "INT", "CS", "SDO", "SDI"};  // PE2..PE6
    for (uint32_t pin = 2; pin <= 6; ++pin) pe_release(pin, board::Pull::Down);
    board::delay_ms(2);
    t.str("baro wires (pull-down/pull-up):");
    const uint32_t down = GPIOE->IDR;
    for (uint32_t pin = 2; pin <= 6; ++pin) pe_release(pin, board::Pull::Up);
    board::delay_ms(2);
    const uint32_t up = GPIOE->IDR;
    for (uint32_t pin = 2; pin <= 6; ++pin) {
        t.ch(' ').str(kNames[pin - 2]).ch('=').u32((down >> pin) & 1u).ch('/').u32((up >> pin) & 1u);
    }
    t.str("\n");
    board::log_write(t.c_str());
    t.clear().str("baro id by hand, as wired: 0x").hex(baro_bitbang_id(2, 4, 5, 6), 2).ch('\n');
    board::log_write(t.c_str());
    bool found = false;
    for (uint32_t sck = 2; sck <= 6; ++sck)
        for (uint32_t cs = 2; cs <= 6; ++cs)
            for (uint32_t miso = 2; miso <= 6; ++miso)
                for (uint32_t mosi = 2; mosi <= 6; ++mosi) {
                    if (sck == cs || sck == miso || sck == mosi || cs == miso || cs == mosi || miso == mosi) continue;
                    const uint8_t id = baro_bitbang_id(sck, cs, miso, mosi);
                    if (id != drv::Bmp581::kChipIdValue) continue;
                    found = true;
                    t.clear().str("baro answers with: sensor SCK on the ").str(kNames[sck - 2]);
                    t.str(" wire, CS on ").str(kNames[cs - 2]).str(", SDO on ").str(kNames[miso - 2]);
                    t.str(", SDI on ").str(kNames[mosi - 2]).ch('\n');
                    board::log_write(t.c_str());
                }
    if (!found) board::log_write("baro: no answer on any pin assignment\n");
    for (uint32_t pin = 2; pin <= 6; ++pin) {
        GPIOE->OTYPER &= ~(1u << pin);
        board::pin_input(GPIOE, pin, board::Pull::None);
    }
    g_baro_bus.init();
    board::pin_input(GPIOE, 3u, board::Pull::Down);
}

void baro_try_init() {  // interrupt off
    static int last = -1;
    const drv::Bmp581Status st = drv::Bmp581::init(g_baro_bus, &board::delay_ms);
    g_baro_ok = st == drv::Bmp581Status::Ok;
    if (static_cast<int>(st) != last) {  // say it once, not every retry
        last = static_cast<int>(st);
        fc::Text<80> t;
        t.str("bmp581: ").str(drv::to_string(st)).str(g_baro_ok ? "" : " (retrying)");
        t.str(" spi_err=").u32(g_baro_bus.errors()).ch('\n');
        board::log_write(t.c_str());
        if (st == drv::Bmp581Status::NoAnswer) baro_wire_check();
    }
    if (g_baro_ok) {
        g_baro = BaroSums{};
        baro_irq(true);
    }
}

// Once a second. No samples through the interrupt: read once directly, which tells a missing INT
// wire (values still good) from a lost sensor (set it up again).
void log_baro() {
    if (!g_baro_ok) return;
    static bool have_ref = false;
    static float ref_pa = 0.0f;
    baro_irq(false);
    const bool polled = g_baro.n == 0;
    if (polled && !baro_read()) {
        g_baro_ok = false;
        log_line("  baro lost, starting it again\n");
        return;
    }
    const BaroSums b = g_baro;
    g_baro = BaroSums{};
    baro_irq(true);

    const double n = static_cast<double>(b.n);
    const double mean = b.p / n;
    double var = b.pp / n - mean * mean;
    if (var < 0.0) var = 0.0;
    const double pa = mean + BaroSums::kPRef;
    if (!have_ref) {
        have_ref = true;
        ref_pa = static_cast<float>(pa);
    }
    fc::Text<160> t;
    t.str("  baro ").u32(b.n).str("/s Pa ").fixed(static_cast<int32_t>(pa * 100.0), 2);
    t.ch('~').fixed(static_cast<int32_t>(std::sqrt(var) * 100.0), 2);
    t.str(" h=").fixed(static_cast<int32_t>(drv::baro_height_m(static_cast<float>(pa), ref_pa) * 1000.0f), 3);
    t.str("m T=").fixed(static_cast<int32_t>(b.t / n * 100.0), 2);
    t.str(" err=").u32(g_baro_bus.errors()).str(" bad=").u32(b.bad);
    if (polled) t.str(" (no pulses on PE3: INT not wired?)");
    t.ch('\n');
    log_line(t.c_str());
}

void log_rc_only(uint32_t seconds, uint32_t rc_frames) {
    fc::RcFrame f;
    __disable_irq();
    f = g_ibus.latest();
    __enable_irq();
    fc::Text<120> t;
    t.str("t=").u32(seconds).str(" no imu; rc ").u32(rc_frames).str("/s ch");
    for (int c = 0; c < 6; ++c) t.ch(' ').u32(f.ch[c]);
    t.ch('\n');
    log_line(t.c_str());
}

}  // namespace

extern "C" void EXTI9_5_IRQHandler() {
    if (EXTI_D1->PR1 & EXTI_PR1_PR7) {
        EXTI_D1->PR1 = EXTI_PR1_PR7;
        ++g_drdy_edges;
        // The gyro holds INT3 high for over 200 us; a spike picked up by the wire is gone by now.
        if (!(GPIOE->IDR & (1u << 7))) ++g_spikes;
        else if (g_source == TickSource::Drdy) tick();
    }
    __DSB();
}

extern "C" void EXTI3_IRQHandler() {
    EXTI_D1->PR1 = EXTI_PR1_PR3;
    (void)baro_read();
    __DSB();
}

extern "C" void UART4_IRQHandler() {
    if (UART4->ISR & (USART_ISR_ORE | USART_ISR_FE | USART_ISR_NE)) {
        UART4->ICR = USART_ICR_ORECF | USART_ICR_FECF | USART_ICR_NECF;
        ++g_gps_line_errors;
    }
    while (UART4->ISR & USART_ISR_RXNE_RXFNE) {
        ++g_gps_bytes;
        g_gps.feed(static_cast<uint8_t>(UART4->RDR), now_us());
    }
    __DSB();
}

extern "C" void TIM6_DAC_IRQHandler() {
    TIM6->SR = 0u;
    if (g_source == TickSource::Timer) tick();
    __DSB();
}

extern "C" void USART6_IRQHandler() {
    const uint32_t isr = USART6->ISR;
    if (isr & USART_ISR_ORE) {
        USART6->ICR = USART_ICR_ORECF;
        ++g_rc_overruns;
    }
    if (isr & (USART_ISR_FE | USART_ISR_NE)) {
        USART6->ICR = USART_ICR_FECF | USART_ICR_NECF;
        ++g_rc_line_errors;
    }
    if (isr & USART_ISR_RXNE_RXFNE) {
        ++g_rc_bytes;
        const uint32_t before = g_ibus.frames();
        g_ibus.feed(static_cast<uint8_t>(USART6->RDR), now_us());
        if (g_ibus.frames() != before) {
            const fc::RcFrame& f = g_ibus.latest();
            for (int c = 0; c < f.count && c < fc::kRcMaxChannels; ++c) {
                if (f.ch[c] < g_rc_min[c]) g_rc_min[c] = f.ch[c];
                if (f.ch[c] > g_rc_max[c]) g_rc_max[c] = f.ch[c];
            }
        }
    }
}

int main() {
    board::caches_init();
    g_clk = board::sysclk_init(/*hse_bypass=*/true);
    board::cycles_init();
    board::leds_init();
    g_time.init(g_clk);
    board::log_init(g_clk, 115200u);
    log_line("\ndrone-fc D1 bench (NUCLEO-H753ZI): BMI088 + compass on I2C1, BMP581 on SPI4, GPS on UART4, i-BUS on USART6, no motors\n");

    fc::FcConfig cfg;
    g_fc.init(cfg, &now_us);
    const uint32_t cyc = g_clk.sysclk_hz / kLoopHz;
    g_stats.configure(cyc, cyc / 100u);  // nominal 500 us; the chip's own clock sets the real rate

    board::g_i2c1.init(board::I2c1::kFast400k, kIrqPrio);
    rc_pin_check();
    rc_range_reset();
    ibus_init();
    drdy_init();
    g_baro_bus.init();
    baro_int_init();
    g_gps_uart.init(g_clk.pclk1_hz, kSlowIrqPrio);

    bool imu_ok = false, burst_done = false;
    uint32_t last_try = now_us() - 2000000u;
    uint32_t last_baro_try = last_try;
    uint32_t last_rc_log = now_us();
    uint32_t seen = g_pub_seq, seconds = 0, last_frames = 0;
    for (;;) {
        const uint32_t now = now_us();
        g_gps.poll(now);
        if (!g_baro_ok && now - last_baro_try >= 2000000u) {
            last_baro_try = now;
            baro_try_init();
        }
        if (!imu_ok) {
            if (now - last_try >= 2000000u) {
                last_try = now;
                if (!g_mag_ok) mag_try_init();
                g_i2c_err_base = board::g_i2c1.errors();
                imu_ok = imu_try_init();
                if (imu_ok) {
                    // Data-ready edges arrive at 2 kHz once the gyro runs; none in 50 ms = no wire.
                    const uint32_t e0 = g_drdy_edges;
                    board::delay_ms(50);
                    const bool drdy = g_drdy_edges - e0 > 20u;
                    g_source = drdy ? TickSource::Drdy : TickSource::Timer;
                    if (!drdy) tim6_start();
                    log_line(drdy ? "tick: gyro data-ready on PE7 (INT3)\n"
                                  : "tick: TIM6 2 kHz (no data-ready edges on PE7: INT3 not wired?)\n");
                }
            }
            if (now - last_rc_log >= 1000000u) {
                last_rc_log = now;
                ++seconds;
                const uint32_t fr = g_ibus.frames();
                log_rc_only(seconds, fr - last_frames);
                log_baro();
                log_gps();
                last_frames = fr;
                board::led_green(seconds & 1u);
            }
            continue;
        }
        if (!burst_done && g_burst.n == Burst::kN) {
            burst_done = true;
            dump_burst();
        }
        const uint32_t seq = g_pub_seq;
        if (seq == seen) continue;
        __disable_irq();
        const Snapshot p = g_pub;
        __enable_irq();
        seen = seq;
        ++seconds;
        const uint32_t fr = g_ibus.frames();
        board::led_green(seconds & 1u);
        board::led_red(p.w.overruns != 0 || p.late != 0);
        log_snapshot(p, seconds, fr - last_frames);
        log_baro();
        log_mag();
        log_gps();
        last_frames = fr;
    }
}
