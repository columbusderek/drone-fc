// D0 bring-up on the NUCLEO-H753ZI: clocks, a 2 kHz loop and its timing, logged once a second.
//
// TIM6 stands in for the gyro data-ready interrupt (D1 replaces it with EXTI7 from the BMI088).
// Each tick runs the real FlightController::step() on synthetic level-and-still IMU data, so
// the logged step time and CPU load are the flight code's. No RC frame ever arrives, so the
// controller stays disarmed, and its motor commands go to a variable: nothing on this board
// drives a motor or an ESC pin.
//
// Log (USART3 → ST-LINK virtual COM port, 115200 8N1), one line per second:
//   t=12 period=499.998..500.002us jit=0.020us(>5us:0) ovr=0 step=3.120/3.400us load=0.6%
#include <cstdint>

#include "board_h7.hpp"
#include "fc/flight_controller.hpp"
#include "fc/loop_stats.hpp"
#include "fc/text.hpp"
#include "stm32h7xx.h"

namespace {

constexpr uint32_t kLoopHz = 2000;
constexpr uint32_t kJitterLimitNs = 5000;  // D0 exit criterion
constexpr uint32_t kBaud = 115200;

board::ClockInfo g_clk;
board::Tim5Clock g_time;
fc::FlightController g_fc;
fc::FcInputs g_in;
fc::FcOutputs g_out;
fc::LoopStats g_stats;
volatile float g_motor_sink[4];  // the controller's motor commands end here, nowhere else

// Published once a second by the interrupt, read by the background loop.
fc::LoopStats::Window g_pub;
volatile uint32_t g_pub_seq = 0;
uint32_t g_tick = 0;

uint32_t now_us() { return board::tim5_now_us(); }

void tim6_init() {
    RCC->APB1LENR |= RCC_APB1LENR_TIM6EN;
    (void)RCC->APB1LENR;
    const uint32_t tim_hz =
        g_clk.sysclk_hz == g_clk.pclk1_hz ? g_clk.pclk1_hz : 2u * g_clk.pclk1_hz;
    TIM6->CR1 = 0u;
    TIM6->PSC = 1u;                          // tim_hz / 2: 120 MHz at 480 MHz CPU
    TIM6->ARR = tim_hz / 2u / kLoopHz - 1u;  // 59999: 16-bit counter, fits
    TIM6->EGR = TIM_EGR_UG;
    TIM6->SR = 0u;
    TIM6->DIER = TIM_DIER_UIE;
    NVIC_SetPriority(TIM6_DAC_IRQn, 1u);
    NVIC_EnableIRQ(TIM6_DAC_IRQn);
    TIM6->CR1 = TIM_CR1_CEN;
}

// cycles -> nanoseconds at the CPU clock.
uint32_t ns(uint64_t cycles) {
    return static_cast<uint32_t>(cycles * 1000u / (g_clk.sysclk_hz / 1000000u));
}

void log_window(const fc::LoopStats::Window& w, uint32_t seconds) {
    fc::Text<160> t;
    t.str("t=").u32(seconds);
    if (w.periods) {
        t.str(" period=").fixed(static_cast<int32_t>(ns(w.period_min)), 3);
        t.str("..").fixed(static_cast<int32_t>(ns(w.period_max)), 3).str("us");
        t.str(" jit=").fixed(static_cast<int32_t>(ns(w.jitter_max)), 3).str("us");
        t.str("(>5us:").u32(w.over_limit).ch(')');
        t.str(" ovr=").u32(w.overruns);
    }
    t.str(" step=").fixed(static_cast<int32_t>(ns(w.exec_mean())), 3);
    t.ch('/').fixed(static_cast<int32_t>(ns(w.exec_max)), 3).str("us");
    t.str(" load=").fixed(static_cast<int32_t>(w.load_permille()), 1).str("%\n");
    board::log_write(t.c_str());
}

void log_boot() {
    fc::Text<160> t;
    t.str("\ndrone-fc D0 (NUCLEO-H753ZI)\n");
    t.str("cpu ").u32(g_clk.sysclk_hz / 1000000u).str(" MHz from ");
    t.str(g_clk.hse ? "HSE 8 MHz" : "HSI (HSE did not start)");
    t.str(g_clk.vos0 ? ", VOS0" : ", VOS1");
    t.str(", silicon rev ");
    t.str(g_clk.rev_id >= 0x2003u ? "V" : (g_clk.rev_id == 0x1003u ? "Y" : "?"));
    t.str(" (0x").u32(g_clk.rev_id).str(" dec)\n");
    board::log_write(t.c_str());
    t.clear().str("reset cause RSR=").u32(RCC->RSR >> 16).str(" (bits 16..31)\n");
    board::log_write(t.c_str());
    t.clear().str("loop ").u32(kLoopHz).str(" Hz from TIM6, jitter limit ");
    t.fixed(static_cast<int32_t>(kJitterLimitNs), 3).str("us, motors: none\n");
    board::log_write(t.c_str());
    RCC->RSR |= RCC_RSR_RMVF;  // clear the reset flags for next time
}

}  // namespace

extern "C" void TIM6_DAC_IRQHandler() {
    const uint32_t start = board::cycles();
    TIM6->SR = 0u;

    g_in.t_us = now_us();
    g_in.imu_seq = ++g_tick;
    g_in.gyro = fc::Vec3{0.0f, 0.0f, 0.0f};
    g_in.accel = fc::Vec3{0.0f, 0.0f, -fc::kGravity};
    g_in.consecutive_overruns = 0;
    g_fc.step(g_in, g_out);
    for (int m = 0; m < 4; ++m) g_motor_sink[m] = g_out.motor[m];

    const uint32_t end = board::cycles();
    g_stats.on_step(start, end);
    g_in.last_step_us = static_cast<float>(ns(end - start)) * 0.001f;
    if (g_stats.window().steps >= kLoopHz) {
        g_pub = g_stats.take_window();
        g_pub_seq = g_pub_seq + 1u;
    }
    __DSB();  // the SR write must land before return, or the interrupt fires twice
}

int main() {
    board::caches_init();
    g_clk = board::sysclk_init(/*hse_bypass=*/true);  // Nucleo: 8 MHz from the ST-LINK MCO
    board::cycles_init();
    board::leds_init();
    g_time.init(g_clk);
    board::log_init(g_clk, kBaud);
    log_boot();

    fc::FcConfig cfg;
    g_fc.init(cfg, &now_us);
    const uint32_t cyc_per_tick = g_clk.sysclk_hz / kLoopHz;
    g_stats.configure(cyc_per_tick,
                      static_cast<uint32_t>(uint64_t{kJitterLimitNs} * g_clk.sysclk_hz /
                                            1000000000u));
    tim6_init();

    uint32_t seen = 0;
    uint32_t seconds = 0;
    for (;;) {
        const uint32_t seq = g_pub_seq;
        if (seq == seen) continue;
        __disable_irq();
        const fc::LoopStats::Window w = g_pub;
        __enable_irq();
        seen = seq;
        ++seconds;
        board::led_green(seconds & 1u);
        board::led_red(w.over_limit != 0 || w.overruns != 0);
        log_window(w, seconds);
    }
}
