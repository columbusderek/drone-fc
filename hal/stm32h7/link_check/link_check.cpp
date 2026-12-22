// Link check for the Cortex-M7 build: never flashed, never run. It proves that the flight core
// compiles with the hard-float ABI and links bare-metal with no heap and no exceptions.
// Motor commands go to a volatile sink, never to a peripheral.
#include <cstdint>
#include <cstring>

#include "fc/flight_controller.hpp"
#include "fc/nav_filter.hpp"

extern "C" {
extern uint32_t _sidata, _sdata, _edata, _sbss, _ebss, _estack;
void __libc_init_array();
int main();

void Reset_Handler() {
    // Enable the FPU (CP10/CP11 full access) before any float code runs.
    volatile uint32_t* cpacr = reinterpret_cast<volatile uint32_t*>(0xE000ED88u);
    *cpacr |= (0xFu << 20);
    __asm volatile("dsb\n isb");
    uint32_t* src = &_sidata;
    for (uint32_t* dst = &_sdata; dst < &_edata;) *dst++ = *src++;
    for (uint32_t* dst = &_sbss; dst < &_ebss;) *dst++ = 0;
    __libc_init_array();
    main();
    for (;;) {
    }
}

void Default_Handler() {
    for (;;) {
    }
}

// Minimal vector table: initial SP + reset.
__attribute__((section(".isr_vector"), used)) const void* const g_vectors[] = {
    &_estack,
    reinterpret_cast<const void*>(&Reset_Handler),
    reinterpret_cast<const void*>(&Default_Handler),  // NMI
    reinterpret_cast<const void*>(&Default_Handler),  // HardFault
};

// newlib's init array helpers reference these; no OS underneath.
void _init() {}
void _fini() {}
}

namespace {
fc::FlightController g_fc;
fc::NavFilter g_nav;
volatile float g_nav_sink;
volatile float g_motor_sink[4];
volatile uint32_t g_fake_time_us = 0;
volatile float g_fake_gyro = 0.0f;
uint32_t clock_us() { return g_fake_time_us; }
}  // namespace

int main() {
    fc::FcConfig cfg;
    g_fc.init(cfg, &clock_us);
    const fc::Vec3 rest{0.0f, 0.0f, -fc::kGravity}, mag{0.2f, 0.0f, 0.4f}, none;
    g_nav.start(fc::NavConfig{}, 0, rest, mag, 0.0f, none, 1.0f);
    fc::FcInputs in;
    fc::FcOutputs out;
    for (uint32_t i = 0;; ++i) {
        in.t_us = i * 500u;
        g_fake_time_us = in.t_us;
        in.imu_seq = i;
        in.gyro = fc::Vec3{g_fake_gyro, 0.0f, 0.0f};
        in.accel = fc::Vec3{0.0f, 0.0f, -fc::kGravity};
        g_fc.step(in, out);
        if (g_nav.imu(in.t_us, in.gyro, in.accel, 0.0005f)) {
            g_nav.gps(in.t_us, none, none, 1.0f, 1.0f, 0.2f);
            g_nav.baro(in.t_us, 0.0f);
            g_nav.compass(in.t_us, mag);
            g_nav.range(in.t_us, 1.0f, 0.1f);
            g_nav.flow(in.t_us, 0.0f, 0.0f, 0.1f);
            g_nav.camera_flow(in.t_us, none, rest);
            g_nav.place_new(in.t_us, 1, mag, 0.01f);
            g_nav.place_seen(in.t_us, 1, none, fc::Quat{}, mag, 0.01f);
            g_nav_sink = g_nav.position_sigma().x;
        }
        for (int m = 0; m < 4; ++m) g_motor_sink[m] = out.motor[m];
    }
}
