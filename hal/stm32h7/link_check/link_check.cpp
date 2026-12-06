// Link check for the Cortex-M7 build: never flashed, never run. It proves that the flight core
// compiles with the hard-float ABI and links bare-metal with no heap and no exceptions.
// Motor commands go to a volatile sink, never to a peripheral.
#include <cstdint>
#include <cstring>

#include "fc/flight_controller.hpp"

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
volatile float g_motor_sink[4];
volatile uint32_t g_fake_time_us = 0;
volatile float g_fake_gyro = 0.0f;
uint32_t clock_us() { return g_fake_time_us; }
}  // namespace

int main() {
    fc::FcConfig cfg;
    g_fc.init(cfg, &clock_us);
    fc::FcInputs in;
    fc::FcOutputs out;
    for (uint32_t i = 0;; ++i) {
        in.t_us = i * 500u;
        g_fake_time_us = in.t_us;
        in.imu_seq = i;
        in.gyro = fc::Vec3{g_fake_gyro, 0.0f, 0.0f};
        in.accel = fc::Vec3{0.0f, 0.0f, -fc::kGravity};
        g_fc.step(in, out);
        for (int m = 0; m < 4; ++m) g_motor_sink[m] = out.motor[m];
    }
}
