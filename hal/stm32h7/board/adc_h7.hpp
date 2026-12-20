// Slow voltage readings on rev A: battery, ESC current, Jetson 12 V (ADC1), the board's own 5 V
// (ADC3, the PC3_C pad) and the 3.3 V supply, worked out from the chip's internal reference.
// Single polled conversions from the background loop (about 0.1 ms each).
#pragma once

#include <cstdint>

namespace board {

struct Volts {
    float v3v3 = 0;     // the analog supply, from the factory-measured internal reference
    float v5 = 0;       // 5V_MAIN, through 10k / 10k
    float battery = 0;  // at the ESC connector's battery pin, through 100k / 10k
    float jetson = 0;   // at VJET, through 100k / 12k
    float current_pin = 0;  // volts on the ESC current pin: its scale is not known yet
    bool ok = false;
};

bool adc_init();
Volts adc_read();

}  // namespace board
