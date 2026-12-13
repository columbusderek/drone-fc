// Bosch BMP581 barometer: set-up, decoding and height. Register map and sequences follow Bosch's
// BMP5_SensorAPI (bmp5.c, bmp5_defs.h).
//
// The bus is a RegBus. On SPI there is no acknowledge: a missing sensor reads as all 0s or all
// 1s, so "no answer" is judged from the chip id, and decode() rejects impossible values.
#pragma once

#include <cstdint>

#include "drv/reg_bus.hpp"
#include "hal/hal.hpp"

namespace drv {

enum class Bmp581Status : uint8_t {
    Ok,
    NoAnswer,     // bus error, or the chip id reads 0x00 / 0xFF
    WrongId,
    NotReady,     // reset not reported complete, or calibration memory not ready / in error
    ConfigCheck,  // a setting did not read back
    OdrInvalid,   // the chip says this rate is too fast for this oversampling
};
const char* to_string(Bmp581Status s);

struct Bmp581Config {
    uint8_t odr = 0x0F;    // 50 Hz
    uint8_t osr_p = 0x04;  // pressure oversampling 2^n: 16x
    uint8_t osr_t = 0x00;  // temperature oversampling 2^n: 1x
};

class Bmp581 {
public:
    struct Reg {
        static constexpr uint8_t kChipId = 0x01, kIntConfig = 0x14, kIntSource = 0x15,
                                 kData = 0x1D,  // temperature then pressure, 3 bytes each, LSB first
                                 kIntStatus = 0x27, kStatus = 0x28, kOsrConfig = 0x36,
                                 kOdrConfig = 0x37, kOsrEff = 0x38, kCmd = 0x7E;
    };
    static constexpr uint8_t kChipIdValue = 0x50;
    static constexpr uint8_t kSoftResetCmd = 0xB6;
    static constexpr int kDataLen = 6;

    // Reset, check, configure, and start continuous sampling with a data-ready pulse on INT
    // (push-pull, active high). The chip's own low-pass filter stays off. Blocking, ~15 ms.
    static Bmp581Status init(RegBus& bus, DelayMsFn delay_ms, const Bmp581Config& cfg = {});

    // False (out untouched) if the values are outside the sensor's range: no sample yet after a
    // reset (0x7F7F7F), or the wires are off (all 0s or 1s). Does not set out.t_us.
    static bool decode(const uint8_t raw[kDataLen], hal::BaroSample& out);
};

// Height above the level where the pressure is p_ref, standard atmosphere at 15 C (m).
float baro_height_m(float p_pa, float p_ref_pa = 101325.0f);

}  // namespace drv
