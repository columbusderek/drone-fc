#include "drv/bmp581.hpp"

#include <cmath>

namespace drv {

const char* to_string(Bmp581Status s) {
    switch (s) {
        case Bmp581Status::Ok: return "ok";
        case Bmp581Status::NoAnswer: return "no answer";
        case Bmp581Status::WrongId: return "wrong chip id";
        case Bmp581Status::NotReady: return "not ready after reset";
        case Bmp581Status::ConfigCheck: return "config did not read back";
        case Bmp581Status::OdrInvalid: return "rate too fast for the oversampling";
    }
    return "?";
}

namespace {

// Change only the masked bits (the rest are reserved or factory settings), then read back.
bool update_check(RegBus& bus, uint8_t reg, uint8_t mask, uint8_t value) {
    uint8_t v = 0;
    if (!bus.read(reg, &v, 1)) return false;
    if (!bus.write(reg, static_cast<uint8_t>((v & ~mask) | value))) return false;
    return bus.read(reg, &v, 1) && (v & mask) == value;
}

}  // namespace

Bmp581Status Bmp581::init(RegBus& bus, DelayMsFn delay_ms, const Bmp581Config& cfg) {
    uint8_t v = 0;
    // On SPI the first read after power-up or reset only selects the interface; ignore it.
    (void)bus.read(Reg::kChipId, &v, 1);
    if (!bus.write(Reg::kCmd, kSoftResetCmd)) return Bmp581Status::NoAnswer;
    delay_ms(3);  // reset takes 2 ms
    (void)bus.read(Reg::kChipId, &v, 1);

    if (!bus.read(Reg::kChipId, &v, 1) || v == 0x00 || v == 0xFF) return Bmp581Status::NoAnswer;
    if (v != kChipIdValue) return Bmp581Status::WrongId;
    uint8_t por = 0, status = 0;
    if (!bus.read(Reg::kIntStatus, &por, 1) || !bus.read(Reg::kStatus, &status, 1)) {
        return Bmp581Status::NoAnswer;
    }
    // Reset complete (bit 4); calibration memory ready (bit 1) and without error (bit 2).
    if (!(por & 0x10u) || (status & 0x06u) != 0x02u) return Bmp581Status::NotReady;

    // Standby with deep standby disabled: the settings below are only kept in this state.
    const uint8_t odr = static_cast<uint8_t>(0x80u | ((cfg.odr & 0x1Fu) << 2));
    if (!update_check(bus, Reg::kOdrConfig, 0xFF, odr)) return Bmp581Status::ConfigCheck;
    delay_ms(3);  // t_standby 2.5 ms
    const uint8_t osr = static_cast<uint8_t>(0x40u | ((cfg.osr_p & 7u) << 3) | (cfg.osr_t & 7u));
    bool ok = update_check(bus, Reg::kOsrConfig, 0x7F, osr);      // 0x40 = pressure on
    ok = ok && update_check(bus, Reg::kIntConfig, 0x0F, 0x0A);    // pulsed, active high, push-pull, on
    ok = ok && update_check(bus, Reg::kIntSource, 0x0F, 0x01);    // data ready only
    ok = ok && update_check(bus, Reg::kOdrConfig, 0xFF, odr | 0x01u);  // normal mode: start
    if (!ok) return Bmp581Status::ConfigCheck;
    delay_ms(5);
    if (!bus.read(Reg::kOsrEff, &v, 1)) return Bmp581Status::NoAnswer;
    return (v & 0x80u) ? Bmp581Status::Ok : Bmp581Status::OdrInvalid;
}

bool Bmp581::decode(const uint8_t raw[kDataLen], hal::BaroSample& out) {
    int32_t t = raw[0] | (raw[1] << 8) | (raw[2] << 16);
    if (t & 0x800000) t -= 0x1000000;
    const int32_t p = raw[3] | (raw[4] << 8) | (raw[5] << 16);
    const float temp_c = static_cast<float>(t) / 65536.0f;
    const float pa = static_cast<float>(p) / 64.0f;
    if (pa < 30000.0f || pa > 125000.0f || temp_c < -40.0f || temp_c > 85.0f) return false;
    out.pressure_pa = pa;
    out.temp_c = temp_c;
    return true;
}

float baro_height_m(float p_pa, float p_ref_pa) {
    return 44330.77f * (1.0f - std::pow(p_pa / p_ref_pa, 0.190263f));  // T0/L, R L / g
}

}  // namespace drv
