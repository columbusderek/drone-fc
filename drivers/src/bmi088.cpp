#include "drv/bmi088.hpp"

namespace drv {

const char* to_string(Bmi088Status s) {
    switch (s) {
        case Bmi088Status::Ok: return "ok";
        case Bmi088Status::GyroBus: return "gyro: no answer";
        case Bmi088Status::GyroId: return "gyro: wrong chip id";
        case Bmi088Status::AccelBus: return "accel: no answer";
        case Bmi088Status::AccelId: return "accel: wrong chip id";
        case Bmi088Status::AccelError: return "accel: error register set";
        case Bmi088Status::ConfigCheck: return "config did not read back";
    }
    return "?";
}

namespace {

bool read1(RegBus& bus, uint8_t reg, uint8_t& v) { return bus.read(reg, &v, 1); }

// Write, then read back (masking bits that read differently from what was written).
bool write_check(RegBus& bus, uint8_t reg, uint8_t value, uint8_t mask = 0xFF) {
    uint8_t v = 0;
    return bus.write(reg, value) && read1(bus, reg, v) && (v & mask) == (value & mask);
}

}  // namespace

void Bmi088::configure_scales(const Bmi088Config& cfg) {
    axes_ = cfg.axes;
    const float dps_full = 2000.0f / static_cast<float>(1u << (cfg.gyro_range & 0x07u));
    gyro_lsb_ = dps_full / 32768.0f * (fc::kPi / 180.0f);
    const float g_full = 1.5f * static_cast<float>(2u << (cfg.acc_range & 0x03u));
    accel_lsb_ = g_full / 32768.0f * fc::kGravity;
}

Bmi088Status Bmi088::init(RegBus& acc, RegBus& gyro, DelayMsFn delay_ms,
                          const Bmi088Config& cfg) {
    configure_scales(cfg);
    uint8_t id = 0;

    // Gyro: soft reset (30 ms), then check the id.
    if (!gyro.write(Gyro::kSoftReset, kSoftResetCmd)) return Bmi088Status::GyroBus;
    delay_ms(30);
    if (!read1(gyro, Gyro::kChipId, id)) return Bmi088Status::GyroBus;
    if (id != Gyro::kChipIdValue) return Bmi088Status::GyroId;

    // Accel: the first read after power-up or reset only switches an SPI accel out of I2C mode
    // (its result is junk); harmless on I2C.
    (void)read1(acc, Acc::kChipId, id);
    if (!acc.write(Acc::kSoftReset, kSoftResetCmd)) return Bmi088Status::AccelBus;
    delay_ms(2);
    (void)read1(acc, Acc::kChipId, id);
    if (!read1(acc, Acc::kChipId, id)) return Bmi088Status::AccelBus;
    if (id != Acc::kChipIdValue) return Bmi088Status::AccelId;

    // Accel power: active mode, then the sensor on. It boots suspended.
    if (!acc.write(Acc::kPwrConf, 0x00)) return Bmi088Status::AccelBus;
    delay_ms(5);
    if (!acc.write(Acc::kPwrCtrl, 0x04)) return Bmi088Status::AccelBus;
    delay_ms(5);

    // Accel: normal filter (0xA) + ODR, range, INT1 push-pull active high, data-ready on INT1.
    bool ok = write_check(acc, Acc::kConf, static_cast<uint8_t>(0xA0u | (cfg.acc_odr & 0x0Fu)));
    ok = ok && write_check(acc, Acc::kRange, cfg.acc_range & 0x03u);
    ok = ok && write_check(acc, Acc::kInt1IoConf, 0x0A);
    ok = ok && write_check(acc, Acc::kIntMapData, 0x04);

    // Gyro: range, bandwidth (bit 7 always reads 1), normal power, data-ready on INT3.
    ok = ok && write_check(gyro, Gyro::kRange, cfg.gyro_range & 0x07u);
    ok = ok && write_check(gyro, Gyro::kBandwidth, cfg.gyro_bw & 0x0Fu, 0x0F);
    ok = ok && write_check(gyro, Gyro::kLpm1, 0x00);
    ok = ok && write_check(gyro, Gyro::kInt34IoConf, 0x01, 0x0F);
    ok = ok && write_check(gyro, Gyro::kInt34IoMap, 0x01);
    ok = ok && gyro.write(Gyro::kIntCtrl, 0x80);  // write-only bit
    if (!ok) return Bmi088Status::ConfigCheck;

    uint8_t err = 0;
    if (!read1(acc, Acc::kErr, err)) return Bmi088Status::AccelBus;
    if (err & 0x1Du) return Bmi088Status::AccelError;  // fatal_err or error_code
    return Bmi088Status::Ok;
}

fc::Vec3 Bmi088::map(const uint8_t raw[kDataLen], float lsb) const {
    float chip[3];
    for (int i = 0; i < 3; ++i) {
        const int16_t v = static_cast<int16_t>(raw[2 * i] | (raw[2 * i + 1] << 8));
        chip[i] = static_cast<float>(v) * lsb;
    }
    return fc::Vec3{static_cast<float>(axes_.sign[0]) * chip[axes_.axis[0]],
                    static_cast<float>(axes_.sign[1]) * chip[axes_.axis[1]],
                    static_cast<float>(axes_.sign[2]) * chip[axes_.axis[2]]};
}

fc::Vec3 Bmi088::gyro(const uint8_t raw[kDataLen]) const { return map(raw, gyro_lsb_); }
fc::Vec3 Bmi088::accel(const uint8_t raw[kDataLen]) const { return map(raw, accel_lsb_); }

float Bmi088::temp_c(const uint8_t raw[2]) {
    int32_t t = (static_cast<int32_t>(raw[0]) << 3) | (raw[1] >> 5);
    if (t > 1023) t -= 2048;
    return static_cast<float>(t) * 0.125f + 23.0f;
}

}  // namespace drv
