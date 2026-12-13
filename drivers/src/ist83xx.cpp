#include "drv/ist83xx.hpp"

namespace drv {

namespace {

struct Bits {
    uint8_t reg, set, clear;
};
constexpr Bits k8308[] = {
    {0x20, 0x00, 0x02},  // ACTR: not suspended
    {0x30, 0x00, 0x60},  // CNTL1: noise filter setting as PX4
    {0x34, 0x01, 0x02},  // CNTL4: +-200 uT, 13.2 LSB/uT
    {0x41, 0x2D, 0x12},  // OSRCNTL: 32x oversampling on all axes
    {0x31, 0x06, 0x09},  // CNTL2: continuous, 50 Hz (last: starts it)
};
constexpr Bits k8310[] = {
    {0x0D, 0x70, 0x00},  // CNTL3: 16-bit output on all axes, 1320 LSB/gauss
    {0x41, 0x24, 0x1B},  // AVGCNTL: average 16 on all axes
    {0x42, 0xC0, 0x00},  // PDCNTL: normal pulse
};

template <size_t N>
bool apply(RegBus& bus, const Bits (&cfg)[N]) {
    for (const Bits& c : cfg) {
        uint8_t v = 0;
        if (!bus.read(c.reg, &v, 1)) return false;
        if (!bus.write(c.reg, static_cast<uint8_t>((v & ~c.clear) | c.set))) return false;
        if (!bus.read(c.reg, &v, 1)) return false;
        if ((v & c.set) != c.set || (v & c.clear) != 0) return false;
    }
    return true;
}

}  // namespace

const char* to_string(Ist83xx::Model m) {
    switch (m) {
        case Ist83xx::Model::None: return "none";
        case Ist83xx::Model::Ist8308: return "IST8308";
        case Ist83xx::Model::Ist8310: return "IST8310";
    }
    return "?";
}
const char* to_string(Ist83xx::Status s) {
    switch (s) {
        case Ist83xx::Status::Ok: return "ok";
        case Ist83xx::Status::NoAnswer: return "no answer";
        case Ist83xx::Status::NotReady: return "not ready after reset";
        case Ist83xx::Status::ConfigCheck: return "config did not read back";
    }
    return "?";
}

Ist83xx::Model Ist83xx::identify(RegBus& bus) {
    uint8_t id = 0;
    if (!bus.read(0x00, &id, 1)) return Model::None;
    if (id == 0x08) return Model::Ist8308;
    if (id == 0x10 || id == 0xA3) return Model::Ist8310;  // 0xA3: IST8310J
    return Model::None;
}

Ist83xx::Status Ist83xx::init(RegBus& bus, Model m, DelayMsFn delay_ms) {
    model_ = Model::None;
    if (m == Model::None) return Status::NoAnswer;
    const uint8_t reset_reg = m == Model::Ist8308 ? 0x32 : 0x0B;
    if (!bus.write(reset_reg, 0x01)) return Status::NoAnswer;
    delay_ms(50);
    uint8_t v = 0xFF;
    if (identify(bus) != m || !bus.read(reset_reg, &v, 1) || (v & 0x01u)) return Status::NotReady;
    delay_ms(10);
    if (!(m == Model::Ist8308 ? apply(bus, k8308) : apply(bus, k8310))) return Status::ConfigCheck;
    model_ = m;
    return Status::Ok;
}

bool Ist83xx::decode(const uint8_t raw[kDataLen], fc::Vec3& gauss) const {
    if (!(raw[0] & 0x01u)) return false;  // DRDY
    float chip[3];
    for (int i = 0; i < 3; ++i) {
        const int16_t v = static_cast<int16_t>(raw[1 + 2 * i] | (raw[2 + 2 * i] << 8));
        chip[i] = static_cast<float>(v) / 1320.0f;
    }
    gauss = fc::Vec3{static_cast<float>(axes.sign[0]) * chip[axes.axis[0]],
                     static_cast<float>(axes.sign[1]) * chip[axes.axis[1]],
                     static_cast<float>(axes.sign[2]) * chip[axes.axis[2]]};
    return true;
}

}  // namespace drv
