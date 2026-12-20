// Bosch BMI088 IMU: accelerometer and gyro are two devices on the same chip, each with its own
// I2C address or SPI chip select, so init() takes two buses.
//
// init() is blocking (soft resets, power-up delays: ~45 ms) and runs once at boot. The 2 kHz
// path does not go through RegBus: the board reads kGyroData / kAccData asynchronously and
// passes the raw bytes to gyro()/accel() here.
//
// Defaults (FC_FIRMWARE): gyro +-2000 dps, ODR 2 kHz, 532 Hz filter, data-ready on INT3;
// accel +-24 g, ODR 1.6 kHz, normal filter, data-ready on INT1. Both interrupt pins push-pull,
// active high.
#pragma once

#include <cstdint>

#include "drv/reg_bus.hpp"
#include "fc/math.hpp"

namespace drv {

// Chip axes to body FRD: body[i] = sign[i] * chip[axis[i]].
struct AxisMap {
    uint8_t axis[3];
    int8_t sign[3];
};
// Chip face up, its x axis forward (Grove board on the rig carrier, X arrow forward):
// chip (fwd, left, up) -> FRD (fwd, right, down).
constexpr AxisMap kChipUpXForward = {{0, 1, 2}, {1, -1, -1}};
// On the rev A board the chip's -y points forward and its -x right (FC_HARDWARE.md 6.1). To be
// confirmed with the tilt and turn tests of FC_BRINGUP.md 6.4 before anything flies.
constexpr AxisMap kFcRevA = {{1, 0, 2}, {-1, -1, -1}};

struct Bmi088Config {
    uint8_t gyro_range = 0x00;  // 0x00 2000 dps ... 0x04 125 dps
    uint8_t gyro_bw = 0x00;     // 0x00: ODR 2000 Hz, filter 532 Hz; 0x01: 2000 / 230 Hz
    uint8_t acc_range = 0x03;   // 0x00 3 g, 0x01 6 g, 0x02 12 g, 0x03 24 g
    uint8_t acc_odr = 0x0C;     // 0x0C 1600 Hz, 0x0B 800 Hz
    AxisMap axes = kChipUpXForward;
};

enum class Bmi088Status : uint8_t {
    Ok = 0,
    GyroBus,      // no answer from the gyro
    GyroId,       // answered, wrong chip id
    AccelBus,
    AccelId,
    AccelError,   // ACC_ERR_REG reports a fault after configuration
    ConfigCheck,  // a configuration register did not read back
};
const char* to_string(Bmi088Status s);

class Bmi088 {
public:
    // Register map (datasheet BST-BMI088-DS001).
    struct Acc {
        static constexpr uint8_t kChipId = 0x00, kErr = 0x02, kStatus = 0x03, kData = 0x12,
                                 kTemp = 0x22, kConf = 0x40, kRange = 0x41, kInt1IoConf = 0x53,
                                 kIntMapData = 0x58, kPwrConf = 0x7C, kPwrCtrl = 0x7D,
                                 kSoftReset = 0x7E;
        static constexpr uint8_t kChipIdValue = 0x1E;
    };
    struct Gyro {
        static constexpr uint8_t kChipId = 0x00, kData = 0x02, kIntStat1 = 0x0A, kRange = 0x0F,
                                 kBandwidth = 0x10, kLpm1 = 0x11, kSoftReset = 0x14,
                                 kIntCtrl = 0x15, kInt34IoConf = 0x16, kInt34IoMap = 0x18;
        static constexpr uint8_t kChipIdValue = 0x0F;
    };
    static constexpr uint8_t kSoftResetCmd = 0xB6;
    static constexpr uint8_t kDataLen = 6;  // x, y, z int16 little-endian

    Bmi088Status init(RegBus& acc, RegBus& gyro, DelayMsFn delay_ms, const Bmi088Config& cfg = {});

    // Raw data registers -> body FRD, SI units.
    fc::Vec3 gyro(const uint8_t raw[kDataLen]) const;   // rad/s
    fc::Vec3 accel(const uint8_t raw[kDataLen]) const;  // m/s^2, specific force
    // ACC 0x22 (MSB), 0x23 (LSB) -> degrees C, 0.125 C steps.
    static float temp_c(const uint8_t raw[2]);

    void configure_scales(const Bmi088Config& cfg);  // init() calls this; exposed for tests
    float gyro_lsb_rad_s() const { return gyro_lsb_; }
    float accel_lsb_ms2() const { return accel_lsb_; }

private:
    fc::Vec3 map(const uint8_t raw[kDataLen], float lsb) const;
    AxisMap axes_ = kChipUpXForward;
    float gyro_lsb_ = 0.0f;
    float accel_lsb_ = 0.0f;
};

}  // namespace drv
