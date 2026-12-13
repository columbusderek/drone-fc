// iSentek IST8308 / IST8310 compass. Holybro's Micro M10 GPS comes with either one, so identify()
// reads which it is. Registers and settings follow PX4's two iSentek drivers.
//
//   IST8308 (I2C 0x0C): measures by itself at 50 Hz.
//   IST8310 (I2C 0x0E): one measurement per trigger (write kTrigger to kTriggerReg, wait >= 6 ms).
//
// Both: status byte then x, y, z (int16, low byte first) from data_reg(), 1320 LSB per gauss.
#pragma once

#include <cstdint>

#include "drv/bmi088.hpp"  // AxisMap
#include "drv/reg_bus.hpp"
#include "fc/math.hpp"

namespace drv {

class Ist83xx {
public:
    enum class Model : uint8_t { None, Ist8308, Ist8310 };
    enum class Status : uint8_t { Ok, NoAnswer, NotReady, ConfigCheck };
    static constexpr uint8_t kAddr8308 = 0x0C, kAddr8310 = 0x0E;
    static constexpr int kDataLen = 7;  // status + 6
    static constexpr uint8_t kTriggerReg = 0x0A, kTrigger = 0x01;

    static Model identify(RegBus& bus);
    // Blocking, ~60 ms. `bus` must be the device identify() found.
    Status init(RegBus& bus, Model m, DelayMsFn delay_ms);

    Model model() const { return model_; }
    bool needs_trigger() const { return model_ == Model::Ist8310; }
    uint8_t data_reg() const { return model_ == Model::Ist8308 ? 0x10 : 0x02; }

    // Gauss, body FRD. False if the status byte says there is no new sample.
    bool decode(const uint8_t raw[kDataLen], fc::Vec3& gauss) const;

    // Chip axes to body FRD for a Holybro Micro M10 with its arrow forward and antenna up. Checked on
    // the bench with the IST8308 version (arrow N/E/S/W, then nose down): forward = chip y,
    // right = chip x, down = chip z. NOT checked on an IST8310 module.
    AxisMap axes = {{1, 0, 2}, {1, 1, 1}};

private:
    Model model_ = Model::None;
};
const char* to_string(Ist83xx::Model m);
const char* to_string(Ist83xx::Status s);

}  // namespace drv
