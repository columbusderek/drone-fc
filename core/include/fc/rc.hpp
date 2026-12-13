// RC input: raw receiver channels (microseconds, i-BUS gives 1000..2000) mapped to
// normalised stick and switch values. Channel mapping matches a FlySky FS-i6 style radio
// (AETR); change RcMap if the radio is set up differently.
#pragma once

#include <cstdint>

namespace fc {

constexpr int kRcMaxChannels = 14;  // i-BUS carries 14

struct RcFrame {
    uint16_t ch[kRcMaxChannels] = {};
    uint8_t count = 0;
    uint32_t t_us = 0;  // time the frame was received (FC clock)
};

enum class FlightMode : uint8_t { Rate = 0, Angle = 1 };

struct RcMap {
    uint8_t roll = 0, pitch = 1, throttle = 2, yaw = 3;
    uint8_t arm = 4;   // two-position switch: high = arm request, low = DISARM
    uint8_t mode = 5;  // low = rate, high = angle
    uint16_t min_us = 1000, mid_us = 1500, max_us = 2000;
    uint16_t switch_high_us = 1700;  // at or above this counts as switch on
    // At or below this the arm switch is really off. In between is no position of a two-way
    // switch: the receiver sends it on signal loss (its failsafe value for this channel, 1500).
    uint16_t switch_low_us = 1300;
    uint16_t deadband_us = 5;
    // Values outside [valid_min_us, valid_max_us] mark the frame invalid.
    uint16_t valid_min_us = 875, valid_max_us = 2125;
};

struct RcCommand {
    float roll = 0, pitch = 0, yaw = 0;  // -1..1
    float throttle = 0;                  // 0..1
    bool arm_switch = false;             // false = disarm
    bool arm_switch_off = false;         // switch seen in its off position (not just "not on")
    FlightMode mode = FlightMode::Rate;
    bool valid = false;                  // frame passed range checks
};

RcCommand decode_rc(const RcFrame& f, const RcMap& map);

}  // namespace fc
