#include "fc/rc.hpp"

#include "fc/math.hpp"

namespace fc {

static float stick(uint16_t us, const RcMap& m) {
    int d = static_cast<int>(us) - static_cast<int>(m.mid_us);
    if (d > -m.deadband_us && d < m.deadband_us) return 0.0f;
    const float half = 0.5f * static_cast<float>(m.max_us - m.min_us);
    return clampf(static_cast<float>(d) / half, -1.0f, 1.0f);
}

RcCommand decode_rc(const RcFrame& f, const RcMap& m) {
    RcCommand c;
    const uint8_t used[6] = {m.roll, m.pitch, m.throttle, m.yaw, m.arm, m.mode};
    uint8_t needed = 0;
    for (uint8_t u : used) needed = u + 1 > needed ? static_cast<uint8_t>(u + 1) : needed;
    if (needed > kRcMaxChannels || f.count < needed) return c;  // invalid: disarm position
    for (uint8_t i = 0; i < needed; ++i) {
        if (f.ch[i] < m.valid_min_us || f.ch[i] > m.valid_max_us) return c;
    }
    c.roll = stick(f.ch[m.roll], m);
    c.pitch = stick(f.ch[m.pitch], m);
    c.yaw = stick(f.ch[m.yaw], m);
    c.throttle = clampf(static_cast<float>(static_cast<int>(f.ch[m.throttle]) - m.min_us) /
                            static_cast<float>(m.max_us - m.min_us),
                        0.0f, 1.0f);
    c.arm_switch = f.ch[m.arm] >= m.switch_high_us;
    c.arm_switch_off = f.ch[m.arm] <= m.switch_low_us;
    c.mode = f.ch[m.mode] >= m.switch_high_us ? FlightMode::Angle : FlightMode::Rate;
    c.valid = true;
    return c;
}

}  // namespace fc
