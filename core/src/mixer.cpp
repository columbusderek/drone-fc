#include "fc/mixer.hpp"

namespace fc {

static Saturation sign_sat(float v) {
    return v > 0.0f ? Saturation::High : (v < 0.0f ? Saturation::Low : Saturation::None);
}

MixerOutput QuadXMixer::mix(const MixerInput& in) const {
    MixerOutput out;
    float roll = in.roll * kAxisScale;
    float pitch = in.pitch * kAxisScale;
    float yaw = in.yaw * kAxisScale;

    // 1. Roll and pitch.
    float rp[kMotors];
    float mn = 0.0f, mx = 0.0f;
    for (int i = 0; i < kMotors; ++i) {
        rp[i] = roll * kRoll[i] + pitch * kPitch[i];
        if (i == 0 || rp[i] < mn) mn = rp[i];
        if (i == 0 || rp[i] > mx) mx = rp[i];
    }
    float rp_range = mx - mn;
    if (rp_range > 1.0f) {
        const float s = 1.0f / rp_range;
        for (float& v : rp) v *= s;
        roll *= s;
        pitch *= s;
        rp_range = 1.0f;
        out.sat_roll = sign_sat(in.roll);
        out.sat_pitch = sign_sat(in.pitch);
    }

    // 2. Yaw gets the headroom that is left (yaw coefficients are +/-1, so it widens the spread
    //    by at most 2|yaw|).
    const float yaw_max = 0.5f * (1.0f - rp_range);
    if (yaw > yaw_max || yaw < -yaw_max) {
        yaw = clampf(yaw, -yaw_max, yaw_max);
        out.sat_yaw = sign_sat(in.yaw);
    }

    // 3. Shift collective thrust so every motor fits in [0, 1].
    float m[kMotors];
    mn = 0.0f;
    mx = 0.0f;
    for (int i = 0; i < kMotors; ++i) {
        m[i] = rp[i] + yaw * kYaw[i];
        if (i == 0 || m[i] < mn) mn = m[i];
        if (i == 0 || m[i] > mx) mx = m[i];
    }
    const float thr = clampf(in.throttle, -mn, 1.0f - mx);
    out.thrust_limited = thr != in.throttle;
    for (int i = 0; i < kMotors; ++i) out.motor[i] = clampf(m[i] + thr, 0.0f, 1.0f);
    return out;
}

}  // namespace fc
