// Quad-X motor mixer.
//
// Motor numbering (top view, nose up), body frame FRD:
//
//        M3 (FL, CW) ------- M0 (FR, CCW)      nose (+x) up the page, +y to the right
//              |                 |
//              |      [FC]       |
//              |                 |
//        M2 (RL, CCW) ------ M1 (RR, CW)
//
// CCW props push the body clockwise seen from above (+yaw in FRD), so speeding up
// M0/M2 yaws right. Left motors give +roll (right side down); front motors give +pitch (nose up).
//
// Saturation policy: roll/pitch first (scaled down together if their spread is more than the
// full motor range), yaw gets what headroom is left, then collective thrust is shifted so all
// motors fit in [0, 1] (attitude authority beats altitude). Per-axis saturation flags go back to
// the PIDs for anti-windup.
#pragma once

#include "fc/pid.hpp"

namespace fc {

struct MixerInput {
    float throttle = 0.0f;  // collective, 0..1
    float roll = 0.0f;      // torque demand, roughly -1..1
    float pitch = 0.0f;
    float yaw = 0.0f;
};

struct MixerOutput {
    float motor[4] = {0, 0, 0, 0};  // 0..1, before the idle mapping
    Saturation sat_roll = Saturation::None;
    Saturation sat_pitch = Saturation::None;
    Saturation sat_yaw = Saturation::None;
    bool thrust_limited = false;
};

class QuadXMixer {
public:
    static constexpr int kMotors = 4;
    static constexpr float kRoll[kMotors] = {-1.0f, -1.0f, 1.0f, 1.0f};
    static constexpr float kPitch[kMotors] = {1.0f, -1.0f, -1.0f, 1.0f};
    static constexpr float kYaw[kMotors] = {1.0f, -1.0f, 1.0f, -1.0f};
    // Mixer gains apply to half the spread: a demand of 1.0 on roll moves the left motors +1 and
    // the right motors -1 relative to each other only after this scale.
    static constexpr float kAxisScale = 0.5f;

    MixerOutput mix(const MixerInput& in) const;
};

}  // namespace fc
