#include "fc/mixer.hpp"
#include "test.hpp"

using namespace fc;

static bool in_range(const MixerOutput& o) {
    for (float m : o.motor)
        if (m < 0.0f || m > 1.0f) return false;
    return true;
}

TEST(mixer, hover_equal_outputs) {
    QuadXMixer mx;
    const MixerOutput o = mx.mix({0.4f, 0, 0, 0});
    for (float m : o.motor) CHECK_NEAR(m, 0.4, 1e-6);
    CHECK(o.sat_roll == Saturation::None);
    CHECK(!o.thrust_limited);
}

TEST(mixer, axis_directions) {
    QuadXMixer mx;
    // +roll (right side down): left motors M2, M3 up, right motors M0, M1 down.
    MixerOutput o = mx.mix({0.5f, 0.2f, 0, 0});
    CHECK(o.motor[2] > 0.5f && o.motor[3] > 0.5f && o.motor[0] < 0.5f && o.motor[1] < 0.5f);
    // +pitch (nose up): front motors M0, M3 up.
    o = mx.mix({0.5f, 0, 0.2f, 0});
    CHECK(o.motor[0] > 0.5f && o.motor[3] > 0.5f && o.motor[1] < 0.5f && o.motor[2] < 0.5f);
    // +yaw (nose right): CCW motors M0, M2 up.
    o = mx.mix({0.5f, 0, 0, 0.2f});
    CHECK(o.motor[0] > 0.5f && o.motor[2] > 0.5f && o.motor[1] < 0.5f && o.motor[3] < 0.5f);
    // Collective is preserved when unsaturated.
    float sum = 0;
    for (float m : o.motor) sum += m;
    CHECK_NEAR(sum / 4.0f, 0.5, 1e-6);
}

TEST(mixer, saturation_high_throttle_big_roll) {
    QuadXMixer mx;
    const MixerOutput o = mx.mix({0.95f, 3.0f, 0.0f, 0.5f});
    CHECK(in_range(o));
    // Roll kept at full authority: left motors at 1, right at 0 (spread = full range).
    CHECK_NEAR(o.motor[2], 1.0, 1e-6);
    CHECK_NEAR(o.motor[3], 1.0, 1e-6);
    CHECK_NEAR(o.motor[0], 0.0, 1e-6);
    CHECK_NEAR(o.motor[1], 0.0, 1e-6);
    CHECK(o.sat_roll == Saturation::High);
    CHECK(o.sat_yaw == Saturation::High);  // no headroom left for yaw
    CHECK(o.thrust_limited);               // collective shifted down to make room
}

TEST(mixer, saturation_keeps_roll_pitch_ratio) {
    QuadXMixer mx;
    const MixerOutput o = mx.mix({0.5f, 2.0f, 1.0f, 0.0f});
    CHECK(in_range(o));
    // Recover roll and pitch demands from the outputs; their ratio must stay 2:1.
    const float roll = (o.motor[2] + o.motor[3] - o.motor[0] - o.motor[1]);
    const float pitch = (o.motor[0] + o.motor[3] - o.motor[1] - o.motor[2]);
    CHECK_NEAR(roll / pitch, 2.0, 1e-4);
    CHECK(o.sat_roll == Saturation::High && o.sat_pitch == Saturation::High);
}

TEST(mixer, low_throttle_shifts_up_for_authority) {
    QuadXMixer mx;
    const MixerOutput o = mx.mix({0.0f, -0.4f, 0, 0});
    CHECK(in_range(o));
    CHECK_NEAR(o.motor[0] - o.motor[2], 0.4, 1e-6);  // full roll differential kept
    CHECK(o.thrust_limited);
}

TEST(mixer, yaw_limited_before_roll) {
    QuadXMixer mx;
    const MixerOutput o = mx.mix({0.5f, 0.8f, 0, 1.0f});  // roll uses 0.8 of the range
    CHECK(in_range(o));
    CHECK(o.sat_roll == Saturation::None);
    CHECK(o.sat_yaw == Saturation::High);
    const float roll = 0.5f * (o.motor[2] + o.motor[3] - o.motor[0] - o.motor[1]);
    CHECK_NEAR(roll, 0.8, 1e-5);
}
