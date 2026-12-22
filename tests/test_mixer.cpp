#include "fc/mixer.hpp"
#include "test.hpp"

#include <initializer_list>

using namespace fc;

static bool in_range(const MixerOutput& o) {
    for (float m : o.motor)
        if (m < 0.0f || m > 1.0f) return false;
    return true;
}

static Mixer make(const MixerGeometry& g) {
    Mixer mx;
    CHECK(mx.configure(g));
    return mx;
}

// Net (collective, roll, pitch, yaw) of a set of motor changes, using the real positions.
// Motor output is treated as thrust; only signs and zeros matter in these tests.
struct Wrench {
    double thrust = 0, roll = 0, pitch = 0, yaw = 0;
};
static Wrench wrench(const MixerGeometry& g, const float d[4]) {
    Wrench w;
    for (int i = 0; i < 4; ++i) {
        w.thrust += d[i];
        w.roll += -g.motor[i].y * d[i];
        w.pitch += g.motor[i].x * d[i];
        w.yaw += g.motor[i].spin * d[i];
    }
    return w;
}
static Wrench delta(const MixerGeometry& g, const MixerOutput& a, const MixerOutput& b) {
    float d[4];
    for (int i = 0; i < 4; ++i) d[i] = a.motor[i] - b.motor[i];
    return wrench(g, d);
}

// ------------------------------------------------------------- symmetric X (regression)

TEST(mixer, quad_x_reproduces_classic_table) {
    const Mixer mx = make(kQuadXGeometry);
    const float roll[4] = {-1, -1, 1, 1}, pitch[4] = {1, -1, -1, 1}, yaw[4] = {1, -1, 1, -1};
    for (int i = 0; i < 4; ++i) {
        CHECK_NEAR(mx.thrust_coef(i), 1.0, 1e-5);
        CHECK_NEAR(mx.roll_coef(i), roll[i], 1e-5);
        CHECK_NEAR(mx.pitch_coef(i), pitch[i], 1e-5);
        CHECK_NEAR(mx.yaw_coef(i), yaw[i], 1e-5);
    }
}

TEST(mixer, hover_equal_outputs) {
    const Mixer mx = make(kQuadXGeometry);
    const MixerOutput o = mx.mix({0.4f, 0, 0, 0});
    for (float m : o.motor) CHECK_NEAR(m, 0.4, 1e-6);
    CHECK(o.sat_roll == Saturation::None);
    CHECK(!o.thrust_limited);
}

TEST(mixer, axis_directions) {
    for (const MixerGeometry* g : {&kQuadXGeometry, &kDeadcatGeometry}) {
        const Mixer mx = make(*g);
        // +roll (right side down): left motors M2, M3 up, right motors M0, M1 down.
        MixerOutput o = mx.mix({0.5f, 0.2f, 0, 0});
        CHECK(o.motor[2] > 0.5f && o.motor[3] > 0.5f && o.motor[0] < 0.5f && o.motor[1] < 0.5f);
        // +pitch (nose up): front motors M0, M3 up (relative to the hover pattern).
        const MixerOutput h = mx.mix({0.5f, 0, 0, 0});
        o = mx.mix({0.5f, 0, 0.2f, 0});
        CHECK(o.motor[0] > h.motor[0] && o.motor[3] > h.motor[3]);
        CHECK(o.motor[1] < h.motor[1] && o.motor[2] < h.motor[2]);
        // +yaw (nose right): CCW motors M0, M2 up.
        o = mx.mix({0.5f, 0, 0, 0.2f});
        CHECK(o.motor[0] > h.motor[0] && o.motor[2] > h.motor[2]);
        CHECK(o.motor[1] < h.motor[1] && o.motor[3] < h.motor[3]);
        // Collective is preserved when unsaturated.
        float sum = 0;
        for (float m : o.motor) sum += m;
        CHECK_NEAR(sum / 4.0f, 0.5, 1e-5);
    }
}

TEST(mixer, saturation_high_throttle_big_roll) {
    const Mixer mx = make(kQuadXGeometry);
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
    const Mixer mx = make(kQuadXGeometry);
    const MixerOutput o = mx.mix({0.5f, 2.0f, 1.0f, 0.0f});
    CHECK(in_range(o));
    // Recover roll and pitch demands from the outputs; their ratio must stay 2:1.
    const float roll = (o.motor[2] + o.motor[3] - o.motor[0] - o.motor[1]);
    const float pitch = (o.motor[0] + o.motor[3] - o.motor[1] - o.motor[2]);
    CHECK_NEAR(roll / pitch, 2.0, 1e-4);
    CHECK(o.sat_roll == Saturation::High && o.sat_pitch == Saturation::High);
}

TEST(mixer, low_throttle_shifts_up_for_authority) {
    const Mixer mx = make(kQuadXGeometry);
    const MixerOutput o = mx.mix({0.0f, -0.4f, 0, 0});
    CHECK(in_range(o));
    CHECK_NEAR(o.motor[0] - o.motor[2], 0.4, 1e-6);  // full roll differential kept
    CHECK(o.thrust_limited);
}

TEST(mixer, yaw_limited_before_roll) {
    const Mixer mx = make(kQuadXGeometry);
    const MixerOutput o = mx.mix({0.5f, 0.8f, 0, 1.0f});  // roll uses 0.8 of the range
    CHECK(in_range(o));
    CHECK(o.sat_roll == Saturation::None);
    CHECK(o.sat_yaw == Saturation::High);
    const float roll = 0.5f * (o.motor[2] + o.motor[3] - o.motor[0] - o.motor[1]);
    CHECK_NEAR(roll, 0.8, 1e-5);
}

// ---------------------------------------------------------------------------- deadcat

TEST(mixer, deadcat_hover_has_no_torque) {
    const Mixer mx = make(kDeadcatGeometry);
    const MixerOutput o = mx.mix({0.5f, 0, 0, 0});
    const Wrench w = wrench(kDeadcatGeometry, o.motor);
    CHECK_NEAR(w.thrust / 4.0, 0.5, 1e-5);  // mean motor = throttle
    CHECK_NEAR(w.roll, 0.0, 1e-6);
    CHECK_NEAR(w.pitch, 0.0, 1e-6);
    CHECK_NEAR(w.yaw, 0.0, 1e-6);
    // Centre of mass midway between the pairs: every motor carries the same.
    for (float m : o.motor) CHECK_NEAR(m, 0.5, 1e-5);
}

TEST(mixer, off_centre_mass_shares_the_weight) {
    // Centre of mass 10 mm nearer the front pair: the front motors carry more, still no torque.
    MixerGeometry g = kDeadcatGeometry;
    for (auto& m : g.motor) m.x -= 0.010f;
    const Mixer mx = make(g);
    const MixerOutput o = mx.mix({0.5f, 0, 0, 0});
    const Wrench w = wrench(g, o.motor);
    CHECK(o.motor[0] > o.motor[1] && o.motor[3] > o.motor[2]);
    CHECK_NEAR(w.thrust / 4.0, 0.5, 1e-5);
    CHECK_NEAR(w.roll, 0.0, 1e-6);
    CHECK_NEAR(w.pitch, 0.0, 1e-6);
    CHECK_NEAR(w.yaw, 0.0, 1e-6);
}

TEST(mixer, deadcat_each_axis_is_pure) {
    const MixerGeometry& g = kDeadcatGeometry;
    const Mixer mx = make(g);
    const MixerOutput h = mx.mix({0.5f, 0, 0, 0});

    Wrench w = delta(g, mx.mix({0.5f, 0.3f, 0, 0}), h);
    CHECK(w.roll > 0.0);
    CHECK_NEAR(w.thrust, 0.0, 1e-5);
    CHECK_NEAR(w.pitch, 0.0, 1e-6);
    CHECK_NEAR(w.yaw, 0.0, 1e-5);  // the plain +/-1 table would yaw here

    w = delta(g, mx.mix({0.5f, 0, 0.3f, 0}), h);
    CHECK(w.pitch > 0.0);
    CHECK_NEAR(w.thrust, 0.0, 1e-5);
    CHECK_NEAR(w.roll, 0.0, 1e-6);
    CHECK_NEAR(w.yaw, 0.0, 1e-5);

    w = delta(g, mx.mix({0.5f, 0, 0, 0.3f}), h);
    CHECK(w.yaw > 0.0);
    CHECK_NEAR(w.thrust, 0.0, 1e-5);
    CHECK_NEAR(w.roll, 0.0, 1e-6);
    CHECK_NEAR(w.pitch, 0.0, 1e-6);
}

TEST(mixer, deadcat_coefficient_shape) {
    const Mixer mx = make(kDeadcatGeometry);
    // Roll and pitch: with left/right symmetry all four motors move equally (an uneven roll
    // pattern would yaw, an uneven pitch pattern would change thrust).
    for (int i = 0; i < 4; ++i) {
        CHECK_NEAR(std::fabs(mx.roll_coef(i)), 1.0, 1e-5);
        CHECK_NEAR(std::fabs(mx.pitch_coef(i)), 1.0, 1e-5);
    }
    // Yaw: the narrow rear pair moves more (front/rear = y_rear / y_front), otherwise the wide
    // front pair's thrust change would roll the quad on every yaw command.
    CHECK_NEAR(std::fabs(mx.yaw_coef(1)), 1.0, 1e-5);
    CHECK_NEAR(std::fabs(mx.yaw_coef(0)), 0.105 / 0.160, 1e-4);
    // Collective shares average 1.
    float s = 0;
    for (int i = 0; i < 4; ++i) s += mx.thrust_coef(i);
    CHECK_NEAR(s, 4.0, 1e-5);
}

TEST(mixer, deadcat_saturation_stays_in_range) {
    const Mixer mx = make(kDeadcatGeometry);
    const float cases[][4] = {{0.95f, 3.0f, 0, 0.5f}, {0.0f, -2.0f, 1.0f, -1.0f},
                              {0.5f, 0.8f, 0, 1.0f},   {1.0f, 0, -3.0f, 2.0f}};
    for (const auto& c : cases) {
        const MixerOutput o = mx.mix({c[0], c[1], c[2], c[3]});
        CHECK(in_range(o));
    }
    // Saturated roll keeps its direction and gets the full range.
    const MixerOutput o = mx.mix({0.5f, 3.0f, 0, 0});
    CHECK(o.sat_roll == Saturation::High);
    float mn = 1, mxv = 0;
    for (float m : o.motor) {
        mn = std::fmin(mn, m);
        mxv = std::fmax(mxv, m);
    }
    CHECK_NEAR(mxv - mn, 1.0, 1e-5);
    CHECK(wrench(kDeadcatGeometry, o.motor).roll > 0.0);
}

TEST(mixer, invalid_geometry_outputs_zero) {
    MixerGeometry line = kQuadXGeometry;  // all motors on the x axis: no roll control
    for (auto& m : line.motor) m.y = 0.0f;
    Mixer mx;
    CHECK(!mx.configure(line));
    CHECK(!mx.valid());
    const MixerOutput o = mx.mix({0.5f, 0.1f, 0, 0});
    for (float m : o.motor) CHECK(m == 0.0f);

    MixerGeometry same_spin = kDeadcatGeometry;  // no yaw control
    for (auto& m : same_spin.motor) m.spin = -1.0f;
    CHECK(!mx.configure(same_spin));

    MixerGeometry outside = kQuadXGeometry;  // centre of mass behind the rear motors
    for (auto& m : outside.motor) m.x += 0.2f;
    CHECK(!mx.configure(outside));

    CHECK(mx.configure(kDeadcatGeometry));  // and it recovers
    CHECK(mx.valid());
}
