// The armed path: what the motors are told from arming to landing, and what happens on bad or late input.
// Findings of the 2026-12-24 design reviews (F01-F03) and V1 in docs/FC_FIRMWARE.md.
#include <cmath>
#include <initializer_list>
#include <limits>

#include "fc/flight_controller.hpp"
#include "test.hpp"

using namespace fc;

namespace {

constexpr float kNaN = std::numeric_limits<float>::quiet_NaN();
constexpr float kInf = std::numeric_limits<float>::infinity();

struct Bench {
    FlightController fc;
    FcInputs in;
    FcOutputs out;
    bool finite = true;  // every motor command so far

    explicit Bench(const FcConfig& cfg = FcConfig{}) {
        fc.init(cfg);
        in.accel = Vec3{0, 0, -kGravity};
        in.battery_v = 24.0f;
        in.rc.count = 14;
        for (auto& c : in.rc.ch) c = 1500;
        ch(cfg.rc_map.throttle, 1000);
        ch(cfg.rc_map.arm, 1000);
        ch(cfg.rc_map.mode, 1000);  // rate mode
    }
    void ch(int i, int us) { in.rc.ch[i] = static_cast<uint16_t>(us); }
    void throttle(int us) { ch(fc.config().rc_map.throttle, us); }
    void arm(int us) { ch(fc.config().rc_map.arm, us); }
    void run(int steps, bool new_sample = true, uint32_t period_us = 500) {
        for (int i = 0; i < steps; ++i) {
            in.t_us += period_us;
            if (new_sample) ++in.imu_seq;
            in.rc.t_us = in.t_us;
            fc.step(in, out);
            for (float m : out.motor) finite = finite && std::isfinite(m) && m >= 0.0f && m <= 1.0f;
        }
    }
    // Calibrated, armed, then the throttle to `us`.
    void fly(int us = 1500, int extra_steps = 0) {
        run(2400 + extra_steps);
        arm(2000);
        run(60);
        throttle(us);
        run(60);
    }
    bool all_idle() const {
        for (float m : out.motor)
            if (std::fabs(m - fc.config().motor_idle) > 0.06f) return false;
        return true;
    }
    float spread() const {
        float lo = out.motor[0], hi = lo;
        for (float m : out.motor) lo = m < lo ? m : lo, hi = m > hi ? m : hi;
        return hi - lo;
    }
    bool stopped() const {
        return !out.armed && out.motor[0] == 0 && out.motor[1] == 0 && out.motor[2] == 0 && out.motor[3] == 0;
    }
};

}  // namespace

TEST(armed_path, arming_never_gives_more_than_idle) {
    for (int us = 1045; us <= 1055; ++us) {
        Bench b;
        b.throttle(us);
        b.ch(b.fc.config().rc_map.pitch, 2000);
        b.ch(b.fc.config().rc_map.roll, 1000);
        b.run(2400);
        b.arm(2000);
        b.run(200);
        CHECK(b.out.armed == (us <= 1050));
        CHECK(b.out.armed ? b.all_idle() && b.spread() < 1e-6f : b.stopped());
    }
}

TEST(armed_path, no_control_before_take_off) {
    Bench b;
    b.fly(1140);
    b.in.gyro.x = 2.0f;
    b.run(100);
    CHECK(b.out.armed && b.spread() < 1e-6f);
}

TEST(armed_path, control_stays_on_at_zero_throttle_in_the_air) {
    Bench b;
    b.fly(1500);
    b.throttle(1000);
    b.run(20);
    b.in.gyro.x = 2.0f;  // rolling right: the right motors (0, 1) must push
    b.run(100);
    CHECK(b.out.armed);
    CHECK(b.out.motor[0] > b.out.motor[3] + 0.1f);
    CHECK(b.out.motor[1] > b.out.motor[2] + 0.1f);
}

TEST(armed_path, no_wind_up_at_zero_throttle) {
    Bench b;
    b.fly(1500);
    b.throttle(1000);
    b.in.gyro.x = 0.1f;  // a small error for 5 s, as after landing on a slope
    b.run(200);
    const float before = b.fc.log_record().pid_out[0];
    b.run(10000);
    CHECK_NEAR(b.fc.log_record().pid_out[0], before, 0.002);
}

TEST(armed_path, next_arming_starts_on_the_ground_again) {
    Bench b;
    b.fly(1500);
    b.arm(1000);
    b.throttle(1000);
    b.run(60);
    CHECK(b.stopped());
    b.arm(2000);
    b.in.gyro.x = 2.0f;
    b.run(60);
    CHECK(b.out.armed && b.spread() < 1e-6f);
}

TEST(armed_path, one_broken_sample_is_ridden_out) {
    for (float bad : {kNaN, kInf, -kInf, 1e30f})
        for (int axis = 0; axis < 6; ++axis) {
            Bench b;
            b.fly();
            const Vec3 g = b.in.gyro, a = b.in.accel;
            float* const v[6] = {&b.in.gyro.x, &b.in.gyro.y, &b.in.gyro.z, &b.in.accel.x, &b.in.accel.y, &b.in.accel.z};
            *v[axis] = bad;
            b.run(1);
            b.in.gyro = g;
            b.in.accel = a;
            b.run(2000);
            CHECK(b.finite && b.out.armed);
            CHECK(b.spread() < 0.01f);
        }
}

TEST(armed_path, broken_samples_that_last_disarm) {
    for (float bad : {kNaN, kInf, -kInf}) {
        Bench b;
        b.fly();
        b.in.gyro.y = bad;
        b.run(30);
        CHECK(b.finite && b.stopped());
        b.in.gyro.y = 0.0f;
        b.run(4000);
        CHECK(b.stopped());  // good samples alone do not start it again
        b.arm(1000);
        b.throttle(1000);
        b.run(60);
        b.arm(2000);
        b.run(60);
        CHECK(b.finite && b.out.armed);
    }
}

TEST(armed_path, broken_samples_before_arming) {
    Bench b;
    b.in.gyro.z = kNaN;
    b.run(4000);
    b.arm(2000);
    b.run(60);
    CHECK(b.stopped());
    b.in.gyro.z = 0.0f;
    b.arm(1000);
    b.run(2400);
    b.arm(2000);
    b.run(60);
    CHECK(b.finite && b.out.armed);
}

TEST(armed_path, broken_rpm_and_battery_readings) {
    Bench b;
    b.fly();
    b.in.rpm_valid = true;
    for (float& hz : b.in.motor_hz) hz = 150.0f;
    b.run(100);
    b.in.motor_hz[2] = kNaN;
    b.in.battery_v = kNaN;
    b.run(400);
    b.in.motor_hz[2] = 150.0f;
    b.in.battery_v = 19.0f;
    b.run(4000);
    CHECK(b.finite && b.out.armed);
    CHECK((b.fc.failsafe_flags() & kFsLowBatteryCritical) != 0);  // the battery warning still works
}

TEST(armed_path, a_broken_command_stops_the_motors) {
    FcConfig cfg;
    cfg.rate_roll.kp = kNaN;  // stands in for any fault inside the controller
    Bench b(cfg);
    b.fly();
    CHECK(b.finite && b.stopped());
}

// Faults are acted on every 20 steps: whichever step they start at, they must count.
TEST(armed_path, short_gyro_dropout_counts_at_every_phase) {
    const int limit = FcConfig{}.gyro_stale_samples;
    for (int phase = 0; phase < 20; ++phase)
        for (int n : {limit - 1, limit, limit + 1}) {
            Bench b;
            b.fly(1500, phase);
            b.run(n, false);
            b.run(20);
            CHECK(n < limit ? b.out.armed : b.stopped());
        }
}

TEST(armed_path, short_gyro_clipping_counts_at_every_phase) {
    const int limit = FcConfig{}.gyro_clip_samples;
    for (int phase = 0; phase < 20; ++phase)
        for (int n : {limit - 1, limit}) {
            Bench b;
            b.fly(1500, phase);
            b.in.gyro.z = 34.9f;
            b.run(n);
            b.in.gyro.z = 0.0f;
            b.run(20);
            CHECK(n < limit ? b.out.armed : b.stopped());
        }
}

TEST(armed_path, short_overrun_counts_at_every_phase) {
    const int limit = FcConfig{}.failsafe.overrun_limit;
    for (int phase = 0; phase < 20; ++phase)
        for (int n : {limit - 1, limit}) {
            Bench b;
            b.fly(1500, phase);
            b.run(n, true, 900);
            b.run(20);
            CHECK(n < limit ? b.out.armed : b.stopped());
        }
}

TEST(armed_path, fault_does_not_block_the_next_arming) {
    Bench b;
    b.fly();
    b.run(6, false);
    b.run(20);
    CHECK(b.stopped());
    b.run(200);
    CHECK(b.stopped());  // switch still on: stays off
    b.arm(1000);
    b.throttle(1000);
    b.run(2400);
    b.arm(2000);
    b.run(60);
    CHECK(b.out.armed);
}
