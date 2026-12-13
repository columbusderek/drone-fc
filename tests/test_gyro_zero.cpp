// The gyro's zero point (bias) on the ground: it must not be spoiled by handling the drone, and it
// must be right again once the drone has been put down. Found on the bench 2026-12-13: yaw drifted
// 0.27 deg/s after a power-up during which the rig was being moved.
#include <cmath>
#include <random>

#include "fc/flight_controller.hpp"
#include "test.hpp"

using namespace fc;

namespace {

struct Bench {
    FlightController fc;
    FcInputs in;
    FcOutputs out;
    std::mt19937 rng{7};
    std::normal_distribution<float> n{0.0f, 1.0f};
    Quat truth;
    Vec3 bias{-0.001f, 0.004f, 0.001f};  // rad/s, as the real BMI088
    bool arm_switch = false;

    Bench() {
        fc.init(FcConfig{});
        in.rc.count = 14;
        for (auto& c : in.rc.ch) c = 1500;
        in.rc.ch[fc.config().rc_map.throttle] = 1000;
        in.rc.ch[fc.config().rc_map.arm] = 1000;
    }
    // omega: true body rate; push: hand acceleration, world frame.
    void step(const Vec3& omega, const Vec3& push = Vec3{}) {
        const float dt = 1.0f / 2000.0f;
        truth = truth.integrate(omega, dt);
        in.t_us += 500;
        ++in.imu_seq;
        in.gyro = omega + bias + Vec3{n(rng), n(rng), n(rng)} * 0.010f;
        in.accel = truth.rotate_inv(push - Vec3{0, 0, kGravity}) + Vec3{n(rng), n(rng), n(rng)} * 0.05f;
        in.rc.ch[fc.config().rc_map.arm] = arm_switch ? 2000 : 1000;
        if (in.t_us % 7000 == 0) in.rc.t_us = in.t_us;
        fc.step(in, out);
    }
    void still(float s) {
        for (int i = 0; i < static_cast<int>(s * 2000.0f); ++i) step(Vec3{});
    }
    // Picked up, tilted, carried and turned by hand, then put down.
    void carry(float s) {
        for (int i = 0; i < static_cast<int>(s * 2000.0f); ++i) {
            const float t = static_cast<float>(i) / 2000.0f;
            step(Vec3{0.6f * std::sin(1.7f * t), 0.5f * std::sin(1.1f * t), 0.5f * std::sin(0.6f * t)},
                 Vec3{1.2f * std::sin(2.3f * t), 1.0f * std::sin(1.9f * t + 0.5f), 0.5f * std::sin(3.1f * t)});
        }
    }
    // Estimated yaw change, deg/s, with the drone still.
    float yaw_drift_dps(float s) {
        const float y0 = fc.estimator().euler().yaw;
        still(s);
        float d = fc.estimator().euler().yaw - y0;
        while (d > 3.14159265f) d -= 6.2831853f;
        while (d < -3.14159265f) d += 6.2831853f;
        return d * kRadToDeg / s;
    }
};

constexpr float kMaxDrift = 0.05f;  // deg/s

}  // namespace

TEST(gyro_zero, still_at_power_up) {
    Bench b;
    b.still(4.0f);
    CHECK(b.fc.imu_calibrated());
    const float d = b.yaw_drift_dps(20.0f);
    NOTE("yaw drift %.4f deg/s", d);
    CHECK(std::fabs(d) < kMaxDrift);
}

TEST(gyro_zero, handled_after_calibration) {
    Bench b;
    b.still(4.0f);
    b.carry(30.0f);
    b.still(3.0f);
    const float d = b.yaw_drift_dps(20.0f);
    NOTE("yaw drift after carrying: %.4f deg/s", d);
    CHECK(std::fabs(d) < kMaxDrift);
}

// The flight case: armed straight after being put down, so there is no time to find a new zero.
TEST(gyro_zero, armed_right_after_handling) {
    Bench b;
    b.still(4.0f);
    b.carry(30.0f);
    b.still(0.3f);
    b.arm_switch = true;
    b.still(0.2f);
    CHECK(b.out.armed);
    CHECK_NEAR(b.fc.gyro_zero().z + b.fc.estimator().gyro_bias().z, b.bias.z, 0.0005);
    b.still(20.0f);  // put down steeply tilted: let the last bit of tilt error settle first
    const float d = b.yaw_drift_dps(20.0f);
    NOTE("yaw drift armed after carrying: %.4f deg/s", d);
    CHECK(std::fabs(d) < kMaxDrift);
}

TEST(gyro_zero, slow_tilt_is_not_still) {
    Bench b;
    for (int i = 0; i < 5 * 2000; ++i) b.step(Vec3{0.0f, 0.03f, 0.0f});  // 1.7 deg/s
    CHECK(!b.fc.imu_calibrated());
    b.still(4.0f);
    CHECK(b.fc.imu_calibrated());
}

// Moving slowly but unevenly at power-up, then put down.
TEST(gyro_zero, moved_during_power_up) {
    Bench b;
    for (int i = 0; i < 6 * 2000; ++i) {
        const float t = static_cast<float>(i) / 2000.0f;
        b.step(Vec3{0.0f, 0.0f, 0.012f + 0.006f * std::sin(1.5f * t)});
    }
    b.still(3.0f);
    CHECK(b.fc.imu_calibrated());
    const float d = b.yaw_drift_dps(20.0f);
    NOTE("yaw drift after a moving power-up: %.4f deg/s", d);
    CHECK(std::fabs(d) < kMaxDrift);
}

// A steady turn that is too fast to be a gyro's zero error must never be taken for one.
TEST(gyro_zero, steady_turn_is_not_a_bias) {
    Bench b;
    for (int i = 0; i < 5 * 2000; ++i) b.step(Vec3{0.0f, 0.0f, 0.10f});
    CHECK(!b.fc.imu_calibrated());
}

// While armed the zero must never change, even if the drone looks still.
TEST(gyro_zero, frozen_while_armed) {
    Bench b;
    b.still(4.0f);
    b.arm_switch = true;
    b.still(0.5f);
    CHECK(b.out.armed);
    const Vec3 z = b.fc.gyro_zero();
    b.bias.z += 0.02f;
    b.still(5.0f);
    CHECK(b.out.armed);
    CHECK_NEAR(b.fc.gyro_zero().z, z.z, 0);
    b.arm_switch = false;
    b.still(3.0f);
    CHECK_NEAR(b.fc.gyro_zero().z, b.bias.z, 0.001);
}
