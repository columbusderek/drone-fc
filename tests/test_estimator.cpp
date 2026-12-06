// Estimator on synthetic IMU data: truth attitude is integrated from a known body rate, the IMU
// sees that rate plus bias and noise, and gravity rotated into the body frame.
#include <random>

#include "fc/estimator.hpp"
#include "test.hpp"

using namespace fc;

static constexpr float kDt = 1.0f / 500.0f;

struct SynthImu {
    std::mt19937 rng{1234};
    std::normal_distribution<float> n{0.0f, 1.0f};
    Vec3 gyro_bias{0.02f, -0.015f, 0.01f};  // rad/s (~1.1 deg/s)
    float gyro_noise = 0.005f;               // rad/s
    float accel_noise = 0.08f;               // m/s^2

    void sample(const Quat& truth, const Vec3& omega, const Vec3& lin_acc_world, Vec3& g, Vec3& a) {
        g = omega + gyro_bias + Vec3{n(rng), n(rng), n(rng)} * gyro_noise;
        // Specific force = acceleration - gravity (NED gravity is +z).
        const Vec3 f_world = lin_acc_world - Vec3{0, 0, kGravity};
        a = truth.rotate_inv(f_world) + Vec3{n(rng), n(rng), n(rng)} * accel_noise;
    }
};

static float tilt_error_deg(const Quat& est, const Quat& truth) {
    // Angle between estimated and true "down" axes: roll/pitch error, yaw ignored.
    const Vec3 d_est = est.rotate_inv(Vec3{0, 0, 1});
    const Vec3 d_true = truth.rotate_inv(Vec3{0, 0, 1});
    return std::acos(clampf(d_est.dot(d_true), -1.0f, 1.0f)) * kRadToDeg;
}

TEST(estimator, reset_from_accel_exact) {
    const Quat truth = Quat::from_euler({20 * kDegToRad, -10 * kDegToRad, 0});
    MahonyEstimator est;
    est.reset_from_accel(truth.rotate_inv(Vec3{0, 0, -kGravity}));
    const Euler e = est.euler();
    CHECK_NEAR(e.roll * kRadToDeg, 20.0, 1e-3);
    CHECK_NEAR(e.pitch * kRadToDeg, -10.0, 1e-3);
}

TEST(estimator, converges_from_wrong_start_and_learns_bias) {
    const Quat truth = Quat::from_euler({20 * kDegToRad, -10 * kDegToRad, 0.5f});
    MahonyEstimator est;
    est.reset();  // level: 22 deg off
    SynthImu imu;
    Vec3 g, a;
    for (int i = 0; i < 30 * 500; ++i) {
        imu.sample(truth, Vec3{}, Vec3{}, g, a);
        est.update(g, a, kDt);
    }
    const float err = tilt_error_deg(est.attitude(), truth);
    NOTE("static tilt error after 30 s: %.3f deg; bias est (%.4f %.4f %.4f) rad/s", err, est.gyro_bias().x,
         est.gyro_bias().y, est.gyro_bias().z);
    CHECK(err < 0.5f);
    // Roll/pitch bias observable from gravity; yaw bias is not without a compass... but at
    // this tilt, gravity has a component on every body axis, so all three converge.
    CHECK_NEAR(est.gyro_bias().x, imu.gyro_bias.x, 0.005);
    CHECK_NEAR(est.gyro_bias().y, imu.gyro_bias.y, 0.005);
}

TEST(estimator, tracks_manoeuvre) {
    // Roll/pitch oscillation (+/-30 deg at 0.5-0.8 Hz) with a slow yaw spin.
    MahonyEstimator est;
    SynthImu imu;
    Quat truth;
    Vec3 g, a;
    imu.sample(truth, Vec3{}, Vec3{}, g, a);
    est.reset_from_accel(a);
    float max_err = 0.0f, sum_err = 0.0f;
    int n = 0;
    for (int i = 0; i < 20 * 500; ++i) {
        const float t = static_cast<float>(i) * kDt;
        // Body rates that produce the oscillation (approximately; truth is what we integrate).
        const Vec3 omega{30 * kDegToRad * 2 * kPi * 0.5f * std::cos(2 * kPi * 0.5f * t),
                         30 * kDegToRad * 2 * kPi * 0.8f * std::cos(2 * kPi * 0.8f * t), 0.6f};
        truth = truth.integrate(omega, kDt);
        imu.sample(truth, omega, Vec3{}, g, a);
        est.update(g, a, kDt);
        if (t > 5.0f) {
            const float e = tilt_error_deg(est.attitude(), truth);
            max_err = e > max_err ? e : max_err;
            sum_err += e;
            ++n;
        }
    }
    NOTE("manoeuvre tilt error: mean %.3f deg, max %.3f deg", sum_err / static_cast<float>(n), max_err);
    CHECK(max_err < 2.0f);  // D2 exit asks < 2 deg during arm moves
}

TEST(estimator, rejects_accel_during_acceleration) {
    // Level, accelerating forward at 1 g for 2 s: a naive accel tilt would read 45 deg pitch.
    MahonyEstimator est;
    SynthImu imu;
    imu.gyro_bias = Vec3{};
    const Quat truth;
    Vec3 g, a;
    imu.sample(truth, Vec3{}, Vec3{}, g, a);
    est.reset_from_accel(a);
    for (int i = 0; i < 2 * 500; ++i) {
        imu.sample(truth, Vec3{}, Vec3{1.0f * kGravity, 0, 0}, g, a);
        est.update(g, a, kDt);
    }
    const float err = tilt_error_deg(est.attitude(), truth);
    NOTE("tilt error after 2 s at 1 g forward: %.2f deg (accel weight %.2f)", err, est.accel_weight());
    CHECK(est.accel_weight() < 0.01f);
    CHECK(err < 1.0f);
}
