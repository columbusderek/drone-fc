#include "fc/estimator.hpp"

#include <cmath>

namespace fc {

void MahonyEstimator::reset_from_accel(const Vec3& accel) {
    // Specific force points "up" in the body frame when at rest.
    const Vec3 up = accel.normalized();
    Euler e;
    e.roll = std::atan2(-up.y, -up.z);
    e.pitch = std::atan2(up.x, std::sqrt(up.y * up.y + up.z * up.z));
    e.yaw = 0.0f;
    q_ = Quat::from_euler(e);
    bias_ = Vec3{};
}

void MahonyEstimator::update(const Vec3& gyro, const Vec3& accel, float dt) {
    Vec3 omega = gyro - bias_;

    const float a_norm = accel.norm();
    const float dev = std::fabs(a_norm - kGravity) / kGravity;
    const float band = cfg_.accel_trust_band;
    accel_weight_ = dev <= band ? 1.0f : (dev >= 2.0f * band ? 0.0f : (2.0f * band - dev) / band);

    if (accel_weight_ > 0.0f && a_norm > 1e-3f) {
        const Vec3 up_meas = accel / a_norm;                    // measured "up", body frame
        const Vec3 up_est = q_.rotate_inv(Vec3{0.0f, 0.0f, -1.0f});  // NED up, in body frame
        const Vec3 err = up_meas.cross(up_est) * accel_weight_;
        if (cfg_.ki > 0.0f) {
            bias_ -= err * (cfg_.ki * dt);
            bias_.x = clampf(bias_.x, -cfg_.bias_limit, cfg_.bias_limit);
            bias_.y = clampf(bias_.y, -cfg_.bias_limit, cfg_.bias_limit);
            bias_.z = clampf(bias_.z, -cfg_.bias_limit, cfg_.bias_limit);
        }
        omega += err * cfg_.kp;
    }
    q_ = q_.integrate(omega, dt);
}

}  // namespace fc
