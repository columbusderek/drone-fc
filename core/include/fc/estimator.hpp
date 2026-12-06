// Mahony complementary attitude estimator (gyro + accelerometer).
//
// The gyro is integrated; the accelerometer's "up" direction corrects roll and pitch through a
// PI feedback (kp pulls the attitude, ki estimates gyro bias). Accelerometer correction fades
// out when |accel| is far from 1 g (manoeuvres, impacts). Yaw is gyro-only until the compass
// is fused (stage D1/D9).
#pragma once

#include "fc/math.hpp"

namespace fc {

struct MahonyConfig {
    float kp = 1.0f;               // rad/s per unit error
    float ki = 0.3f;               // bias learning (PI: wn = sqrt(ki), zeta = kp / (2 wn))
    float bias_limit = 0.1f;       // rad/s, per axis
    float accel_trust_band = 0.15f;  // full trust within +/- 15 % of 1 g, none beyond 2x that
};

class MahonyEstimator {
public:
    void configure(const MahonyConfig& c) { cfg_ = c; }
    void set_gains(float kp, float ki) {
        cfg_.kp = kp;
        cfg_.ki = ki;
    }
    // Snap roll and pitch to the accelerometer (yaw = 0). Call once at rest.
    void reset_from_accel(const Vec3& accel);
    void reset(const Quat& q = Quat{}) {
        q_ = q;
        bias_ = Vec3{};
    }
    // gyro in rad/s (body), accel specific force in m/s^2 (body; reads -g on z when level at rest).
    void update(const Vec3& gyro, const Vec3& accel, float dt);

    const Quat& attitude() const { return q_; }
    Euler euler() const { return q_.to_euler(); }
    const Vec3& gyro_bias() const { return bias_; }
    float accel_weight() const { return accel_weight_; }

private:
    MahonyConfig cfg_;
    Quat q_;
    Vec3 bias_;  // estimated gyro bias, rad/s (subtracted from the gyro)
    float accel_weight_ = 0.0f;
};

}  // namespace fc
