#include "quad_model.hpp"

#include <cmath>

namespace sim {

using fc::Quat;
using fc::Vec3;

namespace {
// Motor positions (body FRD) and yaw reaction sign, matching fc::QuadXMixer.
constexpr float kPosX[4] = {1.0f, -1.0f, -1.0f, 1.0f};
constexpr float kPosY[4] = {1.0f, 1.0f, -1.0f, -1.0f};
constexpr float kSpin[4] = {1.0f, -1.0f, 1.0f, -1.0f};  // +1 = CCW from above = +yaw reaction
}  // namespace

QuadModel::QuadModel(const QuadParams& p, unsigned seed) : p_(p), rng_(seed) {}

float QuadModel::hover_command() const {
    const float t_each = p_.mass * fc::kGravity / 4.0f;
    return std::sqrt(t_each / p_.k_thrust) / p_.w_max;
}

void QuadModel::step(float dt, const float cmd[4]) {
    const float d = p_.arm * 0.70710678f;
    float thrust_total = 0.0f;
    Vec3 torque;
    float sum_cmd = 0.0f;
    for (int i = 0; i < 4; ++i) {
        const float u = fc::clampf(cmd[i], 0.0f, 1.0f);
        sum_cmd += u;
        const float w_target = failed_[i] ? 0.0f : u * p_.w_max;
        const float tau = w_target > s_.w[i] ? p_.motor_tau_up : p_.motor_tau_down;
        const float w_prev = s_.w[i];
        s_.w[i] += (w_target - s_.w[i]) * (dt / (tau + dt));
        const float w_dot = (s_.w[i] - w_prev) / dt;
        s_.phase[i] = std::fmod(s_.phase[i] + s_.w[i] * dt * kSpin[i], 2.0f * fc::kPi);

        const float t = p_.k_thrust * s_.w[i] * s_.w[i];
        thrust_total += t;
        // r x F with F = (0, 0, -t): roll = -y t, pitch = x t.
        torque.x += -kPosY[i] * d * t;
        torque.y += kPosX[i] * d * t;
        torque.z += kSpin[i] * (p_.k_torque * s_.w[i] * s_.w[i] + p_.rotor_inertia * w_dot);
    }

    // Battery: simple sag with average command.
    const float avg = sum_cmd * 0.25f;
    battery_v_ = 24.6f - 3.0f * avg * avg;

    // Translational dynamics.
    const Vec3 thrust_world = s_.att.rotate(Vec3{0.0f, 0.0f, -thrust_total});
    const float speed = s_.vel.norm();
    const Vec3 drag = s_.vel * (-(p_.drag_lin + p_.drag_quad * speed));
    const Vec3 f_nongrav = thrust_world + drag;
    Vec3 acc = f_nongrav / p_.mass + Vec3{0.0f, 0.0f, fc::kGravity};

    // Rotational dynamics: I w_dot = tau - w x I w - c w.
    const Vec3& I = p_.inertia;
    const Vec3 Iw{I.x * s_.omega.x, I.y * s_.omega.y, I.z * s_.omega.z};
    const Vec3 tau_net = torque - s_.omega.cross(Iw) - s_.omega * p_.ang_damping;
    Vec3 omega_dot{tau_net.x / I.x, tau_net.y / I.y, tau_net.z / I.z};

    // Ground contact (z = 0 is the ground, NED down positive).
    const bool pressing_down = s_.pos.z >= 0.0f && acc.z >= 0.0f;
    if (pressing_down) {
        if (!s_.on_ground) s_.impact_speed = s_.vel.z;
        s_.on_ground = true;
        s_.pos.z = 0.0f;
        s_.vel = Vec3{};
        acc = Vec3{};
        // Landing gear: settles level, keeps heading; no spin while resting.
        const fc::Euler e = s_.att.to_euler();
        s_.att = Quat::from_euler({0.0f, 0.0f, e.yaw});
        s_.omega = Vec3{};
        omega_dot = Vec3{};
    } else {
        s_.on_ground = false;
    }

    // Semi-implicit Euler.
    s_.vel += acc * dt;
    s_.pos += s_.vel * dt;
    if (s_.pos.z > 0.0f && !s_.on_ground) {
        s_.impact_speed = s_.vel.z;
        s_.pos.z = 0.0f;
        s_.vel = Vec3{};
        s_.on_ground = true;
    }
    s_.omega += omega_dot * dt;
    s_.att = s_.att.integrate(s_.omega, dt);

    // What the accelerometer feels: non-gravitational force (or the ground's reaction).
    if (s_.on_ground) {
        specific_force_body_ = s_.att.rotate_inv(Vec3{0.0f, 0.0f, -fc::kGravity});
    } else {
        specific_force_body_ = s_.att.rotate_inv(f_nongrav / p_.mass);
    }
}

ImuReading QuadModel::imu() {
    ImuReading r;
    Vec3 gv, av;
    for (int i = 0; i < 4; ++i) {
        const float s = (s_.w[i] / p_.w_max) * (s_.w[i] / p_.w_max);
        const float c = std::cos(s_.phase[i]), sn = std::sin(s_.phase[i]);
        // Imbalance force rotates in the rotor plane: shakes x/y, rocks roll/pitch.
        av += Vec3{c, sn, 0.3f * c} * (p_.accel_vib * s);
        gv += Vec3{sn, c, 0.1f * sn} * (p_.gyro_vib * s);
    }
    auto noise3 = [&](float sd) { return Vec3{n01_(rng_), n01_(rng_), n01_(rng_)} * sd; };
    r.gyro = s_.omega + p_.gyro_bias + noise3(p_.gyro_noise) + gv;
    r.accel = specific_force_body_ + p_.accel_bias + noise3(p_.accel_noise) + av;
    return r;
}

void QuadModel::rpm_hz(float out[4]) {
    for (int i = 0; i < 4; ++i) {
        const float hz = s_.w[i] / (2.0f * fc::kPi) + n01_(rng_) * p_.rpm_noise_hz;
        out[i] = hz > 0.0f ? hz : 0.0f;
    }
}

}  // namespace sim
