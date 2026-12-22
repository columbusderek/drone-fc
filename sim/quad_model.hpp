// Rigid-body quad model for SITL (stage D3). Simple on purpose: enough physics to tune the rate
// and angle loops and to trigger every failsafe, not a substitute for the tether (D7).
//
// Frames as in core: body FRD, world NED. Motor positions and spin directions from
// QuadParams::geom (fc::MixerGeometry, the same type the flight controller's mixer uses).
#pragma once

#include <random>

#include "fc/math.hpp"
#include "fc/mixer.hpp"

namespace sim {

struct QuadParams {
    // Mass and inertia: summed from the frame model's parts list (2026-12-21), estimates until D6.
    float mass = 1.74f;                       // kg, all up
    fc::Vec3 inertia{0.0093f, 0.0192f, 0.0240f};  // kg m^2 about the centre of mass
    float inertia_xz = 0.0035f;               // kg m^2, tensor element: cameras high in front, battery low behind
    fc::MixerGeometry geom = fc::kDeadcatGeometry;  // motor positions from the centre of mass
    float k_thrust = 4.6e-6f;                 // N / (rad/s)^2  -> 24.5 N (2.5 kg) per motor at w_max
    float k_torque = 0.015f * 4.6e-6f;        // N m / (rad/s)^2 (yaw reaction)
    float w_max = 2300.0f;                    // rad/s at full command (~22 krpm, 2806.5 1300KV on 6S)
    float motor_tau_up = 0.030f;              // s, first-order spin-up lag
    float motor_tau_down = 0.040f;            // s, spin-down (BLHeli_32 active braking)
    float rotor_inertia = 2.5e-5f;            // kg m^2 per rotor (adds yaw torque on spin changes)
    float drag_lin = 0.25f;                   // N per m/s
    float drag_quad = 0.03f;                  // N per (m/s)^2
    float drag_height = 0.03f;                // m, drag acts this far above the centre of mass (props, cameras)
    float ang_damping = 0.002f;               // N m per rad/s

    // IMU (BMI088-like) errors.
    float gyro_noise = 0.0056f;               // rad/s std per sample (0.014 dps/rtHz, 532 Hz BW)
    fc::Vec3 gyro_bias{0.008f, -0.006f, 0.004f};
    float accel_noise = 0.03f;                // m/s^2 std
    fc::Vec3 accel_bias{0.05f, -0.03f, 0.08f};
    float gyro_vib = 0.40f;                   // rad/s amplitude per motor at w_max (scales with w^2)
    float accel_vib = 8.0f;                   // m/s^2 amplitude per motor at w_max
    float rpm_noise_hz = 0.5f;                // telemetry noise
};

struct QuadState {
    fc::Vec3 pos;      // m, NED
    fc::Vec3 vel;      // m/s, NED
    fc::Quat att;      // body -> NED
    fc::Vec3 omega;    // rad/s, body
    float w[4] = {0, 0, 0, 0};       // rotor speed, rad/s
    float phase[4] = {0, 0, 0, 0};   // rotor angle (for vibration)
    bool on_ground = true;
    float impact_speed = 0.0f;       // last touchdown vertical speed, m/s
};

struct ImuReading {
    fc::Vec3 gyro, accel;
};

class QuadModel {
public:
    explicit QuadModel(const QuadParams& p = QuadParams{}, unsigned seed = 42);

    // Advance by dt with motor commands 0..1 (0 = stopped).
    void step(float dt, const float cmd[4]);
    ImuReading imu();
    void rpm_hz(float out[4]);

    // Failure injection: motor i produces no thrust (prop off / ESC dead) from now on.
    void fail_motor(int i) { failed_[i] = true; }

    // Environment. Wind (m/s, NED) sets the air the drag acts against; disturbance_torque
    // (N m, body) stands in for turbulence and gusts hitting the arms unevenly.
    fc::Vec3 wind;
    fc::Vec3 disturbance_torque;
    // Pack drain: volts taken off the resting pack voltage (the sag with load comes on top).
    float battery_drop_v = 0.0f;

    const QuadState& state() const { return s_; }
    QuadState& state() { return s_; }
    const QuadParams& params() const { return p_; }
    float battery_v() const { return battery_v_; }
    float hover_command() const;  // command that hovers at the current mass

private:
    QuadParams p_;
    QuadState s_;
    bool failed_[4] = {false, false, false, false};
    fc::Vec3 specific_force_body_;
    float battery_v_ = 24.6f;
    std::mt19937 rng_;
    std::normal_distribution<float> n01_{0.0f, 1.0f};
};

}  // namespace sim
