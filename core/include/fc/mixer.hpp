// Quad motor mixer built from the real motor positions.
//
// Motor numbering (top view, nose up), body frame FRD (+x forward, +y right, +z down):
//
//        M3 (FL, CW)              M0 (FR, CCW)      deadcat: front motors spread wider
//                 \              /                 so their props stay out of the
//                  \   [FC]     /                  stereo cameras' view
//                   \          /
//              M2 (RL, CCW)  M1 (RR, CW)
//
// CCW props push the body clockwise seen from above (+yaw in FRD), so speeding up M0/M2 yaws
// right. Left motors give +roll (right side down); front motors give +pitch (nose up).
//
// How the coefficients are made (once, at configure(), not in the loop): the allocation matrix
//   B = [ 1 ... 1 ; -y_i ; x_i ; spin_i ]
// maps per-motor thrust to (collective, roll torque, pitch torque, yaw torque). With four motors
// B is square, so its inverse gives, for each axis, the motor pattern that makes that torque and
// nothing else. On a deadcat two columns change from the plain X table: yaw (the narrow rear pair
// must move more, or every yaw command would also roll the quad, since the front and rear pairs
// sit at different distances from the centre line) and collective (the pair nearer the centre of
// mass carries more of the weight). Roll and pitch stay +/-1 on a left/right-symmetric frame.
// Each axis column is then scaled so its largest coefficient is 1 (so the rate PID gains keep
// their meaning: on a symmetric X this reproduces the classic +/-1 table exactly), and the
// collective column so its mean is 1.
//
// Positions are measured from the centre of mass. Only ratios matter (units cancel), and the
// yaw-torque constant only scales the yaw column, which the normalisation removes.
//
// Saturation policy: roll/pitch first (scaled down together if their spread is more than the
// full motor range), yaw gets what headroom is left, then collective thrust is shifted so all
// motors fit in [0, 1] (attitude authority beats altitude). Per-axis saturation flags go back to
// the PIDs for anti-windup.
#pragma once

#include "fc/pid.hpp"

namespace fc {

struct MotorPosition {
    float x;     // m forward of the centre of mass
    float y;     // m right of the centre of mass
    float spin;  // +1 = prop turns CCW seen from above (+yaw reaction), -1 = CW
};

struct MixerGeometry {
    MotorPosition motor[4];  // M0 FR, M1 RR, M2 RL, M3 FL
};

// Symmetric X, 315 mm diagonal (the layout the simulator was first tuned on).
inline constexpr MixerGeometry kQuadXGeometry{{
    {0.1114f, 0.1114f, 1.0f},
    {-0.1114f, 0.1114f, -1.0f},
    {-0.1114f, -0.1114f, 1.0f},
    {0.1114f, -0.1114f, -1.0f},
}};

// Deadcat 7" frame, motor positions from the frame model (hw/frame/frame.scad, 2026-12-21): front
// motors 320 mm apart, rear 210 mm, 185 mm front to rear. Assumes the centre of mass midway between
// the front and rear motors, where the battery is placed to put it (7.5 mm behind the FC's middle).
// Replace with the measured centre of mass after the weigh-in (D6).
inline constexpr MixerGeometry kDeadcatGeometry{{
    {0.0925f, 0.160f, 1.0f},
    {-0.0925f, 0.105f, -1.0f},
    {-0.0925f, -0.105f, 1.0f},
    {0.0925f, -0.160f, -1.0f},
}};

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

class Mixer {
public:
    static constexpr int kMotors = 4;
    // Mixer gains apply to half the spread: a demand of 1.0 on roll moves the motors with the
    // largest roll coefficient by +/-0.5.
    static constexpr float kAxisScale = 0.5f;

    Mixer() { configure(kDeadcatGeometry); }

    // Builds the coefficients. Returns false (and leaves the mixer invalid: all outputs zero)
    // if the geometry cannot control every axis, e.g. motors in a line or spin directions wrong.
    bool configure(const MixerGeometry& g);
    bool valid() const { return valid_; }

    MixerOutput mix(const MixerInput& in) const;

    // Coefficients, for tests and the log header.
    float thrust_coef(int i) const { return thr_[i]; }
    float roll_coef(int i) const { return roll_[i]; }
    float pitch_coef(int i) const { return pitch_[i]; }
    float yaw_coef(int i) const { return yaw_[i]; }

private:
    bool valid_ = false;
    float thr_[kMotors] = {1, 1, 1, 1};
    float roll_[kMotors] = {0, 0, 0, 0};
    float pitch_[kMotors] = {0, 0, 0, 0};
    float yaw_[kMotors] = {0, 0, 0, 0};
};

}  // namespace fc
