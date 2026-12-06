// Discrete filters for the gyro and D-term paths. No heap; each filter is a few floats.
#pragma once

#include "fc/math.hpp"

namespace fc {

// First-order low-pass (PT1).
class Pt1 {
public:
    void configure(float cutoff_hz, float sample_hz);
    float apply(float x) {
        y_ += k_ * (x - y_);
        return y_;
    }
    void reset(float v = 0.0f) { y_ = v; }
    float value() const { return y_; }

private:
    float k_ = 1.0f;
    float y_ = 0.0f;
};

// Second-order IIR section, transposed direct form II (good numerics in float).
// Coefficients from the RBJ Audio EQ Cookbook, normalised so a0 = 1.
class Biquad {
public:
    // Low-pass; q = 0.7071 gives a Butterworth response (-3 dB at cutoff).
    void configure_lowpass(float cutoff_hz, float sample_hz, float q = 0.70710678f);
    // Notch at centre_hz; q = centre / bandwidth.
    void configure_notch(float centre_hz, float sample_hz, float q);
    // Retune a notch while running (keeps state, so no glitch). Used by the RPM filter.
    void update_notch(float centre_hz, float sample_hz, float q) { set_notch_coeffs(centre_hz, sample_hz, q); }
    // Pass-through.
    void configure_bypass();

    float apply(float x) {
        const float y = b0_ * x + z1_;
        z1_ = b1_ * x - a1_ * y + z2_;
        z2_ = b2_ * x - a2_ * y;
        return y;
    }
    void reset() { z1_ = z2_ = 0.0f; }

    // Magnitude of the frequency response at f_hz (for tests and tuning tools).
    float gain_at(float f_hz, float sample_hz) const;

private:
    void set_notch_coeffs(float centre_hz, float sample_hz, float q);
    float b0_ = 1.0f, b1_ = 0.0f, b2_ = 0.0f, a1_ = 0.0f, a2_ = 0.0f;
    float z1_ = 0.0f, z2_ = 0.0f;
};

// Three biquads, one per axis, sharing a configuration.
class Biquad3 {
public:
    void configure_lowpass(float cutoff_hz, float sample_hz) {
        for (auto& f : f_) f.configure_lowpass(cutoff_hz, sample_hz);
    }
    void configure_notch(float centre_hz, float sample_hz, float q) {
        for (auto& f : f_) f.configure_notch(centre_hz, sample_hz, q);
    }
    void update_notch(float centre_hz, float sample_hz, float q) {
        for (auto& f : f_) f.update_notch(centre_hz, sample_hz, q);
    }
    void configure_bypass() {
        for (auto& f : f_) f.configure_bypass();
    }
    Vec3 apply(const Vec3& v) { return {f_[0].apply(v.x), f_[1].apply(v.y), f_[2].apply(v.z)}; }
    void reset() {
        for (auto& f : f_) f.reset();
    }

private:
    Biquad f_[3];
};

// One notch per motor on each gyro axis, centred on that motor's rotation frequency
// (from bidirectional DShot RPM). Below min_hz a notch is bypassed.
class RpmNotchBank {
public:
    static constexpr int kMotors = 4;
    void configure(float sample_hz, float q, float min_hz);
    void update(const float motor_hz[kMotors]);
    Vec3 apply(const Vec3& v);
    void reset();

private:
    Biquad3 notch_[kMotors];
    bool active_[kMotors] = {false, false, false, false};
    float sample_hz_ = 2000.0f, q_ = 5.0f, min_hz_ = 60.0f;
};

}  // namespace fc
