#include "fc/filters.hpp"

#include <cmath>

namespace fc {

void Pt1::configure(float cutoff_hz, float sample_hz) {
    const float dt = 1.0f / sample_hz;
    const float rc = 1.0f / (2.0f * kPi * cutoff_hz);
    k_ = dt / (rc + dt);
}

void Biquad::configure_lowpass(float cutoff_hz, float sample_hz, float q) {
    const float nyq = 0.49f * sample_hz;
    if (cutoff_hz > nyq) cutoff_hz = nyq;
    const float w0 = 2.0f * kPi * cutoff_hz / sample_hz;
    const float c = std::cos(w0), s = std::sin(w0);
    const float alpha = s / (2.0f * q);
    const float a0 = 1.0f + alpha;
    b0_ = (1.0f - c) * 0.5f / a0;
    b1_ = (1.0f - c) / a0;
    b2_ = b0_;
    a1_ = -2.0f * c / a0;
    a2_ = (1.0f - alpha) / a0;
    reset();
}

void Biquad::set_notch_coeffs(float centre_hz, float sample_hz, float q) {
    const float nyq = 0.49f * sample_hz;
    if (centre_hz > nyq) centre_hz = nyq;
    const float w0 = 2.0f * kPi * centre_hz / sample_hz;
    const float c = std::cos(w0), s = std::sin(w0);
    const float alpha = s / (2.0f * q);
    const float a0 = 1.0f + alpha;
    b0_ = 1.0f / a0;
    b1_ = -2.0f * c / a0;
    b2_ = b0_;
    a1_ = b1_;
    a2_ = (1.0f - alpha) / a0;
}

void Biquad::configure_notch(float centre_hz, float sample_hz, float q) {
    set_notch_coeffs(centre_hz, sample_hz, q);
    reset();
}

void Biquad::configure_bypass() {
    b0_ = 1.0f;
    b1_ = b2_ = a1_ = a2_ = 0.0f;
    reset();
}

float Biquad::gain_at(float f_hz, float sample_hz) const {
    // |H(e^jw)| with H = (b0 + b1 z^-1 + b2 z^-2) / (1 + a1 z^-1 + a2 z^-2).
    const double b0 = b0_, b1 = b1_, b2 = b2_, a1 = a1_, a2 = a2_;
    const double w = 2.0 * 3.14159265358979323846 * static_cast<double>(f_hz) / static_cast<double>(sample_hz);
    const double c1 = std::cos(w), s1 = std::sin(w), c2 = std::cos(2 * w), s2 = std::sin(2 * w);
    const double nr = b0 + b1 * c1 + b2 * c2, ni = -(b1 * s1 + b2 * s2);
    const double dr = 1.0 + a1 * c1 + a2 * c2, di = -(a1 * s1 + a2 * s2);
    return static_cast<float>(std::sqrt((nr * nr + ni * ni) / (dr * dr + di * di)));
}

void RpmNotchBank::configure(float sample_hz, float q, float min_hz) {
    sample_hz_ = sample_hz;
    q_ = q;
    min_hz_ = min_hz;
    for (int i = 0; i < kMotors; ++i) {
        notch_[i].configure_bypass();
        active_[i] = false;
    }
}

void RpmNotchBank::update(const float motor_hz[kMotors]) {
    for (int i = 0; i < kMotors; ++i) {
        const float f = motor_hz[i];
        if (f >= min_hz_) {
            if (!active_[i]) {
                notch_[i].configure_notch(f, sample_hz_, q_);
                active_[i] = true;
            } else {
                notch_[i].update_notch(f, sample_hz_, q_);
            }
        } else if (active_[i]) {
            notch_[i].configure_bypass();
            active_[i] = false;
        }
    }
}

Vec3 RpmNotchBank::apply(const Vec3& v) {
    Vec3 out = v;
    for (int i = 0; i < kMotors; ++i) {
        if (active_[i]) out = notch_[i].apply(out);
    }
    return out;
}

void RpmNotchBank::reset() {
    for (auto& n : notch_) n.reset();
}

}  // namespace fc
