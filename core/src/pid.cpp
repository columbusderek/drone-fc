#include "fc/pid.hpp"

namespace fc {

void Pid::configure(const PidGains& g, float sample_hz) {
    g_ = g;
    dt_ = 1.0f / sample_hz;
    use_d_filter_ = g.d_lpf_hz > 0.0f;
    if (use_d_filter_) d_filter_.configure_lowpass(g.d_lpf_hz, sample_hz);
    reset();
}

void Pid::reset() {
    i_ = p_ = d_ = 0.0f;
    prev_meas_ = 0.0f;
    first_ = true;
    d_filter_.reset();
}

float Pid::update(float setpoint, float measurement, Saturation sat, bool hold_i) {
    const float err = setpoint - measurement;
    p_ = g_.kp * err;

    // Derivative on measurement: no kick on setpoint steps.
    float d_raw = 0.0f;
    if (!first_) d_raw = -(measurement - prev_meas_) / dt_;
    prev_meas_ = measurement;
    first_ = false;
    d_ = g_.kd * (use_d_filter_ ? d_filter_.apply(d_raw) : d_raw);

    // Conditional integration: block growth that would push further into saturation.
    const float di = g_.ki * err * dt_;
    const bool blocked = (sat == Saturation::High && di > 0.0f) || (sat == Saturation::Low && di < 0.0f);
    if (!blocked && !hold_i) i_ = clampf(i_ + di, -g_.i_limit, g_.i_limit);

    const float out = p_ + i_ + d_ + g_.kff * setpoint;
    return clampf(out, -g_.out_limit, g_.out_limit);
}

}  // namespace fc
