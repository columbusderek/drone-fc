// PID with derivative on measurement, filtered D term and two kinds of anti-windup:
//  1. the integrator is clamped to +/- i_limit;
//  2. conditional integration: while the actuator is saturated, the integrator only
//     moves in the direction that takes the output out of saturation.
#pragma once

#include "fc/filters.hpp"

namespace fc {

struct PidGains {
    float kp = 0.0f;
    float ki = 0.0f;
    float kd = 0.0f;
    float kff = 0.0f;       // feed-forward on the setpoint
    float i_limit = 0.0f;   // |integrator contribution| limit
    float out_limit = 1.0f; // |output| limit
    float d_lpf_hz = 0.0f;  // 0 = no D filtering
};

// Sign of actuator saturation reported back by the mixer.
enum class Saturation : int8_t { None = 0, High = 1, Low = -1 };

class Pid {
public:
    void configure(const PidGains& g, float sample_hz);
    // Returns the controller output. `sat` is the saturation state from the previous mixer run.
    // hold_i: keep the integrator where it is (P and D go on working).
    float update(float setpoint, float measurement, Saturation sat = Saturation::None, bool hold_i = false);
    void reset();

    float p_term() const { return p_; }
    float i_term() const { return i_; }
    float d_term() const { return d_; }
    const PidGains& gains() const { return g_; }

private:
    PidGains g_;
    float dt_ = 0.0005f;
    float i_ = 0.0f, p_ = 0.0f, d_ = 0.0f;
    float prev_meas_ = 0.0f;
    bool first_ = true;
    bool use_d_filter_ = false;
    Biquad d_filter_;
};

}  // namespace fc
