// fc_sim: runs the flight core (core/) against the quad model, headless, and writes logs.
//
//   fc_sim [scenario|all] [--out DIR]     scenarios: hover rate_step angle_step rc_loss
//                                         motor_failure disarm_switch low_battery gyro_stale
//                                         gyro_saturation loop_overrun wind throttle_chop
//   fc_sim --bench [seconds]              CPU time of FlightController::step() on this PC
//   --set name=value (repeatable)         override a gain, e.g. --set rate_kp=0.07 (see set_param)
//
// The "pilot" below stands in for a human on the sticks (it uses truth: a person sees the
// quad). It is not part of the flight code.
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <random>
#include <string>
#include <vector>

#include "fc/flight_controller.hpp"
#include "quad_model.hpp"
#include "sitl_board.hpp"

using fc::kDegToRad;
using fc::kRadToDeg;
using fc::Vec3;

namespace {

using Clock = std::chrono::steady_clock;
Clock::time_point g_t0 = Clock::now();
fc::FcConfig g_cfg;  // flight config used by every run; --set overrides fields

bool set_param(const std::string& kv) {
    const size_t eq = kv.find('=');
    if (eq == std::string::npos) return false;
    const std::string k = kv.substr(0, eq);
    const float v = static_cast<float>(std::atof(kv.c_str() + eq + 1));
    fc::FcConfig& c = g_cfg;
    auto scale = [v](fc::PidGains& g) { g.kp *= v; g.ki *= v; g.kd *= v; };
    if (k == "gain_scale") { scale(c.rate_roll); scale(c.rate_pitch); scale(c.rate_yaw); }  // 0.5 = first tether flights
    else if (k == "roll_scale") scale(c.rate_roll);
    else if (k == "pitch_scale") scale(c.rate_pitch);
    else if (k == "rate_kp") c.rate_roll.kp = c.rate_pitch.kp = v;
    else if (k == "rate_ki") c.rate_roll.ki = c.rate_pitch.ki = v;
    else if (k == "rate_kd") c.rate_roll.kd = c.rate_pitch.kd = v;
    else if (k == "rate_kff") c.rate_roll.kff = c.rate_pitch.kff = v;
    else if (k == "d_lpf") c.rate_roll.d_lpf_hz = c.rate_pitch.d_lpf_hz = v;
    else if (k == "yaw_kp") c.rate_yaw.kp = v;
    else if (k == "yaw_ki") c.rate_yaw.ki = v;
    else if (k == "angle_kp") c.angle_kp = v;
    else if (k == "gyro_lpf") c.gyro_lpf_hz = v;
    else if (k == "rpm_filter") c.rpm_filter = v != 0.0f;
    else if (k == "mahony_kp_armed") c.mahony_kp_armed = v;
    else if (k == "accel_lpf") c.accel_lpf_hz = v;
    else return false;
    return true;
}

uint32_t host_clock_us() {
    return static_cast<uint32_t>(std::chrono::duration_cast<std::chrono::microseconds>(Clock::now() - g_t0).count());
}

// ------------------------------------------------------------------ scenario scripting

struct Command {
    bool arm = false;
    bool angle_mode = true;
    bool pilot_level = true;    // rate mode: pilot keeps it level on the sticks
    float alt_sp = 0.0f;        // pilot's altitude target, m
    float roll = 0, pitch = 0, yaw = 0;  // extra stick input on top of the pilot
    bool throttle_cut = false;  // throttle stick all the way down, whatever the altitude target
    bool rc_link_up = true;
    int fail_motor = -1;
    // Faults and environment.
    float battery_drop_v = 0.0f;   // pack drained by this much from rest
    bool imu_frozen = false;
    bool gyro_saturated = false;
    bool overrunning = false;
    bool hold_position = false;    // angle mode: pilot holds x = y = 0 (on truth)
    Vec3 wind;                     // m/s, NED
    float turbulence = 0.0f;       // N m RMS of the disturbance torque
};

using ScriptFn = void (*)(float t, Command& c);

struct Scenario {
    const char* name;
    const char* what;
    float duration;
    ScriptFn script;
};

// Common: still on the ground for calibration, arm at 1.5 s, climb to 2 m from 2 s.
void base(float t, Command& c) {
    c.arm = t >= 1.5f;
    c.alt_sp = t < 2.0f ? 0.0f : std::min(2.0f, (t - 2.0f) * 1.0f);
}

void s_hover(float t, Command& c) { base(t, c); }

void s_rate_step(float t, Command& c) {
    base(t, c);
    c.angle_mode = false;
    const float r = 200.0f / 400.0f;  // 200 deg/s of the 400 deg/s stick range
    if (t >= 6.0f && t < 6.25f) { c.pilot_level = false; c.roll = r; }
    if (t >= 6.25f && t < 6.5f) { c.pilot_level = false; c.roll = -r; }
    if (t >= 9.0f && t < 9.25f) { c.pilot_level = false; c.pitch = -r; }   // stick back = nose up
    if (t >= 9.25f && t < 9.5f) { c.pilot_level = false; c.pitch = r; }
    if (t >= 12.0f && t < 13.0f) { c.yaw = 180.0f / 250.0f; }
}

void s_angle_step(float t, Command& c) {
    base(t, c);
    if (t >= 6.0f && t < 8.0f) c.roll = 20.0f / 35.0f;    // 20 deg right
    if (t >= 10.0f && t < 12.0f) c.pitch = 15.0f / 35.0f; // 15 deg nose down
}

void s_rc_loss(float t, Command& c) {
    base(t, c);
    c.rc_link_up = t < 8.0f;
}

void s_motor_failure(float t, Command& c) {
    base(t, c);
    if (t >= 8.0f) c.fail_motor = 1;
}

void s_disarm_switch(float t, Command& c) {
    base(t, c);
    if (t >= 8.0f) c.arm = false;
}

// Pack drains 1 V/s from 8 s: warn (3.50 V/cell under load) at about 11 s, critical (3.30) at
// about 12 s. Testing-stage policy: both only warn (no landing mode yet), so it must stay armed.
void s_low_battery(float t, Command& c) {
    base(t, c);
    if (t >= 8.0f) c.battery_drop_v = (t - 8.0f) * 1.0f;
}

void s_gyro_stale(float t, Command& c) {
    base(t, c);
    c.imu_frozen = t >= 8.0f;
}

void s_gyro_saturation(float t, Command& c) {
    base(t, c);
    c.gyro_saturated = t >= 8.0f;
}

void s_loop_overrun(float t, Command& c) {
    base(t, c);
    c.overrunning = t >= 8.0f;
}

// Holding position at 2 m: 6 m/s wind from the south builds up over 6-7 s, a 1-cos gust of
// +5 m/s from the west at 11-12 s, a 1-cos gust of +5 m/s on the main wind at 14-14.6 s;
// turbulence torque throughout, scaled with the wind speed.
void s_wind(float t, Command& c) {
    base(t, c);
    c.hold_position = true;
    if (t < 6.0f) return;
    const float ramp = std::min(1.0f, t - 6.0f);
    c.wind = Vec3{6.0f * ramp, 0.0f, 0.0f};
    if (t >= 11.0f && t < 12.0f) c.wind.y += 2.5f * (1.0f - std::cos(2.0f * fc::kPi * (t - 11.0f)));
    if (t >= 14.0f && t < 14.6f) c.wind.x += 2.5f * (1.0f - std::cos(2.0f * fc::kPi * (t - 14.0f) / 0.6f));
    c.turbulence = 0.006f * c.wind.norm();
}

// Up at 12 m, starting to roll 20 deg right, the pilot chops the throttle to zero for 1 s and wants it level.
// The FC must stop the roll and stay level while it falls (finding V1: it used to give up attitude control).
void s_throttle_chop(float t, Command& c) {
    base(t, c);
    if (t >= 2.0f) c.alt_sp = std::min(12.0f, (t - 2.0f) * 2.0f);
    if (t >= 11.9f && t < 12.0f) c.roll = 20.0f / 35.0f;
    c.throttle_cut = t >= 12.0f && t < 13.0f;
    c.turbulence = t >= 11.0f ? 0.03f : 0.0f;
}

const Scenario kScenarios[] = {
    {"hover", "angle mode, climb to 2 m and hold", 20.0f, s_hover},
    {"rate_step", "rate mode: +/-200 dps roll and pitch doublets, 180 dps yaw step", 15.0f, s_rate_step},
    {"angle_step", "angle mode: 20 deg roll step, 15 deg pitch step", 14.0f, s_angle_step},
    {"rc_loss", "hovering at 2 m, i-BUS frames stop at 8 s", 11.0f, s_rc_loss},
    {"motor_failure", "hovering at 2 m, motor 1 (rear right) stops at 8 s", 11.0f, s_motor_failure},
    {"disarm_switch", "hovering at 2 m, arm switch off at 8 s", 11.0f, s_disarm_switch},
    {"low_battery", "hovering at 2 m, pack drains 1 V/s from 8 s (warn, then critical)", 16.0f, s_low_battery},
    {"gyro_stale", "hovering at 2 m, IMU stops delivering samples at 8 s", 11.0f, s_gyro_stale},
    {"gyro_saturation", "hovering at 2 m, gyro x stuck at full scale from 8 s", 11.0f, s_gyro_saturation},
    {"loop_overrun", "hovering at 2 m, every loop tick overruns from 8 s", 11.0f, s_loop_overrun},
    {"wind", "holding position at 2 m: 6 m/s wind, two 5 m/s gusts, turbulence", 20.0f, s_wind},
    {"throttle_chop", "at 12 m, throttle to zero for 1 s while rolling", 18.0f, s_throttle_chop},
};

// ------------------------------------------------------------------ pilot (human stand-in)

class Pilot {
public:
    sim::Sticks fly(const Command& c, const sim::QuadState& s, float hover_thr, float dt) {
        sim::Sticks st;
        st.arm = c.arm;
        st.angle_mode = c.angle_mode;
        const fc::Euler e = s.att.to_euler();
        // Throttle: PID on altitude, feed-forward hover throttle / cos(tilt).
        const float alt = -s.pos.z, vup = -s.vel.z;
        float thr = 0.0f;
        if (c.arm && c.alt_sp > 0.0f) {
            const float err = c.alt_sp - alt;
            i_ = fc::clampf(i_ + err * dt * 0.05f, -0.1f, 0.1f);
            const float tilt = std::cos(e.roll) * std::cos(e.pitch);
            thr = hover_thr / std::max(0.5f, tilt) + 0.10f * err - 0.08f * vup + i_;
            thr = fc::clampf(thr, 0.06f, 0.9f);
        } else {
            i_ = 0.0f;
        }
        st.throttle = c.throttle_cut ? 0.0f : thr;
        st.roll = c.roll;
        st.pitch = c.pitch;
        st.yaw = c.yaw;
        // Position hold (angle mode): lean toward the target, as a pilot watching the quad would.
        if (c.angle_mode && c.hold_position && thr > 0.0f) {
            const float an = -0.8f * s.pos.x - 1.6f * s.vel.x;   // wanted acceleration, m/s^2, NED
            const float ae = -0.8f * s.pos.y - 1.6f * s.vel.y;
            const float cy = std::cos(e.yaw), sy = std::sin(e.yaw);
            const float fwd = cy * an + sy * ae, right = -sy * an + cy * ae;
            const float lim = 25.0f * kDegToRad, full = 35.0f * kDegToRad;   // angle at full stick
            // Nose down (positive pitch stick) to go forward; right wing down to go right.
            st.pitch += fc::clampf(std::atan(fwd / fc::kGravity), -lim, lim) / full;
            st.roll += fc::clampf(std::atan(right / fc::kGravity), -lim, lim) / full;
        }
        // In rate mode a pilot keeps it upright by hand (roughly 3 rad/s per rad).
        if (!c.angle_mode && c.pilot_level && thr > 0.0f) {
            st.roll += fc::clampf(-3.0f * e.roll / (400.0f * kDegToRad), -0.5f, 0.5f);
            st.pitch += fc::clampf(3.0f * e.pitch / (400.0f * kDegToRad), -0.5f, 0.5f);
        }
        return st;
    }

private:
    float i_ = 0.0f;
};

// ------------------------------------------------------------------ recording + metrics

struct Sample {
    float t;
    bool armed;
    float roll, pitch, yaw, alt;     // truth
    float p, q, r;                   // truth body rates
    float sp_p, sp_q, sp_r;          // FC rate setpoint
    float est_tilt_err;              // deg
    float gyro_raw_err, gyro_filt_err;  // roll axis, vs truth
    float motor[4];
    uint16_t fs;
    float x, y;                      // truth position, m
    float cmd_roll, cmd_pitch;       // angle asked for on the sticks (angle mode), rad
    float battery_v;                 // what the FC filtered
};

struct Result {
    std::string name;
    std::vector<std::string> lines;
    bool pass = true;
    double step_mean_us = 0, step_max_us = 0;
};

void add(Result& r, const char* fmt, double a = 0, double b = 0, double c = 0, double d = 0) {
    char buf[256];
    std::snprintf(buf, sizeof buf, fmt, a, b, c, d);
    r.lines.emplace_back(buf);
}

void expect(Result& r, bool ok, const char* what) {
    if (!ok) {
        r.pass = false;
        r.lines.push_back(std::string("FAIL: ") + what);
    }
}

// Step response of y toward `target` starting at t0, looked at until t1.
struct StepStats {
    double rise_s = -1, overshoot_pct = 0, settle_s = -1;
};
StepStats step_stats(const std::vector<Sample>& v, float t0, float t1, float target, float y0,
                     float Sample::*field, float settle_band) {
    StepStats st;
    double t10 = -1, t90 = -1, peak = y0;
    const double span = target - y0;
    double last_out = t0;
    for (const auto& s : v) {
        if (s.t < t0 || s.t > t1) continue;
        const double y = s.*field;
        const double frac = (y - y0) / span;
        if (t10 < 0 && frac >= 0.1) t10 = s.t;
        if (t90 < 0 && frac >= 0.9) t90 = s.t;
        if ((span > 0 && y > peak) || (span < 0 && y < peak)) peak = y;
        if (std::fabs(y - target) > settle_band) last_out = s.t;
    }
    if (t10 >= 0 && t90 >= 0) st.rise_s = t90 - t10;
    st.overshoot_pct = 100.0 * std::max(0.0, (peak - target) / span);
    st.settle_s = last_out - t0;
    return st;
}

const Sample* first_where(const std::vector<Sample>& v, float after, bool (*pred)(const Sample&)) {
    for (const auto& s : v)
        if (s.t >= after && pred(s)) return &s;
    return nullptr;
}

double tilt_deg(const Sample& s) {
    return std::acos(std::cos(s.roll) * std::cos(s.pitch)) * kRadToDeg;
}

void analyse(const Scenario& sc, const std::vector<Sample>& v, Result& r) {
    const std::string n = sc.name;
    auto window = [&](float a, float b, auto fn) {
        for (const auto& s : v)
            if (s.t >= a && s.t <= b) fn(s);
    };
    if (n == "hover") {
        double sum_t = 0, max_t = 0, alt_e2 = 0, est_sum = 0, est_max = 0, gr2 = 0, gf2 = 0;
        int k = 0;
        window(8.0f, 20.0f, [&](const Sample& s) {
            const double tl = tilt_deg(s);
            sum_t += tl * tl;
            max_t = std::max(max_t, tl);
            alt_e2 += (s.alt - 2.0) * (s.alt - 2.0);
            est_sum += s.est_tilt_err;
            est_max = std::max<double>(est_max, s.est_tilt_err);
            gr2 += s.gyro_raw_err * s.gyro_raw_err;
            gf2 += s.gyro_filt_err * s.gyro_filt_err;
            ++k;
        });
        add(r, "tilt RMS %.2f deg, max %.2f deg (8-20 s)", std::sqrt(sum_t / k), max_t);
        add(r, "altitude RMS error %.3f m (pilot loop on truth)", std::sqrt(alt_e2 / k));
        add(r, "estimator tilt error mean %.2f deg, max %.2f deg", est_sum / k, est_max);
        add(r, "roll gyro error vs truth: raw %.2f dps RMS, filtered %.2f dps RMS",
            std::sqrt(gr2 / k) * kRadToDeg, std::sqrt(gf2 / k) * kRadToDeg);
        expect(r, max_t < 3.0, "hover max tilt < 3 deg");
        expect(r, est_max < 1.0, "estimator error < 1 deg in hover");
        expect(r, v.back().armed, "still armed at the end");
    } else if (n == "rate_step") {
        const StepStats a = step_stats(v, 6.0f, 6.25f, 200 * kDegToRad, 0.0f, &Sample::p, 20 * kDegToRad);
        const StepStats b = step_stats(v, 9.0f, 9.25f, 200 * kDegToRad, 0.0f, &Sample::q, 20 * kDegToRad);
        const StepStats y = step_stats(v, 12.0f, 13.0f, 180 * kDegToRad, 0.0f, &Sample::r, 18 * kDegToRad);
        add(r, "roll rate step 0->200 dps: rise(10-90%%) %.1f ms, overshoot %.1f %%, settle(+/-10%%) %.1f ms",
            a.rise_s * 1e3, a.overshoot_pct, a.settle_s * 1e3);
        add(r, "pitch rate step 0->200 dps: rise %.1f ms, overshoot %.1f %%, settle %.1f ms", b.rise_s * 1e3,
            b.overshoot_pct, b.settle_s * 1e3);
        add(r, "yaw rate step 0->180 dps: rise %.1f ms, overshoot %.1f %%, settle %.1f ms", y.rise_s * 1e3,
            y.overshoot_pct, y.settle_s * 1e3);
        expect(r, a.rise_s > 0 && a.rise_s < 0.06, "roll rate rise < 60 ms");
        expect(r, a.overshoot_pct < 15, "roll rate overshoot < 15 %");
        expect(r, b.rise_s > 0 && b.rise_s < 0.06, "pitch rate rise < 60 ms");
        expect(r, y.rise_s > 0 && y.rise_s < 0.25, "yaw rate rise < 250 ms");
        expect(r, v.back().armed, "still armed at the end");
    } else if (n == "angle_step") {
        const StepStats a = step_stats(v, 6.0f, 8.0f, 20 * kDegToRad, 0.0f, &Sample::roll, 2 * kDegToRad);
        const StepStats b = step_stats(v, 10.0f, 12.0f, -15 * kDegToRad, 0.0f, &Sample::pitch, 1.5f * kDegToRad);
        double est_max = 0;
        window(6.0f, 13.0f, [&](const Sample& s) { est_max = std::max<double>(est_max, s.est_tilt_err); });
        add(r, "roll 0->20 deg: rise %.0f ms, overshoot %.1f %%, settle(+/-2 deg) %.0f ms", a.rise_s * 1e3,
            a.overshoot_pct, a.settle_s * 1e3);
        add(r, "pitch 0->-15 deg: rise %.0f ms, overshoot %.1f %%, settle(+/-1.5 deg) %.0f ms", b.rise_s * 1e3,
            b.overshoot_pct, b.settle_s * 1e3);
        add(r, "estimator tilt error during steps: max %.2f deg", est_max);
        expect(r, a.rise_s > 0 && a.rise_s < 0.4, "roll angle rise < 400 ms");
        // Overshoot here is mostly estimator lag: in a sustained tilt the accelerometer sees
        // thrust, not gravity (unobservable without velocity aiding, D9). See FC_FIRMWARE.md.
        expect(r, a.overshoot_pct < 15, "roll angle overshoot < 15 %");
        expect(r, b.rise_s > 0 && b.rise_s < 0.4, "pitch angle rise < 400 ms");
        expect(r, est_max < 3.0, "estimator error < 3 deg in 2 s sustained 20 deg tilts");
    } else if (n == "low_battery") {
        const Sample* w = first_where(v, 8.0f, [](const Sample& s) { return (s.fs & fc::kFsLowBatteryWarn) != 0; });
        const Sample* cr = first_where(v, 8.0f, [](const Sample& s) { return (s.fs & fc::kFsLowBatteryCritical) != 0; });
        expect(r, w && cr, "warn and critical flags raised");
        if (w) add(r, "warn at %.2f s (FC pack reading %.2f V)", w->t, w->battery_v);
        if (cr) add(r, "critical at %.2f s (FC pack reading %.2f V)", cr->t, cr->battery_v);
        if (w && cr) expect(r, w->t < cr->t, "warn before critical");
        bool armed = true;
        double max_t = 0;
        window(8.0f, sc.duration, [&](const Sample& s) { armed = armed && s.armed; max_t = std::max(max_t, tilt_deg(s)); });
        add(r, "tilt max %.2f deg after the drain starts", max_t);
        expect(r, armed, "stays armed (testing-stage policy: low battery only warns)");
        expect(r, (v.back().fs & (fc::kFsRcLoss | fc::kFsGyroFault | fc::kFsLoopOverrun | fc::kFsMotorFault)) == 0,
               "no other failsafe flag");
    } else if (n == "wind") {
        double max_t = 0, est_max = 0, pos_max = 0, track2 = 0;
        int k = 0, sat = 0;
        window(6.0f, sc.duration, [&](const Sample& s) {
            max_t = std::max(max_t, tilt_deg(s));
            est_max = std::max<double>(est_max, s.est_tilt_err);
            pos_max = std::max<double>(pos_max, std::hypot(s.x, s.y));
            const double er = s.roll - s.cmd_roll, ep = s.pitch - s.cmd_pitch;
            track2 += er * er + ep * ep;
            for (float m : s.motor) if (m >= 0.99f) { ++sat; break; }
            ++k;
        });
        add(r, "tilt max %.1f deg; angle tracking error RMS %.2f deg (truth vs stick command)", max_t,
            std::sqrt(track2 / k) * kRadToDeg);
        add(r, "estimator tilt error max %.2f deg", est_max);
        add(r, "position error max %.2f m (pilot's loop on truth); a motor at full %.2f %% of the time", pos_max,
            100.0 * sat / k);
        expect(r, v.back().armed, "still armed at the end");
        expect(r, est_max < 3.0, "estimator error < 3 deg in wind and gusts");
        expect(r, std::sqrt(track2 / k) * kRadToDeg < 2.0, "angle tracking RMS < 2 deg");
        expect(r, sat < k / 100, "motors at full < 1 % of the time");
    } else if (n == "throttle_chop") {
        double roll_rate = 0, max_t = 0, late_t = 0, min_alt = 99;
        window(11.98f, 12.0f, [&](const Sample& s) { roll_rate = std::max<double>(roll_rate, std::fabs(s.p)); });
        window(12.0f, sc.duration, [&](const Sample& s) {
            max_t = std::max(max_t, tilt_deg(s));
            min_alt = std::min<double>(min_alt, s.alt);
        });
        window(12.5f, 13.0f, [&](const Sample& s) { late_t = std::max(late_t, tilt_deg(s)); });
        add(r, "rolling at %.0f dps when the throttle goes to zero; tilt max %.1f deg", roll_rate * kRadToDeg, max_t);
        add(r, "tilt max %.1f deg in the second half of the fall; lowest height %.1f m", late_t, min_alt);
        expect(r, roll_rate * kRadToDeg > 50.0, "really rolling at the chop");
        expect(r, max_t < 30.0, "tilt stays < 30 deg");
        expect(r, late_t < 5.0, "level again (< 5 deg) within 0.5 s, at zero throttle");
        expect(r, min_alt > 1.0, "recovers above 1 m");
        expect(r, v.back().armed, "still armed at the end");
    } else if (n == "gyro_stale" || n == "gyro_saturation" || n == "loop_overrun") {
        const Sample* d = first_where(v, 8.0f, [](const Sample& s) { return !s.armed; });
        expect(r, d != nullptr, "disarmed");
        if (d) {
            const double lat_ms = (d->t - 8.0) * 1e3;
            add(r, "fault at 8.000 s -> disarmed at %.4f s (%.1f ms), tilt then %.1f deg", d->t, lat_ms, tilt_deg(*d));
            char fl[64];
            std::snprintf(fl, sizeof fl, "failsafe flags at disarm: 0x%02X", static_cast<unsigned>(d->fs));
            r.lines.emplace_back(fl);
            const uint16_t want = n == "loop_overrun" ? fc::kFsLoopOverrun : fc::kFsGyroFault;
            expect(r, (d->fs & want) != 0, "the matching failsafe flag is set");
            // Detection (stale 4 samples / clip 20 samples / 10 overruns) + the 100 Hz failsafe task.
            const double limit = n == "gyro_stale" ? 15.0 : n == "gyro_saturation" ? 25.0 : 20.0;
            char what[64];
            std::snprintf(what, sizeof what, "disarms within %.0f ms", limit);
            expect(r, lat_ms <= limit, what);
            expect(r, d->motor[0] == 0 && d->motor[1] == 0 && d->motor[2] == 0 && d->motor[3] == 0, "motors zero");
        }
        expect(r, !v.back().armed, "disarmed at the end");
    } else if (n == "rc_loss" || n == "motor_failure" || n == "disarm_switch") {
        const Sample* d = first_where(v, 8.0f, [](const Sample& s) { return !s.armed; });
        const Sample* z = first_where(v, 8.0f, [](const Sample& s) {
            return s.motor[0] == 0 && s.motor[1] == 0 && s.motor[2] == 0 && s.motor[3] == 0;
        });
        expect(r, d != nullptr && z != nullptr, "disarmed with motors at zero");
        if (d && z) {
            add(r, "event at 8.000 s -> disarmed at %.4f s (%.1f ms), motors zero at %.4f s", d->t,
                (d->t - 8.0) * 1e3, z->t);
            char fl[64];
            std::snprintf(fl, sizeof fl, "failsafe flags at disarm: 0x%02X", static_cast<unsigned>(d->fs));
            r.lines.emplace_back(fl);
            const double lat_ms = (d->t - 8.0) * 1e3;
            if (n == "rc_loss") expect(r, lat_ms <= 270.0, "RC loss disarms within 270 ms");
            if (n == "motor_failure") expect(r, lat_ms <= 130.0, "motor fault disarms within 130 ms");
            if (n == "disarm_switch") expect(r, lat_ms <= 8.0, "switch disarms within one i-BUS frame (7 ms)");
            if (n == "motor_failure") add(r, "tilt when disarmed: %.1f deg", tilt_deg(*d));
        }
        expect(r, !v.back().armed, "disarmed at the end");
    }
}

// ------------------------------------------------------------------ run one scenario

Result run(const Scenario& sc, const std::string& out_dir) {
    Result res;
    res.name = sc.name;

    sim::QuadModel model;
    sim::SitlBoard board(model);
    fc::FlightController fcc;
    fcc.init(g_cfg, &host_clock_us);
    Pilot pilot;
    // Pilot's throttle feed-forward: mixer throttle that hovers (motor = idle + (1-idle)*thr).
    const float idle = fcc.config().motor_idle;
    const float hover_thr = (model.hover_command() - idle) / (1.0f - idle);

    const std::string path = out_dir + "/" + sc.name + ".bin";
    sim::FileLogSink log(path.c_str());
    fc::LogHeader hdr;
    hdr.record_size = sizeof(fc::LogRecord);
    hdr.rate_hz = sim::SitlBoard::kLoopHz;
    std::snprintf(hdr.source, sizeof hdr.source, "sim:%s", sc.name);
    log.write(&hdr, sizeof hdr);

    std::vector<Sample> samples;
    const int steps = static_cast<int>(sc.duration * sim::SitlBoard::kLoopHz);
    samples.reserve(steps);
    double t_sum = 0, t_max = 0;
    float last_step_us = 0;
    const float dt = 1.0f / sim::SitlBoard::kLoopHz;

    fc::FcInputs in;
    fc::FcOutputs out;
    std::mt19937 turb_rng(7);
    std::normal_distribution<float> n01(0.0f, 1.0f);
    Vec3 turb;   // turbulence torque, low-passed white noise (about 3 Hz)
    for (int i = 0; i < steps; ++i) {
        const float t = static_cast<float>(i) * dt;
        Command c;
        sc.script(t, c);
        if (c.fail_motor >= 0) model.fail_motor(c.fail_motor);
        board.rc_link_up = c.rc_link_up;
        board.imu_frozen = c.imu_frozen;
        board.gyro_saturated = c.gyro_saturated;
        board.overrunning = c.overrunning;
        model.battery_drop_v = c.battery_drop_v;
        model.wind = c.wind;
        {
            const float a = 2.0f * fc::kPi * 3.0f * dt;   // first-order low-pass at 3 Hz
            // Scaled so the filtered torque has RMS c.turbulence: white sd * sqrt(2 / a).
            const float sd = c.turbulence * std::sqrt(2.0f / a);
            turb += (Vec3{n01(turb_rng), n01(turb_rng), 0.3f * n01(turb_rng)} * sd - turb) * a;
            model.disturbance_torque = turb;
        }
        board.sticks = pilot.fly(c, model.state(), hover_thr, dt);
        board.advance();

        // ---- the board loop, as it will run on the H7 ----
        hal::ImuSample imu;
        board.read(imu);
        in.t_us = board.now_us();
        in.gyro = imu.gyro;
        in.accel = imu.accel;
        in.imu_seq = imu.seq;
        board.latest(in.rc);
        in.rpm_valid = board.rpm_hz(in.motor_hz);
        in.battery_v = board.battery_v();
        in.consecutive_overruns = board.consecutive_overruns();
        in.last_step_us = last_step_us;

        const auto t0 = Clock::now();
        fcc.step(in, out);
        const auto t1 = Clock::now();
        const double us = std::chrono::duration<double, std::micro>(t1 - t0).count();
        t_sum += us;
        t_max = std::max(t_max, us);
        last_step_us = static_cast<float>(us);

        if (out.armed) board.write(out.motor);
        else board.stop();
        // ----------------------------------------------------

        const sim::QuadState& s = model.state();
        const fc::Euler e = s.att.to_euler();
        fc::LogRecord rec = fcc.log_record();
        const float dbg[8] = {e.roll, e.pitch, e.yaw, -s.pos.z, s.vel.z, s.omega.x, s.omega.y, s.omega.z};
        std::memcpy(rec.debug, dbg, sizeof dbg);
        log.write(&rec, sizeof rec);

        Sample smp{};
        smp.t = t;
        smp.armed = out.armed;
        smp.roll = e.roll;
        smp.pitch = e.pitch;
        smp.yaw = e.yaw;
        smp.alt = -s.pos.z;
        smp.p = s.omega.x;
        smp.q = s.omega.y;
        smp.r = s.omega.z;
        const Vec3 sp = fcc.rate_setpoint();
        smp.sp_p = sp.x;
        smp.sp_q = sp.y;
        smp.sp_r = sp.z;
        const Vec3 d_est = fcc.estimator().attitude().rotate_inv(Vec3{0, 0, 1});
        const Vec3 d_true = s.att.rotate_inv(Vec3{0, 0, 1});
        smp.est_tilt_err = std::acos(fc::clampf(d_est.dot(d_true), -1.0f, 1.0f)) * kRadToDeg;
        smp.gyro_raw_err = in.gyro.x - s.omega.x;
        smp.gyro_filt_err = rec.gyro_filt[0] - s.omega.x;
        for (int m = 0; m < 4; ++m) smp.motor[m] = out.motor[m];
        smp.fs = fcc.failsafe_flags();
        smp.x = s.pos.x;
        smp.y = s.pos.y;
        smp.cmd_roll = board.sticks.angle_mode ? board.sticks.roll * 35.0f * kDegToRad : 0.0f;
        smp.cmd_pitch = board.sticks.angle_mode ? -board.sticks.pitch * 35.0f * kDegToRad : 0.0f;
        smp.battery_v = rec.battery_v;
        samples.push_back(smp);
    }
    log.flush();
    res.step_mean_us = t_sum / steps;
    res.step_max_us = t_max;
    analyse(sc, samples, res);
    add(res, "log: %s (%d records)", 0, steps);
    res.lines.back() = "log: " + path + " (" + std::to_string(steps) + " records)";
    return res;
}

// ------------------------------------------------------------------ CPU bench

int bench(float seconds) {
    // Fly the hover scenario but time only FlightController::step(). Blocks of 2000 steps
    // are timed as a whole so the host clock resolution does not matter for the mean.
    sim::QuadModel model;
    sim::SitlBoard board(model);
    fc::FlightController fcc;
    fcc.init(g_cfg, &host_clock_us);
    Pilot pilot;
    const float idle = fcc.config().motor_idle;
    const float hover_thr = (model.hover_command() - idle) / (1.0f - idle);
    const float dt = 1.0f / sim::SitlBoard::kLoopHz;
    const int steps = static_cast<int>(seconds * sim::SitlBoard::kLoopHz);

    std::vector<double> per_step;
    per_step.reserve(steps);
    std::vector<double> blocks;
    fc::FcInputs in;
    fc::FcOutputs out;
    double block_acc = 0;
    int armed_steps = 0;
    for (int i = 0; i < steps; ++i) {
        Command c;
        s_hover(static_cast<float>(i) * dt, c);
        board.sticks = pilot.fly(c, model.state(), hover_thr, dt);
        board.advance();
        hal::ImuSample imu;
        board.read(imu);
        in.t_us = board.now_us();
        in.gyro = imu.gyro;
        in.accel = imu.accel;
        in.imu_seq = imu.seq;
        board.latest(in.rc);
        in.rpm_valid = board.rpm_hz(in.motor_hz);
        in.battery_v = board.battery_v();

        const auto t0 = Clock::now();
        fcc.step(in, out);
        const auto t1 = Clock::now();
        const double us = std::chrono::duration<double, std::micro>(t1 - t0).count();
        if (out.armed) {
            per_step.push_back(us);
            block_acc += us;
            if (++armed_steps % 2000 == 0) {
                blocks.push_back(block_acc / 2000.0);
                block_acc = 0;
            }
        }
        if (out.armed) board.write(out.motor);
        else board.stop();
    }
    std::sort(per_step.begin(), per_step.end());
    std::sort(blocks.begin(), blocks.end());
    double mean = 0;
    for (double b : blocks) mean += b;
    mean /= static_cast<double>(blocks.size());
    const double tick = std::chrono::duration<double, std::micro>(Clock::duration(1)).count();
    auto pct = [&](double p) { return per_step[static_cast<size_t>(p * (per_step.size() - 1))]; };
    std::printf("FlightController::step() on this PC (armed hover, %d steps, clock tick %.3f us):\n",
                static_cast<int>(per_step.size()), tick);
    std::printf("  mean %.3f us/step  (block means: min %.3f, max %.3f)\n", mean, blocks.front(), blocks.back());
    std::printf("  per-step p50 %.3f us, p99 %.3f us, p99.9 %.3f us, max %.3f us\n", pct(0.5), pct(0.99),
                pct(0.999), per_step.back());
    std::printf("  budget at 2 kHz is 500 us -> %.2f %% of one PC core\n", 100.0 * mean / 500.0);
    std::printf("  scheduler tasks (max us): ");
    for (int i = 0; i < fcc.scheduler().task_count(); ++i)
        std::printf("%s %u  ", fcc.scheduler().task(i).name, fcc.scheduler().task(i).max_us);
    std::printf("\n");
    return 0;
}

}  // namespace

int main(int argc, char** argv) {
    std::string which = "all", out_dir = "logs";
    float bench_secs = 0.0f;
    for (int i = 1; i < argc; ++i) {
        if (!std::strcmp(argv[i], "--bench")) {
            bench_secs = 60.0f;
            if (i + 1 < argc && std::atof(argv[i + 1]) > 0.0) bench_secs = static_cast<float>(std::atof(argv[++i]));
        } else if (!std::strcmp(argv[i], "--out") && i + 1 < argc) out_dir = argv[++i];
        else if (!std::strcmp(argv[i], "--set") && i + 1 < argc) {
            if (!set_param(argv[++i])) {
                std::printf("unknown parameter '%s'\n", argv[i]);
                return 2;
            }
        } else which = argv[i];
    }

    if (bench_secs > 0.0f) return bench(bench_secs > 5.0f ? bench_secs : 5.0f);

    int failures = 0, ran = 0;
    for (const auto& sc : kScenarios) {
        if (which != "all" && which != sc.name) continue;
        ++ran;
        const Result r = run(sc, out_dir);
        std::printf("== %s: %s  [%s]\n", sc.name, sc.what, r.pass ? "PASS" : "FAIL");
        for (const auto& l : r.lines) std::printf("   %s\n", l.c_str());
        std::printf("   step() time: mean %.2f us, max %.1f us\n", r.step_mean_us, r.step_max_us);
        if (!r.pass) ++failures;
    }
    if (ran == 0) {
        std::printf("unknown scenario '%s'\n", which.c_str());
        return 2;
    }
    std::printf("%d scenario(s), %d failed\n", ran, failures);
    return failures;
}
