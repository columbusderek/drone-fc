#include "fc/flight_controller.hpp"

#include <cmath>
#include <cstring>

namespace fc {

namespace {
bool within(const Vec3& v, float limit) {  // false for NaN
    return std::fabs(v.x) <= limit && std::fabs(v.y) <= limit && std::fabs(v.z) <= limit;
}
bool all_finite(const float v[4]) {
    return std::isfinite(v[0]) && std::isfinite(v[1]) && std::isfinite(v[2]) && std::isfinite(v[3]);
}
// Far outside what any IMU can read: such a sample is broken, not a fast movement.
constexpr float kGyroPossible = 1000.0f;    // rad/s
constexpr float kAccelPossible = 10000.0f;  // m/s^2
}  // namespace

void FlightController::init(const FcConfig& cfg, uint32_t (*clock_us)()) {
    cfg_ = cfg;
    const float loop_hz = static_cast<float>(cfg.loop_hz);

    sched_.configure(cfg.loop_hz, clock_us);
    // Phases keep the slow tasks off the same tick: attitude on 0 mod 4, RC on 1 mod 20.
    sched_.add("attitude", cfg.attitude_hz, 0, &FlightController::task_attitude, this);
    sched_.add("rc_arm_failsafe", cfg.rc_hz, 1, &FlightController::task_rc, this);
    sched_.add("battery", 10, 3, &FlightController::task_battery, this);

    arming_.configure(cfg.arming);
    failsafe_.configure(cfg.failsafe);
    motor_health_.configure(cfg.motor_health);
    mixer_.configure(cfg.geometry);  // invalid geometry -> mixer outputs zero, arming refused
    estimator_.configure(cfg.mahony);
    estimator_.reset();

    pid_[0].configure(cfg.rate_roll, loop_hz);
    pid_[1].configure(cfg.rate_pitch, loop_hz);
    pid_[2].configure(cfg.rate_yaw, loop_hz);

    gyro_lpf_.configure_lowpass(cfg.gyro_lpf_hz, loop_hz);
    accel_lpf_.configure_lowpass(cfg.accel_lpf_hz, loop_hz);
    rpm_notch_.configure(loop_hz, cfg.rpm_notch_q, cfg.rpm_notch_min_hz);
    battery_filter_.configure(1.0f, 10.0f);
}

void FlightController::zero_motors(FcOutputs& out) {
    out.motor[0] = 0.0f;
    out.motor[1] = 0.0f;
    out.motor[2] = 0.0f;
    out.motor[3] = 0.0f;
    out.armed = false;
}

void FlightController::step(const FcInputs& in, FcOutputs& out) {
    // ---- 1. DISARM PATH ------------------------------------------------------------------
    // First thing, every step, straight from the raw receiver channel. Nothing above this line.
    // Keep it this simple (AGENTS.md safety rule 3).
    const RcMap& map = cfg_.rc_map;
    if (!(in.rc.count > map.arm && in.rc.ch[map.arm] >= map.switch_high_us)) {
        arming_.disarm(DisarmReason::Switch);
    }
    if (!arming_.armed()) zero_motors(out);
    // ---------------------------------------------------------------------------------------

    in_ = &in;

    // ---- 2. Gyro health, calibration, filtering ----
    // An impossible sample (NaN, infinite) must not reach the filters, which would never recover: the last
    // good one is used instead, and it counts as a missing sample.
    const bool sample_ok = within(in.gyro, kGyroPossible) && within(in.accel, kAccelPossible);
    if (sample_ok) {
        last_gyro_ = in.gyro;
        last_accel_ = in.accel;
    }
    const Vec3 gyro = last_gyro_, accel = last_accel_;
    if (in.imu_seq == last_imu_seq_ || !sample_ok) {
        if (imu_stale_ < 0xFFFF) ++imu_stale_;
    } else {
        imu_stale_ = 0;
    }
    last_imu_seq_ = in.imu_seq;
    const bool clipping = !within(gyro, cfg_.gyro_clip);
    gyro_clip_count_ = clipping ? static_cast<uint16_t>(gyro_clip_count_ + (gyro_clip_count_ < 0xFFFF)) : 0;
    if (imu_stale_ >= cfg_.gyro_stale_samples || gyro_clip_count_ >= cfg_.gyro_clip_samples) gyro_fault_seen_ = true;

    if (arming_.armed() || !sample_ok) restart_gyro_calibration();
    else update_gyro_calibration(gyro, accel);

    const bool rpm_ok = in.rpm_valid && all_finite(in.motor_hz);
    Vec3 g = gyro - gyro_bias_;
    if (cfg_.rpm_filter && rpm_ok) {
        rpm_notch_.update(in.motor_hz);
        g = rpm_notch_.apply(g);
    }
    gyro_filt_ = gyro_lpf_.apply(g);
    accel_sum_ += accel_lpf_.apply(accel);
    ++accel_n_;

    // New RC frame: decode it now so the sticks are fresh for the attitude loop.
    if (in.rc.t_us != last_rc_frame_us_ || !rc_seen_) {
        rc_seen_ = true;
        last_rc_frame_us_ = in.rc.t_us;
        rc_ = decode_rc(in.rc, map);
        if (rc_.valid) {
            last_valid_rc_us_ = in.rc.t_us;
            rc_ever_valid_ = true;
        }
    }

    // ---- 3. Slower tasks ----
    sched_.tick(in.t_us);
    const uint16_t overruns = consecutive_overruns();
    if (overruns > overrun_peak_) overrun_peak_ = overruns;

    // ---- 4. Rate loop and mixer (armed only) ----
    bool armed = arming_.armed();
    if (armed != was_armed_) {
        if (armed) estimator_.set_gains(cfg_.mahony_kp_armed, cfg_.mahony_ki_armed);
        else estimator_.set_gains(cfg_.mahony.kp, cfg_.mahony.ki);
    }
    if (armed && !was_armed_) {
        for (auto& p : pid_) p.reset();
        motor_health_.reset();
        last_mix_ = MixerOutput{};
        airborne_ = false;
    }
    was_armed_ = armed;

    if (armed) {
        throttle_ = rc_.throttle;
        if (throttle_ > cfg_.airborne_throttle) airborne_ = true;
        if (!airborne_) {
            // Not taken off yet: hold the PIDs at zero so the quad cannot wind up and flip.
            for (auto& p : pid_) p.reset();
            pid_out_ = Vec3{};
        } else {
            // Stays on at zero throttle too, or a throttle chop in the air would leave no attitude control.
            const bool hold_i = throttle_ < cfg_.throttle_low;
            pid_out_.x = pid_[0].update(rate_sp_.x, gyro_filt_.x, last_mix_.sat_roll, hold_i);
            pid_out_.y = pid_[1].update(rate_sp_.y, gyro_filt_.y, last_mix_.sat_pitch, hold_i);
            pid_out_.z = pid_[2].update(rate_sp_.z, gyro_filt_.z, last_mix_.sat_yaw, hold_i);
        }
        last_mix_ = mixer_.mix(MixerInput{throttle_, pid_out_.x, pid_out_.y, pid_out_.z});
        const float idle = cfg_.motor_idle;
        for (int i = 0; i < 4; ++i) out.motor[i] = idle + (1.0f - idle) * last_mix_.motor[i];
        out.armed = true;
        if (all_finite(out.motor)) {
            motor_health_.update(in.t_us, out.motor, in.motor_hz, rpm_ok);
        } else {
            // Must not happen (inputs are checked above). Stop, and start over with clean filters and a new
            // calibration before the next arming.
            arming_.disarm(DisarmReason::Failsafe);
            armed = false;
            gyro_lpf_.reset();
            accel_lpf_.reset();
            rpm_notch_.reset();
            accel_sum_ = Vec3{};
            accel_n_ = 0;
            gyro_cal_done_ = false;
        }
    }
    if (!armed) {
        // Disarmed (possibly by a failsafe in this very step): outputs to zero now.
        zero_motors(out);
        throttle_ = 0.0f;
        pid_out_ = Vec3{};
    }

    // ---- 5. Log record ----
    rec_.t_us = in.t_us;
    rec_.status = static_cast<uint16_t>((armed ? kLogArmed : 0) | (rc_.mode == FlightMode::Angle ? kLogAngleMode : 0) |
                                        (gyro_cal_done_ ? kLogImuCalibrated : 0) | (rc_.valid ? kLogRcValid : 0));
    rec_.failsafe = failsafe_.flags();
    const Quat& q = estimator_.attitude();
    const float vals_q[4] = {q.w, q.x, q.y, q.z};
    for (int i = 0; i < 3; ++i) {
        rec_.gyro_raw[i] = in.gyro[i];
        rec_.gyro_filt[i] = gyro_filt_[i];
        rec_.accel[i] = in.accel[i];
        rec_.rate_sp[i] = rate_sp_[i];
        rec_.pid_out[i] = pid_out_[i];
    }
    for (int i = 0; i < 4; ++i) {
        rec_.q[i] = vals_q[i];
        rec_.motor[i] = out.motor[i];
        rec_.motor_hz[i] = in.motor_hz[i];
    }
    rec_.throttle = throttle_;
    rec_.battery_v = battery_v_;
    rec_.step_us = in.last_step_us;
    in_ = nullptr;
}

void FlightController::restart_gyro_calibration() {
    gyro_cal_n_ = 0;
    gyro_cal_blocks_ = 0;
    gyro_cal_sum_ = Vec3{};
    accel_cal_sum_ = Vec3{};
}

namespace {
void widen(Vec3& lo, Vec3& hi, const Vec3& v, bool first) {
    if (first) {
        lo = hi = v;
        return;
    }
    lo = Vec3{std::fmin(lo.x, v.x), std::fmin(lo.y, v.y), std::fmin(lo.z, v.z)};
    hi = Vec3{std::fmax(hi.x, v.x), std::fmax(hi.y, v.y), std::fmax(hi.z, v.z)};
}
}  // namespace

// Called every step while disarmed.
void FlightController::update_gyro_calibration(const Vec3& gyro, const Vec3& accel) {
    gyro_cal_sum_ += gyro;
    accel_cal_sum_ += accel;
    if (++gyro_cal_n_ < cfg_.gyro_cal_block) return;

    const Vec3 g = gyro_cal_sum_ / static_cast<float>(gyro_cal_n_);
    const Vec3 a = accel_cal_sum_ / static_cast<float>(gyro_cal_n_);
    gyro_cal_n_ = 0;
    gyro_cal_sum_ = Vec3{};
    accel_cal_sum_ = Vec3{};
    const bool first = gyro_cal_blocks_ == 0;
    widen(gyro_cal_min_, gyro_cal_max_, g, first);
    widen(accel_cal_min_, accel_cal_max_, a, first);
    if (first) gyro_cal_total_ = Vec3{};
    gyro_cal_total_ += g;
    if (!within(gyro_cal_max_ - gyro_cal_min_, cfg_.gyro_cal_gyro_range) ||
        !within(accel_cal_max_ - accel_cal_min_, cfg_.gyro_cal_accel_range) || !within(g, cfg_.gyro_cal_max_bias)) {
        restart_gyro_calibration();  // moving
        return;
    }
    if (++gyro_cal_blocks_ < kGyroCalBlocks) return;

    gyro_bias_ = gyro_cal_total_ / static_cast<float>(kGyroCalBlocks);
    restart_gyro_calibration();
    if (!gyro_cal_done_) {
        gyro_cal_done_ = true;
        estimator_.reset_from_accel(a);
    }
}

void FlightController::task_attitude(void* self) { static_cast<FlightController*>(self)->attitude_update(); }
void FlightController::task_rc(void* self) { static_cast<FlightController*>(self)->rc_update(); }
void FlightController::task_battery(void* self) {
    auto* fc = static_cast<FlightController*>(self);
    const float v = fc->in_->battery_v;
    if (!(v > 0.0f)) {  // no reading, or not a number
        fc->battery_v_ = 0.0f;
    } else {
        if (fc->battery_v_ <= 0.0f) fc->battery_filter_.reset(v);
        fc->battery_v_ = fc->battery_filter_.apply(v);
    }
}

void FlightController::attitude_update() {
    const float dt = 1.0f / static_cast<float>(cfg_.attitude_hz);
    const Vec3 accel = accel_n_ > 0 ? accel_sum_ / static_cast<float>(accel_n_) : in_->accel;
    accel_sum_ = Vec3{};
    accel_n_ = 0;
    if (gyro_cal_done_) estimator_.update(gyro_filt_, accel, dt);

    // Setpoints from the sticks.
    if (rc_.mode == FlightMode::Angle) {
        const Quat& q = estimator_.attitude();
        Euler target;
        target.roll = rc_.roll * cfg_.max_angle;
        target.pitch = -rc_.pitch * cfg_.max_angle;  // stick forward = nose down
        target.yaw = q.to_euler().yaw;
        Quat err = q.conj() * Quat::from_euler(target);  // body-frame error rotation
        if (err.w < 0.0f) err = Quat{-err.w, -err.x, -err.y, -err.z};
        const float k = 2.0f * cfg_.angle_kp;
        rate_sp_.x = clampf(k * err.x, -cfg_.angle_max_rate, cfg_.angle_max_rate);
        rate_sp_.y = clampf(k * err.y, -cfg_.angle_max_rate, cfg_.angle_max_rate);
    } else {
        rate_sp_.x = rc_.roll * cfg_.max_rate_rp;
        rate_sp_.y = -rc_.pitch * cfg_.max_rate_rp;
    }
    rate_sp_.z = rc_.yaw * cfg_.max_rate_yaw;
}

uint16_t FlightController::consecutive_overruns() const {
    const uint16_t sched_over = sched_.consecutive_overruns();
    return in_->consecutive_overruns > sched_over ? in_->consecutive_overruns : sched_over;
}

void FlightController::rc_update() {
    FailsafeInputs fi;
    fi.now_us = in_->t_us;
    fi.last_valid_rc_us = last_valid_rc_us_;
    fi.rc_ever_valid = rc_ever_valid_;
    fi.battery_v = battery_v_;
    const uint16_t overruns = consecutive_overruns();
    fi.consecutive_overruns = overruns > overrun_peak_ ? overruns : overrun_peak_;
    fi.gyro_ok = !gyro_fault_seen_;
    overrun_peak_ = 0;
    gyro_fault_seen_ = false;
    fi.motor_fault = arming_.armed() && motor_health_.faulted_mask() != 0;
    const FailsafeAction action = failsafe_.update(fi);

    ArmingInputs ai;
    ai.arm_switch = rc_.valid && rc_.arm_switch;
    ai.arm_switch_off = rc_.valid && rc_.arm_switch_off && (failsafe_.flags() & kFsRcLoss) == 0;
    ai.throttle = rc_.throttle;
    ai.rc_valid = rc_.valid && (failsafe_.flags() & kFsRcLoss) == 0;
    const float a = in_->accel.norm();
    // An unusable mixer geometry also blocks arming (reported as a sensor/health refusal).
    ai.sensors_healthy = fi.gyro_ok && a > 0.5f * kGravity && a < 1.5f * kGravity && mixer_.valid();
    ai.imu_calibrated = gyro_cal_done_;
    ai.failsafe_disarm = action == FailsafeAction::Disarm;
    arming_.update(ai);
}

}  // namespace fc
