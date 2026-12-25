// The flight-control core: everything between "sensor samples in" and "motor commands out".
// Hardware-free and heap-free; the same object runs on the STM32H7, in the PC simulator and in
// unit tests. Call step() once per gyro sample (2 kHz).
//
// Inside one step, in this order:
//   1. DISARM PATH (always first, see AGENTS.md): arm switch off or not armed -> motors stop.
//   2. Gyro health, RPM notches, gyro low-pass.
//   3. Scheduler: 500 Hz estimator + angle loop, 100 Hz RC/arming/failsafe, 10 Hz battery.
//   4. Rate PIDs -> mixer -> motor outputs (only if still armed).
//   5. Log record.
#pragma once

#include "fc/arming.hpp"
#include "fc/estimator.hpp"
#include "fc/failsafe.hpp"
#include "fc/filters.hpp"
#include "fc/log_record.hpp"
#include "fc/math.hpp"
#include "fc/mixer.hpp"
#include "fc/pid.hpp"
#include "fc/rc.hpp"
#include "fc/scheduler.hpp"

namespace fc {

struct FcConfig {
    uint32_t loop_hz = 2000;
    uint32_t attitude_hz = 500;
    uint32_t rc_hz = 100;

    // Gyro filtering.
    float gyro_lpf_hz = 120.0f;
    bool rpm_filter = true;
    float rpm_notch_q = 6.0f;
    float rpm_notch_min_hz = 60.0f;

    // Rate loop (output is a normalised torque demand into the mixer). Tuned in the simulator
    // (docs/FC_FIRMWARE.md, "Tuning"); start the real quad at about half of these on the tether.
    // Pitch needs more than roll: the battery and the camera section sit far out along x, so the
    // pitch inertia is about twice the roll inertia, on a shorter lever.
    PidGains rate_roll{0.16f, 0.20f, 0.0029f, 0.0f, 0.15f, 1.0f, 80.0f};
    PidGains rate_pitch{0.42f, 0.50f, 0.0076f, 0.0f, 0.15f, 1.0f, 80.0f};
    PidGains rate_yaw{1.3f, 1.0f, 0.0f, 0.0f, 0.20f, 1.0f, 0.0f};  // 1.3: deadcat yaw (see mixer.hpp)

    // Stick limits.
    float max_rate_rp = 400.0f * kDegToRad;   // rate mode, roll/pitch
    float max_rate_yaw = 250.0f * kDegToRad;
    float max_angle = 35.0f * kDegToRad;      // angle mode tilt
    float angle_kp = 8.0f;                    // rad/s per rad of tilt error
    float angle_max_rate = 250.0f * kDegToRad;

    // Motors. Geometry: measured motor positions from the centre of mass (see mixer.hpp).
    MixerGeometry geometry = kDeadcatGeometry;
    float motor_idle = 0.05f;                 // armed idle (0..1)
    // After arming the PIDs stay at zero until the throttle has once been above take-off level (far
    // below hover, about 0.39). From then until disarm they stay on, also at zero throttle.
    float airborne_throttle = 0.15f;
    float throttle_low = 0.05f;               // in the air below this: integrators hold (no wind-up after landing)

    // Estimator. On the ground (disarmed) the accelerometer is trusted strongly; in flight it
    // mostly measures thrust, not gravity, so its pull is weak. Bias learning (ki) is off in both:
    // carried by hand, it learns the hand's movement as gyro bias and yaw then drifts. The at-rest
    // calibration below finds the bias instead.
    MahonyConfig mahony{2.0f, 0.0f, 0.1f, 0.15f};
    float mahony_kp_armed = 0.08f;
    float mahony_ki_armed = 0.0f;
    float accel_lpf_hz = 15.0f;
    ArmingConfig arming;
    FailsafeConfig failsafe;
    MotorHealthConfig motor_health;
    RcMap rc_map;

    // Gyro health.
    float gyro_clip = 34.0f;                  // rad/s (BMI088 +/-2000 dps = 34.9)
    uint16_t gyro_clip_samples = 20;
    uint16_t gyro_stale_samples = 4;
    // Gyro zero: measured over a still window of kGyroCalBlocks blocks, again and again while
    // disarmed, never while armed. Still = the block averages agree with each other.
    uint16_t gyro_cal_block = 250;            // samples (8 blocks = 1 s)
    float gyro_cal_gyro_range = 0.003f;       // rad/s, largest minus smallest block average
    float gyro_cal_accel_range = 0.10f;       // m/s^2, same (0.6 deg of tilt)
    float gyro_cal_max_bias = 0.06f;          // rad/s; more is a turn, not a zero error (BMI088: ~0.02)
};

struct FcInputs {
    uint32_t t_us = 0;
    Vec3 gyro;                // rad/s, body FRD
    Vec3 accel;               // m/s^2 specific force, body FRD
    uint32_t imu_seq = 0;     // increments with every new IMU sample
    RcFrame rc;               // latest receiver frame (t_us = when it arrived)
    float motor_hz[4] = {0, 0, 0, 0};  // RPM telemetry, mechanical Hz
    bool rpm_valid = false;
    float battery_v = 0.0f;
    uint16_t consecutive_overruns = 0;  // from the board's loop timer
    float last_step_us = 0.0f;          // for the log only
};

struct FcOutputs {
    float motor[4] = {0, 0, 0, 0};  // 0 = stop (DShot 0); else idle..1
    bool armed = false;
};

class FlightController {
public:
    void init(const FcConfig& cfg, uint32_t (*clock_us)() = nullptr);
    void step(const FcInputs& in, FcOutputs& out);

    // Fast disarm from outside (e.g. a hard-fault hook or a bench "kill" command).
    void emergency_disarm() { arming_.disarm(DisarmReason::Failsafe); }

    bool armed() const { return arming_.armed(); }
    bool imu_calibrated() const { return gyro_cal_done_; }
    const Vec3& gyro_zero() const { return gyro_bias_; }
    uint16_t failsafe_flags() const { return failsafe_.flags(); }
    const Arming& arming() const { return arming_; }
    const MahonyEstimator& estimator() const { return estimator_; }
    const RateScheduler& scheduler() const { return sched_; }
    const LogRecord& log_record() const { return rec_; }
    const RcCommand& rc() const { return rc_; }
    Vec3 rate_setpoint() const { return rate_sp_; }
    const FcConfig& config() const { return cfg_; }
    uint8_t motor_fault_mask() const { return motor_health_.faulted_mask(); }

private:
    static void task_attitude(void* self);
    static void task_rc(void* self);
    static void task_battery(void* self);
    void attitude_update();
    void rc_update();
    uint16_t consecutive_overruns() const;
    void update_gyro_calibration(const Vec3& gyro, const Vec3& accel);
    void restart_gyro_calibration();
    void zero_motors(FcOutputs& out);

    FcConfig cfg_;
    RateScheduler sched_;
    Arming arming_;
    Failsafe failsafe_;
    MotorHealth motor_health_;
    MahonyEstimator estimator_;
    Mixer mixer_;
    Pid pid_[3];
    Biquad3 gyro_lpf_;
    Biquad3 accel_lpf_;
    RpmNotchBank rpm_notch_;
    Pt1 battery_filter_;

    const FcInputs* in_ = nullptr;  // valid during step()
    RcCommand rc_;
    uint32_t last_rc_frame_us_ = 0;
    bool rc_seen_ = false;
    uint32_t last_valid_rc_us_ = 0;
    bool rc_ever_valid_ = false;

    Vec3 gyro_filt_;
    Vec3 gyro_bias_;          // from the at-rest calibration
    Vec3 accel_sum_;          // accel averaged over the attitude period
    int accel_n_ = 0;
    Vec3 rate_sp_;
    Vec3 pid_out_;
    float throttle_ = 0.0f;
    bool airborne_ = false;   // throttle has been above take-off level since arming
    MixerOutput last_mix_;
    float battery_v_ = 0.0f;

    // Gyro health and calibration.
    uint32_t last_imu_seq_ = 0;
    uint16_t imu_stale_ = 0;
    uint16_t gyro_clip_count_ = 0;
    Vec3 last_gyro_, last_accel_;     // last usable sample, stands in for an unusable one
    // Faults are counted every step but acted on at 100 Hz: remembered here until then, so a short one counts too.
    bool gyro_fault_seen_ = false;
    uint16_t overrun_peak_ = 0;
    bool gyro_cal_done_ = false;
    static constexpr uint16_t kGyroCalBlocks = 8;
    uint16_t gyro_cal_n_ = 0, gyro_cal_blocks_ = 0;  // samples in this block, blocks in this window
    Vec3 gyro_cal_sum_, accel_cal_sum_;              // this block
    Vec3 gyro_cal_total_, gyro_cal_min_, gyro_cal_max_, accel_cal_min_, accel_cal_max_;  // the window
    bool was_armed_ = false;

    LogRecord rec_{};
};

}  // namespace fc
