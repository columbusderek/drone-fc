#include "fc/failsafe.hpp"

namespace fc {

FailsafeAction Failsafe::update(const FailsafeInputs& in) {
    uint16_t f = kFsNone;

    // RC loss: never had a frame, or the last valid one is too old. Unsigned subtraction
    // handles timer wrap.
    if (!in.rc_ever_valid || static_cast<uint32_t>(in.now_us - in.last_valid_rc_us) > cfg_.rc_timeout_us) {
        f |= kFsRcLoss;
    }
    if (in.battery_v > 0.0f) {
        const float cell = in.battery_v / cfg_.cell_count;
        if (cell < cfg_.critical_cell_v) f |= kFsLowBatteryCritical | kFsLowBatteryWarn;
        else if (cell < cfg_.warn_cell_v) f |= kFsLowBatteryWarn;
    }
    if (!in.gyro_ok) f |= kFsGyroFault;
    if (in.consecutive_overruns >= cfg_.overrun_limit) f |= kFsLoopOverrun;
    if (in.motor_fault) f |= kFsMotorFault;

    // Faults latch until the next update finds them cleared; the arming logic additionally
    // requires a switch cycle before re-arming.
    flags_ = f;
    if (f & cfg_.disarm_mask) return FailsafeAction::Disarm;
    if (f) return FailsafeAction::Warn;
    return FailsafeAction::None;
}

bool MotorHealth::update(uint32_t now_us, const float cmd[kMotors], const float motor_hz[kMotors],
                         bool telemetry_valid) {
    if (!telemetry_valid) {
        reset();
        return false;
    }
    float k[kMotors];  // Hz per unit command
    for (int i = 0; i < kMotors; ++i) k[i] = cmd[i] > 0.01f ? motor_hz[i] / cmd[i] : 0.0f;
    for (int i = 0; i < kMotors; ++i) {
        // Median of the other three: robust to one motor whose Hz/cmd is inflated while it
        // spins down after a command drop.
        float o[3];
        int n = 0;
        for (int j = 0; j < kMotors; ++j)
            if (j != i) o[n++] = k[j];
        const float lo = o[0] < o[1] ? o[0] : o[1], hi = o[0] < o[1] ? o[1] : o[0];
        const float median = o[2] < lo ? lo : (o[2] > hi ? hi : o[2]);
        const bool slow = motor_hz[i] < cfg_.min_hz || k[i] < cfg_.rel_ratio * median;
        const bool bad = cmd[i] > cfg_.min_cmd && slow;
        if (bad && !bad_[i]) bad_since_[i] = now_us;
        bad_[i] = bad;
        if (bad && static_cast<uint32_t>(now_us - bad_since_[i]) >= cfg_.fault_time_us) {
            faulted_ |= static_cast<uint8_t>(1u << i);
        }
    }
    return faulted_ != 0;
}

void MotorHealth::reset() {
    for (int i = 0; i < kMotors; ++i) {
        bad_[i] = false;
        bad_since_[i] = 0;
    }
    faulted_ = 0;
}

}  // namespace fc
