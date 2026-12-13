#include "fc/arming.hpp"

namespace fc {

void Arming::update(const ArmingInputs& in) {
    // Disarm rules first; the switch always wins. Not "on" is enough to disarm; only a switch
    // really seen off allows the next arming.
    if (!in.arm_switch) {
        disarm(DisarmReason::Switch);
        switch_was_off_ = in.arm_switch_off;
        refusal_ = ArmRefusal::None;
        return;
    }
    if (in.failsafe_disarm) {
        disarm(DisarmReason::Failsafe);
        switch_was_off_ = false;  // pilot must cycle the switch after a failsafe
        refusal_ = ArmRefusal::FailsafeActive;
        return;
    }
    if (armed_) return;

    // Switch is on and we are disarmed: is this a valid arming edge?
    if (!switch_was_off_) {
        refusal_ = ArmRefusal::NoSwitchEdge;
        return;
    }
    // From here on, any refusal consumes the edge so arming cannot happen later by surprise
    // (for example when the throttle is lowered with the switch still on).
    switch_was_off_ = false;
    if (!in.rc_valid) {
        refusal_ = ArmRefusal::RcInvalid;
    } else if (in.throttle > cfg_.max_arm_throttle) {
        refusal_ = ArmRefusal::ThrottleHigh;
    } else if (!in.sensors_healthy) {
        refusal_ = ArmRefusal::SensorsUnhealthy;
    } else if (!in.imu_calibrated) {
        refusal_ = ArmRefusal::NotCalibrated;
    } else {
        refusal_ = ArmRefusal::None;
        armed_ = true;
        last_disarm_ = DisarmReason::None;
    }
}

}  // namespace fc
