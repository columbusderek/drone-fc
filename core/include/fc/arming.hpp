// Arming state machine.
//
// Rules (Drone design tab, "Failsafes"):
//  * Arm only on an off -> on edge of the arm switch, with throttle low, RC valid, sensors
//    healthy, the IMU calibrated and no disarming failsafe active. A switch that is already
//    on (at boot, after a failsafe, or when throttle was high) must be cycled off first.
//  * "Off" must be SEEN: a good, fresh frame with the switch in its off position. Anything else
//    that is not "on" (signal-loss value, bad frame, no receiver) disarms but does not count as
//    off, so the link coming back with the switch on cannot arm.
//  * The disarm switch always wins: switch off disarms, whatever else is happening.
//  * A disarming failsafe (RC loss, gyro fault, loop overrun, motor fault) disarms.
//
// disarm() is the fast path: a single store, callable from anywhere, every control step.
#pragma once

#include <cstdint>

namespace fc {

enum class DisarmReason : uint8_t {
    None = 0,
    Boot = 1,
    Switch = 2,
    Failsafe = 3,
};

enum class ArmRefusal : uint8_t {
    None = 0,
    NoSwitchEdge = 1,
    ThrottleHigh = 2,
    RcInvalid = 3,
    SensorsUnhealthy = 4,
    NotCalibrated = 5,
    FailsafeActive = 6,
};

struct ArmingInputs {
    bool arm_switch = false;      // on; anything else disarms
    bool arm_switch_off = false;  // seen off in a good, fresh frame: allows the next arming
    float throttle = 0.0f;  // 0..1
    bool rc_valid = false;
    bool sensors_healthy = false;
    bool imu_calibrated = false;
    bool failsafe_disarm = false;  // a disarming failsafe is active
};

struct ArmingConfig {
    float max_arm_throttle = 0.05f;
};

class Arming {
public:
    void configure(const ArmingConfig& c) { cfg_ = c; }

    // Fast path. Keep this trivial.
    void disarm(DisarmReason r) {
        if (armed_) last_disarm_ = r;
        armed_ = false;
    }
    bool armed() const { return armed_; }

    // Slow path (100 Hz). Applies the disarm rules first, then considers arming.
    void update(const ArmingInputs& in);

    DisarmReason last_disarm_reason() const { return last_disarm_; }
    ArmRefusal last_refusal() const { return refusal_; }

private:
    ArmingConfig cfg_;
    bool armed_ = false;
    bool switch_was_off_ = false;  // armed only after seeing the switch off
    DisarmReason last_disarm_ = DisarmReason::Boot;
    ArmRefusal refusal_ = ArmRefusal::None;
};

}  // namespace fc
