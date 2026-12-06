// Failsafe monitor. Runs at 100 Hz, raises flags and says what to do.
//
// Testing-stage policy (Drone design tab): RC loss, gyro fault, loop overrun and motor fault
// all DISARM (on a tether or stand that is the safe answer). Low battery only warns until a
// landing mode exists. Jetson heartbeat loss is never a reason to disarm (not handled here).
#pragma once

#include <cstdint>

namespace fc {

enum FailsafeFlag : uint16_t {
    kFsNone = 0,
    kFsRcLoss = 1u << 0,
    kFsLowBatteryWarn = 1u << 1,
    kFsLowBatteryCritical = 1u << 2,
    kFsGyroFault = 1u << 3,
    kFsLoopOverrun = 1u << 4,
    kFsMotorFault = 1u << 5,
};

enum class FailsafeAction : uint8_t { None = 0, Warn = 1, Disarm = 2 };

struct FailsafeConfig {
    uint32_t rc_timeout_us = 250000;      // no valid frame for this long = RC loss
    float cell_count = 6.0f;
    float warn_cell_v = 3.50f;            // per cell, filtered, under load
    float critical_cell_v = 3.30f;
    uint16_t overrun_limit = 10;          // consecutive overrun 2 kHz steps
    uint16_t disarm_mask = kFsRcLoss | kFsGyroFault | kFsLoopOverrun | kFsMotorFault;
};

struct FailsafeInputs {
    uint32_t now_us = 0;
    uint32_t last_valid_rc_us = 0;
    bool rc_ever_valid = false;
    float battery_v = 0.0f;         // filtered pack voltage; <= 0 = no measurement
    uint16_t consecutive_overruns = 0;
    bool gyro_ok = true;
    bool motor_fault = false;
};

class Failsafe {
public:
    void configure(const FailsafeConfig& c) { cfg_ = c; }
    FailsafeAction update(const FailsafeInputs& in);
    uint16_t flags() const { return flags_; }
    bool disarm_active() const { return (flags_ & cfg_.disarm_mask) != 0; }

private:
    FailsafeConfig cfg_;
    uint16_t flags_ = kFsNone;
};

// Detects a stalled, desynced or dead motor from bidirectional-DShot RPM, while it is commanded
// well above idle, if for longer than fault_time_us either
//  * it reports (almost) no rotation, or
//  * its speed per unit command is far below the median of the other three (a healthy motor's
//    Hz/cmd is about the same for all four; a short lag after a command step is tolerated).
struct MotorHealthConfig {
    float min_cmd = 0.20f;       // only judge when command is above this (0..1 motor output)
    float min_hz = 15.0f;        // mechanical rotation frequency below this = not spinning
    float rel_ratio = 0.25f;     // (hz/cmd) below this fraction of the others' median = bad
    uint32_t fault_time_us = 80000;
};

class MotorHealth {
public:
    static constexpr int kMotors = 4;
    void configure(const MotorHealthConfig& c) { cfg_ = c; }
    // Returns true while any motor is faulted. Call every control step while armed.
    bool update(uint32_t now_us, const float cmd[kMotors], const float motor_hz[kMotors],
                bool telemetry_valid);
    void reset();
    uint8_t faulted_mask() const { return faulted_; }

private:
    MotorHealthConfig cfg_;
    uint32_t bad_since_[kMotors] = {0, 0, 0, 0};
    bool bad_[kMotors] = {false, false, false, false};
    uint8_t faulted_ = 0;
};

}  // namespace fc
