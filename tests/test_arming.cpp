// Arming, failsafe and the disarm path (the safety-critical part: see AGENTS.md).
#include "fc/arming.hpp"
#include "fc/failsafe.hpp"
#include "fc/flight_controller.hpp"
#include "test.hpp"

using namespace fc;

static ArmingInputs good(bool sw, float thr = 0.0f) {
    ArmingInputs in;
    in.arm_switch = sw;
    in.arm_switch_off = !sw;
    in.throttle = thr;
    in.rc_valid = true;
    in.sensors_healthy = true;
    in.imu_calibrated = true;
    return in;
}

// ---------------------------------------------------------------- arming state machine

TEST(arming, arms_on_switch_edge_with_throttle_low) {
    Arming a;
    a.update(good(false));
    CHECK(!a.armed());
    a.update(good(true));
    CHECK(a.armed());
}

TEST(arming, switch_on_at_boot_does_not_arm) {
    Arming a;
    for (int i = 0; i < 10; ++i) a.update(good(true));
    CHECK(!a.armed());
    CHECK(a.last_refusal() == ArmRefusal::NoSwitchEdge);
    a.update(good(false));
    a.update(good(true));
    CHECK(a.armed());
}

TEST(arming, throttle_high_refused_and_edge_consumed) {
    Arming a;
    a.update(good(false));
    a.update(good(true, 0.3f));
    CHECK(!a.armed());
    CHECK(a.last_refusal() == ArmRefusal::ThrottleHigh);
    // Lowering the throttle with the switch still on must NOT arm by surprise.
    for (int i = 0; i < 10; ++i) a.update(good(true, 0.0f));
    CHECK(!a.armed());
}

TEST(arming, refuses_when_not_ready) {
    struct Case {
        ArmingInputs in;
        ArmRefusal why;
    } cases[4] = {{good(true), ArmRefusal::RcInvalid},
                  {good(true), ArmRefusal::SensorsUnhealthy},
                  {good(true), ArmRefusal::NotCalibrated},
                  {good(true), ArmRefusal::FailsafeActive}};
    cases[0].in.rc_valid = false;
    cases[1].in.sensors_healthy = false;
    cases[2].in.imu_calibrated = false;
    cases[3].in.failsafe_disarm = true;
    for (auto& c : cases) {
        Arming a;
        a.update(good(false));
        a.update(c.in);
        CHECK(!a.armed());
        CHECK(a.last_refusal() == c.why);
    }
}

TEST(arming, disarm_switch_always_wins) {
    Arming a;
    a.update(good(false));
    a.update(good(true));
    CHECK(a.armed());
    // Switch off with throttle high and everything else fine: disarmed.
    a.update(good(false, 0.9f));
    CHECK(!a.armed());
    CHECK(a.last_disarm_reason() == DisarmReason::Switch);
    // Also the fast path on its own.
    a.update(good(true));
    CHECK(a.armed());
    a.disarm(DisarmReason::Switch);
    CHECK(!a.armed());
}

TEST(arming, failsafe_disarms_and_requires_switch_cycle) {
    Arming a;
    a.update(good(false));
    a.update(good(true));
    ArmingInputs fs = good(true, 0.5f);
    fs.failsafe_disarm = true;
    a.update(fs);
    CHECK(!a.armed());
    CHECK(a.last_disarm_reason() == DisarmReason::Failsafe);
    // Failsafe clears, switch still on: stays disarmed.
    for (int i = 0; i < 5; ++i) a.update(good(true));
    CHECK(!a.armed());
    a.update(good(false));
    a.update(good(true));
    CHECK(a.armed());
}

// ---------------------------------------------------------------- failsafe monitor

static FailsafeInputs fs_ok(uint32_t now) {
    FailsafeInputs in;
    in.now_us = now;
    in.last_valid_rc_us = now;
    in.rc_ever_valid = true;
    in.battery_v = 24.0f;
    return in;
}

TEST(failsafe, rc_loss_after_timeout) {
    Failsafe f;
    FailsafeInputs in = fs_ok(1000000);
    CHECK(f.update(in) == FailsafeAction::None);
    in.now_us = in.last_valid_rc_us + 200000;  // 200 ms: still fine
    CHECK(f.update(in) == FailsafeAction::None);
    in.now_us = in.last_valid_rc_us + 260000;  // > 250 ms: RC loss -> disarm
    CHECK(f.update(in) == FailsafeAction::Disarm);
    CHECK((f.flags() & kFsRcLoss) != 0);
}

TEST(failsafe, rc_never_seen_is_loss) {
    Failsafe f;
    FailsafeInputs in = fs_ok(5000);
    in.rc_ever_valid = false;
    CHECK(f.update(in) == FailsafeAction::Disarm);
}

TEST(failsafe, timer_wrap) {
    Failsafe f;
    FailsafeInputs in = fs_ok(0);
    in.last_valid_rc_us = 0xFFFFFF00u;  // just before wrap
    in.now_us = 0x00000100u;            // 512 us later
    CHECK(f.update(in) == FailsafeAction::None);
}

TEST(failsafe, low_battery_warns_only) {
    Failsafe f;
    FailsafeInputs in = fs_ok(0);
    in.battery_v = 6 * 3.45f;
    CHECK(f.update(in) == FailsafeAction::Warn);
    CHECK((f.flags() & kFsLowBatteryWarn) != 0);
    in.battery_v = 6 * 3.2f;
    CHECK(f.update(in) == FailsafeAction::Warn);  // critical: warn until a land mode exists
    CHECK((f.flags() & kFsLowBatteryCritical) != 0);
}

TEST(failsafe, overrun_gyro_motor_faults_disarm) {
    Failsafe f;
    FailsafeInputs in = fs_ok(0);
    in.consecutive_overruns = 9;
    CHECK(f.update(in) == FailsafeAction::None);
    in.consecutive_overruns = 10;
    CHECK(f.update(in) == FailsafeAction::Disarm);
    in = fs_ok(0);
    in.gyro_ok = false;
    CHECK(f.update(in) == FailsafeAction::Disarm);
    in = fs_ok(0);
    in.motor_fault = true;
    CHECK(f.update(in) == FailsafeAction::Disarm);
}

TEST(failsafe, motor_health_detects_stalled_motor) {
    MotorHealth mh;
    const float cmd[4] = {0.5f, 0.5f, 0.5f, 0.5f};
    float hz[4] = {200, 200, 200, 200};
    uint32_t t = 0;
    for (int i = 0; i < 400; ++i, t += 500) CHECK(!mh.update(t, cmd, hz, true));
    hz[2] = 0.0f;  // motor 2 stops
    bool fault = false;
    uint32_t t_fault = 0;
    const uint32_t t_stop = t;
    for (int i = 0; i < 400 && !fault; ++i, t += 500) {
        fault = mh.update(t, cmd, hz, true);
        if (fault) t_fault = t;
    }
    CHECK(fault);
    CHECK(mh.faulted_mask() == (1u << 2));
    CHECK_NEAR(static_cast<double>(t_fault - t_stop), 80000.0, 1000.0);
    // No telemetry: no judgement.
    mh.reset();
    CHECK(!mh.update(t, cmd, hz, false));
}

TEST(failsafe, motor_health_no_false_alarm_on_command_steps) {
    // Four healthy motors with a 30 ms first-order lag; motor 0 gets big command steps
    // (0.2 <-> 1.0 every 150 ms), like a hard roll.
    MotorHealth mh;
    float w[4] = {0.5f, 0.5f, 0.5f, 0.5f};  // normalised speed
    float cmd[4] = {0.5f, 0.5f, 0.5f, 0.5f}, hz[4];
    bool any = false;
    uint32_t t = 0;
    for (int i = 0; i < 6000; ++i, t += 500) {
        cmd[0] = ((i / 300) % 2) ? 1.0f : 0.2f;
        cmd[1] = 1.2f - cmd[0];
        for (int m = 0; m < 4; ++m) {
            w[m] += (cmd[m] - w[m]) * (0.0005f / 0.030f);
            hz[m] = w[m] * 366.0f;
        }
        any = mh.update(t, cmd, hz, true) || any;
    }
    CHECK(!any);
}

TEST(failsafe, motor_health_detects_spinning_down_motor_fast) {
    // Hover at 135 Hz; motor 1 dies (spins down, tau 40 ms) while the mixer drives it to full.
    MotorHealth mh;
    float hz[4] = {135, 135, 135, 135};
    float cmd[4] = {0.37f, 0.37f, 0.37f, 0.37f};
    uint32_t t = 0;
    for (int i = 0; i < 200; ++i, t += 500) mh.update(t, cmd, hz, true);
    const uint32_t t_fail = t;
    cmd[1] = 1.0f;
    bool fault = false;
    for (int i = 0; i < 1000 && !fault; ++i, t += 500) {
        hz[1] *= 1.0f - 0.0005f / 0.040f;
        fault = mh.update(t, cmd, hz, true);
    }
    CHECK(fault);
    NOTE("dead motor detected %.1f ms after failure", (t - t_fail) / 1000.0);
    CHECK(t - t_fail < 100000u);
}

// ---------------------------------------------------------------- full FlightController

// A bench harness around FlightController: still IMU, RC frames every 7 ms.
struct Bench {
    FlightController fc;
    FcInputs in;
    FcOutputs out;
    uint32_t step_n = 0;
    bool rc_alive = true;

    explicit Bench(bool arm_switch_at_boot = false, const FcConfig& cfg = FcConfig{}) {
        fc.init(cfg);
        set_rc(0.0f, arm_switch_at_boot);
        in.accel = Vec3{0, 0, -kGravity};
        in.battery_v = 24.0f;
    }
    void set_rc(float throttle, bool arm) {
        in.rc.count = 8;
        for (int i = 0; i < 8; ++i) in.rc.ch[i] = 1500;
        in.rc.ch[2] = static_cast<uint16_t>(1000 + throttle * 1000);
        in.rc.ch[4] = arm ? 2000 : 1000;
        in.rc.ch[5] = 1000;
    }
    void step() {
        in.t_us = step_n * 500u;
        in.imu_seq = step_n;
        if (rc_alive && (step_n % 14) == 0) in.rc.t_us = in.t_us;  // new frame every 7 ms
        fc.step(in, out);
        ++step_n;
    }
    void run_ms(int ms) {
        for (int i = 0; i < ms * 2; ++i) step();
    }
    bool motors_zero() const {
        return out.motor[0] == 0.0f && out.motor[1] == 0.0f && out.motor[2] == 0.0f && out.motor[3] == 0.0f;
    }
    void arm() {
        set_rc(0.0f, false);
        run_ms(1200);  // gyro calibration (1 s still) + RC
        set_rc(0.0f, true);
        run_ms(30);
    }
};

TEST(disarm_path, arms_after_calibration_and_spins_idle) {
    Bench b;
    b.run_ms(500);
    CHECK(!b.fc.imu_calibrated());
    b.arm();
    CHECK(b.fc.imu_calibrated());
    CHECK(b.fc.armed());
    CHECK(b.out.armed);
    CHECK_NEAR(b.out.motor[0], b.fc.config().motor_idle, 1e-6);
}

TEST(disarm_path, switch_off_stops_motors_in_the_same_step) {
    Bench b;
    b.arm();
    b.set_rc(0.5f, true);
    b.run_ms(50);
    CHECK(b.fc.armed());
    CHECK(b.out.motor[0] > 0.2f);
    // Flip the switch: a new frame arrives, and the very next step must output zero.
    b.set_rc(0.5f, false);
    b.in.rc.t_us = b.step_n * 500u;
    const uint32_t before = b.step_n;
    b.in.t_us = b.step_n * 500u;
    b.in.imu_seq = b.step_n;
    b.fc.step(b.in, b.out);
    CHECK(b.step_n == before);
    CHECK(!b.fc.armed());
    CHECK(b.motors_zero());
    CHECK(!b.out.armed);
}

TEST(disarm_path, disarm_switch_wins_over_everything) {
    // Even with a stale RC frame (switch read straight from the raw channel), full throttle and
    // a manoeuvre in progress, switch off = zero output.
    Bench b;
    b.arm();
    b.set_rc(1.0f, true);
    b.in.rc.ch[0] = 2000;  // full roll
    b.run_ms(20);
    CHECK(b.fc.armed());
    b.in.rc.ch[4] = 1000;  // switch off, same frame timestamp (not even decoded yet)
    b.step();
    CHECK(!b.fc.armed());
    CHECK(b.motors_zero());
}

TEST(disarm_path, rc_loss_disarms) {
    Bench b;
    b.arm();
    b.set_rc(0.5f, true);
    b.run_ms(100);
    CHECK(b.fc.armed());
    b.rc_alive = false;  // frames stop; the last one still says "armed, half throttle"
    const uint32_t t_loss = b.step_n * 500u;
    uint32_t t_disarm = 0;
    for (int i = 0; i < 2000 && b.fc.armed(); ++i) {
        b.step();
        if (!b.fc.armed()) t_disarm = b.step_n * 500u;
    }
    CHECK(!b.fc.armed());
    CHECK(b.motors_zero());
    CHECK((b.fc.failsafe_flags() & kFsRcLoss) != 0);
    NOTE("RC loss -> disarm after %.1f ms (timeout 250 ms + up to 10 ms task period)",
         (t_disarm - t_loss) / 1000.0);
    CHECK(t_disarm - t_loss <= 270000u);
    // RC comes back with the switch still on: stays disarmed until the switch is cycled.
    b.rc_alive = true;
    b.run_ms(200);
    CHECK(!b.fc.armed());
}

TEST(disarm_path, switch_on_at_boot_never_arms) {
    Bench b(true);
    b.run_ms(2000);
    CHECK(b.fc.imu_calibrated());
    CHECK(!b.fc.armed());
    CHECK(b.motors_zero());
}

TEST(disarm_path, throttle_high_never_arms) {
    Bench b;
    b.set_rc(0.0f, false);
    b.run_ms(1200);
    b.set_rc(0.4f, true);
    b.run_ms(100);
    CHECK(!b.fc.armed());
    b.set_rc(0.0f, true);  // lowering the throttle with the switch on: still no
    b.run_ms(100);
    CHECK(!b.fc.armed());
}

TEST(disarm_path, gyro_stale_disarms) {
    Bench b;
    b.arm();
    b.set_rc(0.5f, true);
    b.run_ms(50);
    CHECK(b.fc.armed());
    const uint32_t frozen = b.in.imu_seq;
    for (int i = 0; i < 40; ++i) {  // IMU stops delivering new samples
        b.in.t_us = b.step_n * 500u;
        b.in.imu_seq = frozen;
        b.fc.step(b.in, b.out);
        ++b.step_n;
    }
    CHECK(!b.fc.armed());
    CHECK((b.fc.failsafe_flags() & kFsGyroFault) != 0);
}

TEST(disarm_path, emergency_disarm) {
    Bench b;
    b.arm();
    b.set_rc(0.5f, true);
    b.run_ms(20);
    b.fc.emergency_disarm();
    b.step();
    CHECK(b.motors_zero());
}

TEST(disarm_path, no_rc_receiver_never_arms) {
    Bench b;
    b.in.rc.count = 0;
    b.run_ms(2000);
    CHECK(!b.fc.armed());
    CHECK(b.motors_zero());
}

TEST(disarm_path, bad_mixer_geometry_refuses_to_arm) {
    FcConfig cfg;
    for (auto& m : cfg.geometry.motor) m.spin = 1.0f;  // all props the same way: no yaw control
    Bench b(false, cfg);
    b.arm();
    CHECK(!b.fc.armed());
    CHECK(b.motors_zero());
}

// ---------------------------------------------------------------- no surprise arming
//
// Arming needs the switch SEEN off in a good, fresh frame, then on. "No information" (link lost,
// bad frame, no receiver yet) must never count as off: the link coming back with the switch on
// and the throttle low would then look like the pilot arming.

// The receiver's signal-loss setting puts the arm channel in the middle (1500), a value the
// real two-position switch cannot send.
static void arm_channel(Bench& b, uint16_t us) { b.in.rc.ch[4] = us; }

static void expect_arms_only_after_cycle(Bench& b) {
    b.set_rc(0.0f, true);
    b.run_ms(300);
    CHECK(!b.fc.armed());
    CHECK(b.motors_zero());
    b.set_rc(0.0f, false);  // a real off, then on: arms as usual
    b.run_ms(100);
    b.set_rc(0.0f, true);
    b.run_ms(50);
    CHECK(b.fc.armed());
}

TEST(no_surprise_arming, signal_loss_value_disarms_in_the_same_step) {
    Bench b;
    b.arm();
    b.set_rc(0.5f, true);
    b.run_ms(50);
    CHECK(b.fc.armed());
    arm_channel(b, 1500);
    b.step();
    CHECK(!b.fc.armed());
    CHECK(b.motors_zero());
}

TEST(no_surprise_arming, signal_back_with_switch_on) {
    Bench b;
    b.arm();
    CHECK(b.fc.armed());
    arm_channel(b, 1500);
    b.run_ms(2000);
    CHECK(!b.fc.armed());
    expect_arms_only_after_cycle(b);
}

TEST(no_surprise_arming, bad_frame_then_switch_on) {
    Bench b;
    b.arm();
    CHECK(b.fc.armed());
    b.in.rc.ch[0] = 0;  // out of range: the whole frame is invalid
    b.run_ms(50);
    CHECK(!b.fc.armed());
    expect_arms_only_after_cycle(b);
}

TEST(no_surprise_arming, receiver_appears_late_with_switch_on) {
    Bench b;
    b.in.rc.count = 0;
    b.run_ms(1500);  // calibrated and healthy, but no receiver yet
    CHECK(b.fc.imu_calibrated());
    expect_arms_only_after_cycle(b);
}

TEST(no_surprise_arming, frames_stop_with_switch_off_and_return_with_it_on) {
    Bench b;
    b.set_rc(0.0f, false);
    b.run_ms(1200);
    b.rc_alive = false;
    b.run_ms(1000);
    CHECK((b.fc.failsafe_flags() & kFsRcLoss) != 0);
    b.rc_alive = true;
    expect_arms_only_after_cycle(b);
}
