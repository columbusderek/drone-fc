#include "fc/pid.hpp"
#include "test.hpp"

using namespace fc;

static constexpr float kFs = 2000.0f;

TEST(pid, proportional_only) {
    Pid p;
    p.configure(PidGains{2.0f, 0, 0, 0, 0, 10.0f, 0}, kFs);
    CHECK_NEAR(p.update(1.5f, 0.5f), 2.0, 1e-6);
    CHECK_NEAR(p.update(-1.0f, 0.0f), -2.0, 1e-6);
}

TEST(pid, output_clamped) {
    Pid p;
    p.configure(PidGains{10.0f, 0, 0, 0, 0, 1.0f, 0}, kFs);
    CHECK_NEAR(p.update(1.0f, 0.0f), 1.0, 1e-6);
    CHECK_NEAR(p.update(-1.0f, 0.0f), -1.0, 1e-6);
}

TEST(pid, derivative_on_measurement_no_setpoint_kick) {
    Pid p;
    p.configure(PidGains{0, 0, 0.01f, 0, 0, 10.0f, 0}, kFs);
    p.update(0.0f, 0.0f);
    CHECK_NEAR(p.update(5.0f, 0.0f), 0.0, 1e-9);  // setpoint step: no D kick
    // Measurement ramps at 10 units/s -> D = -kd * 10 = -0.1
    p.reset();
    float out = 0;
    for (int i = 0; i < 10; ++i) out = p.update(0.0f, static_cast<float>(i) * 10.0f / kFs);
    CHECK_NEAR(out, -0.1, 1e-4);
}

TEST(pid, integrator_clamped) {
    Pid p;
    p.configure(PidGains{0, 1.0f, 0, 0, 0.2f, 10.0f, 0}, kFs);
    for (int i = 0; i < 2000; ++i) p.update(1.0f, 0.0f);  // would reach 1.0 unclamped
    CHECK_NEAR(p.i_term(), 0.2, 1e-6);
}

TEST(pid, conditional_integration_blocks_windup) {
    Pid p;
    p.configure(PidGains{0, 1.0f, 0, 0, 1.0f, 10.0f, 0}, kFs);
    for (int i = 0; i < 200; ++i) p.update(1.0f, 0.0f, Saturation::High);
    CHECK_NEAR(p.i_term(), 0.0, 1e-9);  // pushing further into +saturation: blocked
    for (int i = 0; i < 200; ++i) p.update(-1.0f, 0.0f, Saturation::High);
    CHECK(p.i_term() < -0.05f);         // unwinding direction still allowed
}

// Closed loop on an integrating plant with a saturating actuator: anti-windup must cut the
// overshoot after a long saturated stretch.
static float overshoot(bool anti_windup) {
    Pid p;
    p.configure(PidGains{2.0f, 4.0f, 0, 0, 5.0f, 100.0f, 0}, kFs);
    float x = 0.0f, max_x = 0.0f;
    const float dt = 1.0f / kFs, u_max = 0.3f;
    Saturation sat = Saturation::None;
    for (int i = 0; i < static_cast<int>(10.0f * kFs); ++i) {
        const float u = p.update(1.0f, x, anti_windup ? sat : Saturation::None);
        const float u_sat = clampf(u, -u_max, u_max);
        sat = u > u_max ? Saturation::High : (u < -u_max ? Saturation::Low : Saturation::None);
        x += u_sat * dt;
        if (x > max_x) max_x = x;
    }
    return max_x - 1.0f;
}

TEST(pid, anti_windup_reduces_overshoot) {
    const float with = overshoot(true), without = overshoot(false);
    NOTE("overshoot with anti-windup %.3f, without %.3f", with, without);
    CHECK(with < 0.05f);
    CHECK(without > 3.0f * with + 0.05f);
}
