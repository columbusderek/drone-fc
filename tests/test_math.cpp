#include "fc/log_record.hpp"
#include "fc/math.hpp"
#include "test.hpp"

using namespace fc;

static void check_vec(const Vec3& a, const Vec3& b, float tol) {
    CHECK_NEAR(a.x, b.x, tol);
    CHECK_NEAR(a.y, b.y, tol);
    CHECK_NEAR(a.z, b.z, tol);
}

TEST(math, vector_ops) {
    const Vec3 a{1, 2, 3}, b{4, -5, 6};
    CHECK_NEAR(a.dot(b), 12.0, 1e-6);
    check_vec(a.cross(b), Vec3{27, 6, -13}, 1e-6f);
    CHECK_NEAR(Vec3(3, 4, 0).norm(), 5.0, 1e-6);
    CHECK_NEAR(a.normalized().norm(), 1.0, 1e-6);
}

TEST(math, quat_rotation_90deg) {
    // +90 deg yaw (about +z down, i.e. nose turns right): body x (nose) -> world +y (east).
    const Quat q = Quat::from_axis_angle(Vec3{0, 0, 1}, kPi / 2);
    check_vec(q.rotate(Vec3{1, 0, 0}), Vec3{0, 1, 0}, 1e-6f);
    check_vec(q.rotate_inv(Vec3{0, 1, 0}), Vec3{1, 0, 0}, 1e-6f);
}

TEST(math, quat_multiply_composes) {
    const Quat a = Quat::from_axis_angle(Vec3{1, 0, 0}, 0.3f);
    const Quat b = Quat::from_axis_angle(Vec3{0, 1, 0}, -0.7f);
    const Vec3 v{0.2f, -1.0f, 0.5f};
    check_vec((a * b).rotate(v), a.rotate(b.rotate(v)), 1e-6f);
    // q * conj(q) = identity
    const Quat i = a * a.conj();
    CHECK_NEAR(i.w, 1.0, 1e-6);
    CHECK_NEAR(Vec3(i.x, i.y, i.z).norm(), 0.0, 1e-6);
}

TEST(math, euler_round_trip) {
    const float cases[][3] = {{0.1f, 0.2f, 0.3f}, {-1.0f, 0.5f, 2.5f}, {0.7f, -1.2f, -3.0f}, {0, 0, 0}};
    for (auto& c : cases) {
        const Euler e{c[0], c[1], c[2]};
        const Euler r = Quat::from_euler(e).to_euler();
        CHECK_NEAR(r.roll, e.roll, 1e-5);
        CHECK_NEAR(r.pitch, e.pitch, 1e-5);
        CHECK_NEAR(r.yaw, e.yaw, 1e-5);
    }
}

TEST(math, euler_sign_conventions) {
    // Positive roll = right side down: body +y (right) points partly down (+z world).
    const Quat r = Quat::from_euler({0.3f, 0, 0});
    CHECK(r.rotate(Vec3{0, 1, 0}).z > 0.2f);
    // Positive pitch = nose up: body +x points partly up (-z world).
    const Quat p = Quat::from_euler({0, 0.3f, 0});
    CHECK(p.rotate(Vec3{1, 0, 0}).z < -0.2f);
}

TEST(math, integrate_constant_rate) {
    // 90 deg/s about body x for 1 s in 2000 steps -> 90 deg roll.
    Quat q;
    const Vec3 w{kPi / 2, 0, 0};
    for (int i = 0; i < 2000; ++i) q = q.integrate(w, 0.0005f);
    CHECK_NEAR(q.to_euler().roll, kPi / 2, 1e-3);
    CHECK_NEAR(q.norm(), 1.0, 1e-6);
    CHECK_NEAR(q.angle_to(Quat::from_axis_angle(Vec3{1, 0, 0}, kPi / 2)), 0.0, 2e-3);
}

TEST(math, angle_to) {
    const Quat a = Quat::from_euler({0.1f, 0.0f, 0.0f});
    const Quat b = Quat::from_euler({0.1f, 0.0f, 0.25f});
    CHECK_NEAR(a.angle_to(b), 0.25, 1e-4);
}

TEST(log, record_layout) {
    CHECK(sizeof(LogRecord) == 160);
    CHECK(sizeof(LogHeader) == 32);
    CHECK(offsetof(LogRecord, q) == 44);
    CHECK(offsetof(LogRecord, motor) == 88);
    CHECK(offsetof(LogRecord, step_us) == 124);
    LogHeader h;
    char magic[5] = {};
    std::memcpy(magic, &h.magic, 4);
    CHECK(std::strcmp(magic, "DFCL") == 0);
}
