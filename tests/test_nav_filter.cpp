// Position filter: the rules it must keep. Whether its uncertainty is honest in flight is checked by nav_sim.
#include "fc/nav_filter.hpp"
#include "test.hpp"

using namespace fc;

namespace {

const Vec3 kRest{0.0f, 0.0f, -kGravity}, kMag{0.2f, 0.0f, 0.4f};

// A drone that hangs still, or moves north at `speed`, 5 m up. No sensor noise.
struct Rig {
    NavFilter nav;
    uint32_t t = 1000000;
    Vec3 p{0.0f, 0.0f, -5.0f}, v;
    explicit Rig(float pos_sigma = 0.02f) { nav.start(NavConfig{}, t, kRest, kMag, 0.0f, p, pos_sigma);
        run(0.5f, [&] { nav.range(t, 5.0f - NavConfig{}.flow_arm.z, 0.05f); });   // finds the ground 5 m below
    }
    template <class F>
    void run(float seconds, F every_40ms) {
        const int n = static_cast<int>(seconds * 2000.0f);
        for (int i = 1; i <= n; ++i) {
            t += 500;
            p += v * 0.0005f;
            nav.imu(t, Vec3{}, kRest, 0.0005f);
            if (i % 80 == 0) every_40ms();
        }
    }
    void speeds() { cam(); down(); }
    void cam(float side = 0.0f) { nav.camera_flow(t, v + Vec3{0.0f, side, 0.0f}, {0.08f, 0.03f, 0.03f}); }
    void down() { nav.flow(t, -v.x / 5.0f, -v.y / 5.0f, 0.06f); }
};

}  // namespace

TEST(nav_filter, still_drone_stays_put) {
    Rig r;
    r.run(20.0f, [&] { r.speeds(); r.nav.compass(r.t, kMag); r.nav.baro(r.t, 5.0f); });
    CHECK(r.nav.ok());
    CHECK((r.nav.position() - r.p).norm() < 0.05f);
    CHECK(r.nav.attitude().angle_to(Quat{}) < 0.005f);
}

TEST(nav_filter, one_place_is_one_data_point) {
    // A thousand looks at one place never make the drone surer than that place is itself.
    Rig r(3.0f);
    const Vec3 place{0.12f, 0.04f, 0.04f}, look{0.1f, 0.04f, 0.04f};
    r.run(0.1f, [&] { r.speeds(); });
    CHECK(r.nav.place_new(r.t, 7, place, 0.004f));
    const float before = r.nav.position_sigma().x;
    r.run(40.0f, [&] { r.speeds(); r.nav.place_seen(r.t, 7, Vec3{}, Quat{}, look, 0.006f); });
    CHECK(r.nav.used(NavSource::Place) > 900);
    CHECK(r.nav.position_sigma().x > 0.98f * before);
    // GPS then says where the drone is; a drone that sees the place again shares that, but keeps the place's error.
    r.run(1.0f, [&] { r.nav.gps(r.t, r.p, Vec3{}, 0.3f, 0.5f, 0.15f); });
    CHECK(r.nav.position_sigma().x > 0.7f);                  // GPS wander stays: 25 fixes are not 25 opinions
}

TEST(nav_filter, seeing_a_place_again_takes_out_drift) {
    Rig r;
    r.run(1.0f, [&] { r.speeds(); });
    r.nav.place_new(r.t, 1, {0.12f, 0.04f, 0.04f}, 0.004f);
    r.run(8.0f, [&] {});                                     // blind
    const float drifted = r.nav.position_sigma().x;
    r.run(0.5f, [&] { r.nav.place_seen(r.t, 1, Vec3{}, Quat{}, {0.1f, 0.04f, 0.04f}, 0.006f); });
    NOTE("sigma north: %.2f m after 8 s blind, %.2f m seeing the place again", static_cast<double>(drifted),
         static_cast<double>(r.nav.position_sigma().x));
    CHECK(drifted > 0.5f);
    CHECK(r.nav.position_sigma().x < 0.2f);
}

TEST(nav_filter, places_beyond_30_m_are_forgotten) {
    Rig r;
    r.nav.imu(r.t, Vec3{}, kRest, 0.0005f);
    r.run(0.1f, [&] { r.speeds(); });
    r.nav.place_new(r.t, 1, {0.1f, 0.1f, 0.1f}, 0.01f);
    CHECK(r.nav.places() == 1);
    // Off north at 5 m/s: accelerate for 1 s at 5 m/s^2 (felt by the accelerometer), then coast.
    for (int i = 1; i <= 2000; ++i) {
        r.t += 500;
        r.v.x += 5.0f * 0.0005f;
        r.p += r.v * 0.0005f;
        r.nav.imu(r.t, Vec3{}, kRest + Vec3{5.0f, 0.0f, 0.0f}, 0.0005f);
    }
    r.run(4.0f, [&] { r.speeds(); });
    CHECK(r.nav.places() == 1);                              // 22 m
    r.run(3.0f, [&] { r.speeds(); });
    CHECK(r.nav.places() == 0);                              // 37 m
}

TEST(nav_filter, more_places_than_room_drops_the_farthest) {
    Rig r;
    r.run(0.1f, [&] { r.speeds(); });
    for (uint16_t k = 0; k < NavFilter::kPlaces + 3; ++k) CHECK(r.nav.place_new(r.t, k, {0.1f, 0.1f, 0.1f}, 0.01f));
    CHECK(r.nav.places() == NavFilter::kPlaces);
    CHECK(r.nav.ok());
}

TEST(nav_filter, a_place_that_moved_is_refused_and_dropped) {
    Rig r;
    r.run(0.5f, [&] { r.speeds(); });
    r.nav.place_new(r.t, 1, {0.1f, 0.1f, 0.1f}, 0.01f);
    r.run(1.0f, [&] { r.speeds(); r.nav.place_seen(r.t, 1, {3.0f, 0.0f, 0.0f}, Quat{}, {0.1f, 0.04f, 0.04f}, 0.006f); });
    CHECK(r.nav.used(NavSource::Place) == 0);
    CHECK(r.nav.places() == 0);
    CHECK((r.nav.position() - r.p).norm() < 0.1f);
}

TEST(nav_filter, flow_does_not_teach_heading) {
    // Speed over ground in body axes says nothing about north.
    Rig r;
    r.run(0.1f, [&] { r.speeds(); });
    const float before = r.nav.attitude_sigma().z;
    r.run(60.0f, [&] { r.speeds(); });
    CHECK(r.nav.attitude_sigma().z > 0.99f * before);
}

TEST(nav_filter, gps_jump_refused_at_first_in_doubt_if_it_lasts) {
    Rig r;
    auto fix = [&](float off) { r.nav.gps(r.t, r.p + NavConfig{}.gps_arm + Vec3{off, 0.0f, 0.0f}, Vec3{}, 0.3f, 0.5f, 0.15f); };
    r.run(20.0f, [&] { r.speeds(); fix(0.0f); });
    r.run(1.5f, [&] { r.speeds(); fix(30.0f); });
    CHECK(r.nav.position().x < 0.5f);
    CHECK(r.nav.refused(NavSource::GpsPos) > 0);
    CHECK(r.nav.position_sigma().x < 2.0f);
    r.run(10.0f, [&] { r.speeds(); fix(30.0f); });
    NOTE("10 s into a 30 m offset: %.1f m, claimed %.1f m", static_cast<double>(r.nav.position().x),
         static_cast<double>(r.nav.position_sigma().x));
    CHECK(r.nav.position_sigma().x > 10.0f);                 // does not know which of the two is right
    CHECK(r.nav.position().x > 5.0f && r.nav.position().x < 25.0f);
    CHECK(r.nav.recent(NavSource::GpsPos, 1000000u));
    CHECK(r.nav.ok());
}

TEST(nav_filter, flows_that_differ_count_for_less) {
    Rig r;
    r.run(5.0f, [&] { r.speeds(); });
    const float sure = r.nav.velocity_sigma().y;
    CHECK(r.nav.flows_differ() == 0.0f);
    r.run(10.0f, [&] { r.cam(0.4f); r.down(); });
    CHECK(r.nav.flows_differ() > 0.2f);
    CHECK(r.nav.velocity_sigma().y > 3.0f * sure);
}

TEST(nav_filter, compass_noise_does_not_tip_the_attitude) {
    // Steep field, noise at right angles to it, both ways in turn: must average out.
    Rig r;
    float side = 0.006f;
    r.run(100.0f, [&] { r.speeds(); r.nav.compass(r.t, kMag + Vec3{0.0f, side = -side, 0.0f}); });
    NOTE("attitude off by %.2f deg after 100 s", static_cast<double>(r.nav.attitude().angle_to(Quat{}) * kRadToDeg));
    CHECK(r.nav.attitude().angle_to(Quat{}) < 0.3f * kDegToRad);
}

TEST(nav_filter, level_says_travel_slow_stop) {
    Rig r;
    r.run(1.0f, [&] { r.speeds(); });
    CHECK(r.nav.level() == NavLevel::Travel);
    r.run(1.0f, [&] { r.down(); });
    CHECK(r.nav.level() == NavLevel::Slow);
    r.run(1.0f, [&] {});
    CHECK(r.nav.level() == NavLevel::Stop);
    r.run(0.5f, [&] { r.nav.gps(r.t, r.p + NavConfig{}.gps_arm, Vec3{}, 0.3f, 0.5f, 0.15f); });
    CHECK(r.nav.level() == NavLevel::Travel);
}

TEST(nav_filter, a_roof_below_changes_the_ground_not_the_height) {
    Rig r;
    const float arm = NavConfig{}.flow_arm.z;
    r.run(5.0f, [&] { r.speeds(); r.nav.baro(r.t, 5.0f); r.nav.range(r.t, 5.0f - arm, 0.05f); });
    r.run(3.0f, [&] { r.cam(); r.nav.baro(r.t, 5.0f); r.nav.range(r.t, 2.0f - arm, 0.05f); });
    CHECK_NEAR(r.nav.position().z, -5.0f, 0.2f);
    CHECK_NEAR(r.nav.height_above_ground(), 2.0f, 0.2f);
}

TEST(nav_filter, bad_numbers_and_bad_times_are_refused) {
    Rig r;
    r.run(1.0f, [&] { r.speeds(); });
    const float nan = std::nanf("");
    const Vec3 bad{nan, 0.0f, 0.0f};
    CHECK(!r.nav.imu(r.t, bad, kRest, 0.0005f));
    CHECK(!r.nav.gps(r.t, bad, Vec3{}, 1.0f, 1.0f, 1.0f));
    CHECK(!r.nav.baro(r.t, nan));
    CHECK(!r.nav.compass(r.t, bad));
    CHECK(!r.nav.flow(r.t, nan, 0.0f, 0.1f));
    CHECK(!r.nav.range(r.t, nan, 0.1f));
    CHECK(!r.nav.camera_flow(r.t, bad, {0.1f, 0.1f, 0.1f}));
    CHECK(!r.nav.camera_flow(r.t - 400000u, r.v, {0.1f, 0.1f, 0.1f}));   // older than the buffer
    CHECK(!r.nav.camera_flow(r.t + 50000u, r.v, {0.1f, 0.1f, 0.1f}));    // from the future
    CHECK(!r.nav.place_seen(r.t, 99, Vec3{}, Quat{}, {0.1f, 0.1f, 0.1f}, 0.1f));
    r.run(1.0f, [&] { r.speeds(); });
    CHECK(r.nav.ok());
    CHECK((r.nav.position() - r.p).norm() < 0.05f);
    CHECK(r.nav.level() == NavLevel::Travel);
}
