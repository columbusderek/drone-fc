// nav_sim: flies the quad model past simulated sensors and checks the position filter
// (core/nav_filter) against the truth: is the real error what the filter claims?
//
//   nav_sim [flight|all] [--runs N] [--csv FILE]     flights: see kFlights; --csv writes run 0
//
// The pilot flies on truth. The filter only watches, as it does in the firmware. Sensor errors here
// are drawn anew for every run; sizes are estimates unless noted (docs/NAV_FILTER.md).
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <deque>
#include <random>
#include <string>
#include <thread>
#include <vector>

#include "fc/flight_controller.hpp"
#include "fc/nav_filter.hpp"
#include "quad_model.hpp"
#include "sitl_board.hpp"

using fc::kDegToRad;
using fc::NavFilter;
using fc::NavLevel;
using fc::NavSource;
using fc::Quat;
using fc::Vec3;

namespace {

constexpr float kNever = 1e9f;

struct Flight {
    const char* name;
    const char* what;
    bool places;                 // scenery worth remembering
    float gps_until;             // s; 0 = none from the start
    float camera_until, flow_until;
    float vision_wrong_from;     // places lie by metres and camera flow drifts, both sure of themselves
    float duration = 100.0f;
    bool straight = false;       // out and away: the oval closes on itself, which hides drift
};

const Flight kFlights[] = {
    {"rich", "rich scenery, all sensors", true, kNever, kNever, kNever, kNever},
    {"grass", "uniform grassland: no places, GPS good", false, kNever, kNever, kNever, kNever},
    {"grass_gps_lost", "uniform grassland, GPS lost at 40 s", false, 40.0f, kNever, kNever, kNever},
    {"grass_no_gps", "uniform grassland, no GPS at all: both flows", false, 0.0f, kNever, kNever, kNever},
    {"grass_flow_fails", "as before; camera flow ends at 50 s, downward flow at 75 s", false, 0.0f, 50.0f, 75.0f, kNever, 85.0f},
    {"straight_no_gps", "uniform grassland, no GPS, 270 m straight out", false, 0.0f, kNever, kNever, kNever, 100.0f, true},
    {"straight_gps_lost", "uniform grassland, straight out, GPS lost at 40 s (90 m out)", false, 40.0f, kNever, kNever, kNever, 100.0f, true},
    {"rich_no_gps", "rich scenery, no GPS at all", true, 0.0f, kNever, kNever, kNever},
    {"vision_wrong", "rich scenery, GPS good, vision wrong but sure of itself from 50 s", true, kNever, kNever, kNever, 50.0f},
};

float ground_z(float x, float y) { return 0.3f * std::sin(x / 15.0f) + 0.2f * std::sin(y / 11.0f); }  // NED

struct Row {
    float t;
    Vec3 p, v, pe, ve, sp, sv;   // truth, estimate, claimed sigma
    float yaw_err, yaw_sigma, tilt_err;
    float chi2_h;                // horizontal position error against the claimed covariance, 2 numbers
    NavLevel level;
};

struct Run {
    std::vector<Row> rows;
    uint32_t used[9] = {}, refused[9] = {};
    bool ok = true;
};

Run fly(const Flight& f, unsigned seed) {
    std::mt19937 rng(seed * 7919u + 17u);
    std::normal_distribution<float> n01(0.0f, 1.0f);
    std::uniform_real_distribution<float> u01(0.0f, 1.0f);
    auto n = [&](float s) { return s * n01(rng); };
    auto n3 = [&](const Vec3& s) { return Vec3{n(s.x), n(s.y), n(s.z)}; };

    sim::QuadParams qp;
    qp.gyro_bias = n3({0.008f, 0.008f, 0.008f});
    qp.accel_bias = n3({0.07f, 0.07f, 0.07f});
    sim::QuadModel model(qp, seed + 1000u);
    sim::SitlBoard board(model);
    fc::FlightController fcc;
    fcc.init(fc::FcConfig{}, nullptr);
    const float idle = fcc.config().motor_idle;
    const float hover = (model.hover_command() - idle) / (1.0f - idle);
    const float dt = 1.0f / sim::SitlBoard::kLoopHz;

    const fc::NavConfig cfg;
    NavFilter nav;
    bool started = false;

    // Errors that last the whole run or wander slowly.
    Vec3 gps_wander = n3({0.7f, 0.7f, 1.2f});
    float baro_drift = 0.0f;
    const float comp_off = n(0.05f), flow_scale = n(0.03f), decl = 0.18f;
    float cam_scale = n(0.015f);
    const Vec3 field{std::cos(decl) * 0.2f, std::sin(decl) * 0.2f, 0.45f};   // steep, as in mid-latitudes
    Vec3 accel_sum;
    int accel_n = 0;

    // Readings on their way to the filter.
    struct Late { uint32_t due; int kind; uint32_t t; uint16_t id; Vec3 a, b; Quat q; };
    std::deque<Late> late;
    enum { kGps, kCam, kNewPlace, kSeen };

    struct Spot { uint16_t id; Vec3 p; Quat q; Vec3 err, err_rot; Vec3 lie; };   // what the Jetson remembers
    std::vector<Spot> spots;
    uint16_t next_id = 1;
    const Vec3 place_sig{0.12f, 0.04f, 0.04f}, seen_sig{0.10f, 0.04f, 0.04f};
    const float place_rot = 0.004f, seen_rot = 0.006f;

    Run out;
    fc::FcInputs in;
    fc::FcOutputs fo;
    float thr_i = 0.0f;
    const int steps = static_cast<int>(f.duration / dt);
    for (int i = 0; i < steps; ++i) {
        const float t = static_cast<float>(i) * dt;
        const auto& s = model.state();
        const fc::Euler e = s.att.to_euler();

        // Path: up to 6 m, then an oval, 24 x 14 m, nose along the path, 3 m/s; a new lap every ~20 s.
        Vec3 want, want_v;
        want.z = -std::min(6.0f, std::max(0.0f, t - 2.0f));
        float want_yaw = 0.0f;
        const float a0 = 0.25f * std::max(0.0f, t - 10.0f);
        want = Vec3{12.0f * std::sin(a0), 7.0f * (1.0f - std::cos(a0)), want.z};
        if (t > 10.0f) {
            want_v = Vec3{12.0f * std::cos(a0), 7.0f * std::sin(a0), 0.0f} * 0.25f;
            want_yaw = std::atan2(want_v.y, want_v.x);
        }
        if (f.straight) {
            const float go = std::max(0.0f, t - 10.0f);
            want = Vec3{3.0f * go, 0.0f, want.z};
            want_v = Vec3{t > 10.0f ? 3.0f : 0.0f, 0.0f, 0.0f};
            want_yaw = 0.0f;
        }
        const Vec3 ep = want - s.pos, ev = want_v - s.vel;
        const float an = 0.8f * ep.x + 1.8f * ev.x, ae = 0.8f * ep.y + 1.8f * ev.y;
        const float cy = std::cos(e.yaw), sy = std::sin(e.yaw);
        const float lim = 0.35f, full = 35.0f * kDegToRad;
        board.sticks.arm = t >= 1.5f;
        board.sticks.angle_mode = true;
        const bool up = t > 2.0f;
        const float err_z = -ep.z;
        if (up) thr_i = fc::clampf(thr_i + err_z * dt * 0.05f, -0.1f, 0.1f);
        board.sticks.throttle = up ? fc::clampf(hover / std::max(0.5f, std::cos(e.roll) * std::cos(e.pitch)) +
                                                    0.10f * err_z + 0.08f * s.vel.z + thr_i, 0.06f, 0.9f) : 0.0f;
        const bool lifted = -s.pos.z > 0.5f;
        board.sticks.pitch = lifted ? fc::clampf(std::atan((cy * an + sy * ae) / fc::kGravity), -lim, lim) / full : 0.0f;
        board.sticks.roll = lifted ? fc::clampf(std::atan((-sy * an + cy * ae) / fc::kGravity), -lim, lim) / full : 0.0f;
        float dyaw = want_yaw - e.yaw;
        while (dyaw > fc::kPi) dyaw -= 2.0f * fc::kPi;
        while (dyaw < -fc::kPi) dyaw += 2.0f * fc::kPi;
        board.sticks.yaw = lifted ? fc::clampf(1.5f * dyaw, -1.0f, 1.0f) / (250.0f * kDegToRad) : 0.0f;
        model.wind = Vec3{2.0f + std::sin(0.4f * t), 1.0f * std::sin(0.23f * t), 0.0f};

        board.advance();
        hal::ImuSample imu;
        board.read(imu);
        const uint32_t now = board.now_us();
        in.t_us = now;
        in.gyro = imu.gyro;
        in.accel = imu.accel;
        in.imu_seq = imu.seq;
        board.latest(in.rc);
        in.rpm_valid = board.rpm_hz(in.motor_hz);
        in.battery_v = board.battery_v();
        fcc.step(in, fo);
        if (fo.armed) board.write(fo.motor);
        else board.stop();

        // ------------------------------------------------------------ sensors
        const Vec3 mag = s.att.rotate_inv(Quat::from_axis_angle({0, 0, 1}, comp_off).rotate(field)) +
                         (i % 80 == 0 ? n3({0.005f, 0.005f, 0.005f}) : Vec3{});
        const float wander = dt * 100.0f;
        if (i % 100 == 0) {
            const float kg = std::exp(-wander * 0.5f / 200.0f);
            const float q = std::sqrt(1.0f - kg * kg);
            gps_wander = gps_wander * kg + n3({0.7f * q, 0.7f * q, 1.2f * q});
            const float kb = std::exp(-wander * 0.5f / 100.0f);
            baro_drift = baro_drift * kb + n(0.5f * std::sqrt(1.0f - kb * kb));
            cam_scale += n(3e-4f * std::sqrt(0.05f));
        }
        if (!started) {
            accel_sum += imu.accel;
            if (++accel_n < 2000) continue;
            const bool fix = f.gps_until > 0.0f;
            nav.start(cfg, now, accel_sum / static_cast<float>(accel_n), mag, decl,
                      fix ? gps_wander + n3({0.3f, 0.3f, 0.5f}) : Vec3{}, fix ? 5.0f : 0.02f);
            started = true;
            continue;
        }
        const bool stepped = nav.imu(now, imu.gyro, imu.accel, dt);
        if (t < 1.9f) {
            if (i % 40 == 0) nav.still(now);
        }
        const Vec3 cam_at = s.pos + s.att.rotate(cfg.cam_arm);

        if (i % 400 == 0 && t < f.gps_until) {
            const Vec3 at = s.pos + s.att.rotate(cfg.gps_arm) + gps_wander + n3({0.25f, 0.25f, 0.4f});
            late.push_back({now + 120000u, kGps, now, 0, at, s.vel + s.att.rotate(s.omega.cross(cfg.gps_arm)) + n3({0.08f, 0.08f, 0.12f}), {}});
        }
        if (i % 80 == 0) {
            nav.compass(now, mag);
            nav.baro(now, -s.pos.z + baro_drift + 0.01f * s.vel.dot(s.vel) + n(0.06f));
        }
        if (i % 40 == 20 && t < f.flow_until && lifted) {
            const Vec3 down = s.att.rotate({0, 0, 1});
            const Vec3 at = s.pos + s.att.rotate(cfg.flow_arm);
            const float d = (ground_z(at.x, at.y) - at.z) / down.z;
            const Vec3 vs = s.att.rotate_inv(s.vel) + s.omega.cross(cfg.flow_arm);
            if (d < 8.0f) nav.range(now, d * (1.0f + n(0.01f)) + n(0.02f), 0.02f + 0.015f * d);
            nav.flow(now, -(1.0f + flow_scale) * vs.x / d - s.omega.y + n(0.05f),
                     -(1.0f + flow_scale) * vs.y / d + s.omega.x + n(0.05f), 0.06f);
        }
        const bool wrong = t > f.vision_wrong_from;
        if (i % 100 == 0 && t < f.camera_until && lifted) {
            // Forward (from depth) worse than sideways; grass twice as bad.
            const float k = f.places ? 1.0f : 2.0f;
            const Vec3 sig = Vec3{0.08f, 0.03f, 0.03f} * k;
            Vec3 v = (s.att.rotate_inv(s.vel) + s.omega.cross(cfg.cam_arm)) * (1.0f + cam_scale) + n3(sig);
            if (wrong) v.y += std::min(0.6f, 0.03f * (t - f.vision_wrong_from));
            const uint32_t jitter = static_cast<uint32_t>(3000.0f * u01(rng));
            late.push_back({now + 30000u, kCam, now - jitter, 0, v, sig * 1.2f, {}});
        }
        if (f.places && i % 500 == 250 && t < f.camera_until && lifted) {
            // The Jetson's memory: looks at the nearest known place it can recognise from here (10 m, 40 deg), else keeps this one.
            const Spot* best = nullptr;
            float bd = 6.0f;
            for (const Spot& sp : spots) {
                const float d = (sp.p - s.pos).norm();
                if (d < bd && sp.q.angle_to(s.att) < 40.0f * kDegToRad) { bd = d; best = &sp; }
            }
            if (!best) {
                Spot sp{next_id++, s.pos, s.att, n3(place_sig), n3({place_rot, place_rot, place_rot}), {}};
                sp.lie = Vec3{n(3.0f), n(3.0f), n(1.0f)};
                spots.push_back(sp);
                late.push_back({now + 60000u, kNewPlace, now, sp.id, {}, {}, {}});
            } else {
                const Vec3 cam0 = best->p + best->q.rotate(cfg.cam_arm);
                const Quat rel = best->q.conj() * s.att;
                Vec3 shift = best->q.rotate_inv(cam_at - cam0) - best->err + rel.rotate(n3(seen_sig));
                if (wrong) shift += best->lie;
                if (u01(rng) < 0.01f) shift += n3({3.0f, 3.0f, 3.0f});               // now and then a false match
                const Quat turn = Quat::from_rotation_vector(n3({seen_rot, seen_rot, seen_rot}) - best->err_rot) * rel;
                late.push_back({now + 60000u, kSeen, now, best->id, shift, seen_sig, turn});
            }
        }
        for (size_t k = 0; k < late.size();) {
            if (static_cast<int32_t>(now - late[k].due) < 0) { ++k; continue; }
            const Late m = late[k];
            late.erase(late.begin() + static_cast<long>(k));
            if (m.kind == kGps) nav.gps(m.t, m.a, m.b, 0.3f, 0.5f, 0.15f);
            else if (m.kind == kCam) nav.camera_flow(m.t, m.a, m.b);
            else if (m.kind == kNewPlace) nav.place_new(m.t, m.id, place_sig, place_rot);
            else nav.place_seen(m.t, m.id, m.a, m.q, m.b, seen_rot);
        }

        if (i % 400 == 399 && stepped) {
            Row r;
            r.t = t;
            r.p = s.pos;
            r.v = s.vel;
            r.pe = nav.position();
            r.ve = nav.velocity();
            r.sp = nav.position_sigma();
            r.sv = nav.velocity_sigma();
            const fc::Euler ee = nav.attitude().to_euler();
            const float d = ee.yaw - s.att.to_euler().yaw;
            r.yaw_err = std::atan2(std::sin(d), std::cos(d));
            r.yaw_sigma = nav.attitude_sigma().z;
            const Vec3 up_e = nav.attitude().rotate_inv({0, 0, 1}), up_t = s.att.rotate_inv({0, 0, 1});
            r.tilt_err = std::acos(fc::clampf(up_e.dot(up_t), -1.0f, 1.0f));
            const Vec3 d3 = r.pe - r.p;
            const float a = nav.cov(6, 6), b = nav.cov(6, 7), c = nav.cov(7, 7);
            r.chi2_h = (c * d3.x * d3.x - 2 * b * d3.x * d3.y + a * d3.y * d3.y) / (a * c - b * b);
            r.level = nav.level();
            out.rows.push_back(r);
        }
    }
    for (int k = 0; k < static_cast<int>(NavSource::Count); ++k) {
        out.used[k] = nav.used(static_cast<NavSource>(k));
        out.refused[k] = nav.refused(static_cast<NavSource>(k));
    }
    out.ok = nav.ok();
    return out;
}

struct Stats {
    double pos_rms, pos_claim, inside, h_nees, z_nees, v_nees, vel_rms, yaw_nees, yaw_deg, tilt_deg;
};

Stats stats(const std::vector<Run>& runs, float t0, float t1) {
    Stats s{};
    double k = 0, in = 0;
    for (const Run& r : runs)
        for (const Row& q : r.rows) {
            if (q.t < t0 || q.t > t1) continue;
            const Vec3 d = q.pe - q.p, v = q.ve - q.v;
            ++k;
            s.pos_rms += d.x * d.x + d.y * d.y;
            s.pos_claim += q.sp.x * q.sp.x + q.sp.y * q.sp.y;
            in += q.chi2_h < 5.99f;
            s.h_nees += 0.5 * q.chi2_h;
            s.z_nees += fc::sq(d.z / q.sp.z);
            s.v_nees += (fc::sq(v.x / q.sv.x) + fc::sq(v.y / q.sv.y) + fc::sq(v.z / q.sv.z)) / 3.0;
            s.vel_rms += v.x * v.x + v.y * v.y;
            s.yaw_nees += fc::sq(q.yaw_err / q.yaw_sigma);
            s.yaw_deg += fc::sq(q.yaw_err * fc::kRadToDeg);
            s.tilt_deg += fc::sq(q.tilt_err * fc::kRadToDeg);
        }
    for (double* x : {&s.pos_rms, &s.pos_claim, &s.vel_rms, &s.yaw_deg, &s.tilt_deg}) *x = std::sqrt(*x / k);
    for (double* x : {&s.h_nees, &s.z_nees, &s.v_nees, &s.yaw_nees}) *x /= k;
    s.inside = 100.0 * in / k;
    return s;
}

}  // namespace

int main(int argc, char** argv) {
    std::string which = "all", csv;
    int runs = 30;
    for (int i = 1; i < argc; ++i) {
        if (!std::strcmp(argv[i], "--runs") && i + 1 < argc) runs = std::max(1, std::atoi(argv[++i]));
        else if (!std::strcmp(argv[i], "--csv") && i + 1 < argc) csv = argv[++i];
        else which = argv[i];
    }
    const unsigned workers = std::max(1u, std::min(6u, std::thread::hardware_concurrency() / 2));
    int failed = 0, ran = 0;
    for (const Flight& f : kFlights) {
        if (which != "all" && which != f.name) continue;
        ++ran;
        std::vector<Run> all(static_cast<size_t>(runs));
        std::vector<std::thread> pool;
        for (unsigned w = 0; w < workers; ++w)
            pool.emplace_back([&, w] {
                for (size_t k = w; k < all.size(); k += workers) all[k] = fly(f, static_cast<unsigned>(k));
            });
        for (auto& th : pool) th.join();

        std::printf("== %s: %s (%d runs)\n", f.name, f.what, runs);
        std::printf("   %-9s %10s %10s %8s | error^2/claim^2: %5s %6s %6s %6s | %6s %6s %6s\n", "from-to s", "error m", "claimed m",
                    "in 95 %", "horiz", "height", "speed", "head", "v m/s", "head d", "tilt d");
        bool pass = true;
        for (float t0 = 10.0f; t0 < f.duration - 1.0f; t0 += 15.0f) {
            const float t1 = std::min(t0 + 15.0f, f.duration);
            const Stats s = stats(all, t0, t1);
            std::printf("   %3.0f-%-5.0f %10.2f %10.2f %8.1f | %22.2f %6.2f %6.2f %6.2f | %6.2f %6.2f %6.2f\n", t0, t1, s.pos_rms,
                        s.pos_claim, s.inside, s.h_nees, s.z_nees, s.v_nees, s.yaw_nees, s.vel_rms, s.yaw_deg, s.tilt_deg);
        }
        const Stats s = stats(all, 10.0f, f.duration);
        std::printf("   whole     %10.2f %10.2f %8.1f | %22.2f %6.2f %6.2f %6.2f | %6.2f %6.2f %6.2f\n", s.pos_rms, s.pos_claim,
                    s.inside, s.h_nees, s.z_nees, s.v_nees, s.yaw_nees, s.vel_rms, s.yaw_deg, s.tilt_deg);
        auto expect = [&](bool ok, const char* what) {
            if (!ok) { pass = false; std::printf("   FAIL: %s\n", what); }
        };
        uint32_t used[9] = {}, refused[9] = {};
        for (const Run& r : all) {
            expect(r.ok, "numbers stayed sound");
            for (int k = 0; k < 9; ++k) { used[k] += r.used[k]; refused[k] += r.refused[k]; }
        }
        std::printf("   refused %%: gps %.2f/%.2f baro %.2f compass %.2f flow %.2f range %.2f camera %.2f places %.2f\n",
                    100.0 * refused[0] / std::max(1u, used[0] + refused[0]), 100.0 * refused[1] / std::max(1u, used[1] + refused[1]),
                    100.0 * refused[2] / std::max(1u, used[2] + refused[2]), 100.0 * refused[3] / std::max(1u, used[3] + refused[3]),
                    100.0 * refused[4] / std::max(1u, used[4] + refused[4]), 100.0 * refused[5] / std::max(1u, used[5] + refused[5]),
                    100.0 * refused[6] / std::max(1u, used[6] + refused[6]), 100.0 * refused[7] / std::max(1u, used[7] + refused[7]));
        // Honest: the 95 % region holds the truth at least 90 % of the time, and the claim is not far too wide either.
        expect(s.inside >= 90.0, "the claimed 95 % region holds the truth at least 90 % of the time");
        if (f.vision_wrong_from < f.duration) {
            // A fault smaller than the normal difference between the flows cannot be told from a good reading, so speed
            // and heading are off by more than claimed for a while. They must stay small, and position honest.
            for (float t0 = f.vision_wrong_from; t0 < f.duration - 1.0f; t0 += 10.0f) {
                const Stats w = stats(all, t0, t0 + 10.0f);
                expect(w.vel_rms < 0.15 && w.yaw_deg < 2.0, "speed within 0.15 m/s and heading within 2 deg");
            }
            expect(s.h_nees < 1.5 && s.z_nees < 1.5, "position errors no larger than claimed (ratio < 1.5)");
        } else {
            expect(s.h_nees < 1.5 && s.z_nees < 1.5 && s.v_nees < 1.5 && s.yaw_nees < 1.5, "errors no larger than claimed (ratio < 1.5)");
        }
        expect(s.h_nees > 0.4, "claimed uncertainty not needlessly wide");
        auto level_at = [&](float t, NavLevel want) {
            for (const Run& r : all)
                for (const Row& q : r.rows)
                    if (q.t > t && q.t < t + 1.0f && q.level != want) return false;
            return true;
        };
        if (!std::strcmp(f.name, "grass_flow_fails")) {
            expect(level_at(45.0f, NavLevel::Travel), "two flows: travel");
            expect(level_at(52.0f, NavLevel::Slow), "one flow: slow");
            expect(level_at(77.0f, NavLevel::Stop), "no flow: stop");
        } else {
            expect(level_at(f.duration - 2.0f, NavLevel::Travel), "fit to travel at the end");
        }
        std::printf("   [%s]\n", pass ? "PASS" : "FAIL");
        failed += !pass;
        if (!csv.empty()) {
            if (std::FILE* o = std::fopen(csv.c_str(), "w")) {
                std::fprintf(o, "t,x,y,z,xe,ye,ze,sx,sy,sz,vx,vy,vz,vxe,vye,vze\n");
                for (const Row& q : all[0].rows)
                    std::fprintf(o, "%.2f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f\n", q.t, q.p.x, q.p.y,
                                 q.p.z, q.pe.x, q.pe.y, q.pe.z, q.sp.x, q.sp.y, q.sp.z, q.v.x, q.v.y, q.v.z, q.ve.x, q.ve.y, q.ve.z);
                std::fclose(o);
            }
        }
    }
    if (ran == 0) {
        std::printf("unknown flight '%s'\n", which.c_str());
        return 2;
    }
    std::printf("%d flight(s), %d failed\n", ran, failed);
    return failed;
}
