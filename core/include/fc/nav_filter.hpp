// Position filter (stage D9): one estimate of attitude, velocity and position, with an honest
// uncertainty. Error-state Kalman filter; design in docs/NAV_FILTER.md.
//
// The IMU carries the estimate; every other sensor only corrects it, weighted by its uncertainty:
//   GPS (position, velocity), baro (height), compass (heading), downward flow + distance,
//   camera flow (velocity), remembered places (position and attitude against a place seen before).
//
// Errors that stay the same from one reading to the next (GPS wander, baro drift, compass offset,
// flow scale) are states of their own, so many readings do not make the filter surer than it may be.
// Each remembered place is a state too (where it was seen from, with its own error): looks at it
// average out the noise of looking, but never make the drone surer than the place itself.
//
// It only observes: nothing in FlightController depends on it. No heap, float only.
// World NED (origin = launch), body FRD. Attitude error is a small rotation in the world frame.
#pragma once

#include <cstdint>

#include "fc/math.hpp"

namespace fc {

struct NavConfig {
    // IMU, as random walk per sqrt(s), with room for vibration.
    float gyro_noise = 0.0015f;       // rad/s/sqrt(Hz)
    float accel_noise = 0.03f;        // m/s^2/sqrt(Hz)
    float gyro_bias_walk = 2e-5f;     // rad/s per sqrt(s)
    float accel_bias_walk = 5e-4f;    // m/s^2 per sqrt(s)
    // At start (1 sigma).
    float tilt0 = 0.005f;             // rad, besides what the accelerometer bias does
    float gyro_bias0 = 0.012f;        // rad/s
    float accel_bias0 = 0.10f;        // m/s^2
    // Slow sensor errors: size (1 sigma) and how long they last (s).
    float gps_wander_h = 0.8f, gps_wander_v = 1.3f, gps_wander_s = 200.0f;
    float baro_drift = 0.6f, baro_drift_s = 100.0f;
    float compass_offset = 0.06f;     // rad
    float flow_scale = 0.04f;         // downward sensor
    float cam_scale = 0.02f;          // camera flow
    float scale_walk = 5e-4f;         // per sqrt(s), both
    float ground_walk = 0.08f;        // m of ground height per sqrt(m flown)
    // Noise the filter sets itself.
    float baro_noise = 0.10f;         // m
    float baro_speed = 0.02f;         // m per (m/s)^2 of speed: wind on the port
    float compass_noise = 0.04f;      // rad
    // Where the sensors sit, from the IMU (m, body).
    Vec3 gps_arm{-0.05f, 0.0f, -0.08f};
    Vec3 flow_arm{0.117f, 0.0f, 0.03f};
    Vec3 cam_arm{0.12f, 0.0f, -0.03f};
    // The two flows check each other: a lasting difference beyond this makes both count for less.
    float differ = 0.05f, differ_share = 0.04f;   // m/s, and share of the speed
    float differ_s = 2.0f;            // averaged over this long
    float forget_m = 30.0f;           // places farther away than this are dropped
};

enum class NavSource : uint8_t { GpsPos, GpsVel, Baro, Compass, Flow, Range, CamFlow, Place, Still, Count };

// What the position is good for. Speed sources: GPS velocity, camera flow, downward flow.
enum class NavLevel : uint8_t {
    Travel,   // a position source, or two speed sources
    Slow,     // one speed source left: go slowly
    Stop,     // none: stop, level off, then land or hand back
};

class NavFilter {
public:
    static constexpr int kPlaces = 8;
    static constexpr int kCore = 23;
    static constexpr int kStates = kCore + 6 * kPlaces;

    // At rest. mag: body field, any unit. pos_sigma: small if the world starts here, metres if from a GPS fix.
    void start(const NavConfig& cfg, uint32_t t_us, const Vec3& accel, const Vec3& mag, float declination,
               const Vec3& pos, float pos_sigma);

    // Every IMU sample. Returns true when the estimate moved on (every 4 ms).
    bool imu(uint32_t t_us, const Vec3& gyro, const Vec3& accel, float dt);

    // Readings, with the time they were taken (up to 0.25 s ago). Sigmas are 1 sigma. True = used.
    bool still(uint32_t t_us);                                                  // standing on the ground
    bool gps(uint32_t t_us, const Vec3& pos, const Vec3& vel, float sigma_h, float sigma_v, float sigma_vel);
    bool baro(uint32_t t_us, float height);                                     // m above the start
    bool compass(uint32_t t_us, const Vec3& mag);
    // Apparent motion of the ground straight below, rad/s: x = -vx/d - wy, y = -vy/d + wx (body rates included).
    bool flow(uint32_t t_us, float rate_x, float rate_y, float sigma);
    bool range(uint32_t t_us, float distance, float sigma);
    // Velocity of the cameras in body axes; sigma per body axis (depth is worse than sideways).
    bool camera_flow(uint32_t t_us, const Vec3& vel, const Vec3& sigma);
    // Remember where the drone is now as place `id`; place_sigma (body axes) is how well its objects were measured.
    bool place_new(uint32_t t_us, uint16_t id, const Vec3& place_sigma, float place_sigma_rot);
    // Seen again: camera position from the place in the place's body axes, attitude against it (now -> place).
    // sigma in the body axes of now.
    bool place_seen(uint32_t t_us, uint16_t id, const Vec3& shift, const Quat& turn, const Vec3& sigma, float sigma_rot);

    const Vec3& position() const { return p_; }
    const Vec3& velocity() const { return v_; }
    const Quat& attitude() const { return q_; }
    Vec3 position_sigma() const { return sigma(kPos); }
    Vec3 velocity_sigma() const { return sigma(kVel); }
    Vec3 attitude_sigma() const { return sigma(kAtt); }     // world axes: z is heading
    float cov(int i, int j) const { return P_[i][j]; }
    float height_above_ground() const { return ground_ - p_.z; }
    NavLevel level() const;
    bool ok() const { return ok_; }                         // false: numbers went bad, do not use
    bool recent(NavSource s, uint32_t within_us) const;
    uint32_t used(NavSource s) const { return used_[idx(s)]; }
    uint32_t refused(NavSource s) const { return refused_[idx(s)]; }
    int places() const;
    // How far the two flows differ, beyond what is normal (m/s). 0 with only one of them.
    float flows_differ() const { return differ_; }

    // Indices of the error states.
    enum : int { kAtt = 0, kVel = 3, kPos = 6, kBg = 9, kBa = 12, kGpsErr = 15, kBaroErr = 18, kCompErr = 19,
                 kGround = 20, kFlowScale = 21, kCamScale = 22 };

private:
    struct Row {                       // one line of the measurement matrix, only what is not zero
        int n = 0;
        int idx[24];
        float val[24];
        void add(int i, float v) { idx[n] = i; val[n++] = v; }
        void add3(int i, const Vec3& v) { add(i, v.x); add(i + 1, v.y); add(i + 2, v.z); }
    };
    struct Past { uint32_t t_us = 0; Quat q; Vec3 p, v, w; };
    struct Place { bool in_use = false; uint16_t id = 0; uint8_t refusals = 0; Quat q; Vec3 p; };

    static int idx(NavSource s) { return static_cast<int>(s); }
    Vec3 sigma(int i) const;
    void catch_up();                                        // covariance to now
    bool past(uint32_t t_us, Past& out) const;
    // m readings: miss = measured - expected, noise R (m x m). Refused if beyond the gate, unless insist.
    bool correct(NavSource s, const Row* H, int m, const float* miss, const float* R, bool insist = false);
    void drop_place(int k);
    int find_place(uint16_t id) const;
    bool accept(NavSource s, bool good);
    float cross_check(NavSource s, float miss_x, float miss_y, float speed);  // extra variance, (m/s)^2

    static constexpr int kPast = 64;
    static constexpr int kDivide = 8;                       // IMU samples per step of the estimate
    static constexpr int kCovDivide = 5;                    // steps per covariance step

    NavConfig cfg_;
    uint32_t now_ = 0;
    Quat q_;
    Vec3 p_, v_, bg_, ba_, gps_err_, w_;
    float baro_err_ = 0, comp_err_ = 0, ground_ = 0, flow_scale_ = 0, cam_scale_ = 0, declination_ = 0;
    Vec3 dang_, dvel_;                                      // sums since the last step
    float dt_sum_ = 0;
    int n_imu_ = 0, n_step_ = 0;
    Vec3 cov_dv_;                                           // world velocity change from specific force since catch_up
    float cov_dt_ = 0;
    Past past_[kPast];
    int past_head_ = 0, past_n_ = 0;
    Place place_[kPlaces];
    uint32_t last_[static_cast<int>(NavSource::Count)] = {};
    uint32_t used_[static_cast<int>(NavSource::Count)] = {};
    uint32_t refused_[static_cast<int>(NavSource::Count)] = {};
    uint32_t gps_refused_since_ = 0;
    bool gps_refusing_ = false;
    Vec3 flow_miss_[2];                                     // camera, downward: slow average of reading - estimate
    uint32_t flow_t_[2] = {};
    int flow_n_[2] = {};
    float differ_ = 0;
    int range_refusals_ = 0;                                // on end
    bool ok_ = false;
    float P_[kStates][kStates] = {};
};

}  // namespace fc
