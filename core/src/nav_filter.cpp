#include "fc/nav_filter.hpp"

#include <cmath>

namespace fc {
namespace {

constexpr float kMinVar = 1e-10f;
constexpr float kGate[7] = {0.0f, 10.8f, 13.8f, 16.3f, 18.5f, 20.5f, 22.5f};  // chi-square, 99.9 %

Vec3 axis(int i) { return Vec3{i == 0 ? 1.0f : 0.0f, i == 1 ? 1.0f : 0.0f, i == 2 ? 1.0f : 0.0f}; }

float wrap(float a) {
    while (a > kPi) a -= 2.0f * kPi;
    while (a < -kPi) a += 2.0f * kPi;
    return a;
}

Vec3 to_rotation_vector(const Quat& q0) {
    const Quat q = q0.w < 0.0f ? Quat{-q0.w, -q0.x, -q0.y, -q0.z} : q0;
    const Vec3 u{q.x, q.y, q.z};
    const float s = u.norm();
    return s < 1e-6f ? u * 2.0f : u * (2.0f * std::atan2(s, q.w) / s);
}

}  // namespace

Vec3 NavFilter::sigma(int i) const {
    return {std::sqrt(P_[i][i]), std::sqrt(P_[i + 1][i + 1]), std::sqrt(P_[i + 2][i + 2])};
}

void NavFilter::start(const NavConfig& cfg, uint32_t t_us, const Vec3& accel, const Vec3& mag, float declination,
                      const Vec3& pos, float pos_sigma) {
    cfg_ = cfg;
    now_ = t_us;
    declination_ = declination;
    const Vec3 up = accel.normalized();
    Euler e;
    e.roll = std::atan2(-up.y, -up.z);
    e.pitch = std::atan2(up.x, std::sqrt(up.y * up.y + up.z * up.z));
    const Vec3 level = Quat::from_euler(e).rotate(mag);
    e.yaw = wrap(declination - std::atan2(level.y, level.x));
    q_ = Quat::from_euler(e);
    p_ = pos;
    v_ = bg_ = ba_ = gps_err_ = w_ = dang_ = dvel_ = cov_dv_ = Vec3{};
    baro_err_ = comp_err_ = flow_scale_ = cam_scale_ = dt_sum_ = cov_dt_ = 0.0f;
    ground_ = pos.z;
    n_imu_ = n_step_ = past_head_ = past_n_ = 0;
    gps_refusing_ = false;
    range_refusals_ = 0;
    differ_ = 0.0f;
    flow_n_[0] = flow_n_[1] = 0;
    for (Place& k : place_) k = Place{};
    for (int i = 0; i < static_cast<int>(NavSource::Count); ++i) last_[i] = used_[i] = refused_[i] = 0;
    for (auto& row : P_)
        for (float& x : row) x = 0.0f;
    auto set = [this](int i, int n, float s) { for (int k = i; k < i + n; ++k) P_[k][k] = s * s; };
    set(kVel, 3, 0.05f);
    set(kPos, 3, pos_sigma);
    set(kBg, 3, cfg.gyro_bias0);
    set(kGpsErr, 2, cfg.gps_wander_h);
    set(kGpsErr + 2, 1, cfg.gps_wander_v);
    set(kBaroErr, 1, cfg.baro_drift);
    // Attitude at the start is as wrong as what it was read from: the accelerometer's bias tilts it, a tilt turns
    // the compass heading (steep field), and the compass's own offset is in it in full.
    const Vec3 field = q_.rotate(mag);
    const float h2 = field.x * field.x + field.y * field.y;
    const float dip_x = h2 > 0.0f ? field.z * field.x / h2 : 0.0f, dip_y = h2 > 0.0f ? field.z * field.y / h2 : 0.0f;
    auto source = [this](float s, const Row& to) {
        for (int a = 0; a < to.n; ++a)
            for (int b = 0; b < to.n; ++b) P_[to.idx[a]][to.idx[b]] += s * s * to.val[a] * to.val[b];
    };
    auto tilt = [&](float s, float tx, float ty, int bias) {
        Row to;
        to.add3(kAtt, {tx, ty, dip_x * tx + dip_y * ty});
        if (bias >= 0) to.add(bias, 1.0f);
        source(s, to);
    };
    for (int i = 0; i < 3; ++i) {
        const Vec3 b = q_.rotate(axis(i));
        tilt(cfg.accel_bias0, b.y / kGravity, -b.x / kGravity, kBa + i);
    }
    tilt(cfg.tilt0, 1.0f, 0.0f, -1);
    tilt(cfg.tilt0, 0.0f, 1.0f, -1);
    Row offset, noise;
    offset.add(kAtt + 2, 1.0f);
    offset.add(kCompErr, 1.0f);
    source(cfg.compass_offset, offset);
    noise.add(kAtt + 2, 1.0f);
    source(cfg.compass_noise, noise);
    // Standing on it: the ground is as uncertain as the drone, together with it.
    P_[kGround][kGround] = sq(pos_sigma) + sq(0.1f);
    P_[kGround][kPos + 2] = P_[kPos + 2][kGround] = sq(pos_sigma);
    set(kFlowScale, 1, cfg.flow_scale);
    set(kCamScale, 1, cfg.cam_scale);
    ok_ = true;
}

bool NavFilter::imu(uint32_t t_us, const Vec3& gyro, const Vec3& accel, float dt) {
    if (!(gyro.dot(gyro) + accel.dot(accel) < 1e8f)) return false;   // not a number, or nonsense
    const Vec3 da = (gyro - bg_) * dt, dv = (accel - ba_) * dt;
    dvel_ += dv + (dang_ + da * 0.5f).cross(dv);            // turned back to the attitude of the last step
    dang_ += da;
    dt_sum_ += dt;
    now_ = t_us;
    if (++n_imu_ < kDivide) return false;

    const Vec3 dv_world = q_.rotate(dvel_);
    const Vec3 v0 = v_;
    v_ += dv_world + Vec3{0.0f, 0.0f, kGravity * dt_sum_};
    p_ += (v0 + v_) * (0.5f * dt_sum_);
    q_ = (q_ * Quat::from_rotation_vector(dang_)).normalized();
    w_ = dang_ / dt_sum_;
    cov_dv_ += dv_world;
    cov_dt_ += dt_sum_;
    dang_ = dvel_ = Vec3{};
    dt_sum_ = 0.0f;
    n_imu_ = 0;

    Past& h = past_[past_head_];
    h.t_us = t_us;
    h.q = q_;
    h.p = p_;
    h.v = v_;
    h.w = w_;
    past_head_ = (past_head_ + 1) % kPast;
    if (past_n_ < kPast) ++past_n_;
    if (++n_step_ >= kCovDivide) catch_up();
    return true;
}

void NavFilter::catch_up() {
    n_step_ = 0;
    if (cov_dt_ <= 0.0f) return;
    const float dt = cov_dt_;
    const Vec3 f = cov_dv_;                                  // already times dt
    const Vec3 R[3] = {q_.rotate(axis(0)), q_.rotate(axis(1)), q_.rotate(axis(2))};  // columns
    cov_dt_ = 0.0f;
    cov_dv_ = Vec3{};

    // P = F P F' + Q. F is the identity plus a few blocks; each block adds rows, then the same columns.
    // Order matters: position uses the old velocity, velocity the old attitude, attitude the old gyro bias.
    auto step = [&](auto at) {
        for (int c = 0; c < kStates; ++c) {
            Vec3 a, v, bg, ba;
            for (int i = 0; i < 3; ++i) {
                a[i] = at(kAtt + i, c);
                v[i] = at(kVel + i, c);
                bg[i] = at(kBg + i, c);
                ba[i] = at(kBa + i, c);
            }
            const Vec3 rbg = R[0] * bg.x + R[1] * bg.y + R[2] * bg.z;
            const Vec3 rba = R[0] * ba.x + R[1] * ba.y + R[2] * ba.z;
            const Vec3 dv = a.cross(f) - rba * dt;           // small turn a moves the force by a x f
            for (int i = 0; i < 3; ++i) {
                at(kPos + i, c) += (v[i] + 0.5f * dv[i]) * dt;
                at(kVel + i, c) += dv[i];
                at(kAtt + i, c) -= rbg[i] * dt;
            }
        }
    };
    step([this](int i, int c) -> float& { return P_[i][c]; });
    step([this](int i, int c) -> float& { return P_[c][i]; });

    // Slow errors fade towards their usual size.
    auto fade = [&](int i, float size, float time) {
        const float k = std::exp(-dt / time);
        for (int c = 0; c < kStates; ++c) P_[i][c] *= k;
        for (int c = 0; c < kStates; ++c) P_[c][i] *= k;
        P_[i][i] += sq(size) * (1.0f - k * k);
        return k;
    };
    for (int i = 0; i < 3; ++i) {
        // An error far beyond the usual is a jump (reflections, or our own fault), not wander: nothing says it fades
        // soon, and assuming so would settle who is right without evidence.
        const float size = i < 2 ? cfg_.gps_wander_h : cfg_.gps_wander_v;
        const bool jump = std::fabs(gps_err_[i]) > 4.0f * size;
        gps_err_[i] *= fade(kGpsErr + i, size, cfg_.gps_wander_s * (jump ? 20.0f : 1.0f));
    }
    baro_err_ *= fade(kBaroErr, cfg_.baro_drift, cfg_.baro_drift_s);

    const float way = std::sqrt(v_.x * v_.x + v_.y * v_.y) * dt;
    for (int i = 0; i < 3; ++i) {
        P_[kAtt + i][kAtt + i] += sq(cfg_.gyro_noise) * dt;
        P_[kVel + i][kVel + i] += sq(cfg_.accel_noise) * dt;
        P_[kBg + i][kBg + i] += sq(cfg_.gyro_bias_walk) * dt;
        P_[kBa + i][kBa + i] += sq(cfg_.accel_bias_walk) * dt;
    }
    P_[kGround][kGround] += sq(cfg_.ground_walk) * way;
    P_[kFlowScale][kFlowScale] += sq(cfg_.scale_walk) * dt;
    P_[kCamScale][kCamScale] += sq(cfg_.scale_walk) * dt;

    for (int i = 0; i < kStates; ++i)
        for (int j = 0; j < i; ++j) P_[i][j] = P_[j][i] = 0.5f * (P_[i][j] + P_[j][i]);
    for (int k = 0; k < kPlaces; ++k)
        if (place_[k].in_use && (place_[k].p - p_).norm() > cfg_.forget_m) drop_place(k);
}

bool NavFilter::past(uint32_t t_us, Past& out) const {
    if (past_n_ == 0) return false;
    const Past* newer = nullptr;
    for (int k = 0; k < past_n_; ++k) {
        const Past& h = past_[(past_head_ - 1 - k + 2 * kPast) % kPast];
        const int32_t ahead = static_cast<int32_t>(t_us - h.t_us);
        if (ahead >= 0) {
            out = h;
            if (newer) {
                const float s = static_cast<float>(ahead) / static_cast<float>(newer->t_us - h.t_us);
                out.p = h.p + (newer->p - h.p) * s;
                out.v = h.v + (newer->v - h.v) * s;
                out.w = newer->w;
                out.q = (h.q * Quat::from_rotation_vector(to_rotation_vector(h.q.conj() * newer->q) * s)).normalized();
            }
            return ahead < 20000;                            // from the future by more than that: a wrong clock
        }
        newer = &h;
    }
    return false;                                            // too old
}

bool NavFilter::accept(NavSource s, bool good) {
    if (good) {
        ++used_[idx(s)];
        last_[idx(s)] = now_;
    } else {
        ++refused_[idx(s)];
    }
    return good;
}

bool NavFilter::correct(NavSource s, const Row* H, int m, const float* miss, const float* R, bool insist) {
    if (!ok_) return false;
    float W[kStates][6];                                     // P H', then P H' L^-T
    for (int i = 0; i < kStates; ++i)
        for (int r = 0; r < m; ++r) {
            float x = 0.0f;
            for (int k = 0; k < H[r].n; ++k) x += P_[i][H[r].idx[k]] * H[r].val[k];
            W[i][r] = x;
        }
    float S0[6][6], L[6][6] = {}, y[6];
    for (int a = 0; a < m; ++a)
        for (int b = 0; b < m; ++b) {
            float x = 0.0f;
            for (int k = 0; k < H[a].n; ++k) x += H[a].val[k] * W[H[a].idx[k]][b];
            S0[a][b] = x;
        }
    float widen = 1.0f;
    for (int attempt = 0;; ++attempt) {
        float chi2 = 0.0f;
        for (int a = 0; a < m; ++a) {
            for (int b = 0; b <= a; ++b) {
                float x = 0.5f * (S0[a][b] + S0[b][a]) + R[a * m + b] * widen;
                for (int k = 0; k < b; ++k) x -= L[a][k] * L[b][k];
                if (a == b) {
                    if (!(x > 0.0f)) return accept(s, false);
                    L[a][a] = std::sqrt(x);
                } else {
                    L[a][b] = x / L[b][b];
                }
            }
            float x = miss[a];
            for (int k = 0; k < a; ++k) x -= L[a][k] * y[k];
            y[a] = x / L[a][a];
            chi2 += y[a] * y[a];
        }
        if (chi2 <= kGate[m]) break;                         // also false for NaN
        if (!insist || attempt >= 6 || !(chi2 < 1e12f)) return accept(s, false);
        widen *= 2.0f * chi2 / kGate[m];                     // believed, but only as much as the miss allows
    }

    float dx[kStates];
    for (int i = 0; i < kStates; ++i) {
        dx[i] = 0.0f;
        for (int r = 0; r < m; ++r) {
            float x = W[i][r];
            for (int k = 0; k < r; ++k) x -= W[i][k] * L[r][k];
            W[i][r] = x / L[r][r];
            dx[i] += W[i][r] * y[r];
        }
    }
    for (int i = 0; i < kStates; ++i) {
        for (int j = i; j < kStates; ++j) {
            float x = P_[i][j];
            for (int r = 0; r < m; ++r) x -= W[i][r] * W[j][r];
            P_[i][j] = P_[j][i] = x;
        }
        if (P_[i][i] < kMinVar) P_[i][i] = kMinVar;
        if (!(P_[i][i] < 1e9f) || !(std::fabs(dx[i]) < 1e6f)) ok_ = false;
    }
    if (!ok_) return false;

    // The correction moves velocity and position, and with them what a turn of the whole picture (about the
    // vertical, which speed and places cannot see) looks like. Carry the covariance along, or the filter believes
    // it has learned its heading from sensors that do not know it.
    auto carry = [this](int to, const Vec3& d) {             // error += attitude error x d
        for (int c = 0; c < kStates; ++c) {
            const Vec3 a = Vec3{P_[kAtt][c], P_[kAtt + 1][c], P_[kAtt + 2][c]}.cross(d);
            for (int i = 0; i < 3; ++i) P_[to + i][c] += a[i];
        }
        for (int c = 0; c < kStates; ++c) {
            const Vec3 a = Vec3{P_[c][kAtt], P_[c][kAtt + 1], P_[c][kAtt + 2]}.cross(d);
            for (int i = 0; i < 3; ++i) P_[c][to + i] += a[i];
        }
    };
    auto v3 = [&dx](int i) { return Vec3{dx[i], dx[i + 1], dx[i + 2]}; };
    const Vec3 dp = v3(kPos), dv = v3(kVel);
    const Quat dq = Quat::from_rotation_vector(v3(kAtt));
    p_ += dp;
    v_ += dv;
    carry(kVel, dv);
    carry(kPos, dp);
    q_ = (dq * q_).normalized();
    for (int k = 0; k < past_n_; ++k) {                      // the recent past was wrong by the same
        past_[k].p += dp;
        past_[k].v += dv;
        past_[k].q = (dq * past_[k].q).normalized();
    }
    bg_ += v3(kBg);
    ba_ += v3(kBa);
    gps_err_ += v3(kGpsErr);
    baro_err_ += dx[kBaroErr];
    comp_err_ += dx[kCompErr];
    ground_ += dx[kGround];
    flow_scale_ += dx[kFlowScale];
    cam_scale_ += dx[kCamScale];
    for (int k = 0; k < kPlaces; ++k) {
        if (!place_[k].in_use) continue;
        const int i = kCore + 6 * k;
        place_[k].p += v3(i);
        carry(i, v3(i));
        place_[k].q = (Quat::from_rotation_vector(v3(i + 3)) * place_[k].q).normalized();
    }
    return accept(s, true);
}

float NavFilter::cross_check(NavSource s, float miss_x, float miss_y, float speed) {
    // The estimate itself cancels in the difference, so it does not matter which of the two it follows.
    const int me = s == NavSource::CamFlow ? 0 : 1, other = 1 - me;
    const float since = 1e-6f * static_cast<float>(now_ - flow_t_[me]);
    const Vec3 m{miss_x, miss_y, 0.0f};
    if (flow_n_[me] == 0 || since > 0.5f) {
        flow_miss_[me] = Vec3{};
        flow_n_[me] = 1;
    } else {
        flow_miss_[me] += (m - flow_miss_[me]) * (since / (cfg_.differ_s + since));
        if (flow_n_[me] < 1000) ++flow_n_[me];
    }
    flow_t_[me] = now_;
    if (flow_n_[other] < 20 || flow_n_[me] < 20 || now_ - flow_t_[other] > 500000u) {
        differ_ = 0.0f;
        return 0.0f;
    }
    const float d = (flow_miss_[0] - flow_miss_[1]).norm() - cfg_.differ - cfg_.differ_share * speed;
    differ_ = d > 0.0f ? d : 0.0f;
    return 40.0f * differ_ * differ_;                        // it lasts: some 40 readings are wrong by the same
}

bool NavFilter::still(uint32_t t_us) {
    Past h;
    if (!past(t_us, h)) return false;
    catch_up();
    Row H[3];
    float miss[3], R[9] = {};
    for (int i = 0; i < 3; ++i) {
        H[i].add(kVel + i, 1.0f);
        miss[i] = -h.v[i];
        R[4 * i] = sq(0.02f);
    }
    return correct(NavSource::Still, H, 3, miss, R, true);
}

bool NavFilter::gps(uint32_t t_us, const Vec3& pos, const Vec3& vel, float sigma_h, float sigma_v, float sigma_vel) {
    Past h;
    if (!past(t_us, h)) return false;
    catch_up();
    const Vec3 arm = h.q.rotate(cfg_.gps_arm);
    Row Hv[3], Hp[3];
    float mv[3], mp[3], Rv[9] = {}, Rp[9] = {};
    const Vec3 spin = h.q.rotate(h.w.cross(cfg_.gps_arm));
    for (int i = 0; i < 3; ++i) {
        Hv[i].add(kVel + i, 1.0f);
        mv[i] = vel[i] - (h.v[i] + spin[i]);
        Rv[4 * i] = sq(sigma_vel);
        Hp[i].add(kPos + i, 1.0f);
        Hp[i].add3(kAtt, arm.cross(axis(i)));                // a x arm along i = a . (arm x i)
        Hp[i].add(kGpsErr + i, 1.0f);
        mp[i] = pos[i] - (h.p[i] + arm[i] + gps_err_[i]);
        Rp[4 * i] = sq(i < 2 ? sigma_h : sigma_v);
    }
    const bool a = correct(NavSource::GpsPos, Hp, 3, mp, Rp);
    // The position may have moved the velocity: take it anew.
    if (past(t_us, h))
        for (int i = 0; i < 3; ++i) mv[i] = vel[i] - (h.v[i] + spin[i]);
    const bool b = correct(NavSource::GpsVel, Hv, 3, mv, Rv);
    if (a && b) {
        gps_refusing_ = false;
    } else if (!gps_refusing_) {
        gps_refusing_ = true;
        gps_refused_since_ = now_;
    } else if (now_ - gps_refused_since_ > 2000000u && ok_) {
        // Refused for 2 s on end: either GPS is off or we are, and nothing here can tell. Say so: both the
        // position and the GPS error may be off by the miss. The next fix is then taken, half of it to each.
        for (int i = 0; i < 3; ++i) {
            if (!a && std::fabs(mp[i]) < 1000.0f) {
                P_[kPos + i][kPos + i] += sq(mp[i]);
                P_[kGpsErr + i][kGpsErr + i] += sq(mp[i]);
            }
            if (!b && std::fabs(mv[i]) < 50.0f) P_[kVel + i][kVel + i] += sq(mv[i]);
        }
        gps_refusing_ = false;
    }
    return a && b;
}

bool NavFilter::baro(uint32_t t_us, float height) {
    Past h;
    if (!past(t_us, h)) return false;
    catch_up();
    Row H;
    H.add(kPos + 2, -1.0f);
    H.add(kBaroErr, 1.0f);
    const float miss = height - (-h.p.z + baro_err_);
    const float R = sq(cfg_.baro_noise) + sq(cfg_.baro_speed * h.v.dot(h.v));
    return correct(NavSource::Baro, &H, 1, &miss, &R);
}

bool NavFilter::compass(uint32_t t_us, const Vec3& mag) {
    Past h;
    if (!past(t_us, h)) return false;
    catch_up();
    const Vec3 m = h.q.rotate(mag);
    const float h2 = m.x * m.x + m.y * m.y;
    if (!(h2 > 0.01f * m.dot(m))) return false;                 // field nearly vertical: no heading in it
    // The field's direction in the world should be the declination plus the compass's own offset. The direction
    // seen depends on our attitude, so its derivatives enter with a minus. They are taken at the expected direction,
    // not the measured one: that shares its noise with the miss, which does not average out and tips the attitude
    // over (2 deg in 100 s).
    const float expected = declination_ + comp_err_, steep = m.z / std::sqrt(h2);
    Row H;
    H.add(kAtt, steep * std::cos(expected));
    H.add(kAtt + 1, steep * std::sin(expected));
    H.add(kAtt + 2, -1.0f);
    H.add(kCompErr, 1.0f);
    const float miss = wrap(std::atan2(m.y, m.x) - expected);
    const float R = sq(cfg_.compass_noise);
    return correct(NavSource::Compass, &H, 1, &miss, &R);
}

bool NavFilter::range(uint32_t t_us, float distance, float sigma_m) {
    Past h;
    if (!past(t_us, h)) return false;
    const Vec3 down = h.q.rotate(axis(2));
    if (down.z < 0.85f || !(distance > 0.0f)) return false;    // over 32 deg of tilt
    catch_up();
    const float d = (ground_ - h.p.z - h.q.rotate(cfg_.flow_arm).z) / down.z;
    Row H;
    H.add(kGround, 1.0f / down.z);
    H.add(kPos + 2, -1.0f / down.z);
    H.add(kAtt, -d * down.y / down.z);
    H.add(kAtt + 1, d * down.x / down.z);
    const float miss = distance - d, R = sq(sigma_m);
    if (correct(NavSource::Range, &H, 1, &miss, &R)) {
        range_refusals_ = 0;
        return true;
    }
    // Something else is below now (roof, car): the ground's height is what changed, not ours.
    if (ok_ && distance > 0.05f && ++range_refusals_ >= 10) {
        range_refusals_ = 0;
        for (int c = 0; c < kStates; ++c) P_[kGround][c] = P_[c][kGround] = 0.0f;
        for (int c = 0; c < kStates; ++c) P_[kGround][c] = P_[c][kGround] = P_[kPos + 2][c];
        P_[kGround][kGround] = P_[kPos + 2][kPos + 2] + sq(sigma_m) + sq(0.1f);
        ground_ = h.p.z + h.q.rotate(cfg_.flow_arm).z + distance * down.z;
    }
    return false;
}

bool NavFilter::flow(uint32_t t_us, float rate_x, float rate_y, float sigma_rate) {
    Past h;
    if (!past(t_us, h)) return false;
    const Vec3 down = h.q.rotate(axis(2));
    const float d = (ground_ - h.p.z - h.q.rotate(cfg_.flow_arm).z) / down.z;
    if (down.z < 0.85f || d < 0.1f) return false;
    catch_up();
    const Vec3 vs = h.q.rotate_inv(h.v) + h.w.cross(cfg_.flow_arm);
    const float meas[2] = {-(rate_x + h.w.y), -(rate_y - h.w.x)};   // speed / distance
    const float g = (1.0f + flow_scale_) / d;
    const float extra = cross_check(NavSource::Flow, meas[0] / g - vs.x, meas[1] / g - vs.y, vs.norm()) * g * g;
    Row H[2];
    float miss[2], R[4] = {};
    for (int i = 0; i < 2; ++i) {
        const Vec3 ax = h.q.rotate(axis(i));                 // body axis in the world
        const float e = g * vs[i];                           // expected
        H[i].add3(kVel, ax * g);
        const Vec3 da = ax.cross(h.v) * g;                   // ax . (v x a) = a . (ax x v)
        const float dd = -e / d;                             // per metre of distance
        H[i].add(kAtt, da.x + dd * (-d * down.y / down.z));
        H[i].add(kAtt + 1, da.y + dd * (d * down.x / down.z));
        H[i].add(kAtt + 2, da.z);
        H[i].add(kGround, dd / down.z);
        H[i].add(kPos + 2, -dd / down.z);
        H[i].add(kFlowScale, vs[i] / d);
        miss[i] = meas[i] - e;
        R[3 * i] = sq(sigma_rate) + extra;
    }
    return correct(NavSource::Flow, H, 2, miss, R);
}

bool NavFilter::camera_flow(uint32_t t_us, const Vec3& vel, const Vec3& sig) {
    Past h;
    if (!past(t_us, h)) return false;
    catch_up();
    const Vec3 vc = h.q.rotate_inv(h.v) + h.w.cross(cfg_.cam_arm);
    const float g = 1.0f + cam_scale_;
    const float extra = cross_check(NavSource::CamFlow, vel.x / g - vc.x, vel.y / g - vc.y, vc.norm());
    Row H[3];
    float miss[3], R[9] = {};
    for (int i = 0; i < 3; ++i) {
        const Vec3 ax = h.q.rotate(axis(i));
        H[i].add3(kVel, ax * g);
        H[i].add3(kAtt, ax.cross(h.v) * g);
        H[i].add(kCamScale, vc[i]);
        miss[i] = vel[i] - g * vc[i];
        R[4 * i] = sq(sig[i]) + extra;
    }
    return correct(NavSource::CamFlow, H, 3, miss, R);
}

int NavFilter::find_place(uint16_t id) const {
    for (int k = 0; k < kPlaces; ++k)
        if (place_[k].in_use && place_[k].id == id) return k;
    return -1;
}

int NavFilter::places() const {
    int n = 0;
    for (const Place& k : place_) n += k.in_use;
    return n;
}

void NavFilter::drop_place(int k) {
    place_[k].in_use = false;
    for (int i = kCore + 6 * k; i < kCore + 6 * k + 6; ++i)
        for (int c = 0; c < kStates; ++c) P_[i][c] = P_[c][i] = 0.0f;
}

bool NavFilter::place_new(uint32_t t_us, uint16_t id, const Vec3& place_sigma, float place_sigma_rot) {
    Past h;
    if (!ok_ || !past(t_us, h)) return false;
    catch_up();
    int k = find_place(id);
    if (k < 0) {
        float farthest = -1.0f;
        for (int i = 0; i < kPlaces; ++i) {
            const float d = place_[i].in_use ? (place_[i].p - p_).norm() : 1e9f;
            if (d > farthest) { farthest = d; k = i; }
        }
    }
    drop_place(k);
    Place& a = place_[k];
    a.in_use = true;
    a.id = id;
    a.refusals = 0;
    a.p = h.p;
    a.q = h.q;
    // It is where the drone is: same error, fully shared ...
    const int at = kCore + 6 * k;
    static constexpr int from[6] = {kPos, kPos + 1, kPos + 2, kAtt, kAtt + 1, kAtt + 2};
    for (int i = 0; i < 6; ++i)
        for (int c = 0; c < kStates; ++c) P_[at + i][c] = P_[from[i]][c];
    for (int i = 0; i < 6; ++i)
        for (int c = 0; c < kStates; ++c) P_[c][at + i] = P_[c][from[i]];
    // ... plus the error of its own objects, which every look at it will have.
    for (int r = 0; r < 3; ++r)
        for (int c = 0; c < 3; ++c) {
            float x = 0.0f;
            for (int i = 0; i < 3; ++i) {
                const Vec3 ax = h.q.rotate(axis(i));
                x += ax[r] * ax[c] * sq(place_sigma[i]);
            }
            P_[at + r][at + c] += x;
        }
    for (int i = 3; i < 6; ++i) P_[at + i][at + i] += sq(place_sigma_rot);
    return true;
}

bool NavFilter::place_seen(uint32_t t_us, uint16_t id, const Vec3& shift, const Quat& turn, const Vec3& sig,
                           float sigma_rot) {
    Past h;
    const int k = find_place(id);
    if (k < 0 || !past(t_us, h)) return false;
    catch_up();
    if (!place_[k].in_use) return false;                     // just forgotten
    Place& a = place_[k];
    const int at = kCore + 6 * k;
    const Vec3 arm = h.q.rotate(cfg_.cam_arm), arm_a = a.q.rotate(cfg_.cam_arm);
    const Vec3 u = (h.p + arm) - (a.p + arm_a);
    const Vec3 e = a.q.rotate_inv(u);
    const Quat rel = a.q.conj() * h.q;
    const Vec3 er = to_rotation_vector((turn * rel.conj()).normalized());
    Row H[6];
    float miss[6], R[36] = {};
    for (int i = 0; i < 3; ++i) {
        const Vec3 ax = a.q.rotate(axis(i));
        H[i].add3(kPos, ax);
        H[i].add3(kAtt, arm.cross(ax));
        H[i].add3(at, -ax);
        H[i].add3(at + 3, -(arm_a + u).cross(ax));
        miss[i] = shift[i] - e[i];
        H[i + 3].add3(kAtt, ax);
        H[i + 3].add3(at + 3, -ax);
        miss[i + 3] = er[i];
        R[7 * (i + 3)] = sq(sigma_rot);
        for (int j = 0; j < 3; ++j)
            for (int n = 0; n < 3; ++n) {
                const Vec3 c = rel.rotate(axis(n));
                R[6 * i + j] += c[i] * c[j] * sq(sig[n]);
            }
    }
    if (correct(NavSource::Place, H, 6, miss, R)) {
        a.refusals = 0;
        return true;
    }
    if (++a.refusals >= 4) drop_place(k);                    // it moved, or it is not that place
    return false;
}

bool NavFilter::recent(NavSource s, uint32_t within_us) const {
    return used_[idx(s)] > 0 && now_ - last_[idx(s)] < within_us;
}

NavLevel NavFilter::level() const {
    if (!ok_) return NavLevel::Stop;
    if (recent(NavSource::GpsPos, 1000000u) || recent(NavSource::Place, 1000000u)) return NavLevel::Travel;
    const int n = recent(NavSource::CamFlow, 500000u) + recent(NavSource::Flow, 500000u);
    return n == 2 ? NavLevel::Travel : (n == 1 ? NavLevel::Slow : NavLevel::Stop);
}

}  // namespace fc
