#include "p6v/capi.h"

#include <algorithm>
#include <cstdio>
#include <cstring>
#include <exception>

#include "p6v/track.hpp"

namespace {

void put(const p6v::Detections &d, int e, p6v_detections *o) {
    int n = 0;
    for (auto &[id, q] : d) {
        if (n == P6V_MAX_MARKERS) break;
        o->id[e][n] = id;
        for (int k = 0; k < 4; ++k) {
            o->px[e][n][k][0] = q[k].x;
            o->px[e][n][k][1] = q[k].y;
        }
        ++n;
    }
    o->n[e] = n;
}

}  // namespace

extern "C" {

void *p6v_tracker_new(const double *K_l, const double *d_l, const double *K_r, const double *d_r, const double *T,
                      int32_t n, const int32_t *ids, const double *c, const p6v_options *o) {
    try {
        if (n < 1 || n > P6V_MAX_MARKERS) return nullptr;
        p6v::StereoRig rig;
        rig.left.K = p6v::Mat3(K_l);
        rig.left.dist = cv::Matx<double, 1, 5>(d_l);
        rig.right.K = p6v::Mat3(K_r);
        rig.right.dist = cv::Matx<double, 1, 5>(d_r);
        for (int i = 0; i < 3; ++i) {
            for (int j = 0; j < 3; ++j) rig.T_rl.R(i, j) = T[4 * i + j];
            rig.T_rl.t[i] = T[4 * i + 3];
        }
        p6v::CubeModel m;
        for (int i = 0; i < n; ++i)
            for (int k = 0; k < 4; ++k, c += 3) m[ids[i]][k] = {c[0], c[1], c[2]};
        p6v::TrackerOptions opt;
        opt.min_view_cos = o->min_view_cos;
        opt.marker_gate_px = o->marker_gate_px;
        opt.joint_gate_px = o->joint_gate_px;
        opt.stereo_only = o->stereo_only != 0;
        opt.allow_mono = o->allow_mono != 0;
        opt.full_every = o->full_every;
        return new p6v::CubeTracker(rig, m, opt);
    } catch (const std::exception &e) {
        std::fprintf(stderr, "p6v_tracker_new: %s\n", e.what());
        return nullptr;
    }
}

void p6v_tracker_free(void *t) { delete static_cast<p6v::CubeTracker *>(t); }

int32_t p6v_detect(void *t, const uint8_t *left, const uint8_t *right, int32_t w, int32_t h, int32_t live,
                   p6v_detections *out) {
    try {
        auto *tr = static_cast<p6v::CubeTracker *>(t);
        const cv::Mat l(h, w, CV_8U, const_cast<uint8_t *>(left)), r(h, w, CV_8U, const_cast<uint8_t *>(right));
        const auto d = live ? tr->detect_next(l, r, live == 2) : tr->detect_pair(l, r);
        std::memset(out, 0, sizeof *out);
        put(d.l, 0, out);
        put(d.r, 1, out);
        return 0;
    } catch (const std::exception &e) {
        std::fprintf(stderr, "p6v_detect: %s\n", e.what());
        return -1;
    }
}

int32_t p6v_estimate(void *t, const p6v_detections *d, p6v_pose *o) {
    try {
        p6v::StereoDetections s;
        for (int e = 0; e < 2; ++e) {
            if (d->n[e] < 0 || d->n[e] > P6V_MAX_MARKERS) return -2;
            for (int i = 0; i < d->n[e]; ++i)
                for (int k = 0; k < 4; ++k) (e ? s.r : s.l)[d->id[e][i]][k] = {d->px[e][i][k][0], d->px[e][i][k][1]};
        }
        const auto p = static_cast<p6v::CubeTracker *>(t)->estimate(s);
        std::memset(o, 0, sizeof *o);
        o->ok = p.ok;
        o->has_pose = p.has_pose;
        o->n_l = int(p.ids_l.size());
        o->n_r = int(p.ids_r.size());
        o->n_corners = p.n_corners;
        std::copy(p.ids_l.begin(), p.ids_l.end(), o->ids_l);
        std::copy(p.ids_r.begin(), p.ids_r.end(), o->ids_r);
        for (int i = 0; i < 3; ++i) {
            for (int j = 0; j < 3; ++j) o->T[4 * i + j] = p.T_left_target.R(i, j);
            o->T[4 * i + 3] = p.T_left_target.t[i];
        }
        o->T[15] = 1;
        o->rms_px = p.rms_px;
        o->max_px = p.max_px;
        std::snprintf(o->method, sizeof o->method, "%s", p.method.c_str());
        std::snprintf(o->reason, sizeof o->reason, "%s", p.reason.c_str());
        return 0;
    } catch (const std::exception &e) {
        std::fprintf(stderr, "p6v_estimate: %s\n", e.what());
        return -1;
    }
}

double p6v_hw_clock(void) {
#if defined(__aarch64__) && defined(__GNUC__)
    uint64_t count, freq;
    __asm__ volatile("isb; mrs %0, cntvct_el0" : "=r"(count));
    __asm__ volatile("mrs %0, cntfrq_el0" : "=r"(freq));
    return double(count) / double(freq);
#else
    return -1;
#endif
}

}  // extern "C"
