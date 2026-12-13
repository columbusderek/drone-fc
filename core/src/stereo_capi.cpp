#include <cstdio>
#include <cstring>
#include <exception>

#include "p6v/capi.h"
#include "p6v/stereo.hpp"

namespace {
struct Stereo {
    cv::Size full;
    p6v::StereoDepth depth;
};
}  // namespace

extern "C" {

void *p6v_stereo_new(const double *K_l, const double *d_l, const double *R1, const double *P1, const double *K_r,
                     const double *d_r, const double *R2, const double *P2, int32_t w, int32_t h,
                     const p6v_stereo_options *o) {
    try {
        p6v::Camera l, r;
        l.K = p6v::Mat3(K_l);
        l.dist = cv::Matx<double, 1, 5>(d_l);
        r.K = p6v::Mat3(K_r);
        r.dist = cv::Matx<double, 1, 5>(d_r);
        p6v::StereoOptions opt;
        opt.diagonals = o->diagonals != 0;
        opt.min_support = o->min_support;
        opt.refine = o->refine;
        opt.max_lr_px = o->max_lr_px;
        opt.max_depth_m = o->max_depth_m;
        return new Stereo{{w, h}, {l, p6v::Mat3(R1), cv::Matx34d(P1), r, p6v::Mat3(R2), cv::Matx34d(P2), {w, h}, opt}};
    } catch (const std::exception &e) {
        std::fprintf(stderr, "p6v_stereo_new: %s\n", e.what());
        return nullptr;
    }
}

void p6v_stereo_free(void *s) { delete static_cast<Stereo *>(s); }

int32_t p6v_stereo_run(void *s, const uint8_t *left, const uint8_t *right, float *depth, uint8_t *rectified) {
    try {
        auto *t = static_cast<Stereo *>(s);
        const cv::Mat l(t->full, CV_8U, const_cast<uint8_t *>(left)), r(t->full, CV_8U, const_cast<uint8_t *>(right));
        const auto f = t->depth.run(l, r);       // both outputs are freshly made, so in one piece
        std::memcpy(depth, f.depth.data, f.depth.total() * sizeof(float));
        std::memcpy(rectified, f.left.data, f.left.total());
        return 0;
    } catch (const std::exception &e) {
        std::fprintf(stderr, "p6v_stereo_run: %s\n", e.what());
        return -1;
    }
}

}  // extern "C"
