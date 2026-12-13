/* Plain C interface to the tracker, for Python (vision/p6v/core.py, ctypes) and other callers. */
#pragma once
#include <stdint.h>
#ifdef __cplusplus
extern "C" {
#endif
#define P6V_MAX_MARKERS 16

typedef struct {
    int32_t n[2];                               /* markers seen: left, right */
    int32_t id[2][P6V_MAX_MARKERS];
    double px[2][P6V_MAX_MARKERS][4][2];
} p6v_detections;

typedef struct {
    int32_t ok, has_pose, n_l, n_r, n_corners;
    int32_t ids_l[P6V_MAX_MARKERS], ids_r[P6V_MAX_MARKERS];
    double T[16], rms_px, max_px;               /* T_left_target, row-major */
    char method[16], reason[64];
} p6v_pose;

typedef struct {
    double min_view_cos, marker_gate_px, joint_gate_px;
    int32_t stereo_only, allow_mono, full_every;
} p6v_options;

/* K: 3x3, dist: 5, T_rl: 4x4 (left camera -> right camera), all row-major; corners: n x 4 x 3 (m). NULL on error. */
void *p6v_tracker_new(const double *K_l, const double *d_l, const double *K_r, const double *d_r, const double *T_rl,
                      int32_t n, const int32_t *ids, const double *corners, const p6v_options *options);
void p6v_tracker_free(void *t);

/* 8-bit grey images of the same size, rows packed. live = 0: whole images; 1: near the last markers, for consecutive
   frames (one thread at a time); 2: the first of such frames. Returns 0 if it ran. */
int32_t p6v_detect(void *t, const uint8_t *left, const uint8_t *right, int32_t width, int32_t height, int32_t live,
                   p6v_detections *out);
int32_t p6v_estimate(void *t, const p6v_detections *d, p6v_pose *out);

/* Seconds on the processor's hardware counter, the clock of the Jetson's camera time stamps (seconds ahead of
   CLOCK_MONOTONIC); -1 where there is none. */
double p6v_hw_clock(void);

/* Stereo depth, only in builds with NVIDIA VPI. K, R: 3x3, dist: 5, P: 3x4, row-major, for full-size pictures. */
typedef struct {
    int32_t diagonals, min_support, refine;
    double max_lr_px, max_depth_m;
} p6v_stereo_options;
void *p6v_stereo_new(const double *K_l, const double *d_l, const double *R1, const double *P1, const double *K_r,
                     const double *d_r, const double *R2, const double *P2, int32_t width, int32_t height,
                     const p6v_stereo_options *options);
void p6v_stereo_free(void *s);
/* depth (m, 0 = unknown) and the rectified left picture, both half the size each way. Returns 0 if it ran. */
int32_t p6v_stereo_run(void *s, const uint8_t *left, const uint8_t *right, float *depth, uint8_t *rectified);
#ifdef __cplusplus
}
#endif
