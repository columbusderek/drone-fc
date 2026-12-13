// The CUDA side of StereoDepth (stereo.cpp): device pictures and the kernels around the stereo matcher. No OpenCV or VPI
// here, so that nvcc only sees this.
#pragma once
#include <cstddef>
#include <cstdint>
#include <memory>

namespace p6v {

struct RectifyMap {                              // rectified half-size pixel -> pixel of the camera's picture
    float fx, fy, cx, cy, dist[5];               // camera
    float Rt[9];                                 // rectified -> camera rotation, row-major
    float f, rcx, rcy;                           // rectified camera, full size
};

struct Plane {
    void *data;
    size_t pitch;
};

class StereoGpu {
public:
    StereoGpu(int full_w, int full_h, const RectifyMap (&maps)[2]);
    ~StereoGpu();
    StereoGpu(const StereoGpu &) = delete;
    StereoGpu &operator=(const StereoGpu &) = delete;

    Plane grey(int eye) const;                   // half-size U8, input of the matcher
    Plane disparity() const;                     // S16, 5 fractional bits, output of the matcher
    Plane confidence() const;                    // U16

    // Upload both pictures, rectify and halve them.
    void rectify(const uint8_t *left, size_t left_step, const uint8_t *right, size_t right_step);
    // Drop doubtful disparities, then fit the rest to the pictures. Host outputs: depth = fb / disparity (0 = unknown)
    // and the rectified left picture, rows packed.
    void finish(int min_confidence, int min_support, float min_disparity, float max_disparity, int rounds, float fb,
                float *depth, uint8_t *left);

private:
    struct Data;
    std::unique_ptr<Data> d_;
};

}  // namespace p6v
