// Dense depth from the stereo head (plan Step 7): rectify, halve, semi-global matching on the GPU (NVIDIA VPI, and CUDA around it).
// Half size because VPI searches at most 256 px of disparity: at full size (fx 935 px, 150 mm baseline) that stops at
// 0.55 m, at half size at 0.27 m.
#pragma once
#include <memory>
#include <opencv2/core.hpp>

#include "p6v/geom.hpp"

namespace p6v {

struct StereoOptions {
    bool diagonals = false;           // all 8 path directions: a little more coverage, 10 ms more
    // Left-to-right and right-to-left matches must agree within this (half-size px). 2 px knows 60 % of the bench scene
    // instead of 52 %, but 1.6 % instead of 0.6 % of a steep close wall is then more than 2 px wrong.
    double max_lr_px = 1.0;
    int min_support = 40;             // of the 120 pixels within 5 px, at least so many must agree (0 = keep all)
    // Cleaning stays on the GPU: 2.4 ms of it on the CPU let the GPU clock drop from 714 to 408 MHz and cost 17 ms.
    double max_depth_m = 10.0;
    // Rounds of fitting the disparity to the pictures (0 = matcher's own). The matcher alone leans towards whole pixels:
    // up to 0.19 px on flat walls (10 mm at 2 m), under 0.06 px after this (tests/test_depth.py).
    int refine = 2;
};

struct DepthFrame {
    cv::Mat depth;                    // CV_32F, metres along the rectified left camera's axis; 0 = not known
    cv::Mat left;                     // CV_8U, the rectified left picture the depth belongs to
};

class StereoDepth {
public:
    // R1, R2, P1, P2 from cv::stereoRectify for full-size pictures.
    StereoDepth(const Camera &left, const Mat3 &R1, const cv::Matx34d &P1, const Camera &right, const Mat3 &R2,
                const cv::Matx34d &P2, cv::Size size, StereoOptions options);
    ~StereoDepth();
    DepthFrame run(const cv::Mat &left, const cv::Mat &right);
    cv::Size size() const { return half_; }
    Mat3 K() const { return K_; }     // of the half-size depth picture
    double fb() const { return fb_; } // half-size focal length x baseline (px m): depth = fb / disparity

private:
    struct Gpu;
    cv::Size full_, half_;
    StereoOptions opt_;
    Mat3 K_;
    double fb_;
    std::unique_ptr<Gpu> gpu_;
};

}  // namespace p6v
