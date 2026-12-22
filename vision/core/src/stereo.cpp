#include "p6v/stereo.hpp"

#include <vpi/Image.h>
#include <vpi/Status.h>
#include <vpi/Stream.h>
#include <vpi/algo/StereoDisparity.h>

#include <algorithm>
#include <stdexcept>
#include <string>

#include "stereo_gpu.hpp"

namespace p6v {
namespace {

constexpr int kMaxDisparity = 256;

void check(VPIStatus s, const char *what) {
    if (s == VPI_SUCCESS) return;
    char text[VPI_MAX_STATUS_MESSAGE_LENGTH];
    vpiGetLastStatusMessage(text, sizeof text);
    throw std::runtime_error(std::string(what) + ": " + vpiStatusGetName(s) + " " + text);
}

RectifyMap rectify_map(const Camera &c, const Mat3 &R, const cv::Matx34d &P) {
    RectifyMap m;
    m.fx = float(c.K(0, 0));
    m.fy = float(c.K(1, 1));
    m.cx = float(c.K(0, 2));
    m.cy = float(c.K(1, 2));
    for (int i = 0; i < 5; ++i) m.dist[i] = float(c.dist(i));
    const Mat3 Rt = R.t();
    for (int i = 0; i < 9; ++i) m.Rt[i] = float(Rt.val[i]);
    m.f = float(P(0, 0));
    m.rcx = float(P(0, 2));
    m.rcy = float(P(1, 2));
    return m;
}

}  // namespace

// The GPU pictures, seen by VPI in place, and VPI's semi-global matcher.
struct StereoDepth::Gpu {
    StereoGpu cuda;
    VPIStream stream = nullptr;
    VPIImage left = nullptr, right = nullptr, disparity = nullptr, confidence = nullptr;
    VPIPayload sgm = nullptr;
    VPIStereoDisparityEstimatorParams params;

    Gpu(cv::Size full, const RectifyMap (&maps)[2], bool diagonals) : cuda(full.width, full.height, maps) {
        const int w = full.width / 2, h = full.height / 2;
        auto wrap = [&](Plane p, VPIImageFormat format, VPIPixelType pixel, VPIImage *out) {
            VPIImageData d = {};
            d.bufferType = VPI_IMAGE_BUFFER_CUDA_PITCH_LINEAR;
            d.buffer.pitch.format = format;
            d.buffer.pitch.numPlanes = 1;
            auto &q = d.buffer.pitch.planes[0];
            q.pixelType = pixel;
            q.width = w;
            q.height = h;
            q.pitchBytes = int32_t(p.pitch);
            q.data = static_cast<decltype(q.data)>(p.data);
            check(vpiImageCreateWrapper(&d, nullptr, VPI_BACKEND_CUDA, out), "picture on the GPU");
        };
        try {
            check(vpiStreamCreate(VPI_BACKEND_CUDA, &stream), "stream");
            wrap(cuda.grey(0), VPI_IMAGE_FORMAT_Y8_ER, VPI_PIXEL_TYPE_U8, &left);
            wrap(cuda.grey(1), VPI_IMAGE_FORMAT_Y8_ER, VPI_PIXEL_TYPE_U8, &right);
            wrap(cuda.disparity(), VPI_IMAGE_FORMAT_S16, VPI_PIXEL_TYPE_S16, &disparity);
            wrap(cuda.confidence(), VPI_IMAGE_FORMAT_U16, VPI_PIXEL_TYPE_U16, &confidence);
            VPIStereoDisparityEstimatorCreationParams c;
            check(vpiInitStereoDisparityEstimatorCreationParams(&c), "creation defaults");
            c.maxDisparity = kMaxDisparity;
            c.includeDiagonals = diagonals;
            check(vpiCreateStereoDisparityEstimator(VPI_BACKEND_CUDA, w, h, VPI_IMAGE_FORMAT_Y8_ER, &c, &sgm),
                  "stereo matcher");
            check(vpiInitStereoDisparityEstimatorParams(&params), "defaults");
            params.confidenceType = VPI_STEREO_CONFIDENCE_ABSOLUTE;
            params.confidenceThreshold = 1;      // StereoGpu::finish decides from the confidence itself
        } catch (...) {
            free();
            throw;
        }
    }
    ~Gpu() { free(); }
    Gpu(const Gpu &) = delete;
    Gpu &operator=(const Gpu &) = delete;

    void match() {
        check(vpiSubmitStereoDisparityEstimator(stream, VPI_BACKEND_CUDA, sgm, left, right, disparity, confidence, &params),
              "stereo matching");
        check(vpiStreamSync(stream), "stereo matching");
    }

    void free() {
        if (stream) vpiStreamSync(stream);
        vpiPayloadDestroy(sgm);
        for (VPIImage i : {left, right, disparity, confidence}) vpiImageDestroy(i);
        vpiStreamDestroy(stream);
    }
};

StereoDepth::StereoDepth(const Camera &left, const Mat3 &R1, const cv::Matx34d &P1, const Camera &right, const Mat3 &R2,
                         const cv::Matx34d &P2, cv::Size size, StereoOptions options)
    : full_(size), half_(size.width / 2, size.height / 2), opt_(options) {
    if (size.width % 2 || size.height % 2) throw std::invalid_argument("picture size must be even");
    if (!(P2(0, 3) < 0)) throw std::invalid_argument("P2 is not that of a right camera");
    // A half-size pixel u is the mean of full-size pixels 2u and 2u + 1, centred at 2u + 0.5.
    K_ = Mat3(P1(0, 0) / 2, 0, (P1(0, 2) - 0.5) / 2, 0, P1(1, 1) / 2, (P1(1, 2) - 0.5) / 2, 0, 0, 1);
    fb_ = -P2(0, 3) / 2;
    const RectifyMap maps[2] = {rectify_map(left, R1, P1), rectify_map(right, R2, P2)};
    gpu_ = std::make_unique<Gpu>(size, maps, opt_.diagonals);
}

StereoDepth::~StereoDepth() = default;

DepthFrame StereoDepth::run(const cv::Mat &left, const cv::Mat &right) {
    if (left.size() != full_ || right.size() != full_ || left.type() != CV_8U || right.type() != CV_8U)
        throw std::invalid_argument("two 8-bit grey pictures of the calibrated size are needed");
    DepthFrame out;
    out.left.create(half_, CV_8U);
    out.depth.create(half_, CV_32F);
    gpu_->cuda.rectify(left.data, left.step, right.data, right.step);
    gpu_->match();
    // Confidence = (1 - |difference of the two directions| / max disparity) * 65535.
    gpu_->cuda.finish(int(65535 * (1 - opt_.max_lr_px / kMaxDisparity)), opt_.min_support,
                      std::max(1.f, float(fb_ / opt_.max_depth_m)), kMaxDisparity - 1.f, opt_.refine, float(fb_),
                      out.depth.ptr<float>(), out.left.data);
    return out;
}

}  // namespace p6v
