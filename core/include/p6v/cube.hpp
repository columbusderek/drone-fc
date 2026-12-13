// Finding the marker cube's ArUco markers with sub-pixel corners (port of vision/p6v/cube.py).
#pragma once
#include <array>
#include <map>
#include <opencv2/core.hpp>
#include <opencv2/objdetect/aruco_detector.hpp>
#include <optional>
#include <set>
#include <vector>

namespace p6v {

using Quad = std::array<cv::Point2d, 4>;        // corners in OpenCV order (TL, TR, BR, BL of the marker)
using Detections = std::map<int, Quad>;

// Corners from straight-line fits to the marker's four outer edges, starting from `quad`.
std::optional<Quad> refine_edges(const cv::Mat &gray, const Quad &quad, double search_px = 3.0);

class CubeDetector {
public:
    explicit CubeDetector(std::set<int> ids);
    // Whole image.
    Detections detect(const cv::Mat &gray) const;
    // Looks only for the markers in `last`, near where they were.  New ones need a whole image: only there are all
    // neighbours in view that tell a cube marker from a calibration board's.
    Detections detect_near(const cv::Mat &gray, const Detections &last) const;

private:
    Detections find(const cv::Mat &gray, bool subpix, const cv::Rect &area) const;
    Detections detect_in(const cv::Mat &gray, const cv::Rect &area) const;
    std::set<int> ids_;
    cv::aruco::Dictionary dictionary_;
};

}  // namespace p6v
