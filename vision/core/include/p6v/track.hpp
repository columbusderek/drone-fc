// Pose of the marker cube from the calibrated stereo head (port of vision/p6v/track.py: CubeTracker).
#pragma once
#include <future>
#include <string>

#include "p6v/cube.hpp"
#include "p6v/geom.hpp"

namespace p6v {

using Corners3 = std::array<cv::Point3d, 4>;
using CubeModel = std::map<int, Corners3>;       // marker id -> corners in the cube frame (m)

struct TrackerOptions {
    double min_view_cos = 0.15;                  // faces seen more edge-on than this are dropped
    double marker_gate_px = 1.0;                 // largest misfit of one marker fitted alone
    double joint_gate_px = 1.0;                  // largest misfit of one marker in the fit of all
    bool stereo_only = true;
    bool allow_mono = false;
    int full_every = 15;                         // detect_next(): frames between background searches of the whole images
};

struct CubePose {
    bool ok = false, has_pose = false;
    Pose T_left_target;
    double rms_px = 0, max_px = 0;
    std::vector<int> ids_l, ids_r;
    int n_corners = 0;
    std::string method, reason;
};

struct StereoDetections {
    Detections l, r;
};

class CubeTracker {
public:
    CubeTracker(StereoRig rig, CubeModel model, TrackerOptions options);
    StereoDetections detect_pair(const cv::Mat &left, const cv::Mat &right) const;      // whole images, both eyes at once
    // Live use, consecutive frames: searches near the last markers.  New and lost ones come from searches of the whole
    // images in the background, so no frame waits for them unless an eye lost every marker.  restart: forget the
    // last frame.  One caller at a time.
    StereoDetections detect_next(const cv::Mat &left, const cv::Mat &right, bool restart = false);
    CubePose estimate(const StereoDetections &d) const;

private:
    struct Fit {
        Pose T;
        std::vector<cv::Vec2d> r;
    };
    Fit refine(const Pose &T, const StereoDetections &d, int iters = 20) const;
    bool initial(const StereoDetections &d, Pose &T, std::string &method) const;
    Detections visible(const Pose &T_cam_cube, const Detections &d) const;
    double marker_rms(const Pose &T_cam_cube, const Camera &cam, int id, const Quad &px) const;
    double marker_fit(const Pose &T, int id, const StereoDetections &d) const;
    StereoDetections gate(const Pose &T, const StereoDetections &d) const;

    StereoRig rig_;
    CubeModel model_;
    TrackerOptions opt_;
    CubeDetector detector_;
    StereoDetections last_;
    int frame_ = 0;
    std::future<StereoDetections> refresh_;
};

}  // namespace p6v
