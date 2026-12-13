// Frames, poses and camera geometry (docs/CONVENTIONS.md). T_a_b maps points in frame b into frame a.
// Metres and radians; camera frames x right, y down, z forward.
#pragma once
#include <opencv2/core.hpp>
#include <vector>

namespace p6v {

using Vec3 = cv::Vec3d;
using Mat3 = cv::Matx33d;

struct Pose {
    Mat3 R = Mat3::eye();
    Vec3 t{0, 0, 0};
    Vec3 operator*(const Vec3 &p) const { return R * p + t; }
    Pose operator*(const Pose &b) const { return {R * b.R, R * b.t + t}; }
    Pose inv() const { return {R.t(), -(R.t() * t)}; }
    Vec3 rvec() const;
    static Pose from_rvec(const Vec3 &r, const Vec3 &t);
};

double rotation_angle(const Mat3 &R);

struct Camera {
    Mat3 K = Mat3::eye();
    cv::Matx<double, 1, 5> dist = cv::Matx<double, 1, 5>::zeros();
    std::vector<cv::Point2d> project(const Pose &T_cam_world, const std::vector<cv::Point3d> &world) const;
    std::vector<cv::Point2d> undistort_normalized(const std::vector<cv::Point2d> &px) const;
};

struct StereoRig {
    Camera left, right;
    Pose T_rl;                      // left camera -> right camera
};

// Points in the left camera from matched normalized coordinates (linear triangulation).
std::vector<cv::Point3d> triangulate(const StereoRig &rig, const std::vector<cv::Point2d> &l,
                                     const std::vector<cv::Point2d> &r);
// T with b ~ T a (rigid, least squares).
Pose kabsch(const std::vector<cv::Point3d> &a, const std::vector<cv::Point3d> &b);

}  // namespace p6v
