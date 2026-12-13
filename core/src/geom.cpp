#include "p6v/geom.hpp"

#include <algorithm>
#include <cmath>
#include <opencv2/calib3d.hpp>

namespace p6v {

Vec3 Pose::rvec() const {
    Vec3 r;
    cv::Rodrigues(R, r);
    return r;
}

Pose Pose::from_rvec(const Vec3 &r, const Vec3 &t) {
    Pose p;
    cv::Rodrigues(r, p.R);
    p.t = t;
    return p;
}

double rotation_angle(const Mat3 &R) {
    return std::acos(std::clamp((R(0, 0) + R(1, 1) + R(2, 2) - 1) / 2, -1.0, 1.0));
}

std::vector<cv::Point2d> Camera::project(const Pose &T, const std::vector<cv::Point3d> &world) const {
    std::vector<cv::Point2d> px;
    if (!world.empty()) cv::projectPoints(world, T.rvec(), T.t, K, dist, px);
    return px;
}

std::vector<cv::Point2d> Camera::undistort_normalized(const std::vector<cv::Point2d> &px) const {
    std::vector<cv::Point2d> out;
    if (px.empty()) return out;
    cv::undistortPoints(px, out, K, dist, Mat3::eye(), Mat3::eye(),
                        cv::TermCriteria(cv::TermCriteria::COUNT | cv::TermCriteria::EPS, 40, 1e-10));
    return out;
}

std::vector<cv::Point3d> triangulate(const StereoRig &rig, const std::vector<cv::Point2d> &l,
                                     const std::vector<cv::Point2d> &r) {
    const Mat3 &R = rig.T_rl.R;
    const Vec3 &t = rig.T_rl.t;
    const cv::Matx34d P1(1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0);
    const cv::Matx34d P2(R(0, 0), R(0, 1), R(0, 2), t[0], R(1, 0), R(1, 1), R(1, 2), t[1], R(2, 0), R(2, 1), R(2, 2),
                         t[2]);
    cv::Mat X;
    cv::triangulatePoints(P1, P2, l, r, X);
    X.convertTo(X, CV_64F);
    std::vector<cv::Point3d> out(l.size());
    for (int i = 0; i < X.cols; ++i) {
        const double w = X.at<double>(3, i);
        out[i] = {X.at<double>(0, i) / w, X.at<double>(1, i) / w, X.at<double>(2, i) / w};
    }
    return out;
}

Pose kabsch(const std::vector<cv::Point3d> &a, const std::vector<cv::Point3d> &b) {
    Vec3 ca{0, 0, 0}, cb{0, 0, 0};
    for (size_t i = 0; i < a.size(); ++i) {
        ca += Vec3(a[i]);
        cb += Vec3(b[i]);
    }
    ca *= 1.0 / a.size();
    cb *= 1.0 / b.size();
    Mat3 H = Mat3::zeros();
    for (size_t i = 0; i < a.size(); ++i) H += (Vec3(a[i]) - ca) * (Vec3(b[i]) - cb).t();
    cv::Matx31d w;
    Mat3 U, Vt;
    cv::SVD::compute(H, w, U, Vt, cv::SVD::FULL_UV);
    Mat3 D = Mat3::eye();
    D(2, 2) = cv::determinant(Vt.t() * U.t()) < 0 ? -1 : 1;
    Pose p;
    p.R = Vt.t() * D * U.t();
    p.t = cb - p.R * ca;
    return p;
}

}  // namespace p6v
