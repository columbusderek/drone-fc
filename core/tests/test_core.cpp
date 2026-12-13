// Round trips on synthetic data (plan Steps 0 and 6). No test framework: CHECK prints and counts failures.
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <opencv2/imgproc.hpp>
#include <random>

#include "p6v/track.hpp"

using namespace p6v;
static int failures = 0;
#define CHECK(c)                                              \
    do {                                                      \
        if (!(c)) {                                           \
            std::printf("FAIL line %d: %s\n", __LINE__, #c);  \
            ++failures;                                       \
        }                                                     \
    } while (0)

static StereoRig rig() {
    StereoRig r;
    r.left.K = Mat3(912.8, 0, 630.5, 0, 913.6, 395.5, 0, 0, 1);
    r.left.dist = {0.049, -0.077, -8e-5, 5.5e-4, 0.013};
    r.right.K = Mat3(916.1, 0, 629.8, 0, 916.5, 403.9, 0, 0, 1);
    r.right.dist = {0.047, -0.069, -1.6e-4, 9.3e-4, 0.007};
    r.T_rl = Pose::from_rvec({0.001, -0.0045, 0.0021}, {-0.14998, -2e-5, -3e-4});
    return r;
}

static CubeModel cube() {                                   // 50 mm cube, 40 mm markers (p6v/cube.py FACES)
    const Vec3 faces[5][2] = {{{1, 0, 0}, {0, 0, 1}},
                              {{-1, 0, 0}, {0, 0, 1}},
                              {{0, 1, 0}, {0, 0, 1}},
                              {{0, -1, 0}, {0, 0, 1}},
                              {{0, 0, -1}, {1, 0, 0}}};
    CubeModel m;
    for (int i = 0; i < 5; ++i) {
        const Vec3 n = faces[i][0], u = faces[i][1], r = u.cross(n), c = n * 0.025;
        const Vec3 p[4] = {c + 0.02 * (u - r), c + 0.02 * (u + r), c + 0.02 * (r - u), c - 0.02 * (r + u)};
        for (int k = 0; k < 4; ++k) m[i][k] = cv::Point3d(p[k]);
    }
    return m;
}

static double mm(const Pose &a, const Pose &b) { return 1000 * cv::norm(a.t - b.t); }
static double deg(const Pose &a, const Pose &b) { return rotation_angle(a.R.t() * b.R) * 180 / CV_PI; }

static StereoDetections see(const StereoRig &r, const CubeModel &m, const Pose &T, double noise, std::mt19937 &g) {
    std::normal_distribution<double> N(0, 1);
    StereoDetections d;
    for (int e = 0; e < 2; ++e) {
        const Pose Tc = e ? r.T_rl * T : T;
        for (auto &[i, c] : m) {
            const Vec3 n = Tc.R * Vec3(c[3] - c[0]).cross(Vec3(c[1] - c[0]));
            const Vec3 p = Tc * ((Vec3(c[0]) + Vec3(c[2])) * 0.5);
            if (-n.dot(p) / cv::norm(n) / cv::norm(p) < 0.25) continue;
            const auto px = (e ? r.right : r.left).project(Tc, {c.begin(), c.end()});
            for (int k = 0; k < 4; ++k) {
                const double a = N(g), b = N(g);
                (e ? d.r : d.l)[i][k] = px[k] + noise * cv::Point2d(a, b);
            }
        }
    }
    return d;
}

int main() {
    std::mt19937 g(1);
    std::uniform_real_distribution<double> U(-1, 1);
    const StereoRig r = rig();
    const CubeModel m = cube();

    // Poses: inverse and rotation vector.
    for (int i = 0; i < 20; ++i) {
        const Pose T = Pose::from_rvec({2 * U(g), U(g), U(g)}, {U(g), U(g), U(g)}), I = T * T.inv();
        CHECK(cv::norm(I.t) < 1e-12 && rotation_angle(I.R) < 1e-7);
        CHECK(mm(Pose::from_rvec(T.rvec(), T.t), T) < 1e-9 && deg(Pose::from_rvec(T.rvec(), T.t), T) < 1e-5);
    }

    // Projection -> undistortion -> triangulation gives the points back; Kabsch gives the pose back.
    std::vector<cv::Point3d> P, Q;
    for (int i = 0; i < 50; ++i) P.emplace_back(0.2 * U(g), 0.15 * U(g), 0.7 + 0.3 * U(g));
    const auto X = triangulate(r, r.left.undistort_normalized(r.left.project({}, P)),
                               r.right.undistort_normalized(r.right.project(r.T_rl, P)));
    for (size_t i = 0; i < P.size(); ++i) CHECK(cv::norm(X[i] - P[i]) < 1e-6);
    const Pose T = Pose::from_rvec({0.3, -0.9, 0.4}, {0.1, 0.2, 0.3});
    for (auto &p : P) Q.push_back(cv::Point3d(T * Vec3(p)));
    CHECK(mm(kabsch(P, Q), T) < 1e-9 && deg(kabsch(P, Q), T) < 1e-5);

    // Cube pose: exact corners, then 0.05 px noise.
    const CubeTracker tr(r, m, {});
    int seen = 0;
    for (int i = 0; i < 60; ++i) {
        const Pose C = Pose::from_rvec({3 * U(g), 2 * U(g), 2 * U(g)}, {0.08 * U(g), 0.05 * U(g), 0.6 + 0.1 * U(g)});
        const auto d0 = see(r, m, C, 0, g);
        bool stereo = false;
        for (auto &kv : d0.l) stereo |= d0.r.count(kv.first) > 0;
        if (!stereo) continue;
        ++seen;
        const auto p = tr.estimate(d0);
        CHECK(p.ok && mm(p.T_left_target, C) < 1e-4 && deg(p.T_left_target, C) < 1e-3 && p.rms_px < 1e-4);
        const auto q = tr.estimate(see(r, m, C, 0.05, g));
        CHECK(q.ok && mm(q.T_left_target, C) < 0.3);
    }
    CHECK(seen > 30);

    // One eye only, and nothing seen: refused with a reason.
    auto one = see(r, m, Pose::from_rvec({0.4, -0.6, 0.2}, {0.03, -0.02, 0.6}), 0, g);
    one.r.clear();
    CHECK(!tr.estimate(one).ok && tr.estimate(one).reason == "one eye only");
    CHECK(!tr.estimate({}).ok);

    // A marker pushed 3 px out of shape in one eye is left out; the others still give the pose.
    const Pose C = Pose::from_rvec({0.44, -0.61, 0.17}, {0.03, -0.02, 0.5});
    auto bad = see(r, m, C, 0, g);
    CHECK(bad.l.size() >= 2 && bad.r.count(bad.l.begin()->first));
    const int id = bad.l.begin()->first;
    for (int k = 0; k < 4; ++k) bad.l[id][k] += cv::Point2d(0, k % 2 ? 3 : -3);
    const auto pb = tr.estimate(bad);
    CHECK(pb.ok && mm(pb.T_left_target, C) < 1e-3);
    CHECK(std::find(pb.ids_l.begin(), pb.ids_l.end(), id) == pb.ids_l.end());

    // Marker finding: one drawn marker, whole image and near the last place.
    cv::Mat mk, img;
    cv::aruco::generateImageMarker(cv::aruco::getPredefinedDictionary(cv::aruco::DICT_4X4_50), 1, 200, mk);
    cv::copyMakeBorder(mk, mk, 50, 50, 50, 50, cv::BORDER_CONSTANT, 255);
    const cv::Point2f src[4] = {{50, 50}, {250, 50}, {250, 250}, {50, 250}};
    const cv::Point2f dst[4] = {{600, 400}, {672, 412}, {676, 482}, {598, 471}};
    cv::warpPerspective(mk, img, cv::getPerspectiveTransform(src, dst), {1280, 800}, cv::INTER_LINEAR,
                        cv::BORDER_CONSTANT, 128);
    const CubeDetector det({0, 1, 2, 3, 4});
    const auto full = det.detect(img);
    CHECK(full.size() == 1 && full.count(1));
    if (full.count(1)) {
        for (int k = 0; k < 4; ++k) CHECK(cv::norm(full.at(1)[k] - cv::Point2d(dst[k])) < 1.0);
        const auto near = det.detect_near(img, full);
        CHECK(near.count(1));
        if (near.count(1))
            for (int k = 0; k < 4; ++k) CHECK(cv::norm(near.at(1)[k] - full.at(1)[k]) < 1e-9);
    }
    CHECK(det.detect(cv::Mat(800, 1280, CV_8U, cv::Scalar(100))).empty());

    if (failures) std::printf("%d check(s) failed\n", failures);
    else std::printf("all core checks passed\n");
    return failures != 0;
}
