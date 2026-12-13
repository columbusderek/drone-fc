#include "p6v/track.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <opencv2/calib3d.hpp>

namespace p6v {
namespace {

std::set<int> keys(const CubeModel &m) {
    std::set<int> s;
    for (auto &kv : m) s.insert(kv.first);
    return s;
}

std::vector<int> keys(const Detections &d) {
    std::vector<int> v;
    for (auto &kv : d) v.push_back(kv.first);
    return v;
}

std::vector<int> common(const StereoDetections &d) {
    std::vector<int> v;
    for (auto &kv : d.l)
        if (d.r.count(kv.first)) v.push_back(kv.first);
    return v;
}

size_t count_ids(const StereoDetections &d) { return d.l.size() + d.r.size() - common(d).size(); }

Detections only(const Detections &d, const std::vector<int> &ids) {
    Detections o;
    for (int i : ids)
        if (auto it = d.find(i); it != d.end()) o.insert(*it);
    return o;
}

Vec3 centre(const Corners3 &c) { return (Vec3(c[0]) + Vec3(c[1]) + Vec3(c[2]) + Vec3(c[3])) * 0.25; }

double cost(const std::vector<cv::Vec2d> &r) {
    double s = 0;
    for (auto &e : r) s += e.dot(e);
    return s;
}

}  // namespace

CubeTracker::CubeTracker(StereoRig rig, CubeModel model, TrackerOptions options)
    : rig_(std::move(rig)), model_(std::move(model)), opt_(options), detector_(keys(model_)) {}

StereoDetections CubeTracker::detect_pair(const cv::Mat &left, const cv::Mat &right) const {
    auto r = std::async(std::launch::async, [&] { return detector_.detect(right); });
    StereoDetections d;
    d.l = detector_.detect(left);
    d.r = r.get();
    return d;
}

StereoDetections CubeTracker::detect_next(const cv::Mat &left, const cv::Mat &right, bool restart) {
    if (restart) {
        if (refresh_.valid()) refresh_.get();                             // of an older scene: drop it
        last_ = {};
    }
    if (last_.l.empty() && last_.r.empty()) {
        frame_ = 0;
        return last_ = detect_pair(left, right);
    }
    if (refresh_.valid() && refresh_.wait_for(std::chrono::seconds(0)) == std::future_status::ready) {
        const StereoDetections found = refresh_.get();                    // a few frames old: a place to look
        last_.l.insert(found.l.begin(), found.l.end());
        last_.r.insert(found.r.begin(), found.r.end());
    }
    auto eye = [&](const cv::Mat &img, const Detections &last) {
        Detections d = detector_.detect_near(img, last);
        return d.empty() ? detector_.detect(img) : d;                     // all lost: no pose without it, so wait
    };
    auto r = std::async(std::launch::async, [&] { return eye(right, last_.r); });
    StereoDetections d;
    d.l = eye(left, last_.l);
    d.r = r.get();
    const bool lost = d.l.size() < last_.l.size() || d.r.size() < last_.r.size();
    if ((lost || ++frame_ >= opt_.full_every) && !refresh_.valid()) {
        frame_ = 0;
        refresh_ = std::async(std::launch::async, [this, l = left.clone(), r = right.clone()] {
            return StereoDetections{detector_.detect(l), detector_.detect(r)};
        });
    }
    return last_ = d;
}

bool CubeTracker::initial(const StereoDetections &d, Pose &T, std::string &method) const {
    const auto both = common(d);
    if (!both.empty()) {
        std::vector<cv::Point2d> l, r;
        std::vector<cv::Point3d> m;
        for (int i : both) {
            const Quad &ql = d.l.at(i), &qr = d.r.at(i);
            const Corners3 &c = model_.at(i);
            l.insert(l.end(), ql.begin(), ql.end());
            r.insert(r.end(), qr.begin(), qr.end());
            m.insert(m.end(), c.begin(), c.end());
        }
        T = kabsch(m, triangulate(rig_, rig_.left.undistort_normalized(l), rig_.right.undistort_normalized(r)));
        method = "stereo";
        return true;
    }
    const bool left = d.l.size() >= d.r.size();
    const Detections &e = left ? d.l : d.r;
    const Camera &cam = left ? rig_.left : rig_.right;
    if (e.empty()) return false;
    std::vector<cv::Point3d> obj;
    std::vector<cv::Point2d> img;
    for (auto &[i, q] : e) {
        const Corners3 &c = model_.at(i);
        obj.insert(obj.end(), c.begin(), c.end());
        img.insert(img.end(), q.begin(), q.end());
    }
    Vec3 rv, tv;
    if (!cv::solvePnP(obj, img, cam.K, cam.dist, rv, tv, false, e.size() == 1 ? cv::SOLVEPNP_IPPE : cv::SOLVEPNP_SQPNP))
        return false;
    T = Pose::from_rvec(rv, tv);
    if (!left) T = rig_.T_rl.inv() * T;
    method = left ? "pnp-L" : "pnp-R";
    return true;
}

// Levenberg-Marquardt on the reprojection error of all corners in both eyes, over (rvec, tvec) of T_left_target.
CubeTracker::Fit CubeTracker::refine(const Pose &T0, const StereoDetections &d, int iters) const {
    using Vec6 = cv::Matx<double, 6, 1>;
    using Mat6 = cv::Matx<double, 6, 6>;
    std::vector<cv::Point3d> M[2];
    std::vector<cv::Point2d> x[2];
    for (int e = 0; e < 2; ++e)
        for (auto &[i, q] : e ? d.r : d.l) {
            const Corners3 &c = model_.at(i);
            M[e].insert(M[e].end(), c.begin(), c.end());
            x[e].insert(x[e].end(), q.begin(), q.end());
        }
    const Vec3 rv_rl = rig_.T_rl.rvec();
    // Residuals r, and the normal equations A = J'J, g = J'r.
    auto evaluate = [&](const Vec3 &rv, const Vec3 &tv, std::vector<cv::Vec2d> &r, Mat6 &A, Vec6 &g) {
        r.clear();
        A = Mat6::zeros();
        g = Vec6::zeros();
        for (int e = 0; e < 2; ++e) {
            if (M[e].empty()) continue;
            Vec3 rvc = rv, tvc = tv;
            Mat3 drdr = Mat3::eye(), drdt = Mat3::zeros(), dtdr = Mat3::zeros(), dtdt = Mat3::eye(), u1, u2, u3, u4;
            if (e) cv::composeRT(rv, tv, rv_rl, rig_.T_rl.t, rvc, tvc, drdr, drdt, u1, u2, dtdr, dtdt, u3, u4);
            std::vector<cv::Point2d> px;
            cv::Mat J;
            const Camera &cam = e ? rig_.right : rig_.left;
            cv::projectPoints(M[e], rvc, tvc, cam.K, cam.dist, px, J);
            for (size_t k = 0; k < px.size(); ++k) {
                const cv::Vec2d res(px[k].x - x[e][k].x, px[k].y - x[e][k].y);
                r.push_back(res);
                for (int c = 0; c < 2; ++c) {
                    const double *j = J.ptr<double>(int(2 * k) + c);
                    const cv::Matx13d jr(j[0], j[1], j[2]), jt(j[3], j[4], j[5]);
                    const cv::Matx13d a = jr * drdr + jt * dtdr, b = jr * drdt + jt * dtdt;
                    const double v[6] = {a(0), a(1), a(2), b(0), b(1), b(2)};
                    for (int p = 0; p < 6; ++p) {
                        g(p) += v[p] * res[c];
                        for (int q = 0; q < 6; ++q) A(p, q) += v[p] * v[q];
                    }
                }
            }
        }
    };
    Vec3 rv = T0.rvec(), tv = T0.t;
    std::vector<cv::Vec2d> r, r2;
    Mat6 A, A2;
    Vec6 g, g2;
    evaluate(rv, tv, r, A, g);
    double c = cost(r), lam = 1e-3;
    bool done = false;
    for (int it = 0; it < iters && !done; ++it) {
        for (;;) {
            Mat6 H = A;
            for (int i = 0; i < 6; ++i) H(i, i) += lam * (A(i, i) + 1e-12);
            const Vec6 s = H.solve(g, cv::DECOMP_LU) * -1.0;
            const Vec3 rv2 = rv + Vec3(s(0), s(1), s(2)), tv2 = tv + Vec3(s(3), s(4), s(5));
            evaluate(rv2, tv2, r2, A2, g2);
            const double c2 = cost(r2);
            if (c2 <= c) {
                double step = 0;
                for (int i = 0; i < 6; ++i) step = std::max(step, std::abs(s(i)));
                done = c - c2 < 1e-12 * std::max(c, 1e-12) || step < 1e-12;
                rv = rv2;
                tv = tv2;
                A = A2;
                g = g2;
                c = c2;
                r.swap(r2);
                lam = std::max(lam / 10, 1e-9);
                break;
            }
            lam *= 10;
            if (!(lam <= 1e8)) return {Pose::from_rvec(rv, tv), r};
        }
    }
    return {Pose::from_rvec(rv, tv), r};
}

Detections CubeTracker::visible(const Pose &T, const Detections &d) const {
    Detections keep;
    for (auto &[i, q] : d) {
        const Corners3 &m = model_.at(i);
        const Vec3 c = T * centre(m);
        const Vec3 n = T.R * Vec3(m[3] - m[0]).cross(Vec3(m[1] - m[0]));
        if (-n.dot(c) / (cv::norm(n) * cv::norm(c)) >= opt_.min_view_cos) keep[i] = q;
    }
    return keep;
}

double CubeTracker::marker_rms(const Pose &T, const Camera &cam, int id, const Quad &q) const {
    const Corners3 &m = model_.at(id);
    const auto px = cam.project(T, {m.begin(), m.end()});
    double s = 0;
    for (int k = 0; k < 4; ++k) s += (px[k] - q[k]).dot(px[k] - q[k]);
    return std::sqrt(s / 4);
}

double CubeTracker::marker_fit(const Pose &T, int id, const StereoDetections &d) const {
    const auto r = refine(T, {only(d.l, {id}), only(d.r, {id})}, 10).r;
    return std::sqrt(cost(r) / r.size());
}

StereoDetections CubeTracker::gate(const Pose &T, const StereoDetections &d) const {
    const auto both = common(d);
    if (count_ids(d) < 2 || both.empty()) return d;
    std::vector<int> bad;
    for (int i : both)
        if (marker_fit(T, i, d) > opt_.marker_gate_px) bad.push_back(i);
    if (bad.size() == count_ids(d)) return d;              // nothing better: keep all, the residual will tell
    StereoDetections o = d;
    for (int i : bad) {
        o.l.erase(i);
        o.r.erase(i);
    }
    return o;
}

CubePose CubeTracker::estimate(const StereoDetections &d) const {
    CubePose p;
    if (d.l.empty() && d.r.empty()) {
        p.reason = "no cube markers";
        return p;
    }
    Pose T;
    if (!initial(d, T, p.method)) {
        p.ids_l = keys(d.l);
        p.ids_r = keys(d.r);
        p.reason = "initial pose failed";
        return p;
    }
    StereoDetections u{visible(T, d.l), visible(rig_.T_rl * T, d.r)};
    if (u.l.empty() && u.r.empty()) u = d;
    u = gate(T, u);
    if (opt_.stereo_only)                                   // a marker in one eye only flickers and adds little
        if (const auto both = common(u); !both.empty()) u = {only(u.l, both), only(u.r, both)};
    Fit f = refine(T, u);
    while (u.l.size() + u.r.size() > 1) {                   // prune the worst marker over the gate
        double worst = -1;
        int id = -1;
        bool left = true;
        for (int e = 0; e < 2; ++e)
            for (auto &[i, q] : e ? u.r : u.l) {
                const double m = e ? marker_rms(rig_.T_rl * f.T, rig_.right, i, q) : marker_rms(f.T, rig_.left, i, q);
                if (m > worst) {
                    worst = m;
                    id = i;
                    left = e == 0;
                }
            }
        if (!(worst > opt_.joint_gate_px)) break;
        if (opt_.stereo_only && !common(u).empty()) {
            if (count_ids(u) == 1) break;                   // the last marker: keep both eyes
            u.l.erase(id);
            u.r.erase(id);
        } else {
            (left ? u.l : u.r).erase(id);
        }
        f = refine(f.T, u);
    }
    p.has_pose = true;
    p.T_left_target = f.T;
    for (auto &e : f.r) p.max_px = std::max(p.max_px, cv::norm(e));
    p.rms_px = std::sqrt(cost(f.r) / f.r.size());
    p.ok = p.rms_px < 2.0;
    const bool stereo = !common(u).empty();
    if (!p.ok) {
        p.reason = cv::format("residual %.2f px", p.rms_px);
    } else if (!stereo && !opt_.allow_mono) {
        p.ok = false;
        p.reason = "one eye only";
    }
    p.ids_l = keys(u.l);
    p.ids_r = keys(u.r);
    p.n_corners = int(f.r.size());
    if (!stereo) p.method = "mono";
    return p;
}

}  // namespace p6v
