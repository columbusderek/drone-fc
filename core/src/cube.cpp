#include "p6v/cube.hpp"

#include <algorithm>
#include <cmath>
#include <opencv2/imgproc.hpp>

namespace p6v {
namespace {

double bilinear(const cv::Mat &g, double x, double y) {
    x = std::clamp(x, 0.0, g.cols - 1.001);
    y = std::clamp(y, 0.0, g.rows - 1.001);
    const int x0 = int(x), y0 = int(y);
    const double fx = x - x0, fy = y - y0;
    const float *a = g.ptr<float>(y0) + x0, *b = g.ptr<float>(y0 + 1) + x0;
    return (a[0] * (1 - fx) + a[1] * fx) * (1 - fy) + (b[0] * (1 - fx) + b[1] * fx) * fy;
}

// Gaussian over the slope profile, 0.5 px sigma in steps of 0.25 px (cube.py: SLOPE_KERNEL).
constexpr int kReach = 8;                        // samples, = 2 px
const std::array<double, 2 * kReach + 1> &slope_kernel() {
    static const auto kernel = [] {
        std::array<double, 2 * kReach + 1> k;
        double sum = 0;
        for (int i = 0; i <= 2 * kReach; ++i) sum += k[i] = std::exp(-0.5 * std::pow((i - kReach) * 0.25 / 0.5, 2));
        for (auto &v : k) v /= sum;
        return k;
    }();
    return kernel;
}

struct Line {
    cv::Point2d m, d;
};

Line fit_line(const std::vector<cv::Point2d> &p) {
    cv::Point2d m{0, 0};
    for (auto &q : p) m += q;
    m *= 1.0 / p.size();
    double xx = 0, xy = 0, yy = 0;
    for (auto &q : p) {
        const auto e = q - m;
        xx += e.x * e.x;
        xy += e.x * e.y;
        yy += e.y * e.y;
    }
    const double a = 0.5 * std::atan2(2 * xy, xx - yy);      // direction of largest spread
    return {m, {std::cos(a), std::sin(a)}};
}

}  // namespace

std::optional<Quad> refine_edges(const cv::Mat &gray, const Quad &quad, double search_px) {
    constexpr int kSamples = 16;
    double minx = 1e9, miny = 1e9, maxx = -1e9, maxy = -1e9;
    for (auto &c : quad) {
        minx = std::min(minx, c.x);
        maxx = std::max(maxx, c.x);
        miny = std::min(miny, c.y);
        maxy = std::max(maxy, c.y);
    }
    const double reach = kReach * 0.25;
    const int pad = int(search_px + reach) + 4;
    const int x0 = std::max(int(minx) - pad, 0), y0 = std::max(int(miny) - pad, 0);
    const int x1 = std::min(int(maxx) + pad + 2, gray.cols), y1 = std::min(int(maxy) + pad + 2, gray.rows);
    if (x1 - x0 < 3 || y1 - y0 < 3) return std::nullopt;
    cv::Mat g;
    cv::GaussianBlur(gray(cv::Rect(x0, y0, x1 - x0, y1 - y0)), g, {0, 0}, 0.7, 0,
                     cv::BORDER_REFLECT_101 | cv::BORDER_ISOLATED);
    g.convertTo(g, CV_32F);
    Quad q;
    cv::Point2d centre{0, 0};
    for (int k = 0; k < 4; ++k) {
        q[k] = quad[k] - cv::Point2d(x0, y0);
        centre += q[k] * 0.25;
    }
    const int n_off = int(std::lround(2 * (search_px + reach) / 0.25)) + 1;
    const auto &kernel = slope_kernel();
    std::vector<double> prof(n_off), d(n_off - 1 - 2 * kReach);
    std::vector<int> peaks;
    std::vector<cv::Point2d> pts;
    std::array<Line, 4> lines;
    for (int k = 0; k < 4; ++k) {
        const cv::Point2d a = q[k], b = q[(k + 1) % 4], e = b - a;
        const double len = cv::norm(e);
        if (len < 1e-9) return std::nullopt;
        cv::Point2d n{e.y / len, -e.x / len};
        if (((a + b) * 0.5 - centre).dot(n) < 0) n = -n;                   // outward
        pts.clear();
        for (int s = 0; s < kSamples; ++s) {
            const cv::Point2d p = a + (0.15 + 0.70 * s / (kSamples - 1)) * e;
            for (int i = 0; i < n_off; ++i) {
                const double o = -search_px - reach + 0.25 * i;
                prof[i] = bilinear(g, p.x + o * n.x, p.y + o * n.y);
            }
            for (size_t i = 0; i < d.size(); ++i) {
                d[i] = 0;
                for (int m = 0; m <= 2 * kReach; ++m) d[i] += kernel[m] * (prof[i + m + 1] - prof[i + m]);
            }
            // Nearest strong dark->bright step to the first estimate, not the strongest (see cube.py).
            peaks.clear();
            double strong = 0;
            const int nd = int(d.size());
            for (int j = 1; j < nd - 1; ++j)
                if (d[j] >= d[j - 1] && d[j] >= d[j + 1] && d[j] > 4) {
                    peaks.push_back(j);
                    strong = std::max(strong, d[j]);
                }
            if (peaks.empty()) continue;
            const double mid = (nd - 1) / 2.0;
            int best = -1;
            for (int j : peaks)
                if (d[j] >= 0.4 * strong && (best < 0 || std::abs(j - mid) < std::abs(best - mid))) best = j;
            const double den = d[best - 1] - 2 * d[best] + d[best + 1];
            const double sub = den < 0 ? 0.5 * (d[best - 1] - d[best + 1]) / den : 0.0;
            pts.push_back(p + (-search_px + 0.125 + (best + sub) * 0.25) * n);
        }
        if (pts.size() < kSamples / 2) return std::nullopt;
        lines[k] = fit_line(pts);
    }
    Quad out;
    double worst = 0;
    for (int k = 0; k < 4; ++k) {                                          // corner k = side k-1 x side k
        const Line &u = lines[(k + 3) % 4], &v = lines[k];
        const double det = -u.d.x * v.d.y + v.d.x * u.d.y;
        if (std::abs(det) < 1e-6) return std::nullopt;
        const cv::Point2d w = v.m - u.m;
        const cv::Point2d c = u.m + (-w.x * v.d.y + v.d.x * w.y) / det * u.d;
        worst = std::max({worst, std::abs(c.x - q[k].x), std::abs(c.y - q[k].y)});
        out[k] = c + cv::Point2d(x0, y0);
    }
    if (!(worst < search_px + 1)) return std::nullopt;
    return out;
}

// The 250-marker superset of the cube's 4x4 family: other markers in view (a ChArUco board) are then seen as such and
// can veto look-alikes.
CubeDetector::CubeDetector(std::set<int> ids)
    : ids_(std::move(ids)), dictionary_(cv::aruco::getPredefinedDictionary(cv::aruco::DICT_4X4_250)) {}

Detections CubeDetector::find(const cv::Mat &gray, bool subpix, const cv::Rect &area) const {
    cv::aruco::DetectorParameters p;
    p.cornerRefinementMethod = subpix ? cv::aruco::CORNER_REFINE_SUBPIX : cv::aruco::CORNER_REFINE_NONE;
    // The size limits are relative to the searched image: keep them the same in pixels.
    const double scale = double(std::max(gray.cols, gray.rows)) / std::max(area.width, area.height);
    p.minMarkerPerimeterRate *= scale;
    p.maxMarkerPerimeterRate *= scale;
    std::vector<std::vector<cv::Point2f>> corners;
    std::vector<int> ids;
    cv::aruco::ArucoDetector(dictionary_, p).detectMarkers(gray(area).clone(), corners, ids);
    std::vector<Quad> foreign;
    std::vector<std::pair<int, Quad>> cand;
    auto centre = [](const Quad &q) { return (q[0] + q[1] + q[2] + q[3]) * 0.25; };
    for (size_t i = 0; i < ids.size(); ++i) {
        Quad q;
        for (int k = 0; k < 4; ++k) q[k] = cv::Point2d(corners[i][k]) + cv::Point2d(area.x, area.y);
        if (ids_.count(ids[i])) cand.emplace_back(ids[i], q);
        else foreign.push_back(q);
    }
    Detections out;
    std::set<int> twice;
    for (auto &[id, q] : cand) {
        const double side = cv::norm(q[1] - q[0]);
        const auto c = centre(q);
        bool part_of_board = false;
        for (auto &f : foreign) {
            // A smaller one centred inside this marker is a misreading of its own pattern (id 190 inside id 3).
            const double dist = cv::norm(centre(f) - c);
            const bool inside = dist < 0.5 * side && cv::norm(f[1] - f[0]) < 0.7 * side;
            part_of_board |= dist < 2.5 * side && !inside;
        }
        if (part_of_board) continue;
        if (!out.emplace(id, q).second) twice.insert(id);
    }
    for (int id : twice) out.erase(id);                                    // ambiguous
    return out;
}

Detections CubeDetector::detect_in(const cv::Mat &gray, const cv::Rect &area) const {
    Detections out;
    std::vector<int> missed;
    for (auto &[id, q] : find(gray, false, area)) {
        if (auto r = refine_edges(gray, q)) out[id] = *r;
        else missed.push_back(id);
    }
    if (!missed.empty()) {
        const Detections sub = find(gray, true, area);
        for (int id : missed)
            if (auto it = sub.find(id); it != sub.end()) out[id] = refine_edges(gray, it->second).value_or(it->second);
    }
    return out;
}

Detections CubeDetector::detect(const cv::Mat &gray) const { return detect_in(gray, {0, 0, gray.cols, gray.rows}); }

Detections CubeDetector::detect_near(const cv::Mat &gray, const Detections &last) const {
    if (last.empty()) return detect(gray);
    double x0 = 1e9, y0 = 1e9, x1 = -1e9, y1 = -1e9, side = 0;
    for (auto &kv : last)
        for (int k = 0; k < 4; ++k) {
            const cv::Point2d p = kv.second[k];
            x0 = std::min(x0, p.x);
            x1 = std::max(x1, p.x);
            y0 = std::min(y0, p.y);
            y1 = std::max(y1, p.y);
            side = std::max(side, cv::norm(p - kv.second[(k + 1) % 4]));
        }
    const double m = std::max(40.0, side);                                 // movement between two frames
    cv::Rect area(cv::Point(int(x0 - m), int(y0 - m)), cv::Point(int(x1 + m) + 1, int(y1 + m) + 1));
    area &= cv::Rect(0, 0, gray.cols, gray.rows);
    if (area.width < 32 || area.height < 32) return detect(gray);
    Detections d = detect_in(gray, area), known;
    for (auto &kv : d)
        if (last.count(kv.first)) known.insert(kv);
    return known;
}

}  // namespace p6v
