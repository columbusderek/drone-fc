#include "fc/mixer.hpp"

#include <cmath>

namespace fc {

static Saturation sign_sat(float v) {
    return v > 0.0f ? Saturation::High : (v < 0.0f ? Saturation::Low : Saturation::None);
}

bool Mixer::configure(const MixerGeometry& g) {
    valid_ = false;
    for (int i = 0; i < kMotors; ++i) {
        thr_[i] = 0.0f;
        roll_[i] = pitch_[i] = yaw_[i] = 0.0f;
    }

    // Augmented matrix [B | I], Gauss-Jordan with partial pivoting. Rows of B: collective,
    // roll torque (-y), pitch torque (x), yaw torque (spin). Runs once at init.
    double a[4][8];
    for (int i = 0; i < 4; ++i) {
        const MotorPosition& m = g.motor[i];
        if (!(m.spin == 1.0f || m.spin == -1.0f)) return false;
        a[0][i] = 1.0;
        a[1][i] = -m.y;
        a[2][i] = m.x;
        a[3][i] = m.spin;
    }
    // Scale the torque rows to order 1 so the singularity test below is unit-free.
    for (int r = 1; r < 3; ++r) {
        double mx = 0.0;
        for (int c = 0; c < 4; ++c) mx = std::fmax(mx, std::fabs(a[r][c]));
        if (mx < 1e-6) return false;
        for (int c = 0; c < 4; ++c) a[r][c] /= mx;
    }
    for (int r = 0; r < 4; ++r)
        for (int c = 0; c < 4; ++c) a[r][4 + c] = (r == c) ? 1.0 : 0.0;

    for (int col = 0; col < 4; ++col) {
        int piv = col;
        for (int r = col + 1; r < 4; ++r)
            if (std::fabs(a[r][col]) > std::fabs(a[piv][col])) piv = r;
        if (std::fabs(a[piv][col]) < 1e-3) return false;  // cannot control some axis
        if (piv != col)
            for (int c = 0; c < 8; ++c) {
                const double t = a[col][c];
                a[col][c] = a[piv][c];
                a[piv][c] = t;
            }
        const double p = a[col][col];
        for (int c = 0; c < 8; ++c) a[col][c] /= p;
        for (int r = 0; r < 4; ++r) {
            if (r == col) continue;
            const double f = a[r][col];
            if (f == 0.0) continue;
            for (int c = 0; c < 8; ++c) a[r][c] -= f * a[col][c];
        }
    }

    // Inverse is a[motor][4 + axis]. Column 0 = collective, 1 = roll, 2 = pitch, 3 = yaw.
    double sum_thr = 0.0, max_axis[3] = {0.0, 0.0, 0.0};
    for (int i = 0; i < 4; ++i) {
        sum_thr += a[i][4];
        for (int k = 0; k < 3; ++k) max_axis[k] = std::fmax(max_axis[k], std::fabs(a[i][5 + k]));
    }
    if (sum_thr <= 0.0) return false;
    for (int i = 0; i < 4; ++i) {
        // Collective share must be positive for every motor (centre of mass inside the motors).
        if (a[i][4] <= 0.0) return false;
        thr_[i] = static_cast<float>(4.0 * a[i][4] / sum_thr);
        roll_[i] = static_cast<float>(a[i][5] / max_axis[0]);
        pitch_[i] = static_cast<float>(a[i][6] / max_axis[1]);
        yaw_[i] = static_cast<float>(a[i][7] / max_axis[2]);
    }
    valid_ = true;
    return true;
}

MixerOutput Mixer::mix(const MixerInput& in) const {
    MixerOutput out;
    if (!valid_) return out;  // all motors zero
    float roll = in.roll * kAxisScale;
    float pitch = in.pitch * kAxisScale;
    float yaw = in.yaw * kAxisScale;

    // 1. Roll and pitch.
    float rp[kMotors];
    float mn = 0.0f, mx = 0.0f;
    for (int i = 0; i < kMotors; ++i) {
        rp[i] = roll * roll_[i] + pitch * pitch_[i];
        if (i == 0 || rp[i] < mn) mn = rp[i];
        if (i == 0 || rp[i] > mx) mx = rp[i];
    }
    float rp_range = mx - mn;
    if (rp_range > 1.0f) {
        const float s = 1.0f / rp_range;
        for (float& v : rp) v *= s;
        out.sat_roll = sign_sat(in.roll);
        out.sat_pitch = sign_sat(in.pitch);
    }

    // 2. Yaw gets the headroom that is left: the largest |yaw| (up to the demand) that keeps the
    //    spread of every motor pair within the full range.
    if (yaw != 0.0f) {
        const float s = yaw > 0.0f ? 1.0f : -1.0f;
        float u = yaw * s;
        for (int i = 0; i < kMotors; ++i)
            for (int j = 0; j < kMotors; ++j) {
                const float dk = s * (yaw_[i] - yaw_[j]);
                if (dk <= 0.0f) continue;
                const float room = 1.0f - (rp[i] - rp[j]);
                const float lim = room > 0.0f ? room / dk : 0.0f;
                if (lim < u) u = lim;
            }
        if (u < yaw * s) out.sat_yaw = sign_sat(in.yaw);
        yaw = u * s;
    }

    // 3. Shift collective thrust (along the collective pattern) so every motor fits in [0, 1].
    float m[kMotors];
    float lo = -1e9f, hi = 1e9f;
    for (int i = 0; i < kMotors; ++i) {
        m[i] = rp[i] + yaw * yaw_[i];
        const float l = -m[i] / thr_[i];
        const float h = (1.0f - m[i]) / thr_[i];
        if (l > lo) lo = l;
        if (h < hi) hi = h;
    }
    float thr = in.throttle;
    if (lo <= hi) thr = clampf(thr, lo, hi);
    out.thrust_limited = thr != in.throttle;
    for (int i = 0; i < kMotors; ++i) out.motor[i] = clampf(m[i] + thr * thr_[i], 0.0f, 1.0f);
    return out;
}

}  // namespace fc
