#include "fc/filters.hpp"
#include "test.hpp"

using namespace fc;

static constexpr float kFs = 2000.0f;

// Measured steady-state gain: run a sine through the filter, skip the transient, take the
// RMS ratio over a whole number of cycles.
template <class F>
static double measured_gain(F& f, float freq) {
    const int settle = 4000, n = static_cast<int>(kFs * 1.0f);  // 2 s settle, 1 s measure
    double in2 = 0, out2 = 0;
    for (int i = 0; i < settle + n; ++i) {
        const float x = std::sin(2.0f * kPi * freq * static_cast<float>(i) / kFs);
        const float y = f.apply(x);
        if (i >= settle) {
            in2 += static_cast<double>(x) * x;
            out2 += static_cast<double>(y) * y;
        }
    }
    return std::sqrt(out2 / in2);
}

static double db(double g) { return 20.0 * std::log10(g); }

TEST(filters, biquad_lowpass_response) {
    Biquad f;
    f.configure_lowpass(100.0f, kFs);
    const double g_dc = measured_gain(f, 5.0f);
    f.reset();
    const double g_fc = measured_gain(f, 100.0f);
    f.reset();
    const double g_10fc = measured_gain(f, 900.0f);
    NOTE("LPF 100 Hz: 5 Hz %.2f dB, 100 Hz %.2f dB, 900 Hz %.1f dB", db(g_dc), db(g_fc), db(g_10fc));
    CHECK_NEAR(db(g_dc), 0.0, 0.1);
    CHECK_NEAR(db(g_fc), -3.01, 0.25);  // Butterworth: -3 dB at cutoff
    CHECK(db(g_10fc) < -35.0);           // 2nd order: ~-40 dB/decade (bilinear adds more near Nyquist)
    // Analytic and measured agree.
    CHECK_NEAR(f.gain_at(100.0f, kFs), g_fc, 0.01);
}

TEST(filters, biquad_notch_response) {
    Biquad f;
    f.configure_notch(200.0f, kFs, 5.0f);
    const double g_c = measured_gain(f, 200.0f);
    f.reset();
    const double g_lo = measured_gain(f, 50.0f);
    f.reset();
    const double g_hi = measured_gain(f, 600.0f);
    NOTE("notch 200 Hz Q5: centre %.1f dB, 50 Hz %.2f dB, 600 Hz %.2f dB", db(g_c), db(g_lo), db(g_hi));
    CHECK(db(g_c) < -40.0);
    CHECK_NEAR(db(g_lo), 0.0, 0.3);
    CHECK_NEAR(db(g_hi), 0.0, 0.5);
    // -3 dB points at centre +/- bandwidth/2 = 200 +/- 20 Hz (approximately, after prewarp).
    CHECK_NEAR(db(f.gain_at(180.0f, kFs)), -3.0, 0.6);
}

TEST(filters, notch_retune_keeps_tracking) {
    // A notch following a sweeping tone keeps it suppressed.
    Biquad f;
    f.configure_notch(150.0f, kFs, 4.0f);
    double out2 = 0, in2 = 0;
    float phase = 0.0f;
    for (int i = 0; i < 8000; ++i) {
        const float freq = 150.0f + 100.0f * static_cast<float>(i) / 8000.0f;
        f.update_notch(freq, kFs, 4.0f);
        phase += 2.0f * kPi * freq / kFs;
        const float x = std::sin(phase);
        const float y = f.apply(x);
        if (i > 2000) {
            in2 += static_cast<double>(x) * x;
            out2 += static_cast<double>(y) * y;
        }
    }
    NOTE("swept tone through tracking notch: %.1f dB", db(std::sqrt(out2 / in2)));
    CHECK(db(std::sqrt(out2 / in2)) < -20.0);
}

TEST(filters, pt1_step) {
    Pt1 f;
    f.configure(10.0f, kFs);  // tau = 15.9 ms
    float y = 0;
    for (int i = 0; i < 32; ++i) y = f.apply(1.0f);  // 16 ms ~ one tau
    CHECK_NEAR(y, 0.63, 0.03);
}

TEST(filters, rpm_bank_bypass_below_min) {
    RpmNotchBank bank;
    bank.configure(kFs, 6.0f, 60.0f);
    const float hz[4] = {0, 0, 0, 0};
    bank.update(hz);
    const Vec3 v{1.0f, -2.0f, 3.0f};
    const Vec3 o = bank.apply(v);
    CHECK_NEAR(o.x, 1.0, 1e-6);
    CHECK_NEAR(o.z, 3.0, 1e-6);
}
