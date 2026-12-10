#include <cstring>

#include "fc/loop_stats.hpp"
#include "fc/text.hpp"
#include "test.hpp"

using namespace fc;

// Advance the clock by dt, then log one step of length exec (keeps the order well defined).
static void step(LoopStats& s, uint32_t& t, uint32_t dt, uint32_t exec) {
    t += dt;
    s.on_step(t, t + exec);
}

TEST(loop_stats, steady_loop_has_no_jitter) {
    LoopStats s;
    s.configure(500, 5);
    for (uint32_t i = 0; i < 2000; ++i) s.on_step(i * 500u, i * 500u + 20u);
    const auto& w = s.window();
    CHECK(w.steps == 2000);
    CHECK(w.periods == 1999);
    CHECK(w.period_min == 500);
    CHECK(w.period_max == 500);
    CHECK(w.jitter_max == 0);
    CHECK(w.over_limit == 0);
    CHECK(w.overruns == 0);
    CHECK(w.exec_max == 20);
    CHECK(w.exec_mean() == 20);
    CHECK(w.load_permille() == 40);  // 20 of 500
}

TEST(loop_stats, late_and_early_ticks) {
    LoopStats s;
    s.configure(500, 5);
    uint32_t t = 0;
    s.on_step(t, t + 10);
    step(s, t, 503, 10);  // 3 late: within the limit
    step(s, t, 491, 10);  // 9 early: over the limit
    step(s, t, 507, 10);  // 7 late: over the limit
    const auto& w = s.window();
    CHECK(w.period_min == 491);
    CHECK(w.period_max == 507);
    CHECK(w.jitter_max == 9);
    CHECK(w.over_limit == 2);
    CHECK(w.overruns == 0);
}

TEST(loop_stats, missed_tick_is_an_overrun) {
    LoopStats s;
    s.configure(500, 5);
    uint32_t t = 0;
    s.on_step(t, t + 10);
    step(s, t, 500, 10);
    step(s, t, 1000, 10);  // one tick missed
    step(s, t, 750, 10);   // exactly 1.5 x: not an overrun
    step(s, t, 751, 10);   // just over
    CHECK(s.window().overruns == 2);
    CHECK(s.window().jitter_max == 500);
}

TEST(loop_stats, counter_wrap_is_harmless) {
    LoopStats s;
    s.configure(500, 5);
    uint32_t t = 0xFFFFFFFFu - 1200u;  // wraps during the run
    for (int i = 0; i < 10; ++i, t += 500u) s.on_step(t, t + 30u);
    CHECK(s.window().period_min == 500);
    CHECK(s.window().period_max == 500);
    CHECK(s.window().exec_max == 30);
    CHECK(s.window().overruns == 0);
}

TEST(loop_stats, window_resets_totals_keep_running) {
    LoopStats s;
    s.configure(500, 5);
    uint32_t t = 0;
    for (int i = 0; i < 100; ++i, t += 500u) s.on_step(t, t + 10u);
    step(s, t, 20u, 400u);  // a slow, late step in the first window: start 520 after the last
    const LoopStats::Window first = s.take_window();
    CHECK(first.steps == 101);
    CHECK(first.exec_max == 400);
    CHECK(first.jitter_max == 20);
    CHECK(s.window().steps == 0);
    // Second window: steady again, and the first period is measured across the boundary.
    t += 500u;
    for (int i = 0; i < 50; ++i, t += 500u) s.on_step(t, t + 10u);
    CHECK(s.window().steps == 50);
    CHECK(s.window().periods == 50);
    CHECK(s.window().jitter_max == 0);
    CHECK(s.window().exec_max == 10);
    CHECK(s.total().steps == 151);
    CHECK(s.total().exec_max == 400);
    CHECK(s.total().jitter_max == 20);
}

TEST(loop_stats, empty_window_reports_zero) {
    LoopStats s;
    s.configure(500, 5);
    CHECK(s.window().exec_mean() == 0);
    CHECK(s.window().load_permille() == 0);
    s.on_step(100, 120);
    CHECK(s.window().periods == 0);
    CHECK(s.window().load_permille() == 0);
}

TEST(loop_stats, text_formatting) {
    Text<64> t;
    t.str("a=").u32(0).ch(' ').u32(4294967295u).ch(' ').i32(-2147483647 - 1);
    CHECK(std::strcmp(t.c_str(), "a=0 4294967295 -2147483648") == 0);
    t.clear().fixed(1234, 3).ch(' ').fixed(5, 3).ch(' ').fixed(-1500, 3).ch(' ').fixed(42, 0);
    CHECK(std::strcmp(t.c_str(), "1.234 0.005 -1.500 42") == 0);
    CHECK(!t.truncated());
    t.clear().hex(0x2003u, 4).ch(' ').hex(0xDEADBEEFu).ch(' ').hex(0xAu, 2);
    CHECK(std::strcmp(t.c_str(), "2003 DEADBEEF 0A") == 0);
    Text<6> small;
    small.str("123456789");
    CHECK(std::strcmp(small.c_str(), "12345") == 0);
    CHECK(small.truncated());
    CHECK(small.size() == 5);
}
