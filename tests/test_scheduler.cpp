#include "fc/scheduler.hpp"
#include "test.hpp"

using namespace fc;

static int g_counts[3];
static uint32_t g_ticks_seen[3][4];
static RateScheduler* g_sched;
static void count0(void*) { g_ticks_seen[0][g_counts[0]++ % 4] = g_sched->ticks(); }
static void count1(void*) { g_ticks_seen[1][g_counts[1]++ % 4] = g_sched->ticks(); }
static void count2(void*) { g_ticks_seen[2][g_counts[2]++ % 4] = g_sched->ticks(); }

TEST(scheduler, rates_and_phases) {
    RateScheduler s;
    g_sched = &s;
    s.configure(2000);
    g_counts[0] = g_counts[1] = g_counts[2] = 0;
    CHECK(s.add("500", 500, 0, &count0, nullptr) == 0);
    CHECK(s.add("100", 100, 1, &count1, nullptr) == 1);
    CHECK(s.add("10", 10, 3, &count2, nullptr) == 2);
    for (uint32_t i = 0; i < 2000; ++i) s.tick(i * 500u);  // 1 s
    CHECK(g_counts[0] == 500);
    CHECK(g_counts[1] == 100);
    CHECK(g_counts[2] == 10);
    CHECK(s.task(1).runs == 100);
    // Phases: the 100 Hz task runs on ticks = 1 mod 20, never together with the 500 Hz one.
    CHECK(g_ticks_seen[1][0] % 20 == 1);
    CHECK(g_ticks_seen[0][0] % 4 == 0);
    CHECK(s.overruns() == 0);
}

TEST(scheduler, rejects_bad_rates) {
    RateScheduler s;
    s.configure(2000);
    CHECK(s.add("x", 300, 0, &count0, nullptr) == -1);  // does not divide 2000
    CHECK(s.add("x", 4000, 0, &count0, nullptr) == -1);
    CHECK(s.add("x", 0, 0, &count0, nullptr) == -1);
    CHECK(s.add("x", 100, 0, nullptr, nullptr) == -1);
}

TEST(scheduler, counts_overruns) {
    RateScheduler s;
    s.configure(2000);
    uint32_t t = 0;
    s.tick(t);
    for (int i = 0; i < 10; ++i) s.tick(t += 500);
    for (int i = 0; i < 3; ++i) s.tick(t += 900);  // three late ticks
    CHECK(s.overruns() == 3);
    CHECK(s.consecutive_overruns() == 3);
    s.tick(t += 500);
    CHECK(s.consecutive_overruns() == 0);
}
