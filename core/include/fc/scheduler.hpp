// Fixed-rate cooperative scheduler. The base tick is the 2 kHz gyro data-ready; every task
// runs on an integer divider of it, with a phase so slow tasks do not pile onto one tick.
// No heap: tasks live in a fixed array, callbacks are plain function pointers + context.
//
// It also measures each task's execution time with an injected microsecond clock and counts
// base-tick overruns (tick period longer than 1.5 x nominal).
#pragma once

#include <cstdint>

namespace fc {

class RateScheduler {
public:
    static constexpr int kMaxTasks = 12;
    using TaskFn = void (*)(void* ctx);
    using ClockFn = uint32_t (*)();

    struct Task {
        TaskFn fn = nullptr;
        void* ctx = nullptr;
        const char* name = "";
        uint16_t divider = 1;
        uint16_t phase = 0;
        uint32_t runs = 0;
        uint32_t last_us = 0;
        uint32_t max_us = 0;
    };

    void configure(uint32_t base_hz, ClockFn clock = nullptr) {
        base_hz_ = base_hz;
        period_us_ = 1000000u / base_hz;
        clock_ = clock;
    }
    // rate_hz must divide base_hz. Returns the task index or -1.
    int add(const char* name, uint32_t rate_hz, uint16_t phase, TaskFn fn, void* ctx);

    // Called once per base tick with the tick's timestamp.
    void tick(uint32_t now_us);

    int task_count() const { return n_; }
    const Task& task(int i) const { return tasks_[i]; }
    uint32_t ticks() const { return ticks_; }
    uint32_t overruns() const { return overruns_; }
    uint16_t consecutive_overruns() const { return consecutive_overruns_; }
    uint32_t base_hz() const { return base_hz_; }

private:
    Task tasks_[kMaxTasks];
    int n_ = 0;
    uint32_t base_hz_ = 2000, period_us_ = 500;
    ClockFn clock_ = nullptr;
    uint32_t ticks_ = 0;
    uint32_t last_tick_us_ = 0;
    uint32_t overruns_ = 0;
    uint16_t consecutive_overruns_ = 0;
};

}  // namespace fc
