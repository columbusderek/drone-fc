#include "fc/scheduler.hpp"

namespace fc {

int RateScheduler::add(const char* name, uint32_t rate_hz, uint16_t phase, TaskFn fn, void* ctx) {
    if (n_ >= kMaxTasks || fn == nullptr || rate_hz == 0 || rate_hz > base_hz_ || base_hz_ % rate_hz != 0) {
        return -1;
    }
    Task& t = tasks_[n_];
    t = Task{};
    t.fn = fn;
    t.ctx = ctx;
    t.name = name;
    t.divider = static_cast<uint16_t>(base_hz_ / rate_hz);
    t.phase = static_cast<uint16_t>(phase % t.divider);
    return n_++;
}

void RateScheduler::tick(uint32_t now_us) {
    if (ticks_ > 0) {
        const uint32_t dt = now_us - last_tick_us_;
        if (dt > period_us_ + period_us_ / 2) {
            ++overruns_;
            if (consecutive_overruns_ < 0xFFFF) ++consecutive_overruns_;
        } else {
            consecutive_overruns_ = 0;
        }
    }
    last_tick_us_ = now_us;

    for (int i = 0; i < n_; ++i) {
        Task& t = tasks_[i];
        if ((ticks_ % t.divider) != t.phase) continue;
        const uint32_t t0 = clock_ ? clock_() : 0;
        t.fn(t.ctx);
        if (clock_) {
            t.last_us = clock_() - t0;
            if (t.last_us > t.max_us) t.max_us = t.last_us;
        }
        ++t.runs;
    }
    ++ticks_;
}

}  // namespace fc
