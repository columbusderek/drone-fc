#include "fc/loop_stats.hpp"

#include <initializer_list>

namespace fc {

void LoopStats::configure(uint32_t nominal_period, uint32_t jitter_limit) {
    nominal_ = nominal_period;
    limit_ = jitter_limit;
    overrun_threshold_ = nominal_period + nominal_period / 2u;
    have_last_ = false;
    window_ = Window{};
    total_ = Window{};
}

void LoopStats::add_period(Window& w, uint32_t period, uint32_t jitter) const {
    if (w.periods == 0 || period < w.period_min) w.period_min = period;
    if (w.periods == 0 || period > w.period_max) w.period_max = period;
    ++w.periods;
    w.period_sum += period;
    if (jitter > w.jitter_max) w.jitter_max = jitter;
    if (jitter > limit_) ++w.over_limit;
    if (period > overrun_threshold_) ++w.overruns;
}

void LoopStats::on_step(uint32_t start, uint32_t end) {
    const uint32_t exec = end - start;
    for (Window* w : {&window_, &total_}) {
        ++w->steps;
        w->exec_sum += exec;
        if (exec > w->exec_max) w->exec_max = exec;
    }
    if (have_last_) {
        const uint32_t period = start - last_start_;
        const uint32_t jitter = period > nominal_ ? period - nominal_ : nominal_ - period;
        add_period(window_, period, jitter);
        add_period(total_, period, jitter);
    }
    last_start_ = start;
    have_last_ = true;
}

LoopStats::Window LoopStats::take_window() {
    const Window w = window_;
    window_ = Window{};
    return w;
}

}  // namespace fc
