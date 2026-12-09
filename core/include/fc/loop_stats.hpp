// Timing statistics for a fixed-rate loop: period, jitter, execution time and CPU load.
//
// Units are whatever the board's timestamp counter counts: the STM32 build feeds CPU cycles
// from the DWT cycle counter (2.08 ns at 480 MHz), the tests feed microseconds. Timestamps are
// free-running uint32 counters and every difference is unsigned, so wrap-around is harmless as
// long as one period is shorter than the wrap (8.9 s at 480 MHz).
//
// Per loop step the board calls on_step(start, end): start = when the step began (interrupt
// entry), end = when it finished. Period = start - previous start. Jitter = |period - nominal|.
// A period above 1.5 x nominal counts as an overrun (at least one tick was missed).
//
// No heap, no floating point: the same code runs in the 2 kHz interrupt.
#pragma once

#include <cstdint>

namespace fc {

class LoopStats {
public:
    struct Window {
        uint32_t steps = 0;        // on_step calls
        uint32_t periods = 0;      // periods measured (steps minus the very first one)
        uint32_t period_min = 0;   // valid when periods > 0
        uint32_t period_max = 0;
        uint32_t jitter_max = 0;   // largest |period - nominal|
        uint32_t over_limit = 0;   // periods whose jitter exceeded the limit
        uint32_t overruns = 0;     // periods longer than 1.5 x nominal
        uint32_t exec_max = 0;     // longest step
        uint64_t exec_sum = 0;
        uint64_t period_sum = 0;

        uint32_t exec_mean() const { return steps ? static_cast<uint32_t>(exec_sum / steps) : 0u; }
        // Share of the loop period spent in the step, in 0.1 % (exec time / elapsed time).
        uint32_t load_permille() const {
            return period_sum ? static_cast<uint32_t>(exec_sum * 1000u / period_sum) : 0u;
        }
    };

    // nominal_period and jitter_limit in counter units.
    void configure(uint32_t nominal_period, uint32_t jitter_limit);

    void on_step(uint32_t start, uint32_t end);

    // The current reporting window, and everything since configure().
    const Window& window() const { return window_; }
    const Window& total() const { return total_; }

    // Returns the current window and starts a new one. The totals keep running.
    Window take_window();

    uint32_t nominal() const { return nominal_; }
    uint32_t jitter_limit() const { return limit_; }

private:
    void add_period(Window& w, uint32_t period, uint32_t jitter) const;

    uint32_t nominal_ = 0;
    uint32_t limit_ = 0;
    uint32_t overrun_threshold_ = 0;
    uint32_t last_start_ = 0;
    bool have_last_ = false;
    Window window_;
    Window total_;
};

}  // namespace fc
