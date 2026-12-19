#pragma once

#include <core/clock.hpp>
#include <cstdint>
#include <zephyr/kernel.h>

namespace skywalker::core {

struct CycleTick {
    TimeUs now_us = 0;
    std::uint64_t now_ms = 0;
    TimeUs dt_us = 0;
    bool dt_valid = false;
};

class PeriodicLoop {
public:
    using CycleTick = core::CycleTick;

    explicit PeriodicLoop(TimeUs period_us)
        : period_ticks_(period_us ? k_us_to_ticks_ceil64(period_us) : 1), deadline_(k_uptime_ticks()) {
    }

    CycleTick beginCycle(TimeUs max_valid_dt_us) {
        const auto now = monotonicTimeUs();
        const auto dt = have_previous_ && now > previous_cycle_us_ ? now - previous_cycle_us_ : 0;
        previous_cycle_us_ = now;
        have_previous_ = true;
        return {.now_us = now, .now_ms = now / 1000, .dt_us = dt, .dt_valid = dt > 0 && dt <= max_valid_dt_us};
    }

    void sleepUntilNext() {
        deadline_ += period_ticks_;
        const auto ticks = k_uptime_ticks();
        // Skip missed periods while keeping the original phase.
        if (deadline_ <= ticks)
            deadline_ += ((ticks - deadline_) / period_ticks_ + 1) * period_ticks_;
        k_sleep(K_TIMEOUT_ABS_TICKS(deadline_));
    }

private:
    const std::int64_t period_ticks_;
    std::int64_t deadline_;
    TimeUs previous_cycle_us_ = 0;
    bool have_previous_ = false;
};

inline std::uint32_t ageMs(const Stamp &stamp, TimeUs now_us) noexcept {
    if (!stamp.valid || now_us < stamp.time_us)
        return UINT32_MAX;
    const auto age = (now_us - stamp.time_us) / 1000;
    return age > UINT32_MAX ? UINT32_MAX : static_cast<std::uint32_t>(age);
}

} // namespace skywalker::core
