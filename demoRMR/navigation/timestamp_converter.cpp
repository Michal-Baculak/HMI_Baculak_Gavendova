#include "timestamp_converter.hpp"
#include "../parameters.h"

#include <cmath>
#include <stdexcept>

namespace navigation {

TimestampConverter::TimestampConverter(double seconds_per_tick)
    : seconds_per_tick_(seconds_per_tick)
{
    if (!std::isfinite(seconds_per_tick) || seconds_per_tick <= 0.0) {
        throw std::invalid_argument("Timestamp tick duration must be finite and positive");
    }
}

double TimestampConverter::toSeconds(std::uint32_t timestamp)
{
    if (!initialized_) {
        initialized_ = true;
        newest_raw_ = timestamp;
        return 0.0;
    }

    // Unsigned subtraction is defined across wraparound; convert explicitly to
    // the nearest signed difference without implementation-defined signed casts.
    const std::uint32_t difference = timestamp - newest_raw_;
    std::int64_t delta = difference;
    if (difference >= 0x80000000u) {
        delta -= 0x100000000LL;
    }
    const std::int64_t ticks = newest_ticks_ + delta;
    if (ticks > newest_ticks_) {
        newest_raw_ = timestamp;
        newest_ticks_ = ticks;
    }
    return static_cast<double>(ticks) * seconds_per_tick_;
}

void TimestampConverter::reset()
{
    initialized_ = false;
    newest_raw_ = 0;
    newest_ticks_ = 0;
    checked_initialized_ = false;
}

bool TimestampConverter::toSecondsChecked(std::uint32_t timestamp, double host_time, double& seconds)
{
    if (!std::isfinite(host_time)) return false;
    TimestampConverter candidate = *this;
    const double converted = candidate.toSeconds(timestamp);
    if (checked_initialized_) {
        const double acquisition_delta = converted - checked_seconds_;
        const double host_delta = host_time - checked_host_time_;
        // Allow delayed scans and transport jitter, but not a minutes-long jump
        // in a packet received milliseconds later. Real host pauses remain valid.
        if (std::abs(acquisition_delta - host_delta) > parameters::timing::clock_max_skew) return false;
    }
    if (!checked_initialized_ || converted > checked_seconds_) {
        candidate.checked_initialized_ = true;
        candidate.checked_seconds_ = converted;
        candidate.checked_host_time_ = host_time;
    }
    *this = candidate;
    seconds = converted;
    return true;
}

} // namespace navigation
