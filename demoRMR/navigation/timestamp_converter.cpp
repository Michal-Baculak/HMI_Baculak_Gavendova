#include "timestamp_converter.hpp"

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
}

} // namespace navigation
