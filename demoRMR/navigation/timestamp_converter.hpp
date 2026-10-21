#pragma once

#include <cstdint>

namespace navigation {

// One instance shared by both streams. Assumes a common 32-bit acquisition clock.
// Samples must be less than half a counter period from the newest observed sample.
class TimestampConverter {
public:
    explicit TimestampConverter(double seconds_per_tick);
    double toSeconds(std::uint32_t timestamp);
    void reset();

private:
    double seconds_per_tick_;
    bool initialized_ = false;
    std::uint32_t newest_raw_ = 0;
    std::int64_t newest_ticks_ = 0;
};

} // namespace navigation
