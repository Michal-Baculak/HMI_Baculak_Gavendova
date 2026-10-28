#pragma once

#include <cstdint>

namespace navigation {

// One instance shared by both streams. Assumes a common 32-bit acquisition clock.
// Samples must be less than half a counter period from the newest observed sample.
class TimestampConverter {
public:
    explicit TimestampConverter(double seconds_per_tick);
    double toSeconds(std::uint32_t timestamp);
    // Reject clock discontinuities without changing the shared clock anchor.
    // Host time is monotonic receive time in seconds, shared by both streams.
    bool toSecondsChecked(std::uint32_t timestamp, double host_time, double& seconds);
    void reset();

private:
    double seconds_per_tick_;
    bool initialized_ = false;
    std::uint32_t newest_raw_ = 0;
    std::int64_t newest_ticks_ = 0;
    bool checked_initialized_ = false;
    double checked_seconds_ = 0;
    double checked_host_time_ = 0;
};

} // namespace navigation
