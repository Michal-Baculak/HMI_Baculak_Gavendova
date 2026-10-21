#pragma once

#include "types.hpp"

namespace navigation {

enum class CellState : std::uint8_t { Unknown, Free, Occupied };

struct OccupancyGrid {
    int width = 0;
    int height = 0;
    double resolution = 0.05;
    double origin_x = 0.0; // Lower-left cell corner, in odom.
    double origin_y = 0.0;
    double timestamp = 0.0; // Most recent integrated scan, not snapshot creation time.
    std::vector<CellState> cells; // Row-major; y increases upward in odom.

    bool worldToCell(double x, double y, int& column, int& row) const;
};

struct MapperConfig {
    double size_meters = 10.0;
    double resolution = 0.05;
    double observation_lifetime = 5.0;
};

class LocalMapper {
public:
    explicit LocalMapper(const MapperConfig& config = MapperConfig());
    // Input must be deskewed odom-frame rays. Older/duplicate scans are ignored.
    // Free/occupied evidence is applied once per cell per scan; hits win conflicts.
    bool integrate(const DeskewedScan& scan, const Pose2D& center);
    void expire(double timestamp);
    void clear();
    OccupancyGrid snapshot() const;

private:
    void recenter(const Pose2D& center);
    MapperConfig config_;
    OccupancyGrid grid_;
    std::vector<float> log_odds_;
    std::vector<double> last_seen_;
    bool centered_ = false;
    double last_scan_time_;
    double latest_time_;
};

} // namespace navigation
