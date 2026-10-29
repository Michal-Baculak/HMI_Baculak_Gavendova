#pragma once

#include "local_mapper.hpp"

namespace navigation {

struct CostmapConfig {
    double robot_radius = 0.22;
    double hard_margin = 0.08;
    double soft_inflation = 1.0; // Extent beyond footprint + hard margin.
    double cost_decay = 3.0; // Exponential decay per meter.
};

struct Costmap {
    int width = 0;
    int height = 0;
    double resolution = 0.025;
    double origin_x = 0.0;
    double origin_y = 0.0;
    double timestamp = 0.0;
    double hard_radius = 0.3;
    double soft_inflation = 1.0;
    double cost_decay = 3.0;
    // Lower bounds on clearance for any robot-center point in each lookup cell.
    std::vector<float> obstacle_clearance;
    std::vector<float> clearance; // Includes unknown space and map boundary.
    std::vector<float> costs; // -1 unknown, 1 hard forbidden, [0,1) soft/free.

    // Unknown, outside-map, and nonfinite queries are always forbidden.
    float costAt(double x, double y, double extra_clearance = 0.0) const;
    bool isTraversable(double x, double y, double max_cost) const;
};

class CostmapBuilder {
public:
    explicit CostmapBuilder(const CostmapConfig& config = CostmapConfig());
    // Fixed geometry only: speed-dependent tolerance belongs to the planner.
    Costmap build(const OccupancyGrid& map) const;

private:
    CostmapConfig config_;
};

} // namespace navigation
