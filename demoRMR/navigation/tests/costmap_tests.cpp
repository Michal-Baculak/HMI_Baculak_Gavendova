#include "costmap.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <iostream>
#include <limits>
#include <stdexcept>

using namespace navigation;

namespace {
void check(bool condition, const char* message)
{
    if (!condition) throw std::runtime_error(message);
}

OccupancyGrid freeMap(int width = 100, int height = 100, double resolution = 0.1)
{
    OccupancyGrid map;
    map.width = width;
    map.height = height;
    map.resolution = resolution;
    map.cells.assign(width * height, CellState::Free);
    return map;
}

void testDistanceTransformAgainstBruteForce()
{
    OccupancyGrid map = freeMap(31, 23, 0.05);
    for (int i = 0; i < 12; ++i) map.cells[((i * 7) % map.height) * map.width + (i * 13) % map.width] = CellState::Occupied;
    map.cells[11 * map.width + 16] = CellState::Unknown;
    const Costmap costs = CostmapBuilder().build(map);
    for (int y = 0; y < map.height; ++y) {
        for (int x = 0; x < map.width; ++x) {
            double obstacle = std::numeric_limits<double>::infinity();
            double forbidden = obstacle;
            for (int sy = 0; sy < map.height; ++sy) {
                for (int sx = 0; sx < map.width; ++sx) {
                    const CellState state = map.cells[sy * map.width + sx];
                    if (state == CellState::Free) continue;
                    const double distance = std::hypot(x - sx, y - sy) * map.resolution;
                    forbidden = std::min(forbidden, distance);
                    if (state == CellState::Occupied) obstacle = std::min(obstacle, distance);
                }
            }
            const double diagonal = std::sqrt(2.0) * map.resolution;
            obstacle = std::max(0.0, obstacle - diagonal);
            forbidden = std::max(0.0, forbidden - diagonal);
            const double boundary = std::max(0.0, map.resolution *
                std::min(std::min(x + 0.5, map.width - x - 0.5),
                         std::min(y + 0.5, map.height - y - 0.5)) - diagonal / 2.0);
            check(std::abs(costs.obstacle_clearance[y * map.width + x] - obstacle) < 1e-6,
                  "Exact distance transform must match exhaustive nearest-obstacle calculation");
            check(std::abs(costs.clearance[y * map.width + x] - std::min(forbidden, boundary)) < 1e-6,
                  "Forbidden clearance must include unknown space and map boundary");
        }
    }
}

void testInflationAndTolerance()
{
    OccupancyGrid map = freeMap();
    map.origin_x = -5;
    map.origin_y = -5;
    map.timestamp = 12.5;
    map.cells[50 * map.width + 50] = CellState::Occupied;
    map.cells[20 * map.width + 20] = CellState::Unknown;
    CostmapConfig config;
    config.robot_radius = 0.2;
    config.hard_margin = 0;
    config.soft_inflation = 2;
    config.cost_decay = 2;
    const Costmap costs = CostmapBuilder(config).build(map);
    check(costs.timestamp == 12.5 && costs.origin_x == -5, "Preserve map frame and acquisition time");
    check(costs.costAt(0.05, 0.05) == 1, "Obstacle always forbidden");
    check(costs.costAt(0.35, 0.05) == 1, "Include footprint and conservative cell area");
    const float soft = costs.costAt(0.75, 0.05);
    check(soft > 0.15 && soft < 0.8, "Soft inflation has intermediate cost");
    check(costs.isTraversable(0.75, 0.05, 0.8), "Low-speed tolerance may accept soft region");
    check(!costs.isTraversable(0.75, 0.05, 0.15), "High-speed tolerance rejects the same fixed map cell");
    check(!costs.isTraversable(0.05, 0.05, 1), "Cost threshold cannot admit hard collision");
    check(costs.costAt(3.05, 0.05) == 0, "Soft inflation ends at configured extent");
    check(costs.costAt(-2.95, -2.95) == 1, "Unknown cells are forbidden to queries");
    check(costs.costAt(-2.65, -2.95) == 1, "Robot footprint cannot overlap unknown space");
    check(costs.costs[20 * map.width + 20] == -1, "Keep unknown distinct for display");
    check(costs.costAt(-4.95, 0.05) == 1, "Robot footprint cannot cross map boundary");
    check(costs.costAt(-5.01, 0) == 1 && costs.costAt(5, 0) == 1, "Outside map is forbidden");
    check(costs.costAt(std::numeric_limits<double>::quiet_NaN(), 0) == 1, "Nonfinite queries are forbidden");

    config.hard_margin = 0.6;
    check(CostmapBuilder(config).build(map).costAt(0.75, 0.05) == 1, "Margin increases hard inflation");
    config.hard_margin = 0;
    config.soft_inflation = 0;
    check(CostmapBuilder(config).build(map).costAt(0.75, 0.05) == 0, "Zero soft extent preserves hard geometry only");
}

void testEmptyMapsAndValidation()
{
    CostmapBuilder builder;
    check(builder.build(OccupancyGrid()).costs.empty(), "Default empty map");
    OccupancyGrid map = freeMap();
    const Costmap free = builder.build(map);
    check(std::isinf(free.obstacle_clearance[50 * map.width + 50]), "No obstacle gives infinite obstacle distance");
    check(free.costAt(5, 5) == 0, "Known free room interior");
    map.cells.assign(map.cells.size(), CellState::Unknown);
    const Costmap unknown = builder.build(map);
    for (float cost : unknown.costs) check(cost == -1, "Entirely unknown map remains unknown");
    map.cells.pop_back();
    bool rejected = false;
    try { builder.build(map); } catch (const std::invalid_argument&) { rejected = true; }
    check(rejected, "Reject mismatched grid dimensions");
    CostmapConfig config;
    config.cost_decay = 0;
    rejected = false;
    try { CostmapBuilder invalid(config); } catch (const std::invalid_argument&) { rejected = true; }
    check(rejected, "Reject nonpositive decay");
}

void benchmarkDefaultSize()
{
    OccupancyGrid map = freeMap(200, 200, 0.05);
    for (int y = 30; y < 170; ++y) map.cells[y * map.width + 130] = CellState::Occupied;
    CostmapBuilder builder;
    const auto start = std::chrono::steady_clock::now();
    for (int i = 0; i < 10; ++i) check(!builder.build(map).costs.empty(), "Benchmark map");
    const double milliseconds = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - start).count() / 10;
    std::cout << "200x200 costmap mean build time (this build/machine): " << milliseconds << " ms\n";
}
}

int main()
{
    try {
        testDistanceTransformAgainstBruteForce();
        testInflationAndTolerance();
        testEmptyMapsAndValidation();
        benchmarkDefaultSize();
        std::cout << "Distance field, fixed inflation, unknown-space, and cost-query checks passed.\n";
    } catch (const std::exception& error) {
        std::cerr << error.what() << '\n';
        return 1;
    }
    return 0;
}
