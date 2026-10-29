#include "costmap.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>

namespace navigation {
namespace {
const double infinity = std::numeric_limits<double>::infinity();

// Exact 1D squared-distance transform: lower envelope of parabolas
// (query - site)^2 + input[site]. Finite sites only, so empty lines stay infinite.
void transformLine(const std::vector<double>& input, std::vector<double>& output)
{
    const int size = static_cast<int>(input.size());
    std::vector<int> sites(size);
    std::vector<double> starts(size);
    int count = 0;
    for (int query = 0; query < size; ++query) {
        if (!std::isfinite(input[query])) continue;
        double crossing = -infinity;
        while (count > 0) {
            const int previous = sites[count - 1];
            crossing = (input[query] + static_cast<double>(query) * query -
                input[previous] - static_cast<double>(previous) * previous) / (2.0 * (query - previous));
            if (crossing > starts[count - 1]) break;
            --count;
        }
        if (count == 0) crossing = -infinity;
        sites[count] = query;
        starts[count] = crossing;
        ++count;
    }
    output.assign(size, infinity);
    if (count == 0) return;
    int best = 0;
    for (int query = 0; query < size; ++query) {
        while (best + 1 < count && starts[best + 1] < query) ++best;
        const double delta = query - sites[best];
        output[query] = delta * delta + input[sites[best]];
    }
}

std::vector<double> squaredDistances(const OccupancyGrid& map, bool include_unknown)
{
    std::vector<double> distances(map.cells.size(), infinity);
    std::vector<double> input;
    std::vector<double> output;
    input.resize(map.width);
    for (int y = 0; y < map.height; ++y) {
        for (int x = 0; x < map.width; ++x) {
            const CellState cell = map.cells[y * map.width + x];
            const bool seed = cell == CellState::Occupied || (include_unknown && cell == CellState::Unknown);
            input[x] = seed ? 0.0 : infinity;
        }
        transformLine(input, output);
        for (int x = 0; x < map.width; ++x) distances[y * map.width + x] = output[x];
    }
    input.resize(map.height);
    for (int x = 0; x < map.width; ++x) {
        for (int y = 0; y < map.height; ++y) input[y] = distances[y * map.width + x];
        transformLine(input, output);
        for (int y = 0; y < map.height; ++y) distances[y * map.width + x] = output[y];
    }
    return distances;
}
}

float Costmap::costAt(double x, double y, double extra_clearance) const
{
    if (!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(extra_clearance) ||
        extra_clearance < 0 || resolution <= 0) return 1.0f;
    const double column = (x - origin_x) / resolution;
    const double row = (y - origin_y) / resolution;
    if (column < 0 || row < 0 || column >= width || row >= height) return 1.0f;
    const std::size_t index = static_cast<int>(std::floor(row)) * width + static_cast<int>(std::floor(column));
    if (index >= costs.size() || costs[index] < 0) return 1.0f;
    if (extra_clearance == 0) return costs[index];
    if (index >= clearance.size() || index >= obstacle_clearance.size() ||
        clearance[index] - extra_clearance <= hard_radius) return 1.0f;
    const double gap = obstacle_clearance[index] - extra_clearance - hard_radius;
    if (gap >= soft_inflation) return 0.0f;
    return std::min(std::nextafter(1.0f, 0.0f), static_cast<float>(std::exp(-cost_decay * gap)));
}

bool Costmap::isTraversable(double x, double y, double max_cost) const
{
    if (!std::isfinite(max_cost) || max_cost < 0 || max_cost > 1) return false;
    const float cost = costAt(x, y);
    return cost < 1.0f && cost <= max_cost;
}

CostmapBuilder::CostmapBuilder(const CostmapConfig& config) : config_(config)
{
    if (!std::isfinite(config.robot_radius) || config.robot_radius <= 0 ||
        !std::isfinite(config.hard_margin) || config.hard_margin < 0 ||
        !std::isfinite(config.soft_inflation) || config.soft_inflation < 0 ||
        !std::isfinite(config.cost_decay) || config.cost_decay <= 0) {
        throw std::invalid_argument("Costmap radius, margins, and decay are invalid");
    }
}

Costmap CostmapBuilder::build(const OccupancyGrid& map) const
{
    if (map.width == 0 && map.height == 0 && map.cells.empty()) return Costmap();
    if (map.width <= 0 || map.height <= 0 || !std::isfinite(map.resolution) || map.resolution <= 0 ||
        !std::isfinite(map.origin_x) || !std::isfinite(map.origin_y) ||
        map.cells.size() != static_cast<std::size_t>(map.width) * map.height) {
        throw std::invalid_argument("Invalid occupancy grid geometry");
    }
    Costmap result;
    result.width = map.width;
    result.height = map.height;
    result.resolution = map.resolution;
    result.origin_x = map.origin_x;
    result.origin_y = map.origin_y;
    result.timestamp = map.timestamp;
    result.hard_radius = config_.robot_radius + config_.hard_margin;
    result.soft_inflation = config_.soft_inflation;
    result.cost_decay = config_.cost_decay;
    result.costs.resize(map.cells.size());
    result.observed_cells = map.cells;
    result.obstacle_clearance.resize(map.cells.size());
    result.clearance.resize(map.cells.size());
    const std::vector<double> obstacle_distance = squaredDistances(map, false);
    const std::vector<double> forbidden_distance = squaredDistances(map, true);
    // One half-diagonal for obstacle cell area and one for any query within its cell.
    const double cell_diagonal = std::sqrt(2.0) * map.resolution;
    const double hard_radius = config_.robot_radius + config_.hard_margin;
    for (int y = 0; y < map.height; ++y) {
        for (int x = 0; x < map.width; ++x) {
            const int index = y * map.width + x;
            const double obstacle = std::max(0.0, std::sqrt(obstacle_distance[index]) * map.resolution - cell_diagonal);
            const double forbidden = std::max(0.0, std::sqrt(forbidden_distance[index]) * map.resolution - cell_diagonal);
            const double boundary = std::max(0.0, map.resolution *
                std::min(std::min(x + 0.5, map.width - x - 0.5),
                         std::min(y + 0.5, map.height - y - 0.5)) - cell_diagonal / 2.0);
            const double clearance = std::min(forbidden, boundary);
            result.obstacle_clearance[index] = static_cast<float>(obstacle);
            result.clearance[index] = static_cast<float>(clearance);
            if (map.cells[index] == CellState::Unknown) result.costs[index] = -1.0f;
            else if (clearance <= hard_radius) result.costs[index] = 1.0f;
            else if (obstacle - hard_radius < config_.soft_inflation) {
                // Keep every positive soft cost below the hard-forbidden sentinel.
                result.costs[index] = std::min(std::nextafter(1.0f, 0.0f),
                    static_cast<float>(std::exp(-config_.cost_decay * (obstacle - hard_radius))));
            } else result.costs[index] = 0.0f;
        }
    }
    return result;
}

} // namespace navigation
