#include "local_mapper.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>

namespace navigation {
namespace {
const float free_evidence = -0.4f;
const float hit_evidence = 0.85f;
const float evidence_limit = 3.0f;

bool validRay(const DeskewedRay& ray)
{
    return std::isfinite(ray.timestamp) && std::isfinite(ray.origin.x) &&
        std::isfinite(ray.origin.y) && std::isfinite(ray.endpoint.x) && std::isfinite(ray.endpoint.y);
}

// Liang-Barsky clipping prevents out-of-map returns from becoming edge obstacles.
bool clipRay(const OccupancyGrid& grid, Point2D& start, Point2D& end)
{
    const double epsilon = grid.resolution * 1e-6;
    const double dx = end.x - start.x;
    const double dy = end.y - start.y;
    const double p[] = {-dx, dx, -dy, dy};
    const double q[] = {start.x - grid.origin_x,
        grid.origin_x + grid.width * grid.resolution - epsilon - start.x,
        start.y - grid.origin_y,
        grid.origin_y + grid.height * grid.resolution - epsilon - start.y};
    double enter = 0.0;
    double leave = 1.0;
    for (int i = 0; i < 4; ++i) {
        if (p[i] == 0.0) {
            if (q[i] < 0.0) return false;
            continue;
        }
        const double fraction = q[i] / p[i];
        if (p[i] < 0.0) enter = std::max(enter, fraction);
        else leave = std::min(leave, fraction);
        if (enter > leave) return false;
    }
    end.x = start.x + leave * dx;
    end.y = start.y + leave * dy;
    start.x += enter * dx;
    start.y += enter * dy;
    return true;
}
}

bool OccupancyGrid::worldToCell(double x, double y, int& column, int& row) const
{
    if (!std::isfinite(x) || !std::isfinite(y)) return false;
    const double gx = (x - origin_x) / resolution;
    const double gy = (y - origin_y) / resolution;
    if (gx < 0 || gy < 0 || gx >= width || gy >= height) return false;
    column = static_cast<int>(std::floor(gx));
    row = static_cast<int>(std::floor(gy));
    return true;
}

LocalMapper::LocalMapper(const MapperConfig& config) : config_(config)
{
    if (!std::isfinite(config.size_meters) || !std::isfinite(config.resolution) ||
        !std::isfinite(config.observation_lifetime) || config.size_meters <= 0 ||
        config.resolution <= 0 || config.observation_lifetime <= 0) {
        throw std::invalid_argument("Map size, resolution, and lifetime must be finite and positive");
    }
    const double cells = std::ceil(config.size_meters / config.resolution);
    if (cells < 2 || cells > 1000) throw std::invalid_argument("Map side must contain 2 to 1000 cells");
    grid_.width = static_cast<int>(cells);
    grid_.height = grid_.width;
    grid_.resolution = config.resolution;
    grid_.cells.resize(grid_.width * grid_.height, CellState::Unknown);
    log_odds_.resize(grid_.cells.size());
    last_seen_.resize(grid_.cells.size());
    clear();
}

void LocalMapper::clear()
{
    std::fill(log_odds_.begin(), log_odds_.end(), 0.0f);
    std::fill(last_seen_.begin(), last_seen_.end(), -std::numeric_limits<double>::infinity());
    last_scan_time_ = -std::numeric_limits<double>::infinity();
    latest_time_ = -std::numeric_limits<double>::infinity();
    grid_.timestamp = 0.0;
    centered_ = false;
}

void LocalMapper::recenter(const Pose2D& center)
{
    const double origin_x = (std::floor(center.x / grid_.resolution) - grid_.width / 2) * grid_.resolution;
    const double origin_y = (std::floor(center.y / grid_.resolution) - grid_.height / 2) * grid_.resolution;
    const double delta_x = (origin_x - grid_.origin_x) / grid_.resolution;
    const double delta_y = (origin_y - grid_.origin_y) / grid_.resolution;
    if (centered_ && std::abs(delta_x) < std::max(1, grid_.width / 10) &&
        std::abs(delta_y) < std::max(1, grid_.height / 10)) return;

    std::vector<float> shifted_odds(log_odds_.size(), 0.0f);
    std::vector<double> shifted_times(last_seen_.size(), -std::numeric_limits<double>::infinity());
    if (centered_ && std::abs(delta_x) < grid_.width && std::abs(delta_y) < grid_.height) {
        const int shift_x = static_cast<int>(std::lround(delta_x));
        const int shift_y = static_cast<int>(std::lround(delta_y));
        for (int y = 0; y < grid_.height; ++y) {
            for (int x = 0; x < grid_.width; ++x) {
                const int old_x = x + shift_x;
                const int old_y = y + shift_y;
                if (old_x < 0 || old_y < 0 || old_x >= grid_.width || old_y >= grid_.height) continue;
                const int index = y * grid_.width + x;
                const int old_index = old_y * grid_.width + old_x;
                shifted_odds[index] = log_odds_[old_index];
                shifted_times[index] = last_seen_[old_index];
            }
        }
    }
    log_odds_.swap(shifted_odds);
    last_seen_.swap(shifted_times);
    grid_.origin_x = origin_x;
    grid_.origin_y = origin_y;
    centered_ = true;
}

void LocalMapper::expire(double timestamp)
{
    if (!std::isfinite(timestamp)) return;
    latest_time_ = std::max(latest_time_, timestamp);
    for (std::size_t i = 0; i < last_seen_.size(); ++i) {
        if (latest_time_ - last_seen_[i] > config_.observation_lifetime) {
            log_odds_[i] = 0.0f;
            last_seen_[i] = -std::numeric_limits<double>::infinity();
        }
    }
}

bool LocalMapper::integrate(const DeskewedScan& scan, const Pose2D& center)
{
    if (!std::isfinite(center.x) || !std::isfinite(center.y)) return false;
    double newest = -std::numeric_limits<double>::infinity();
    for (const DeskewedRay& ray : scan.rays) {
        if (validRay(ray)) newest = std::max(newest, ray.timestamp);
    }
    if (!std::isfinite(newest) || newest <= last_scan_time_) return false;
    recenter(center);
    expire(newest);
    std::vector<std::uint8_t> evidence(log_odds_.size(), 0);
    for (const DeskewedRay& ray : scan.rays) {
        if (!validRay(ray) || latest_time_ - ray.timestamp > config_.observation_lifetime) continue;
        Point2D start = ray.origin;
        Point2D end = ray.endpoint;
        int hit_x = 0;
        int hit_y = 0;
        const bool hit_inside = ray.hit && grid_.worldToCell(end.x, end.y, hit_x, hit_y);
        if (!clipRay(grid_, start, end)) continue;
        int x = 0;
        int y = 0;
        int end_x = 0;
        int end_y = 0;
        if (!grid_.worldToCell(start.x, start.y, x, y) || !grid_.worldToCell(end.x, end.y, end_x, end_y)) continue;
        const int dx = std::abs(end_x - x);
        const int dy = -std::abs(end_y - y);
        const int step_x = x < end_x ? 1 : -1;
        const int step_y = y < end_y ? 1 : -1;
        int error = dx + dy;
        while (true) {
            const int index = y * grid_.width + x;
            const bool is_hit = hit_inside && x == hit_x && y == hit_y;
            evidence[index] |= is_hit ? 2 : 1;
            last_seen_[index] = std::max(last_seen_[index], ray.timestamp);
            if (x == end_x && y == end_y) break;
            const int twice_error = 2 * error;
            if (twice_error >= dy) { error += dy; x += step_x; }
            if (twice_error <= dx) { error += dx; y += step_y; }
        }
    }
    for (std::size_t i = 0; i < evidence.size(); ++i) {
        if (evidence[i] == 0) continue;
        const float change = (evidence[i] & 2) ? hit_evidence : free_evidence;
        log_odds_[i] = std::max(-evidence_limit, std::min(evidence_limit, log_odds_[i] + change));
    }
    last_scan_time_ = newest;
    grid_.timestamp = newest;
    return true;
}

OccupancyGrid LocalMapper::snapshot() const
{
    OccupancyGrid result = grid_;
    for (std::size_t i = 0; i < log_odds_.size(); ++i) {
        result.cells[i] = CellState::Unknown;
        if (!std::isfinite(last_seen_[i])) continue;
        if (log_odds_[i] >= 0.2f) result.cells[i] = CellState::Occupied;
        else if (log_odds_[i] <= -0.2f) result.cells[i] = CellState::Free;
    }
    return result;
}

} // namespace navigation
