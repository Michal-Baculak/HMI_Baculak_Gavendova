#include "hard_escape.hpp"
#include <algorithm>
#include <cmath>
#include <chrono>

namespace navigation {
namespace {
double distance(const Pose2D& pose, double x, double y)
{
    return std::hypot(pose.x - x, pose.y - y);
}

double segmentDistance(const Pose2D& from, const Pose2D& to, double x, double y)
{
    const double dx = to.x - from.x;
    const double dy = to.y - from.y;
    const double length_squared = dx * dx + dy * dy;
    double fraction = 0;
    if (length_squared > 0) fraction = std::max(0.0, std::min(1.0,
        ((x - from.x) * dx + (y - from.y) * dy) / length_squared));
    return std::hypot(x - from.x - fraction * dx, y - from.y - fraction * dy);
}

// Use the same conservative cell-area allowance as the normal costmap.
// Each initially overlapping occupied cell may only get farther away. Once an
// overlap is cleared it cannot be re-entered. Unknown cells never get an exception.
bool escapeStep(const Pose2D& initial, const Pose2D& from, const Pose2D& to,
    const Costmap& map, double& overlap)
{
    const double radius = map.hard_radius + std::sqrt(2.0) * map.resolution;
    const double min_x = std::min(from.x, to.x) - radius;
    const double min_y = std::min(from.y, to.y) - radius;
    const double max_x = std::max(from.x, to.x) + radius;
    const double max_y = std::max(from.y, to.y) + radius;
    if (min_x < map.origin_x || min_y < map.origin_y ||
        max_x >= map.origin_x + map.width * map.resolution ||
        max_y >= map.origin_y + map.height * map.resolution) return false;
    const int x0 = static_cast<int>((min_x - map.origin_x) / map.resolution);
    const int y0 = static_cast<int>((min_y - map.origin_y) / map.resolution);
    const int x1 = static_cast<int>((max_x - map.origin_x) / map.resolution);
    const int y1 = static_cast<int>((max_y - map.origin_y) / map.resolution);
    overlap = 0;
    for (int y = y0; y <= y1; ++y) {
        for (int x = x0; x <= x1; ++x) {
            const CellState cell = map.observed_cells[y * map.width + x];
            if (cell == CellState::Free) continue;
            const double world_x = map.origin_x + (x + 0.5) * map.resolution;
            const double world_y = map.origin_y + (y + 0.5) * map.resolution;
            const double swept_distance = segmentDistance(from, to, world_x, world_y);
            const bool existing = cell == CellState::Occupied && distance(initial, world_x, world_y) < radius;
            const double allowed_distance = existing ? std::min(radius, distance(from, world_x, world_y)) : radius;
            if (swept_distance < allowed_distance - 1e-9) return false;
            if (cell == CellState::Occupied) overlap += std::max(0.0, radius - distance(to, world_x, world_y));
        }
    }
    return true;
}
}

bool safeHardEscapeCommand(const RobotState& state, const VelocityCommand& command,
    const Costmap& map, const MotionLimits& limits, double reaction_time)
{
    if (!parameters::escape::enabled || !validControllerInput(state, command, limits, map, parameters::escape::check_step) ||
        !std::isfinite(reaction_time) || reaction_time < 0 || reaction_time > 2 ||
        map.width <= 0 || map.height <= 0 || !std::isfinite(map.resolution) ||
        !std::isfinite(map.origin_x) || !std::isfinite(map.origin_y) ||
        !std::isfinite(map.hard_radius) || map.hard_radius <= 0 ||
        map.observed_cells.size() != map.costs.size() ||
        map.observed_cells.size() != static_cast<std::size_t>(map.width) * map.height || map.resolution <= 0 ||
        std::abs(command.linear) > parameters::escape::max_linear + 1e-9 ||
        std::abs(command.angular) > parameters::escape::max_angular + 1e-9 ||
        std::abs(state.linear_velocity) > parameters::escape::max_measured_linear ||
        std::abs(state.angular_velocity) > parameters::escape::max_measured_angular) return false;
    const auto bounded = boundedCommand(command, limits);
    if (std::abs(bounded.linear - command.linear) > 1e-9 || std::abs(bounded.angular - command.angular) > 1e-9) return false;
    const int x = static_cast<int>(std::floor((state.pose.x - map.origin_x) / map.resolution));
    const int y = static_cast<int>(std::floor((state.pose.y - map.origin_y) / map.resolution));
    if (x < 0 || y < 0 || x >= map.width || y >= map.height ||
        map.observed_cells[y * map.width + x] != CellState::Free) return false;
    double initial_overlap = 0;
    if (!escapeStep(state.pose, state.pose, state.pose, map, initial_overlap)) return false;
    if (map.costAt(state.pose.x, state.pose.y) >= 1 && initial_overlap <= 0) {
        // The cell-wide conservative cost can remain hard just after the actual
        // pose clears our envelope. Permit that occupied-obstacle discretization
        // case, but never a hard cost caused solely by unknown/boundary clearance.
        const std::size_t index = y * map.width + x;
        if (map.obstacle_clearance.size() != map.costs.size() || map.obstacle_clearance[index] > map.hard_radius) return false;
    }
    RobotState current = state;
    double final_overlap = initial_overlap;
    const double stop_time = std::max(std::max(std::abs(state.linear_velocity), parameters::escape::max_linear) / limits.braking,
        std::max(std::abs(state.angular_velocity), parameters::escape::max_angular) / limits.angular_acceleration) + parameters::escape::check_step;
    const double duration = reaction_time + stop_time;
    for (double time = 0; time < duration; time += parameters::escape::check_step) {
        const double dt = std::min(parameters::escape::check_step, duration - time);
        const auto target = time < reaction_time ? command : VelocityCommand();
        const auto next = advanceMotion(current, target, limits, dt);
        if (!escapeStep(state.pose, current.pose, next.pose, map, final_overlap)) return false;
        current = next;
    }
    if (std::abs(command.linear) > 1e-6 && initial_overlap > 0 && final_overlap >= initial_overlap - 1e-9) return false;
    return std::abs(current.linear_velocity) < 1e-6 && std::abs(current.angular_velocity) < 1e-6;
}

ControllerResult hardEscapePlan(const RobotState& state, const VelocityCommand& intent,
    const VelocityCommand& previous_command, const MotionLimits& limits, const Costmap& map, double dt)
{
    const auto started = std::chrono::steady_clock::now();
    ControllerResult result;
    const auto finish = [&]() {
        result.plan.milliseconds = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - started).count();
        return result;
    };
    result.hard_escape = true;
    result.plan.status = PlanStatus::Blocked;
    result.plan.reason = "Escape blocked: unknown space, occupied centre, excessive motion or non-improving overlap";
    if (!validControllerInput(state, intent, limits, map, dt)) return finish();
    result.plan.reference = requestedTrajectory(state, intent, parameters::escape::prediction_seconds);
    if (std::abs(intent.linear) < 1e-6 && std::abs(intent.angular) < 1e-6) {
        result.plan.reason = "Escape: stopped on command release";
        return finish();
    }
    MotionLimits escape_limits = limits;
    escape_limits.max_forward = std::min(limits.max_forward, parameters::escape::max_linear);
    escape_limits.max_reverse = std::min(limits.max_reverse, parameters::escape::max_linear);
    escape_limits.max_angular = std::min(limits.max_angular, parameters::escape::max_angular);
    const auto command = rampCommand(previous_command, boundedCommand(intent, escape_limits), escape_limits, dt);
    if (!safeHardEscapeCommand(state, command, map, limits, parameters::escape::prediction_seconds)) return finish();
    result.command = command;
    result.plan.status = PlanStatus::Valid;
    result.plan.reason = std::abs(intent.linear) > 1e-6 ?
        "Restricted escape: improving occupied overlap; low-speed human control" :
        "Restricted escape: low-speed rotation within existing overlap";
    result.plan.trajectory.states.push_back(state);
    for (double time = 0; time < parameters::escape::prediction_seconds - 1e-9; time += parameters::timing::rollout_step) {
        result.controls.push_back(command);
        result.plan.trajectory.states.push_back(advanceMotion(result.plan.trajectory.states.back(), command,
            limits, parameters::timing::rollout_step));
    }
    return finish();
}
}
