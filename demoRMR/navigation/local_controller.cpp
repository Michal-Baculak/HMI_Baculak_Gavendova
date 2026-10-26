#include "local_controller.hpp"

#include <algorithm>
#include <cmath>

namespace navigation {
namespace {
const double step = 0.1;

double clamp(double value, double low, double high)
{
    return std::max(low, std::min(high, value));
}

double angle(double value)
{
    return std::atan2(std::sin(value), std::cos(value));
}

double recoveryCost(const Costmap& map, const Pose2D& pose)
{
    // A cell lookup is flat inside each 5 cm cell. Interpolation is used only
    // for the recovery direction, so tiny steps toward a wall cannot hide there.
    // Hard collision checking still uses the conservative, un-interpolated map.
    const double column = (pose.x - map.origin_x) / map.resolution - 0.5;
    const double row = (pose.y - map.origin_y) / map.resolution - 0.5;
    const double left = std::floor(column);
    const double bottom = std::floor(row);
    const double fx = column - left;
    const double fy = row - bottom;
    double cost = 0;
    for (int y = 0; y < 2; ++y) {
        for (int x = 0; x < 2; ++x) {
            const double weight = (x == 0 ? 1 - fx : fx) * (y == 0 ? 1 - fy : fy);
            cost += weight * map.costAt(map.origin_x + (left + x + 0.5) * map.resolution,
                map.origin_y + (bottom + y + 0.5) * map.resolution);
        }
    }
    return cost;
}

}

Pose2D trajectoryPoseAt(const Trajectory& path, double time)
{
    const double sample = clamp(time / step, 0.0, static_cast<double>(path.states.size() - 1));
    const std::size_t index = std::min(static_cast<std::size_t>(sample), path.states.size() - 2);
    const double fraction = sample - index;
    const Pose2D& a = path.states[index].pose;
    const Pose2D& b = path.states[index + 1].pose;
    Pose2D pose;
    pose.x = a.x + fraction * (b.x - a.x);
    pose.y = a.y + fraction * (b.y - a.y);
    pose.heading = angle(a.heading + fraction * angle(b.heading - a.heading));
    return pose;
}

Trajectory requestedTrajectory(const RobotState& state, const VelocityCommand& intent, double horizon)
{
    Trajectory reference;
    const int steps = static_cast<int>(std::round(horizon / step));
    for (int i = 0; i <= steps; ++i) {
        const double time = i * step;
        const double heading = state.pose.heading + intent.angular * time;
        RobotState requested = state;
        requested.timestamp += time;
        requested.linear_velocity = intent.linear;
        requested.angular_velocity = intent.angular;
        requested.pose.heading = angle(heading);
        if (std::abs(intent.angular) <= 1e-9) {
            requested.pose.x += intent.linear * time * std::cos(state.pose.heading);
            requested.pose.y += intent.linear * time * std::sin(state.pose.heading);
        } else {
            requested.pose.x += intent.linear / intent.angular * (std::sin(heading) - std::sin(state.pose.heading));
            requested.pose.y += intent.linear / intent.angular * (std::cos(state.pose.heading) - std::cos(heading));
        }
        reference.states.push_back(requested);
    }
    return reference;
}

bool validControllerInput(const RobotState& state, const VelocityCommand& intent,
    const MotionLimits& limits, const Costmap& map, double dt)
{
    return std::isfinite(state.timestamp) && std::isfinite(state.pose.x) && std::isfinite(state.pose.y) &&
        std::isfinite(state.pose.heading) && std::isfinite(state.linear_velocity) &&
        std::isfinite(state.angular_velocity) && std::isfinite(intent.linear) && std::isfinite(intent.angular) &&
        std::isfinite(dt) && dt > 0 && dt <= 0.1 && validLimits(limits) && !map.costs.empty();
}

bool recoveryStep(const RobotState& current, const RobotState& next, const Costmap& map,
    const PlannerConfig& policy, double dt)
{
    const double speed = std::max(std::abs(current.linear_velocity), std::abs(next.linear_velocity));
    return admissible(next, map, policy, speed * dt, speed, true) &&
        map.costAt(next.pose.x, next.pose.y) <= map.costAt(current.pose.x, current.pose.y) + 1e-6 &&
        recoveryCost(map, next.pose) <= recoveryCost(map, current.pose) + 1e-9 &&
        std::abs(next.linear_velocity) <= std::max(controller_recovery_speed, std::abs(current.linear_velocity)) + 1e-9;
}

VelocityCommand inPlaceSteering(const RobotState& state, const VelocityCommand& intent, VelocityCommand target)
{
    const double crawl_speed = 0.02;
    if (std::abs(state.linear_velocity) <= crawl_speed && std::abs(target.linear) <= crawl_speed) {
        target.angular = intent.angular;
    }
    return target;
}

VelocityCommand boundedCommand(const VelocityCommand& command, const MotionLimits& limits)
{
    VelocityCommand result;
    if (!validLimits(limits) || !std::isfinite(command.linear) || !std::isfinite(command.angular)) return result;
    result.linear = clamp(command.linear, -limits.max_reverse, limits.max_forward);
    result.angular = clamp(command.angular, -limits.max_angular, limits.max_angular);
    return result;
}

VelocityCommand rampCommand(const VelocityCommand& previous, const VelocityCommand& target,
    const MotionLimits& limits, double dt)
{
    if (!validLimits(limits) || !std::isfinite(dt) || dt <= 0 ||
        !std::isfinite(previous.linear) || !std::isfinite(previous.angular) ||
        !std::isfinite(target.linear) || !std::isfinite(target.angular)) return VelocityCommand();
    const VelocityCommand bounded = boundedCommand(target, limits);
    const bool braking = previous.linear * bounded.linear < 0 ||
        std::abs(bounded.linear) < std::abs(previous.linear);
    const double rate = braking ? limits.braking : limits.acceleration;
    VelocityCommand result;
    result.linear = previous.linear + clamp(bounded.linear - previous.linear, -rate * dt, rate * dt);
    result.angular = previous.angular + clamp(bounded.angular - previous.angular,
        -limits.angular_acceleration * dt, limits.angular_acceleration * dt);
    return boundedCommand(result, limits);
}

VelocityCommand controllerSetpoint(const RobotState& state, const VelocityCommand& intent,
    const ControllerResult& result, const MotionLimits& limits)
{
    if (!std::isfinite(state.linear_velocity) || !std::isfinite(state.angular_velocity) ||
        result.plan.status != PlanStatus::Valid ||
        (std::abs(intent.linear) < 1e-6 && std::abs(intent.angular) < 1e-6)) return VelocityCommand();
    return boundedCommand(inPlaceSteering(state, intent, result.command), limits);
}

bool recoveryBrake(const RobotState& state, const Costmap& map, const MotionLimits& limits,
    const PlannerConfig& policy)
{
    if (!canBrake(state, map, limits, policy, true)) return false;
    RobotState current = state;
    const double duration = std::max(std::abs(state.linear_velocity) / limits.braking,
        std::abs(state.angular_velocity) / limits.angular_acceleration);
    for (int i = 0; i <= static_cast<int>(std::ceil(duration / step)); ++i) {
        const RobotState next = advanceMotion(current, VelocityCommand(), limits, step);
        if (!recoveryStep(current, next, map, policy, step)) return false;
        current = next;
    }
    return true;
}

bool safeRecoveryCommand(const RobotState& actual, const VelocityCommand& command,
    const Costmap& map, const MotionLimits& limits, const PlannerConfig& policy, double reaction_time)
{
    if (std::abs(command.linear) > controller_recovery_speed + 1e-9 ||
        !admissible(actual, map, policy, 0, -1, true) ||
        !safeCommand(actual, command, map, limits, policy, reaction_time, true)) return false;
    RobotState current = actual;
    for (double time = 0; time < reaction_time; time += 0.025) {
        const double dt = std::min(0.025, reaction_time - time);
        const RobotState next = advanceMotion(current, command, limits, dt);
        if (!recoveryStep(current, next, map, policy, dt)) return false;
        current = next;
    }
    return recoveryBrake(current, map, limits, policy);
}

} // namespace navigation
