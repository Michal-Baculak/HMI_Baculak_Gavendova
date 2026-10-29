#include "trajectory_planner.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <set>
#include <stdexcept>
#include <tuple>
#include <utility>

namespace navigation {
namespace {
const double simulation_step = parameters::timing::rollout_step;
const int primitive_steps = 5;

double clamp(double value, double low, double high)
{
    return std::max(low, std::min(high, value));
}

double angleDifference(double angle)
{
    return std::atan2(std::sin(angle), std::cos(angle));
}

bool finiteState(const RobotState& state)
{
    return std::isfinite(state.timestamp) && std::isfinite(state.pose.x) &&
        std::isfinite(state.pose.y) && std::isfinite(state.pose.heading) &&
        std::isfinite(state.linear_velocity) && std::isfinite(state.angular_velocity);
}

struct SearchNode {
    RobotState state;
    double score = 0.0;
    Trajectory path;
};
}

bool validLimits(const MotionLimits& limits)
{
    return std::isfinite(limits.max_forward) && limits.max_forward > 0 &&
        std::isfinite(limits.max_reverse) && limits.max_reverse > 0 &&
        std::isfinite(limits.max_angular) && limits.max_angular > 0 &&
        std::isfinite(limits.acceleration) && limits.acceleration > 0 &&
        std::isfinite(limits.braking) && limits.braking > 0 &&
        std::isfinite(limits.angular_acceleration) && limits.angular_acceleration > 0 &&
        std::isfinite(limits.max_wheel_speed) && limits.max_wheel_speed >= 0 &&
        std::isfinite(limits.wheel_separation) && limits.wheel_separation > 0;
}

VelocityCommand boundedCommand(const VelocityCommand& command, const MotionLimits& limits)
{
    VelocityCommand result;
    if (!validLimits(limits) || !std::isfinite(command.linear) || !std::isfinite(command.angular)) return result;
    result.linear = clamp(command.linear, -limits.max_reverse, limits.max_forward);
    result.angular = clamp(command.angular, -limits.max_angular, limits.max_angular);
    if (limits.max_wheel_speed > 0) {
        const double half_track = limits.wheel_separation / 2.0;
        const double left = result.linear - result.angular * half_track;
        const double right = result.linear + result.angular * half_track;
        const double peak = std::max(std::abs(left), std::abs(right));
        if (peak > limits.max_wheel_speed) {
            const double scale = limits.max_wheel_speed / peak;
            result.linear *= scale;
            result.angular *= scale;
        }
    }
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
    if (limits.max_wheel_speed > 0) {
        // A shared fraction stays on the segment between feasible commands.
        // Independent axis ramps can otherwise push a wheel above its limit.
        const double dv = bounded.linear - previous.linear;
        const double dw = bounded.angular - previous.angular;
        double fraction = 1.0;
        if (std::abs(dv) > 1e-12) fraction = std::min(fraction, rate * dt / std::abs(dv));
        if (std::abs(dw) > 1e-12) fraction = std::min(fraction, limits.angular_acceleration * dt / std::abs(dw));
        result.linear = previous.linear + fraction * dv;
        result.angular = previous.angular + fraction * dw;
    }
    return boundedCommand(result, limits);
}

RobotState advanceMotion(const RobotState& state, const VelocityCommand& target,
                         const MotionLimits& limits, double dt)
{
    RobotState next = state;
    const VelocityCommand feasible = boundedCommand(target, limits);
    const double requested = feasible.linear;
    const bool reversing = state.linear_velocity * requested < 0;
    const bool braking = reversing || std::abs(requested) < std::abs(state.linear_velocity);
    const double acceleration = braking ? limits.braking : limits.acceleration;
    double velocity = state.linear_velocity + clamp(requested - state.linear_velocity,
        -acceleration * dt, acceleration * dt);
    if (reversing && velocity * state.linear_velocity < 0) velocity = 0;
    const double requested_yaw = feasible.angular;
    double yaw = state.angular_velocity + clamp(requested_yaw - state.angular_velocity,
        -limits.angular_acceleration * dt, limits.angular_acceleration * dt);
    if (limits.max_wheel_speed > 0) {
        const double peak = std::abs(state.linear_velocity) +
            std::abs(state.angular_velocity) * limits.wheel_separation / 2.0;
        if (peak <= limits.max_wheel_speed + 1e-9) {
            VelocityCommand measured;
            measured.linear = state.linear_velocity;
            measured.angular = state.angular_velocity;
            const auto achievable = rampCommand(measured, feasible, limits, dt);
            velocity = achievable.linear;
            yaw = achievable.angular;
            if (reversing && velocity * state.linear_velocity < 0) velocity = 0;
        }
        // An initially overspeed state still decelerates from its true velocity;
        // never hide measured momentum by clipping it to the wheel limit.
    }
    const double mean_v = (state.linear_velocity + velocity) / 2.0;
    const double mean_w = (state.angular_velocity + yaw) / 2.0;
    const double midpoint = state.pose.heading + mean_w * dt / 2.0;
    next.pose.x += mean_v * std::cos(midpoint) * dt;
    next.pose.y += mean_v * std::sin(midpoint) * dt;
    next.pose.heading = angleDifference(state.pose.heading + mean_w * dt);
    next.linear_velocity = velocity;
    next.angular_velocity = yaw;
    next.timestamp += dt;
    return next;
}

double maximumCost(double speed, const PlannerConfig& config)
{
    const double fraction = clamp(std::abs(speed) / config.reference_speed, 0.0, 1.0);
    return config.slow_cost + fraction * (config.fast_cost - config.slow_cost);
}

bool admissible(const RobotState& state, const Costmap& map, const PlannerConfig& config,
                double padding, double speed_for_tolerance, bool hard_only)
{
    const float cost = map.costAt(state.pose.x, state.pose.y, padding);
    if (cost >= 1.0f) return false;
    if (hard_only) return true;
    const double speed = speed_for_tolerance >= 0 ? speed_for_tolerance : std::abs(state.linear_velocity);
    return cost <= maximumCost(speed, config);
}

bool canBrake(const RobotState& state, const Costmap& map, const MotionLimits& limits,
              const PlannerConfig& config, bool hard_only)
{
    if (!finiteState(state) || !validLimits(limits)) return false;
    RobotState current = state;
    const double duration = std::max(std::abs(state.linear_velocity) / limits.braking,
        std::abs(state.angular_velocity) / limits.angular_acceleration);
    if (!std::isfinite(duration) || duration > 10.0) return false;
    const int steps = static_cast<int>(std::ceil(duration / simulation_step)) + 1;
    for (int i = 0; i < steps; ++i) {
        const RobotState next = advanceMotion(current, VelocityCommand(), limits, simulation_step);
        const double speed = std::max(std::abs(current.linear_velocity), std::abs(next.linear_velocity));
        if (!admissible(next, map, config, speed * simulation_step, speed, hard_only)) return false;
        current = next;
    }
    return true;
}

TrajectoryPlanner::TrajectoryPlanner(const PlannerConfig& config) : config_(config)
{
    if (!std::isfinite(config.horizon) || config.horizon < 0.5 || config.horizon > 10 ||
        config.beam_width < 1 || config.beam_width > 200 ||
        !std::isfinite(config.time_budget_ms) || config.time_budget_ms <= 0 ||
        !std::isfinite(config.slow_cost) || config.slow_cost < 0 || config.slow_cost >= 1 ||
        !std::isfinite(config.fast_cost) || config.fast_cost < 0 || config.fast_cost > config.slow_cost ||
        !std::isfinite(config.reference_speed) || config.reference_speed <= 0 ||
        !std::isfinite(config.command_latency) || config.command_latency < 0 || config.command_latency > 1 ||
        !std::isfinite(config.max_plan_age) || config.max_plan_age <= 0 ||
        !std::isfinite(config.max_sensor_age) || config.max_sensor_age <= 0) {
        throw std::invalid_argument("Invalid trajectory planner settings");
    }
}

PlanResult TrajectoryPlanner::plan(const RobotState& initial, const VelocityCommand& input,
    const MotionLimits& limits, const Costmap& map, double preferred_turn) const
{
    const auto start = std::chrono::steady_clock::now();
    const auto elapsed = [&]() {
        return std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - start).count();
    };
    PlanResult result;
    if (!finiteState(initial) || !validLimits(limits) || !std::isfinite(input.linear) ||
        !std::isfinite(input.angular) || map.costs.empty()) {
        result.reason = "Missing/invalid state, intent, or costmap";
        return result;
    }
    VelocityCommand intent;
    intent.linear = clamp(input.linear, -limits.max_reverse, limits.max_forward);
    intent.angular = clamp(input.angular, -limits.max_angular, limits.max_angular);
    const int steps = static_cast<int>(std::round(config_.horizon / simulation_step));
    result.reference.states.push_back(initial);
    for (int i = 0; i < steps; ++i) {
        result.reference.states.push_back(advanceMotion(result.reference.states.back(), intent, limits, simulation_step));
    }
    if (!admissible(initial, map, config_) || !canBrake(initial, map, limits, config_)) {
        result.status = PlanStatus::Blocked;
        result.reason = "Initial state exceeds cost limit or has no admissible braking continuation";
        result.milliseconds = elapsed();
        return result;
    }
    SearchNode first;
    first.state = initial;
    first.path.states.push_back(initial);
    std::vector<SearchNode> beam(1, first);
    std::vector<double> speeds = {intent.linear, intent.linear * 0.65, intent.linear * 0.3, 0.0};
    std::vector<double> turns = {intent.angular, -1.2, -0.7, -0.3, 0.0, 0.3, 0.7, 1.2};
    for (double& turn : turns) turn = clamp(turn, -limits.max_angular, limits.max_angular);
    if (std::abs(intent.linear) < 1e-6) {
        speeds.assign(1, 0.0);
        turns.assign(1, intent.angular); // No autonomous spinning when translation is released.
    }
    std::sort(speeds.begin(), speeds.end());
    speeds.erase(std::unique(speeds.begin(), speeds.end()), speeds.end());
    std::sort(turns.begin(), turns.end());
    turns.erase(std::unique(turns.begin(), turns.end()), turns.end());
    if (intent.angular * preferred_turn < -0.05) preferred_turn = 0;
    for (int depth = 0; depth < steps; depth += primitive_steps) {
        std::vector<SearchNode> candidates;
        for (const SearchNode& node : beam) {
            if (elapsed() > config_.time_budget_ms) {
                result.status = PlanStatus::TimeBudget;
                result.reason = "Planning time budget exceeded";
                result.milliseconds = elapsed();
                return result;
            }
            for (double speed : speeds) {
                for (double turn : turns) {
                    SearchNode candidate;
                    candidate.state = node.state;
                    candidate.score = node.score;
                    std::vector<RobotState> segment;
                    bool valid = true;
                    VelocityCommand target;
                    target.linear = speed;
                    target.angular = turn;
                    for (int step = 0; step < primitive_steps && depth + step < steps; ++step) {
                        const RobotState next = advanceMotion(candidate.state, target, limits, simulation_step);
                        const double tolerance_speed = std::max(std::abs(candidate.state.linear_velocity), std::abs(next.linear_velocity));
                        if (!admissible(next, map, config_, tolerance_speed * simulation_step, tolerance_speed) ||
                            !canBrake(next, map, limits, config_)) { valid = false; break; }
                        const RobotState& reference = result.reference.states[depth + step + 1];
                        const double dx = next.pose.x - reference.pose.x;
                        const double dy = next.pose.y - reference.pose.y;
                        const double heading_error = angleDifference(next.pose.heading - reference.pose.heading);
                        const double speed_error = next.linear_velocity - intent.linear;
                        const double yaw_change = next.angular_velocity - candidate.state.angular_velocity;
                        candidate.score += simulation_step * (0.15 * (dx * dx + dy * dy) +
                            0.08 * heading_error * heading_error + 10 * speed_error * speed_error +
                            0.1 * map.costAt(next.pose.x, next.pose.y) + 0.05 * yaw_change * yaw_change +
                            0.15 * std::max(0.0, -turn * preferred_turn));
                        segment.push_back(next);
                        candidate.state = next;
                    }
                    if (!valid) continue;
                    candidate.path = node.path;
                    candidate.path.states.insert(candidate.path.states.end(), segment.begin(), segment.end());
                    candidates.push_back(std::move(candidate));
                }
            }
        }
        if (candidates.empty()) {
            result.status = PlanStatus::Blocked;
            result.reason = "No feasible trajectory in local search";
            result.milliseconds = elapsed();
            return result;
        }
        std::stable_sort(candidates.begin(), candidates.end(), [](const SearchNode& a, const SearchNode& b) {
            return a.score < b.score;
        });
        std::set<std::tuple<int, int, int, int>> occupied;
        beam.clear();
        for (SearchNode& candidate : candidates) {
            const RobotState& state = candidate.state;
            const auto key = std::make_tuple(static_cast<int>(std::lround((state.pose.x - initial.pose.x) / 0.2)),
                static_cast<int>(std::lround((state.pose.y - initial.pose.y) / 0.2)),
                static_cast<int>(std::lround(state.pose.heading / 0.3)),
                static_cast<int>(std::lround(state.linear_velocity / 0.2)));
            if (!occupied.insert(key).second) continue;
            beam.push_back(std::move(candidate));
            if (static_cast<int>(beam.size()) == config_.beam_width) break;
        }
    }
    result.status = PlanStatus::Valid;
    result.reason = "Valid trajectory";
    result.trajectory = std::move(beam.front().path);
    result.milliseconds = elapsed();
    return result;
}

bool trackTrajectory(const RobotState& actual, const Trajectory& trajectory,
    const VelocityCommand& intent, const MotionLimits& limits, double dt, VelocityCommand& target)
{
    if (trajectory.states.size() < 2 || actual.timestamp < trajectory.states.front().timestamp ||
        actual.timestamp + dt > trajectory.states.back().timestamp) return false;
    const auto after = std::upper_bound(trajectory.states.begin(), trajectory.states.end(), actual.timestamp,
        [](double time, const RobotState& state) { return time < state.timestamp; });
    if (after == trajectory.states.begin() || after == trajectory.states.end()) return false;
    const RobotState& before = *(after - 1);
    const double fraction = (actual.timestamp - before.timestamp) / (after->timestamp - before.timestamp);
    const double x = before.pose.x + fraction * (after->pose.x - before.pose.x);
    const double y = before.pose.y + fraction * (after->pose.y - before.pose.y);
    const double heading = before.pose.heading + fraction * angleDifference(after->pose.heading - before.pose.heading);
    const double dx = x - actual.pose.x;
    const double dy = y - actual.pose.y;
    const double along = std::cos(actual.pose.heading) * dx + std::sin(actual.pose.heading) * dy;
    const double lateral = -std::sin(actual.pose.heading) * dx + std::cos(actual.pose.heading) * dy;
    const double direction = intent.linear < 0 ? -1.0 : 1.0;
    target.linear = clamp(after->linear_velocity + 0.8 * along, std::min(0.0, intent.linear), std::max(0.0, intent.linear));
    target.angular = clamp(after->angular_velocity + 1.5 * angleDifference(heading - actual.pose.heading) +
        1.2 * direction * lateral, -limits.max_angular, limits.max_angular);
    return true;
}

bool safeCommand(const RobotState& actual, const VelocityCommand& command,
    const Costmap& map, const MotionLimits& limits, const PlannerConfig& config, double reaction_time, bool hard_only)
{
    if (!finiteState(actual) || !validLimits(limits) || !std::isfinite(command.linear) ||
        !std::isfinite(command.angular) || !std::isfinite(reaction_time) || reaction_time < 0) return false;
    RobotState current = actual;
    for (double time = 0; time < reaction_time; time += 0.025) {
        const double dt = std::min(0.025, reaction_time - time);
        const RobotState next = advanceMotion(current, command, limits, dt);
        const double speed = std::max(std::abs(current.linear_velocity), std::abs(next.linear_velocity));
        if (!admissible(next, map, config, speed * dt, speed, hard_only)) return false;
        current = next;
    }
    return canBrake(current, map, limits, config, hard_only);
}

} // namespace navigation
