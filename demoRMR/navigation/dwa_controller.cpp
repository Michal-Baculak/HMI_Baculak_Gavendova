#include "dwa_controller.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <utility>

namespace navigation {
namespace {
const double step = parameters::timing::rollout_step;

double clamp(double value, double low, double high)
{
    return std::max(low, std::min(high, value));
}

double angle(double value)
{
    return std::atan2(std::sin(value), std::cos(value));
}

std::vector<double> samples(double low, double high, int count, double requested, double current)
{
    std::vector<double> values;
    if (low > high) return values;
    for (int i = 0; i < count; ++i) {
        values.push_back(clamp(low + (high - low) * i / (count - 1), low, high));
    }
    // Same order as the browser: ties retain the first candidate.
    for (double value : {clamp(requested, low, high), clamp(current, low, high)}) {
        if (std::find(values.begin(), values.end(), value) == values.end()) values.push_back(value);
    }
    return values;
}

}

DwaController::DwaController(const DwaConfig& config, const PlannerConfig& policy)
    : config_(config), policy_(policy)
{
    if (!std::isfinite(config.horizon) || config.horizon < 0.5 || config.horizon > 3 ||
        !std::isfinite(config.pose_lookahead) || config.pose_lookahead < 0.1 || config.pose_lookahead > config.horizon ||
        config.linear_samples < 3 || config.linear_samples > 15 ||
        config.angular_samples < 3 || config.angular_samples > 31 ||
        !std::isfinite(config.max_angular) || config.max_angular <= 0 || config.max_angular > 1.5) {
        throw std::invalid_argument("Invalid DWA horizon, lookahead, samples or yaw limit");
    }
    for (double weight : {config.position_weight, config.heading_weight, config.speed_weight,
                         config.cost_weight, config.turn_weight, config.smooth_weight}) {
        if (!std::isfinite(weight) || weight < 0 || weight > 1000000) {
            throw std::invalid_argument("DWA weights must be finite and nonnegative");
        }
    }
    if (!std::isfinite(policy.slow_cost) || policy.slow_cost < 0 || policy.slow_cost >= 1 ||
        !std::isfinite(policy.fast_cost) || policy.fast_cost < 0 || policy.fast_cost > policy.slow_cost ||
        !std::isfinite(policy.reference_speed) || policy.reference_speed <= 0) {
        throw std::invalid_argument("Invalid DWA speed-dependent cost policy");
    }
}

DwaResult DwaController::compute(const RobotState& state, const VelocityCommand& input,
    const MotionLimits& input_limits, const Costmap& map, double control_dt)
{
    const auto start = std::chrono::steady_clock::now();
    DwaResult result;
    if (!validControllerInput(state, input, input_limits, map, control_dt)) {
        result.plan.reason = "DWA: invalid state, command, timestep or costmap";
        return result;
    }
    MotionLimits limits = input_limits;
    limits.max_angular = std::min(limits.max_angular, config_.max_angular);
    VelocityCommand intent;
    intent.linear = clamp(input.linear, -limits.max_reverse, limits.max_forward);
    intent.angular = clamp(input.angular, -limits.max_angular, limits.max_angular);
    intent = boundedCommand(intent, limits);
    const int steps = static_cast<int>(std::round(config_.horizon / step));
    result.plan.reference = requestedTrajectory(state, intent, config_.horizon);
    result.requested_pose = trajectoryPoseAt(result.plan.reference, config_.pose_lookahead);
    if (!admissible(state, map, policy_, 0, -1, true)) {
        result.plan.status = PlanStatus::Blocked;
        result.plan.reason = "DWA: current footprint is in hard inflation, unknown space or outside map";
        result.plan.milliseconds = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - start).count();
        return result;
    }
    result.recovering = !admissible(state, map, policy_) || !canBrake(state, map, limits, policy_);
    const double requested_speed = result.recovering ?
        clamp(intent.linear, -dwa_recovery_speed, dwa_recovery_speed) : intent.linear;
    std::vector<double> speeds;
    std::vector<double> turns;
    if (std::abs(intent.linear) < 1e-6) {
        speeds.push_back(0.0);
        turns.push_back(intent.angular); // Release/rotation cannot invent translation or steering.
    } else {
        const double low = std::max(std::min(0.0, requested_speed), state.linear_velocity -
            (state.linear_velocity > 0 ? limits.braking : limits.acceleration) * control_dt);
        const double high = std::min(std::max(0.0, requested_speed), state.linear_velocity +
            (state.linear_velocity < 0 ? limits.braking : limits.acceleration) * control_dt);
        speeds = samples(low, high, config_.linear_samples, requested_speed, state.linear_velocity);
        turns = samples(std::max(-limits.max_angular, state.angular_velocity - limits.angular_acceleration * control_dt),
            std::min(limits.max_angular, state.angular_velocity + limits.angular_acceleration * control_dt),
            config_.angular_samples, intent.angular, state.angular_velocity);
        // Outside the model's limits, a measured-velocity window can trap the
        // target in the old motion. Sample bounded targets; rollouts still
        // start from actual odometry and model the deceleration.
        if (state.linear_velocity > limits.max_forward || state.linear_velocity < -limits.max_reverse) {
            speeds = samples(std::min(0.0, requested_speed), std::max(0.0, requested_speed),
                config_.linear_samples, requested_speed, 0);
        }
        if (std::abs(state.angular_velocity) > limits.max_angular) {
            turns = samples(-limits.max_angular, limits.max_angular,
                config_.angular_samples, intent.angular, 0);
        }
    }
    double best_score = std::numeric_limits<double>::infinity();
    if (result.recovering ? recoveryBrake(state, map, limits, policy_) : canBrake(state, map, limits, policy_)) {
        for (double speed : speeds) {
            for (double turn : turns) {
                VelocityCommand command;
                command.linear = speed;
                command.angular = turn;
                command = boundedCommand(inPlaceSteering(state, intent, command), limits);
                Trajectory path;
                path.states.reserve(steps + 1);
                path.states.push_back(state);
                double cost = 0.0;
                bool valid = true;
                for (int i = 0; i < steps; ++i) {
                    const RobotState& current = path.states.back();
                    const RobotState next = advanceMotion(current, command, limits, step);
                    const double tolerance_speed = std::max(std::abs(current.linear_velocity), std::abs(next.linear_velocity));
                    const bool allowed = result.recovering ?
                        recoveryStep(current, next, map, policy_, step) && recoveryBrake(next, map, limits, policy_) :
                        admissible(next, map, policy_, tolerance_speed * step, tolerance_speed) && canBrake(next, map, limits, policy_);
                    if (!allowed) { valid = false; break; }
                    cost += map.costAt(next.pose.x, next.pose.y);
                    path.states.push_back(next);
                }
                if (!valid) continue;
                const Pose2D projected = trajectoryPoseAt(path, config_.pose_lookahead);
                const double dx = projected.x - result.requested_pose.x;
                const double dy = projected.y - result.requested_pose.y;
                const double heading_error = std::abs(angle(projected.heading - result.requested_pose.heading));
                const double score = config_.position_weight * (dx * dx + dy * dy) +
                    config_.heading_weight * heading_error * heading_error +
                    config_.speed_weight * std::abs(intent.linear - speed) +
                    config_.cost_weight * cost / steps + config_.turn_weight * std::abs(intent.angular - command.angular) +
                    config_.smooth_weight * std::abs(state.angular_velocity - command.angular);
                if (score < best_score) {
                    best_score = score;
                    result.command = command;
                    result.controls.assign(steps, command);
                    result.plan.trajectory = std::move(path);
                    result.projected_pose = projected;
                    result.position_error = std::hypot(dx, dy);
                    result.heading_error = heading_error;
                    result.score = score;
                }
            }
        }
    }
    result.plan.status = result.plan.trajectory.states.empty() ? PlanStatus::Blocked : PlanStatus::Valid;
    result.plan.reason = result.plan.status == PlanStatus::Valid ? "DWA direct velocity assistance" :
        "DWA: no admissible motion; braking";
    if (result.recovering) result.plan.reason = result.plan.status == PlanStatus::Valid ?
        "DWA: slow soft-cost recovery (non-increasing cost)" : "DWA: no safe recovery direction; braking";
    result.plan.milliseconds = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - start).count();
    return result;
}

} // namespace navigation
