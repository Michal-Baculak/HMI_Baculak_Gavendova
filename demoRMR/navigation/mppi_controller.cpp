#include "mppi_controller.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <utility>

namespace navigation {
namespace {
const double step = parameters::timing::rollout_step;
double clamp(double value, double low, double high) { return std::max(low, std::min(high, value)); }
double angle(double value) { return std::atan2(std::sin(value), std::cos(value)); }

struct Candidate {
    std::vector<VelocityCommand> controls;
    Trajectory path;
    double score = 0;
    bool valid = false;
    const char* reason = "valid";
    double position_cost = 0, heading_cost = 0, speed_cost = 0, map_cost = 0, smooth_cost = 0;
    double check_time = 0, padding = 0, check_speed = 0;
    RobotState check_state;
};

CandidateDiagnostics diagnostics(const Candidate& candidate, const Costmap& map, const PlannerConfig& policy)
{
    CandidateDiagnostics result;
    result.evaluated = true;
    result.valid = candidate.valid;
    result.reason = candidate.reason;
    result.score = candidate.score;
    result.position_cost = candidate.position_cost;
    result.heading_cost = candidate.heading_cost;
    result.speed_cost = candidate.speed_cost;
    result.map_cost = candidate.map_cost;
    result.smooth_cost = candidate.smooth_cost;
    if (!candidate.controls.empty()) result.first_command = candidate.controls.front();
    for (const auto& control : candidate.controls) result.mean_linear += control.linear;
    if (!candidate.controls.empty()) result.mean_linear /= candidate.controls.size();
    if (!candidate.valid) {
        result.check_time = candidate.check_time;
        result.padding = candidate.padding;
        result.raw_cost = map.costAt(candidate.check_state.pose.x, candidate.check_state.pose.y);
        result.padded_cost = map.costAt(candidate.check_state.pose.x, candidate.check_state.pose.y, candidate.padding);
        result.allowed_cost = maximumCost(candidate.check_speed, policy);
        if (result.reason == "step_clearance_or_cost") {
            if (result.raw_cost >= 1) result.reason = "hard_or_unknown_at_step";
            else if (result.padded_cost >= 1) result.reason = "swept_clearance_at_step";
            else result.reason = "speed_cost_threshold_at_step";
        }
    }
    return result;
}
}

MppiController::MppiController(const MppiConfig& config, const PlannerConfig& policy)
    : config_(config), policy_(policy)
{
    if (!std::isfinite(config.horizon) || config.horizon < 1 || config.horizon > 5 ||
        !std::isfinite(config.pose_lookahead) || config.pose_lookahead < 0.1 || config.pose_lookahead > config.horizon ||
        config.samples < 3 || config.samples > 1024 || config.iterations < 1 || config.iterations > 4 ||
        !std::isfinite(config.temperature) || config.temperature <= 0 ||
        !std::isfinite(config.linear_noise) || config.linear_noise <= 0 ||
        !std::isfinite(config.angular_noise) || config.angular_noise <= 0 ||
        !std::isfinite(config.max_angular) || config.max_angular <= 0 || config.max_angular > 1.5 ||
        !std::isfinite(config.time_budget_ms) || config.time_budget_ms < 0 || config.time_budget_ms > 100) {
        throw std::invalid_argument("Invalid MPPI horizon, sampling, noise or budget settings");
    }
    for (double weight : {config.position_weight, config.heading_weight, config.speed_weight, config.cost_weight, config.smooth_weight}) {
        if (!std::isfinite(weight) || weight < 0 || weight > 1000000) throw std::invalid_argument("Invalid MPPI weight");
    }
    if (!std::isfinite(policy.slow_cost) || policy.slow_cost < 0 || policy.slow_cost >= 1 ||
        !std::isfinite(policy.fast_cost) || policy.fast_cost < 0 || policy.fast_cost > policy.slow_cost ||
        !std::isfinite(policy.reference_speed) || policy.reference_speed <= 0) throw std::invalid_argument("Invalid MPPI cost policy");
    reset();
}

void MppiController::reset()
{
    previous_.clear();
    previous_intent_ = VelocityCommand();
    previous_time_ = 0;
    random_state_ = config_.seed;
}

double MppiController::gaussian()
{
    random_state_ = random_state_ * 1664525u + 1013904223u;
    const double u = (random_state_ + 1.0) / 4294967297.0;
    random_state_ = random_state_ * 1664525u + 1013904223u;
    const double v = (random_state_ + 1.0) / 4294967297.0;
    return std::sqrt(-2 * std::log(u)) * std::cos(6.283185307179586 * v);
}

ControllerResult MppiController::compute(const RobotState& state, const VelocityCommand& input,
    const MotionLimits& input_limits, const Costmap& map, double control_dt)
{
    const auto start = std::chrono::steady_clock::now();
    const auto elapsed = [&]() { return std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - start).count(); };
    ControllerResult result;
    const auto finish = [&]() { result.plan.milliseconds = elapsed(); return result; };
    if (!validControllerInput(state, input, input_limits, map, control_dt)) {
        reset();
        result.plan.reason = "MPPI: invalid state, input, timestep or costmap";
        return finish();
    }
    MotionLimits limits = input_limits;
    limits.max_angular = std::min(limits.max_angular, config_.max_angular);
    VelocityCommand intent;
    intent.linear = clamp(input.linear, -limits.max_reverse, limits.max_forward);
    intent.angular = clamp(input.angular, -limits.max_angular, limits.max_angular);
    intent = boundedCommand(intent, limits);
    result.plan.reference = requestedTrajectory(state, intent, config_.horizon);
    result.requested_pose = trajectoryPoseAt(result.plan.reference, config_.pose_lookahead);
    if (!admissible(state, map, policy_, 0, -1, true)) {
        reset();
        result.plan.status = PlanStatus::Blocked;
        result.plan.reason = "MPPI: footprint is in hard inflation, unknown space or outside map";
        return finish();
    }
    result.recovering = !admissible(state, map, policy_) || !canBrake(state, map, limits, policy_);
    const bool released = std::abs(intent.linear) < 1e-6 && std::abs(intent.angular) < 1e-6;
    if (released) reset();
    if (result.recovering && !recoveryBrake(state, map, limits, policy_)) {
        reset();
        result.plan.status = PlanStatus::Blocked;
        result.plan.reason = "MPPI: no safe recovery; braking";
        return finish();
    }
    const int steps = static_cast<int>(std::round(config_.horizon / step));
    VelocityCommand wanted = intent;
    if (result.recovering) wanted.linear = clamp(wanted.linear, -controller_recovery_speed, controller_recovery_speed);
    const std::vector<VelocityCommand> human(steps, wanted);
    std::vector<VelocityCommand> nominal = human;
    const double age = state.timestamp - previous_time_;
    const bool compatible = previous_.size() == human.size() && age > 0 && age <= 0.5 &&
        previous_intent_.linear * intent.linear >= 0 && std::abs(previous_intent_.linear - intent.linear) < 0.2 &&
        std::abs(previous_intent_.angular - intent.angular) < 0.5;
    if (compatible) {
        // Shift by elapsed acquisition time, not a whole 0.1 s sample per 30 ms callback.
        for (int i = 0; i < steps; ++i) {
            const double index = i + age / step;
            const int before = static_cast<int>(index);
            const double fraction = index - before;
            const VelocityCommand a = before < steps ? previous_[before] : wanted;
            const VelocityCommand b = before + 1 < steps ? previous_[before + 1] : wanted;
            nominal[i].linear = clamp(a.linear + fraction * (b.linear - a.linear), std::min(0.0, wanted.linear), std::max(0.0, wanted.linear));
            nominal[i].angular = clamp(a.angular + fraction * (b.angular - a.angular), -limits.max_angular, limits.max_angular);
        }
    } else random_state_ = config_.seed;

    const auto evaluate = [&](const std::vector<VelocityCommand>& controls) {
        Candidate candidate;
        candidate.controls = controls;
        candidate.path.states.reserve(steps + 1);
        candidate.path.states.push_back(state);
        VelocityCommand previous_control = applied_;
        for (int i = 0; i < steps; ++i) {
            const RobotState& current = candidate.path.states.back();
            VelocityCommand control = boundedCommand(inPlaceSteering(current, intent, controls[i]), limits);
            if (has_applied_ && !released) {
                control = rampCommand(previous_control, control, limits, i == 0 ? control_dt : step);
            }
            candidate.controls[i] = control;
            const RobotState next = advanceMotion(current, control, limits, step);
            const double speed = std::max(std::abs(current.linear_velocity), std::abs(next.linear_velocity));
            const bool step_allowed = result.recovering ? recoveryStep(current, next, map, policy_, step) :
                admissible(next, map, policy_, speed * step, speed);
            const bool brake_allowed = step_allowed && (result.recovering ? recoveryBrake(next, map, limits, policy_) :
                canBrake(next, map, limits, policy_));
            if (!brake_allowed) {
                candidate.reason = "braking_continuation";
                if (!step_allowed) candidate.reason = result.recovering ? "recovery_step" : "step_clearance_or_cost";
                candidate.check_time = (i + 1) * step;
                candidate.padding = speed * step;
                candidate.check_speed = speed;
                candidate.check_state = next;
                return candidate;
            }
            const RobotState& reference = result.plan.reference.states[i + 1];
            const double dx = next.pose.x - reference.pose.x;
            const double dy = next.pose.y - reference.pose.y;
            const double dh = angle(next.pose.heading - reference.pose.heading);
            const double dv = next.linear_velocity - intent.linear;
            const double change_v = next.linear_velocity - current.linear_velocity;
            const double change_w = next.angular_velocity - current.angular_velocity;
            const double cell_cost = map.costAt(next.pose.x, next.pose.y);
            candidate.position_cost += step * config_.position_weight * (dx * dx + dy * dy);
            candidate.heading_cost += step * config_.heading_weight * dh * dh;
            candidate.speed_cost += step * config_.speed_weight * dv * dv;
            candidate.map_cost += step * config_.cost_weight * cell_cost;
            candidate.smooth_cost += step * config_.smooth_weight * (change_v * change_v + change_w * change_w);
            candidate.score += step * (config_.position_weight * (dx * dx + dy * dy) + config_.heading_weight * dh * dh +
                config_.speed_weight * dv * dv + config_.cost_weight * cell_cost +
                config_.smooth_weight * (change_v * change_v + change_w * change_w));
            candidate.path.states.push_back(next);
            previous_control = control;
        }
        const Pose2D projected = trajectoryPoseAt(candidate.path, config_.pose_lookahead);
        const double dx = projected.x - result.requested_pose.x;
        const double dy = projected.y - result.requested_pose.y;
        const double dh = angle(projected.heading - result.requested_pose.heading);
        candidate.score += config_.position_weight * (dx * dx + dy * dy) + config_.heading_weight * dh * dh;
        candidate.position_cost += config_.position_weight * (dx * dx + dy * dy);
        candidate.heading_cost += config_.heading_weight * dh * dh;
        candidate.valid = true;
        return candidate;
    };
    Candidate best;
    Candidate selected;
    for (int iteration = 0; iteration < (released ? 1 : config_.iterations); ++iteration) {
        std::vector<Candidate> candidates;
        candidates.reserve(config_.samples);
        for (int sample = 0; sample < (released ? 1 : config_.samples); ++sample) {
            if (sample >= 3 && config_.time_budget_ms > 0 && elapsed() >= config_.time_budget_ms) { result.budget_hit = true; break; }
            std::vector<VelocityCommand> controls = nominal;
            if (sample == 1) controls = human;
            else if (sample == 2) controls.assign(steps, VelocityCommand());
            else if (sample > 2) {
                double noise_v = 0;
                double noise_w = 0;
                for (int i = 0; i < steps; ++i) {
                    if (i % 4 == 0) { noise_v = gaussian() * config_.linear_noise; noise_w = gaussian() * config_.angular_noise; }
                    controls[i].linear = clamp(nominal[i].linear + noise_v, std::min(0.0, wanted.linear), std::max(0.0, wanted.linear));
                    controls[i].angular = clamp(nominal[i].angular + noise_w, -limits.max_angular, limits.max_angular);
                }
            }
            Candidate candidate = evaluate(controls);
            if (sample == 1 || (iteration == 0 && sample == 0 && (!compatible || released))) {
                result.human_candidate = diagnostics(candidate, map, policy_);
            }
            ++result.evaluated_samples;
            if (!candidate.valid) continue;
            ++result.valid_samples;
            if (!best.valid || candidate.score < best.score) best = candidate;
            candidates.push_back(std::move(candidate));
        }
        ++result.iterations;
        if (candidates.empty()) break;
        double minimum = std::numeric_limits<double>::infinity();
        for (const Candidate& candidate : candidates) minimum = std::min(minimum, candidate.score);
        std::vector<double> weights;
        double total = 0;
        double squares = 0;
        for (const Candidate& candidate : candidates) {
            const double weight = std::exp(-(candidate.score - minimum) / config_.temperature);
            weights.push_back(weight);
            total += weight;
            squares += weight * weight;
        }
        result.effective_samples = total * total / squares;
        std::vector<VelocityCommand> average(steps);
        for (std::size_t k = 0; k < candidates.size(); ++k) {
            for (int i = 0; i < steps; ++i) {
                average[i].linear += weights[k] / total * candidates[k].controls[i].linear;
                average[i].angular += weights[k] / total * candidates[k].controls[i].angular;
            }
        }
        for (VelocityCommand& control : average) {
            control.linear = clamp(control.linear, std::min(0.0, wanted.linear), std::max(0.0, wanted.linear));
            control.angular = clamp(control.angular, -limits.max_angular, limits.max_angular);
        }
        Candidate mean = evaluate(average);
        result.best_candidate = diagnostics(best, map, policy_);
        result.mean_candidate = diagnostics(mean, map, policy_);
        result.used_safe_sample = !mean.valid;
        selected = mean.valid ? std::move(mean) : best;
        nominal = selected.controls;
        if (result.budget_hit) break;
    }
    if (!selected.valid) {
        reset();
        result.plan.status = PlanStatus::Blocked;
        result.plan.reason = "MPPI: no safe sequence; braking";
        return finish();
    }
    result.plan.status = PlanStatus::Valid;
    result.plan.reason = released ? "MPPI: command released; braking" :
        (result.recovering ? "MPPI: slow soft-cost recovery" : "MPPI velocity-sequence assistance");
    result.controls = selected.controls;
    result.plan.trajectory = std::move(selected.path);
    result.projected_pose = trajectoryPoseAt(result.plan.trajectory, config_.pose_lookahead);
    result.position_error = std::hypot(result.projected_pose.x - result.requested_pose.x, result.projected_pose.y - result.requested_pose.y);
    result.heading_error = std::abs(angle(result.projected_pose.heading - result.requested_pose.heading));
    result.score = selected.score;
    result.command = boundedCommand(selected.controls.front(), limits);
    if (released) result.command = VelocityCommand();
    else {
        previous_ = selected.controls;
        previous_intent_ = intent;
        previous_time_ = state.timestamp;
    }
    return finish();
}

} // namespace navigation
