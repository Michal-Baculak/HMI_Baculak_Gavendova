#pragma once

#include "costmap.hpp"
#include <string>

namespace navigation {

struct VelocityCommand {
    double linear = 0.0;
    double angular = 0.0;
};

struct MotionLimits {
    double max_forward = 0.7;
    double max_reverse = 1.0;
    double max_angular = 1.0;
    double acceleration = 0.6;
    double braking = 0.8;
    double angular_acceleration = 2.0;
    double max_wheel_speed = 0.0; // m/s; zero disables the differential-drive constraint.
    double wheel_separation = 0.23;
};

struct PlannerConfig {
    double horizon = 5.0;
    int beam_width = 50;
    double time_budget_ms = 500.0;
    double slow_cost = 0.8;
    double fast_cost = 0.15;
    double reference_speed = 1.0;
    double command_latency = 0.1;
    double max_plan_age = 0.75;
    double max_sensor_age = 0.5;
};

struct Trajectory {
    std::vector<RobotState> states; // Acquisition-clock times, in odom.
};

enum class PlanStatus { Valid, Blocked, TimeBudget, InvalidInput };

struct PlanResult {
    PlanStatus status = PlanStatus::InvalidInput;
    Trajectory reference;
    Trajectory trajectory;
    double milliseconds = 0.0;
    std::string reason;
};

VelocityCommand boundedCommand(const VelocityCommand& command, const MotionLimits& limits);
VelocityCommand rampCommand(const VelocityCommand& previous, const VelocityCommand& target,
    const MotionLimits& limits, double dt);
bool validLimits(const MotionLimits& limits);
RobotState advanceMotion(const RobotState& state, const VelocityCommand& target,
                         const MotionLimits& limits, double dt);
double maximumCost(double speed, const PlannerConfig& config);
bool admissible(const RobotState& state, const Costmap& map, const PlannerConfig& config,
                double padding = 0.0, double speed_for_tolerance = -1.0, bool hard_only = false);
bool canBrake(const RobotState& state, const Costmap& map, const MotionLimits& limits,
              const PlannerConfig& config, bool hard_only = false);

class TrajectoryPlanner {
public:
    explicit TrajectoryPlanner(const PlannerConfig& config = PlannerConfig());
    PlanResult plan(const RobotState& initial, const VelocityCommand& intent,
                    const MotionLimits& limits, const Costmap& map, double preferred_turn = 0.0) const;

private:
    PlannerConfig config_;
};

// Timed feedforward + along-track, lateral, and heading feedback. Returns false
// outside trajectory coverage. Command limiting and final safety remain separate.
bool trackTrajectory(const RobotState& actual, const Trajectory& trajectory,
                     const VelocityCommand& intent, const MotionLimits& limits,
                     double dt, VelocityCommand& target);

// Check the actual outgoing command, its latency interval, then braking. The
// command has already been acceleration-limited by the caller.
bool safeCommand(const RobotState& actual, const VelocityCommand& command,
                 const Costmap& map, const MotionLimits& limits,
                 const PlannerConfig& config, double reaction_time, bool hard_only = false);

} // namespace navigation
