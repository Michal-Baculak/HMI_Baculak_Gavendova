#pragma once

#include "../parameters.h"

#include "costmap.hpp"
#include <string>

namespace navigation {

struct VelocityCommand {
    double linear = 0.0;
    double angular = 0.0;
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
