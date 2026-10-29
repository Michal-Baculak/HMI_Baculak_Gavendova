#pragma once

#include "trajectory_planner.hpp"

namespace navigation {

struct CandidateDiagnostics {
    bool evaluated = false;
    bool valid = false;
    std::string reason = "not_evaluated";
    double score = 0; // Complete score only when valid.
    double position_cost = 0, heading_cost = 0, speed_cost = 0, map_cost = 0, smooth_cost = 0;
    VelocityCommand first_command;
    double mean_linear = 0;
    double check_time = 0; // Start of the failed check; braking failure may occur later.
    double raw_cost = 0, padded_cost = 0, allowed_cost = 0, padding = 0;
};

struct ControllerResult {
    PlanResult plan; // Reference and selected prediction; never a tracking request.
    VelocityCommand command; // Hardware velocity setpoint, not a predicted measured velocity.
    std::vector<VelocityCommand> controls; // Targets for successive prediction intervals.
    Pose2D requested_pose;
    Pose2D projected_pose;
    double position_error = 0;
    double heading_error = 0;
    double score = 0;
    bool recovering = false;
    bool hard_escape = false;
    int evaluated_samples = 0;
    int valid_samples = 0;
    int iterations = 0;
    double effective_samples = 0;
    bool budget_hit = false;
    bool used_safe_sample = false;
    CandidateDiagnostics human_candidate, best_candidate, mean_candidate;
};

// Single-owner, no hardware/Qt. Call reset after discontinuities or rejected output.
// A failed computation returns a zero command and no executable prediction.
class LocalController {
public:
    virtual ~LocalController() = default;
    virtual ControllerResult compute(const RobotState& state, const VelocityCommand& intent,
        const MotionLimits& limits, const Costmap& map, double control_dt = 0.1) = 0;
    virtual void reset() = 0;
    virtual double maxAngular() const = 0;
    // Execution feedback: the last command actually sent, including guarded stops.
    virtual void setAppliedCommand(const VelocityCommand&) {}
};

Trajectory requestedTrajectory(const RobotState& state, const VelocityCommand& intent, double horizon);
Pose2D trajectoryPoseAt(const Trajectory& path, double relative_time);
bool validControllerInput(const RobotState& state, const VelocityCommand& intent,
    const MotionLimits& limits, const Costmap& map, double control_dt);
// Select the outgoing target. Prediction still starts from unmodified odometry.
// The caller collision-checks this setpoint before sending it.
VelocityCommand controllerSetpoint(const RobotState& state, const VelocityCommand& intent,
    const ControllerResult& result, const MotionLimits& limits);
// At a standstill/crawl, turning belongs to the human, not avoidance-side selection.
// The caller still acceleration-limits and collision-checks this target.
VelocityCommand inPlaceSteering(const RobotState& state, const VelocityCommand& intent, VelocityCommand target);
bool recoveryStep(const RobotState& current, const RobotState& next, const Costmap& map,
    const PlannerConfig& policy, double dt);
bool recoveryBrake(const RobotState& state, const Costmap& map, const MotionLimits& limits,
    const PlannerConfig& policy);
bool safeRecoveryCommand(const RobotState& actual, const VelocityCommand& command,
    const Costmap& map, const MotionLimits& limits, const PlannerConfig& policy, double reaction_time);

} // namespace navigation
