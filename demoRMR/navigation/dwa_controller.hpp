#pragma once

#include "trajectory_planner.hpp"

namespace navigation {

// Defaults are the user's joystick-assist-demo configuration.
struct DwaConfig {
    double horizon = 2.0;
    double pose_lookahead = 2.0;
    double position_weight = 4.0;
    double heading_weight = 0.35;
    double speed_weight = 8.0;
    double cost_weight = 0.0;
    double turn_weight = 0.05;
    double smooth_weight = 0.2;
    int linear_samples = 5;
    int angular_samples = 13;
    double max_angular = 1.5;
};

struct DwaResult {
    PlanResult plan; // Reference and selected rollout for visualization only.
    VelocityCommand command;
    Pose2D requested_pose;
    Pose2D projected_pose;
    double position_error = 0.0;
    double heading_error = 0.0;
    double score = 0.0;
};

class DwaController {
public:
    explicit DwaController(const DwaConfig& config = DwaConfig(),
                           const PlannerConfig& policy = PlannerConfig());
    // control_dt sets the reachable velocity window; rollout integration is 0.1 s.
    // On failure command is zero and the selected rollout is empty.
    DwaResult compute(const RobotState& state, const VelocityCommand& intent,
                      const MotionLimits& limits, const Costmap& map, double control_dt = 0.1) const;

private:
    DwaConfig config_;
    PlannerConfig policy_;
};

} // namespace navigation
