#pragma once

#include "local_controller.hpp"

namespace navigation {

constexpr double dwa_recovery_speed = controller_recovery_speed;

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

using DwaResult = ControllerResult;

class DwaController : public LocalController {
public:
    explicit DwaController(const DwaConfig& config = DwaConfig(),
                           const PlannerConfig& policy = PlannerConfig());
    // control_dt sets the reachable velocity window; rollout integration is 0.1 s.
    // On failure command is zero and the selected rollout is empty.
    DwaResult compute(const RobotState& state, const VelocityCommand& intent,
                      const MotionLimits& limits, const Costmap& map, double control_dt = 0.1) override;
    void reset() override {} // DWA has no warm-start state.
    double maxAngular() const override { return config_.max_angular; }

private:
    DwaConfig config_;
    PlannerConfig policy_;
};

} // namespace navigation
