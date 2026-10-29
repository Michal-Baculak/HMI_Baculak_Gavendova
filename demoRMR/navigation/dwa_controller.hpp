#pragma once

#include "../parameters.h"

#include "local_controller.hpp"

namespace navigation {

constexpr double dwa_recovery_speed = controller_recovery_speed;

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
