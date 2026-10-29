#pragma once

#include "../parameters.h"

#include "local_controller.hpp"

namespace navigation {

// Simplified CPU MPPI from the demo, including feasibility checks on the mean.
class MppiController : public LocalController {
public:
    explicit MppiController(const MppiConfig& config = MppiConfig(),
                            const PlannerConfig& policy = PlannerConfig());
    ControllerResult compute(const RobotState& state, const VelocityCommand& intent,
        const MotionLimits& limits, const Costmap& map, double control_dt = 0.1) override;
    void reset() override;
    double maxAngular() const override { return config_.max_angular; }
    void setAppliedCommand(const VelocityCommand& command) override { applied_ = command; has_applied_ = true; }

private:
    MppiConfig config_;
    VelocityCommand applied_;
    bool has_applied_ = false;
    PlannerConfig policy_;
    std::vector<VelocityCommand> previous_;
    VelocityCommand previous_intent_;
    double previous_time_ = 0;
    std::uint32_t random_state_ = 7;
    double gaussian();
};

} // namespace navigation
