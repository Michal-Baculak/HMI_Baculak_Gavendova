#pragma once

#include "local_controller.hpp"

namespace navigation {

struct MppiConfig {
    double horizon = 3.0;
    double pose_lookahead = 2.0;
    int samples = 256;
    int iterations = 2;
    double temperature = 0.15;
    double linear_noise = 0.25;
    double angular_noise = 0.9;
    double max_angular = 1.5;
    double time_budget_ms = 15.0; // Soft sampling budget. Zero disables it for reproducible tests.
    std::uint32_t seed = 7;
    double position_weight = 4;
    double heading_weight = 0.35;
    double speed_weight = 8;
    double cost_weight = 0;
    double smooth_weight = 0.2;
};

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
