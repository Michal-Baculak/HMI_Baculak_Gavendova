#pragma once
#include "local_controller.hpp"

namespace navigation {
// Exception only for existing occupied-cell overlap. Unknown space stays forbidden.
bool safeHardEscapeCommand(const RobotState& state, const VelocityCommand& command,
    const Costmap& map, const MotionLimits& limits, double reaction_time);
ControllerResult hardEscapePlan(const RobotState& state, const VelocityCommand& intent,
    const VelocityCommand& previous_command, const MotionLimits& limits, const Costmap& map, double dt);
}
