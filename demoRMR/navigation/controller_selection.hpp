#pragma once

#include "dwa_controller.hpp"
#include "mppi_controller.hpp"
#include <memory>

namespace navigation {
enum class ControllerKind { Dwa, Mppi };

// The only construction switch. No registry or plugin system is needed.
std::unique_ptr<LocalController> createController(ControllerKind kind, const DwaConfig& dwa,
    const MppiConfig& mppi, const PlannerConfig& policy);
}
