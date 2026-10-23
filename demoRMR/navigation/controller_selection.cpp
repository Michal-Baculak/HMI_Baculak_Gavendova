#include "controller_selection.hpp"
#include <stdexcept>

namespace navigation {
std::unique_ptr<LocalController> createController(ControllerKind kind, const DwaConfig& dwa,
    const MppiConfig& mppi, const PlannerConfig& policy)
{
    switch (kind) {
    case ControllerKind::Dwa: return std::unique_ptr<LocalController>(new DwaController(dwa, policy));
    case ControllerKind::Mppi: return std::unique_ptr<LocalController>(new MppiController(mppi, policy));
    }
    throw std::invalid_argument("Unknown local controller");
}
}
