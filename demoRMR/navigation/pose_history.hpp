#pragma once

#include "types.hpp"
#include "../parameters.h"
#include <deque>

namespace navigation {

class PoseHistory {
public:
    explicit PoseHistory(double duration = parameters::timing::pose_history_seconds,
                         double max_interpolation_gap = parameters::timing::pose_interpolation_gap);
    bool add(const RobotState& state);
    // Linear position and shortest-angle interpolation. No extrapolation, and no
    // interpolation across missing-data gaps larger than max_interpolation_gap.
    bool poseAt(double timestamp, Pose2D& pose) const;
    bool timeRange(double& oldest, double& newest) const;
    void clear() { states_.clear(); }
    std::size_t size() const { return states_.size(); }

private:
    double duration_;
    double max_interpolation_gap_;
    std::deque<RobotState> states_;
};

} // namespace navigation
