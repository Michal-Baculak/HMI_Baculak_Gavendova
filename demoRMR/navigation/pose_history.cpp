#include "pose_history.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace navigation {

PoseHistory::PoseHistory(double duration, double max_interpolation_gap)
    : duration_(duration), max_interpolation_gap_(max_interpolation_gap)
{
    if (!std::isfinite(duration) || duration <= 0.0 ||
        !std::isfinite(max_interpolation_gap) || max_interpolation_gap <= 0.0) {
        throw std::invalid_argument("Pose history duration and interpolation gap must be finite and positive");
    }
}

bool PoseHistory::add(const RobotState& state)
{
    if (!std::isfinite(state.timestamp) || !std::isfinite(state.pose.x) ||
        !std::isfinite(state.pose.y) || !std::isfinite(state.pose.heading)) return false;
    if (!states_.empty() && state.timestamp <= states_.back().timestamp) return false;
    states_.push_back(state);
    const double cutoff = state.timestamp - duration_;
    while (!states_.empty() && states_.front().timestamp < cutoff) states_.pop_front();
    return true;
}

bool PoseHistory::timeRange(double& oldest, double& newest) const
{
    if (states_.empty()) return false;
    oldest = states_.front().timestamp;
    newest = states_.back().timestamp;
    return true;
}

bool PoseHistory::poseAt(double timestamp, Pose2D& pose) const
{
    if (!std::isfinite(timestamp) || states_.empty() ||
        timestamp < states_.front().timestamp || timestamp > states_.back().timestamp) return false;

    const auto next = std::lower_bound(states_.begin(), states_.end(), timestamp,
        [](const RobotState& state, double time) { return state.timestamp < time; });
    if (next->timestamp == timestamp) {
        pose = next->pose;
        return true;
    }
    const auto previous = next - 1;
    const double dt = next->timestamp - previous->timestamp;
    if (dt > max_interpolation_gap_) return false;
    const double fraction = (timestamp - previous->timestamp) / dt;
    Pose2D interpolated;
    interpolated.x = previous->pose.x + fraction * (next->pose.x - previous->pose.x);
    interpolated.y = previous->pose.y + fraction * (next->pose.y - previous->pose.y);
    const double delta = next->pose.heading - previous->pose.heading;
    const double shortest_delta = std::atan2(std::sin(delta), std::cos(delta));
    const double heading = previous->pose.heading + fraction * shortest_delta;
    interpolated.heading = std::atan2(std::sin(heading), std::cos(heading));
    pose = interpolated;
    return true;
}

} // namespace navigation
