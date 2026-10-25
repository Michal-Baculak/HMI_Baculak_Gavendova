#include "camera_path.h"
#include <algorithm>
#include <cmath>

CameraTrack projectCameraTrack(const navigation::Trajectory& path,
    const navigation::Pose2D& robot_pose, const QRectF& viewport, double half_width)
{
    CameraTrack track;
    if (viewport.width() <= 0 || viewport.height() <= 0 || !std::isfinite(half_width) || half_width <= 0) return track;
    const double cosine = std::cos(robot_pose.heading);
    const double sine = std::sin(robot_pose.heading);
    double furthest_forward = 0;
    for (const auto& state : path.states) {
        const double dx = state.pose.x - robot_pose.x;
        const double dy = state.pose.y - robot_pose.y;
        const double forward = cosine * dx + sine * dy;
        const double left = -sine * dx + cosine * dy;
        const double heading = state.pose.heading - robot_pose.heading;
        if (!std::isfinite(forward) || !std::isfinite(left) || !std::isfinite(heading)) break;
        if (forward < -0.001) {
            if (!track.left.isEmpty()) break; // Do not fold a loop behind the camera back into view.
            continue;
        }
        furthest_forward = std::max(furthest_forward, forward);
        for (int side : {1, -1}) {
            const double edge_forward = forward - side * half_width * std::sin(heading);
            const double edge_left = left + side * half_width * std::cos(heading);
            const double depth = 1.0 + edge_forward;
            if (depth <= 0.1) return CameraTrack();
            const QPointF point(viewport.center().x() - viewport.width() * 0.55 * edge_left / depth,
                viewport.bottom() - viewport.height() * 0.48 * edge_forward / depth);
            if (side == 1) track.left.append(point);
            else track.right.append(point);
        }
    }
    if (furthest_forward < 0.02 || track.left.size() < 2) return CameraTrack();
    return track;
}
