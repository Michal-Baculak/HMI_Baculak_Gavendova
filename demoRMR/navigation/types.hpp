#pragma once

#include <cstdint>
#include <vector>

namespace navigation {

// All algorithm inputs use acquisition time in shared seconds, meters, and radians.
// odom is continuous; base has x forward, y left, and positive counterclockwise yaw.
struct Pose2D {
    double x = 0.0;
    double y = 0.0;
    double heading = 0.0;
};

struct RobotState {
    double timestamp = 0.0;
    Pose2D pose;
    double linear_velocity = 0.0;
    double angular_velocity = 0.0;
};

struct WheelSample {
    double timestamp = 0.0;
    std::uint16_t left_encoder = 0;
    std::uint16_t right_encoder = 0;
    bool has_gyro_heading = false;
    double gyro_heading = 0.0;
};

struct LaserBeam {
    double timestamp = 0.0;
    double range = 0.0;
    double angle = 0.0;
    // False for a free-space ray (including explicitly configured no-return clearing).
    bool hit = true;
};

struct RawScan {
    std::vector<LaserBeam> beams;
};

struct Point2D {
    double x = 0.0;
    double y = 0.0;
};

struct DeskewedRay {
    double timestamp = 0.0;
    Point2D origin;
    Point2D endpoint;
    bool hit = true;
};

struct DeskewedScan {
    // Each origin and endpoint is expressed in odom at that beam's acquisition time.
    std::vector<DeskewedRay> rays;
};

} // namespace navigation
