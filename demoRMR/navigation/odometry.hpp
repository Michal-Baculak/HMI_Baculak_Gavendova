#pragma once

#include "../parameters.h"

#include "types.hpp"

namespace navigation {

class Odometry {
public:
    explicit Odometry(const OdometryConfig& config = OdometryConfig());
    // First accepted sample establishes encoder/gyro baselines and zero velocity.
    // Duplicate, backward, nonfinite, or gyro-incomplete samples are rejected
    // without changing state. Fewer than 32768 encoder ticks per interval required.
    bool update(const WheelSample& sample);
    void reset(const Pose2D& pose = Pose2D());
    const RobotState& state() const { return state_; }
    bool initialized() const { return initialized_; }

private:
    OdometryConfig config_;
    RobotState state_;
    WheelSample previous_;
    bool initialized_ = false;
};

} // namespace navigation
