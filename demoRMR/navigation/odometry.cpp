#include "odometry.hpp"

#include <cmath>
#include <stdexcept>

namespace navigation {
namespace {

int encoderDifference(std::uint16_t current, std::uint16_t previous)
{
    int difference = static_cast<int>(current) - static_cast<int>(previous);
    if (difference > 32767) difference -= 65536;
    if (difference < -32768) difference += 65536;
    return difference;
}

double wrapAngle(double angle)
{
    return std::atan2(std::sin(angle), std::cos(angle));
}

} // namespace

Odometry::Odometry(const OdometryConfig& config) : config_(config)
{
    if (!std::isfinite(config.left_meters_per_tick) || config.left_meters_per_tick <= 0.0 ||
        !std::isfinite(config.right_meters_per_tick) || config.right_meters_per_tick <= 0.0 ||
        !std::isfinite(config.wheel_separation) || config.wheel_separation <= 0.0) {
        throw std::invalid_argument("Odometry scales and wheel separation must be finite and positive");
    }
}

bool Odometry::update(const WheelSample& sample)
{
    if (!std::isfinite(sample.timestamp)) return false;
    if (config_.use_gyro_heading &&
        (!sample.has_gyro_heading || !std::isfinite(sample.gyro_heading))) return false;
    if (initialized_ && sample.timestamp <= previous_.timestamp) return false;

    if (!initialized_) {
        previous_ = sample;
        state_.timestamp = sample.timestamp;
        initialized_ = true;
        return true;
    }

    const int left_ticks = encoderDifference(sample.left_encoder, previous_.left_encoder);
    const int right_ticks = encoderDifference(sample.right_encoder, previous_.right_encoder);
    if (left_ticks == -32768 || right_ticks == -32768) return false;
    const double left = left_ticks * config_.left_meters_per_tick;
    const double right = right_ticks * config_.right_meters_per_tick;
    const double distance = (left + right) / 2.0;
    double heading_change = (right - left) / config_.wheel_separation;
    if (config_.use_gyro_heading) {
        heading_change = wrapAngle(sample.gyro_heading - previous_.gyro_heading);
    }

    // Exact constant-curvature integration, with a stable straight-motion limit.
    const double half_turn = heading_change / 2.0;
    double chord = distance;
    if (std::abs(half_turn) > 1e-9) chord *= std::sin(half_turn) / half_turn;
    const double midpoint_heading = state_.pose.heading + half_turn;
    state_.pose.x += chord * std::cos(midpoint_heading);
    state_.pose.y += chord * std::sin(midpoint_heading);
    state_.pose.heading = wrapAngle(state_.pose.heading + heading_change);
    const double dt = sample.timestamp - previous_.timestamp;
    state_.linear_velocity = distance / dt;
    state_.angular_velocity = heading_change / dt;
    state_.timestamp = sample.timestamp;
    previous_ = sample;
    return true;
}

void Odometry::reset(const Pose2D& pose)
{
    if (!std::isfinite(pose.x) || !std::isfinite(pose.y) || !std::isfinite(pose.heading)) {
        throw std::invalid_argument("Reset pose must be finite");
    }
    state_ = RobotState();
    state_.pose = pose;
    state_.pose.heading = wrapAngle(pose.heading);
    previous_ = WheelSample();
    initialized_ = false;
}

} // namespace navigation
