#pragma once

// Central tuning reference. Units: meters, seconds, radians unless marked otherwise.
// Rebuild after edits. Runtime UI settings may override these defaults.
// Algorithm config structs retain their standalone defaults; NavigationSettings
// below defines the live application preset. Change that preset for robot tuning.
// Packet formats, array sizes, conversion factors and drawing styles stay in code.
#include "navigation/types.hpp"

namespace navigation {
enum class ControllerKind { Dwa, Mppi };
constexpr double controller_recovery_speed = 0.15; // Soft-cost escape speed, m/s.

struct OdometryConfig {
    double left_meters_per_tick = 0.00008529209049773756;
    double right_meters_per_tick = 0.00008529209049773756;
    double wheel_separation = 0.23;
    bool use_gyro_heading = false;
};

struct DeskewConfig {
    // Pose of laser in base: mounting translation and counterclockwise yaw.
    Pose2D laser_in_base;
    double min_range = 0.05;
    double max_range = 12.0;
    bool clear_no_return = false; // Interpret explicit zero/+infinity returns as free rays.
    double no_return_range = 2.0; // Clear only this far, not the sensor's nominal maximum.
};

struct MapperConfig {
    double size_meters = 10.0;
    double resolution = 0.05;
    double observation_lifetime = 5.0;
};

struct CostmapConfig {
    double robot_radius = 0.18;
    double hard_margin = 0.08;
    double soft_inflation = 1.0; // Extent beyond footprint + hard margin.
    double cost_decay = 3.0; // Exponential decay per meter.
};

struct MotionLimits {
    double max_forward = 0.7;
    double max_reverse = 0.7;
    double max_angular = 1.5;
    double acceleration = 0.6;
    double braking = 0.8;
    double angular_acceleration = 10.0;
    double max_wheel_speed = 0.0; // m/s; zero disables the differential-drive constraint.
    double wheel_separation = 0.23;
};

struct PlannerConfig {
    double horizon = 5.0;
    int beam_width = 50;
    double time_budget_ms = 500.0;
    double slow_cost = 0.8;
    double fast_cost = 0.15;
    double reference_speed = 1.0;
    double command_latency = 0.1;
    double max_plan_age = 0.75;
    double max_sensor_age = 0.5;
};

struct DwaConfig {
    double horizon = 2.0;
    double pose_lookahead = 2.0;
    double position_weight = 4.0;
    double heading_weight = 0.35;
    double speed_weight = 8.0;
    double cost_weight = 0.0;
    double turn_weight = 0.05;
    double smooth_weight = 0.2;
    int linear_samples = 5;
    int angular_samples = 13;
    double max_angular = 1.5;
};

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

} // namespace navigation

// Gesture recognition and hand-to-velocity response.
// Total screen proportion used for control, centered on the hand's closure position.
constexpr double LEFT_HAND_CONTROL_SPAN = 0.2;
constexpr double RIGHT_HAND_CONTROL_SPAN = 0.2;

enum class VelocityProfile
{
    Linear,
    Exponential
};

constexpr VelocityProfile LEFT_HAND_VELOCITY_PROFILE = VelocityProfile::Exponential;
constexpr VelocityProfile RIGHT_HAND_VELOCITY_PROFILE = VelocityProfile::Exponential;

// Higher values give finer control near zero. Zero gives a linear response.
constexpr double LEFT_HAND_EXPONENTIAL_STRENGTH = 3.0;
constexpr double RIGHT_HAND_EXPONENTIAL_STRENGTH = 3.0;

// Mean squared spread relative to squared palm length (wrist to middle MCP).
constexpr double FIST_CLOSE_DISPERSION_THRESHOLD = 0.1;
constexpr double FIST_OPEN_DISPERSION_THRESHOLD = 0.15;


// Live navigation preset: odometry, deskew, map, costmap and controllers.
struct NavigationSettings {
    NavigationSettings()
    {
        // Live robot defaults. These override the standalone configs above.
        // Odometry and LiDAR mounting (meters, radians, acquisition seconds).
        odometry.left_meters_per_tick = 0.00008529209;
        odometry.right_meters_per_tick = 0.00008529209;
        odometry.wheel_separation = 0.23;
        odometry.use_gyro_heading = false;
        deskew.laser_in_base.x = 0;
        deskew.laser_in_base.y = 0;
        deskew.laser_in_base.heading = 0;
        deskew.min_range = 0.05;
        deskew.max_range = 12.0;
        deskew.clear_no_return = true;
        deskew.no_return_range = 2.0;

        // Rolling map and footprint inflation.
        mapping.size_meters = 10.0;
        mapping.resolution = 0.04;
        mapping.observation_lifetime = 4.9;
        inflation.robot_radius = 0.12;
        inflation.hard_margin = 0.0;
        inflation.soft_inflation = 0.0;
        inflation.cost_decay = 3.0;

        // Shared collision policy and freshness limits.
        planner.horizon = 5.0;
        planner.beam_width = 50; // Legacy beam planner only, not MPPI/DWA.
        planner.time_budget_ms = 500.0; // Legacy beam planner only.
        planner.slow_cost = 0.99;
        planner.fast_cost = 0.35;
        planner.reference_speed = 1.0;
        planner.command_latency = 0.1;
        planner.max_plan_age = 0.75;
        planner.max_sensor_age = 0.5;

        // DWA fallback/controller choice.
        dwa.horizon = 2.0;
        dwa.pose_lookahead = 2.0;
        dwa.position_weight = 4.0;
        dwa.heading_weight = 0.35;
        dwa.speed_weight = 8.0;
        dwa.cost_weight = 0.0;
        dwa.turn_weight = 0.05;
        dwa.smooth_weight = 0.2;
        dwa.linear_samples = 5;
        dwa.angular_samples = 13;
        dwa.max_angular = 1.5;

        // Simplified MPPI: sampling, noise and scoring.
        mppi.horizon = 2.0;
        mppi.pose_lookahead = 1.0;
        mppi.samples = 1024;
        mppi.iterations = 2;
        mppi.temperature = 0.10;
        mppi.linear_noise = 0.20;
        mppi.angular_noise = 0.9;
        mppi.max_angular = 1.5;
        mppi.time_budget_ms = 15.0;
        mppi.seed = 7;
        mppi.position_weight = 1.0;
        mppi.heading_weight = 1.0;
        mppi.speed_weight = 1.0;
        mppi.cost_weight = 0.0;
        mppi.smooth_weight = 6.0;

        // Assisted motion and physical wheel constraints.
        motion.max_forward = 1.0;
        motion.max_reverse = 1.0;
        motion.max_angular = 1.5;
        motion.acceleration = 1.0;
        motion.braking = 0.8;
        motion.angular_acceleration = 2.0;
        motion.max_wheel_speed = 0.7;
        motion.wheel_separation = odometry.wheel_separation;
    }
    // Shared acquisition clock uses microseconds, verified on the live setup.
    double seconds_per_tick = 0.000001;
    double lidar_angle_sign = -1.0;
    navigation::OdometryConfig odometry;
    navigation::DeskewConfig deskew;
    navigation::MapperConfig mapping;
    navigation::CostmapConfig inflation;
    navigation::PlannerConfig planner;
    navigation::DwaConfig dwa;
    navigation::MppiConfig mppi;
    navigation::ControllerKind controller = navigation::ControllerKind::Mppi;
    navigation::MotionLimits motion;
};

namespace parameters {
namespace ui {
const bool show_skeleton = false; // Visualization only; gesture control remains active.
const int    kForwardSpeed = 500;
const int    kBackSpeed    = -250;
const double kRotSpeed     = 3.14159/2; // rad/s; forward/back speeds above are mm/s.

// Connection watchdog, milliseconds.
const int kFirstDataTimeoutMs = 5000;      // Initial telemetry wait.
const int kDataTimeoutMs      = 2000;      // Communication loss threshold.

// Front obstacle indication (degrees, millimeters).
const double kFrontHalfAngle  = 30.0;      // Front sector half-angle, degrees.
const double kMinValidMm      = 130.0;     // Ignore closer raw proximity points, mm.
const double kObstacleWarnMm  = 600.0;     // Proximity warning, mm.
const double kObstacleStopMm  = 300.0;     // Proximity stop indication, mm.

} // namespace ui
} // namespace parameters

namespace parameters {
namespace camera {
const double kMinValidMm   = 130.0;   // Ignore closer raw proximity points, mm.
const double kWarnMm       = 600.0;   // < 60 cm varovanie
const double kStopMm       = 300.0;   // < 30 cm nebezpecenstvo

const double kLidarHeightCm  = 21.0;    // LiDAR height above ground, cm.
const double kCameraHeightCm = 11.5;    // Camera height above ground, cm.
const double kCameraOffsetCm = -14.5;   // Camera forward offset relative to LiDAR, cm.
const double kCameraHFovDeg  = 64.0;    // Horizontal camera field of view, degrees.
const double kMinDepthCm     = 5.0;     // Minimum projection depth, cm.
const int    kSectorDeg    = 10;      // Proximity sector width, degrees.
const int    kSectors      = 360 / kSectorDeg;

} // namespace camera
} // namespace parameters

namespace parameters {
namespace escape {
constexpr bool enabled = true;
constexpr double max_linear = 0.05; // m/s, requested direction only.
constexpr double max_angular = 0.3; // rad/s, circular footprint.
constexpr double max_measured_linear = 0.15; // Entry guard; prediction keeps actual velocity.
constexpr double max_measured_angular = 0.6;
constexpr double prediction_seconds = 0.5;
constexpr double check_step = 0.02;
}
namespace control {
constexpr double MAX_VEL = 1.0, MIN_VEL = -1.0; // Human linear request bounds, m/s.
constexpr double MAX_ANG_VEL = 1.0, MIN_ANG_VEL = -1.0; // Human yaw bounds, rad/s.
constexpr double MAX_A = 2.0, MAX_E = 10 * 3.14159; // Manual ramp, m/s^2 and rad/s^2.
constexpr bool gesture_enabled = true;
constexpr bool assisted_enabled = true;
}
namespace timing {
constexpr double odometry_max_age = 0.15;
constexpr int input_timeout_ms = 250;
constexpr int telemetry_timeout_ms = 250;
constexpr int status_interval_ms = 100;
constexpr int preview_interval_ms = 200;
constexpr double control_dt_min = 0.005;
constexpr double control_dt_max = 0.1;
constexpr double control_dt_initial = 0.025;
constexpr double rollout_step = 0.1;
constexpr int pending_scan_wait_ms = 250;
constexpr int pending_scan_limit = 5;
constexpr int scan_retry_ms = 50;
constexpr double pose_history_seconds = 3.0;
constexpr double pose_interpolation_gap = 0.1;
constexpr double clock_max_skew = 1.0;
constexpr int clock_reset_samples = 5;
constexpr double clock_reset_max_interval = 0.25;
constexpr double clock_reset_jitter = 0.05;
}
namespace display {
constexpr int scan_stale_ms = 500;
constexpr int plan_stale_ms = 750;
constexpr int pose_stale_ms = 250;
constexpr int camera_stale_ms = 2000;
constexpr int proximity_stale_ms = 1500;
constexpr double inset_half_range = 3.0; // Half-width/height in meters.
constexpr double lidar_half_range = 6.0;
}
} // namespace parameters
