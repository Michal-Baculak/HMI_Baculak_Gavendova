#include "odometry.hpp"
#include "pose_history.hpp"
#include "scan_deskewer.hpp"
#include "timestamp_converter.hpp"

#include <algorithm>
#include <cmath>
#include <iostream>
#include <limits>
#include <stdexcept>
#include <string>

using namespace navigation;

namespace {
const double pi = 3.14159265358979323846;

void check(bool condition, const std::string& message)
{
    if (!condition) throw std::runtime_error(message);
}

void near(double actual, double expected, const std::string& message, double tolerance = 1e-9)
{
    if (std::abs(actual - expected) > tolerance || !std::isfinite(actual)) {
        throw std::runtime_error(message + ": expected " + std::to_string(expected) +
                                 ", got " + std::to_string(actual));
    }
}

WheelSample wheels(double time, std::uint16_t left, std::uint16_t right)
{
    WheelSample sample;
    sample.timestamp = time;
    sample.left_encoder = left;
    sample.right_encoder = right;
    return sample;
}

RobotState pose(double time, double x, double y, double heading)
{
    RobotState state;
    state.timestamp = time;
    state.pose.x = x;
    state.pose.y = y;
    state.pose.heading = heading;
    return state;
}

LaserBeam beam(double time, double range, double angle)
{
    LaserBeam result;
    result.timestamp = time;
    result.range = range;
    result.angle = angle;
    return result;
}

void testTimestampClock()
{
    TimestampConverter clock(0.001);
    near(clock.toSeconds(0xfffffff0u), 0.0, "Clock origin");
    near(clock.toSeconds(0x10u), 0.032, "Clock forward wrap");
    near(clock.toSeconds(0xfffffff8u), 0.008, "Delayed beam from before wrap");
    near(clock.toSeconds(0x20u), 0.048, "Delayed input must not move clock anchor");
    clock.reset();
    near(clock.toSeconds(100), 0.0, "Clock reset");
    near(clock.toSeconds(90), -0.01, "Earlier beam relative to initial robot packet");
    near(clock.toSeconds(110), 0.01, "Later packet after earlier beam");
    TimestampConverter guarded(0.000001);
    double seconds = 0;
    check(guarded.toSecondsChecked(1000000, 100, seconds), "Checked clock initializes");
    check(guarded.toSecondsChecked(1030000, 100.03, seconds), "Normal timestamp accepted");
    check(!guarded.toSecondsChecked(1916000000, 100.06, seconds), "Captured forward clock jump rejected");
    check(guarded.toSecondsChecked(1060000, 100.06, seconds), "Valid timestamp resumes without resetting clock");
    near(seconds, 0.06, "Rejected timestamp does not poison anchor");
    check(!guarded.toSecondsChecked(0xffff0000u, 100.07, seconds), "Implausible backward jump rejected");
    check(guarded.toSecondsChecked(1040000, 100.08, seconds), "Delayed beam remains supported");
    check(guarded.toSecondsChecked(11060000, 110.06, seconds), "Real ten-second host pause accepted");
    guarded.reset();
    check(guarded.toSecondsChecked(0xfffffff0u, 200, seconds), "Checked clock reset");
    check(guarded.toSecondsChecked(0x10u, 200.000032, seconds), "Checked clock accepts wraparound");
}

void testOdometry()
{
    OdometryConfig config;
    config.left_meters_per_tick = 0.001;
    config.right_meters_per_tick = 0.001;
    config.wheel_separation = 0.5;
    Odometry odometry(config);
    check(odometry.update(wheels(0, 100, 100)), "First odometry sample");
    check(odometry.update(wheels(0.2, 200, 200)), "Straight motion");
    near(odometry.state().pose.x, 0.1, "Straight x");
    near(odometry.state().pose.y, 0, "Straight y");
    near(odometry.state().linear_velocity, 0.5, "Measured dt");
    check(!odometry.update(wheels(0.2, 400, 400)), "Reject duplicate timestamp");
    check(!odometry.update(wheels(0.1, 400, 400)), "Reject older packet");
    check(odometry.update(wheels(0.4, 300, 300)), "Continue after rejection");
    near(odometry.state().pose.x, 0.2, "Rejected input must not change baseline");

    odometry.reset();
    check(odometry.update(wheels(0, 65530, 65530)), "Wrap baseline");
    check(odometry.update(wheels(0.1, 4, 4)), "Encoder forward wrap");
    near(odometry.state().pose.x, 0.01, "Forward encoder wrap distance");
    check(odometry.update(wheels(0.2, 65530, 65530)), "Encoder reverse wrap");
    near(odometry.state().pose.x, 0, "Reverse encoder wrap distance");

    odometry.reset();
    odometry.update(wheels(0, 1000, 1000));
    odometry.update(wheels(1, 1000, 1250));
    // Left wheel stationary: center follows a circle of radius b/2.
    near(odometry.state().pose.x, 0.25 * std::sin(0.5), "Exact arc x");
    near(odometry.state().pose.y, 0.25 * (1 - std::cos(0.5)), "Exact arc y");
    near(odometry.state().pose.heading, 0.5, "Encoder heading");
    near(odometry.state().angular_velocity, 0.5, "Encoder yaw rate");

    odometry.reset();
    odometry.update(wheels(0, 1000, 1000));
    odometry.update(wheels(1, 900, 1100));
    near(odometry.state().pose.x, 0, "In-place rotation x");
    near(odometry.state().pose.y, 0, "In-place rotation y");
    near(odometry.state().pose.heading, 0.4, "In-place rotation heading");

    config.use_gyro_heading = true;
    Odometry gyro(config);
    check(!gyro.update(wheels(0, 0, 0)), "Gyro mode requires valid gyro data");
    WheelSample first = wheels(0, 0, 0);
    first.has_gyro_heading = true;
    first.gyro_heading = 179 * pi / 180;
    gyro.update(first);
    WheelSample second = wheels(1, 100, 100);
    second.has_gyro_heading = true;
    second.gyro_heading = -179 * pi / 180;
    gyro.update(second);
    near(gyro.state().pose.heading, 2 * pi / 180, "Wrapped relative gyro increment");
    near(gyro.state().linear_velocity, 0.1, "Gyro retains encoder translation");
}

void testPoseHistory()
{
    PoseHistory history(1, 0.2);
    Pose2D result;
    check(!history.poseAt(0, result), "Empty history");
    history.add(pose(0, 0, 0, 179 * pi / 180));
    history.add(pose(0.1, 1, 2, -179 * pi / 180));
    check(history.poseAt(0.05, result), "Interpolated pose");
    near(result.x, 0.5, "Interpolated x");
    near(result.y, 1, "Interpolated y");
    near(std::abs(result.heading), pi, "Shortest heading interpolation");
    check(history.poseAt(0.1, result), "Exact endpoint");
    check(!history.poseAt(-0.01, result), "No past extrapolation");
    check(!history.poseAt(0.11, result), "No future extrapolation");
    check(!history.add(pose(0.1, 3, 3, 0)), "Reject duplicate history");
    history.add(pose(0.5, 0, 0, 0));
    check(!history.poseAt(0.3, result), "Reject interpolation across dropped data");
    history.add(pose(2, 0, 0, 0));
    check(history.size() == 1, "Bounded history duration");
    check(!history.poseAt(0.5, result), "Expired history");
    history.clear();
    check(history.size() == 0, "History reset");
}

void testDeskewing()
{
    PoseHistory history(3, 1.1);
    history.add(pose(0, 0, 0, 0));
    history.add(pose(1, 1, 0, 0));
    ScanDeskewer deskewer;
    RawScan scan;
    scan.beams.push_back(beam(0, 5, 0));
    scan.beams.push_back(beam(0.5, 4.5, 0));
    scan.beams.push_back(beam(1, 4, 0));
    scan.beams.back().hit = false;
    DeskewedScan output;
    check(deskewer.deskew(scan, history, output) == DeskewStatus::Success, "Translating scan");
    for (std::size_t i = 0; i < output.rays.size(); ++i) {
        near(output.rays[i].endpoint.x, 5, "Translation corrected wall");
        near(output.rays[i].origin.x, 0.5 * i, "Per-beam ray origin");
    }
    check(!output.rays.back().hit, "Free-space flag preserved");

    PoseHistory rotation(3, 1.1);
    rotation.add(pose(0, 0, 0, 0));
    rotation.add(pose(1, 0, 0, pi / 2));
    scan.beams.clear();
    scan.beams.push_back(beam(0, 2, 0));
    scan.beams.push_back(beam(0.5, 2, -pi / 4));
    scan.beams.push_back(beam(1, 2, -pi / 2));
    deskewer.deskew(scan, rotation, output);
    for (const DeskewedRay& ray : output.rays) {
        near(ray.endpoint.x, 2, "Rotation corrected target x");
        near(ray.endpoint.y, 0, "Rotation corrected target y");
    }

    DeskewConfig mounting;
    mounting.laser_in_base.x = 0.2;
    mounting.laser_in_base.y = 0.1;
    mounting.laser_in_base.heading = pi / 2;
    ScanDeskewer mounted(mounting);
    scan.beams.clear();
    scan.beams.push_back(beam(1, 2, 0));
    mounted.deskew(scan, rotation, output);
    near(output.rays[0].origin.x, -0.1, "Rotated mounting origin x");
    near(output.rays[0].origin.y, 0.2, "Rotated mounting origin y");
    near(output.rays[0].endpoint.x, -2.1, "Mounting yaw endpoint x");
    near(output.rays[0].endpoint.y, 0.2, "Mounting yaw endpoint y");

    scan.beams.push_back(beam(1.1, 2, 0));
    check(mounted.deskew(scan, rotation, output) == DeskewStatus::MissingPose, "Missing pose status");
    check(output.rays.empty(), "No partial output on missing history");
    scan.beams.pop_back();
    scan.beams.push_back(beam(1, std::numeric_limits<double>::quiet_NaN(), 0));
    check(mounted.deskew(scan, rotation, output) == DeskewStatus::Success, "Skip invalid range");
    check(output.rays.size() == 1, "Invalid return must not become clearing ray");
    scan.beams.push_back(beam(std::numeric_limits<double>::quiet_NaN(), 2, 0));
    check(mounted.deskew(scan, rotation, output) == DeskewStatus::InvalidScan, "Invalid time");
    check(output.rays.empty(), "No stale output after invalid scan");
    scan.beams.clear();
    check(mounted.deskew(scan, rotation, output) == DeskewStatus::EmptyScan, "Empty scan");
}

void testMovingWallEndToEnd()
{
    // Simulated complete revolution while translating and rotating. Each beam
    // observes a fixed wall x=5, when the wall lies in the sensor's forward ray.
    OdometryConfig config;
    config.left_meters_per_tick = 0.001;
    config.right_meters_per_tick = 0.001;
    config.wheel_separation = 0.5;
    Odometry odometry(config);
    PoseHistory poses;
    for (int i = 0; i <= 100; ++i) {
        odometry.update(wheels(i * 0.01, static_cast<std::uint16_t>(i * 3),
                               static_cast<std::uint16_t>(i * 5)));
        poses.add(odometry.state());
    }
    RawScan scan;
    double largest_raw_error = 0;
    for (int i = 0; i < 360; ++i) {
        const double time = i / 360.0;
        const double heading = 0.4 * time;
        const double x = std::sin(heading); // v / omega = 1 m
        const double angle = 2 * pi * i / 360;
        const double cosine = std::cos(heading + angle);
        if (cosine <= 0) continue;
        const double range = (5 - x) / cosine;
        if (range > 12) continue;
        scan.beams.push_back(beam(time, range, angle));
        largest_raw_error = std::max(largest_raw_error, std::abs(range * std::cos(angle) - 5));
    }
    ScanDeskewer deskewer;
    DeskewedScan corrected;
    check(deskewer.deskew(scan, poses, corrected) == DeskewStatus::Success, "End-to-end moving scan");
    check(corrected.rays.size() > 50, "Sufficient simulated wall observations");
    for (const DeskewedRay& ray : corrected.rays) {
        near(ray.endpoint.x, 5, "Straight wall after deskew", 3e-6);
    }
    check(largest_raw_error > 0.1, "Synthetic scan must exhibit meaningful motion distortion");
}

} // namespace

int main()
{
    try {
        testTimestampClock();
        testOdometry();
        testPoseHistory();
        testDeskewing();
        testMovingWallEndToEnd();
        std::cout << "Timestamp, odometry, pose history, and deskewing tests passed.\n";
    } catch (const std::exception& error) {
        std::cerr << error.what() << '\n';
        return 1;
    }
    return 0;
}
