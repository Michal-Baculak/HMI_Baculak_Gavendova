#include "scan_deskewer.hpp"

#include <cmath>
#include <stdexcept>
#include <utility>

namespace navigation {

ScanDeskewer::ScanDeskewer(const DeskewConfig& config) : config_(config)
{
    if (!std::isfinite(config.min_range) || !std::isfinite(config.max_range) ||
        config.min_range <= 0.0 || config.max_range < config.min_range ||
        !std::isfinite(config.laser_in_base.x) || !std::isfinite(config.laser_in_base.y) ||
        !std::isfinite(config.laser_in_base.heading) ||
        (config.clear_no_return && (!std::isfinite(config.no_return_range) ||
            config.no_return_range < config.min_range || config.no_return_range > config.max_range))) {
        throw std::invalid_argument("Deskew ranges and laser mounting pose are invalid");
    }
}

DeskewStatus ScanDeskewer::deskew(const RawScan& scan, const PoseHistory& poses,
                                 DeskewedScan& output) const
{
    output.rays.clear();
    if (scan.beams.empty()) return DeskewStatus::EmptyScan;
    DeskewedScan result;
    result.rays.reserve(scan.beams.size());
    for (const LaserBeam& beam : scan.beams) {
        if (!std::isfinite(beam.timestamp)) return DeskewStatus::InvalidScan;
        if (!std::isfinite(beam.range) || !std::isfinite(beam.angle) ||
            beam.range < config_.min_range || beam.range > config_.max_range) continue;

        Pose2D robot;
        if (!poses.poseAt(beam.timestamp, robot)) return DeskewStatus::MissingPose;
        const double cosine = std::cos(robot.heading);
        const double sine = std::sin(robot.heading);
        DeskewedRay ray;
        ray.timestamp = beam.timestamp;
        ray.hit = beam.hit;
        ray.origin.x = robot.x + cosine * config_.laser_in_base.x - sine * config_.laser_in_base.y;
        ray.origin.y = robot.y + sine * config_.laser_in_base.x + cosine * config_.laser_in_base.y;
        const double beam_heading = robot.heading + config_.laser_in_base.heading + beam.angle;
        ray.endpoint.x = ray.origin.x + beam.range * std::cos(beam_heading);
        ray.endpoint.y = ray.origin.y + beam.range * std::sin(beam_heading);
        result.rays.push_back(ray);
    }
    if (result.rays.empty()) return DeskewStatus::InvalidScan;
    output = std::move(result);
    return DeskewStatus::Success;
}

} // namespace navigation
