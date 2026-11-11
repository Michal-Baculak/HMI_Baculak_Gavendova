#include "scan.h"

#include <cmath>
#include <limits>

namespace {
constexpr double kMinRangeMm = 130.0;  // returns from the robot body
constexpr double kMaxRangeMm = 8000.0;
constexpr double kNoObstacle = std::numeric_limits<double>::infinity();

double corridorClearance(const Scan &scan, double halfWidthMm, double direction)
{
    double nearest = kNoObstacle;
    for (const ScanPoint &p : scan) {
        const QPointF local = scanPointLocal(p);
        const double along = local.x() * direction;
        if (along > 0.0 && std::abs(local.y()) < halfWidthMm)
            nearest = std::min(nearest, along);
    }
    return nearest;
}
} // namespace

Scan toScan(const LaserMeasurement &measurement)
{
    Scan scan;
    scan.reserve(measurement.numberOfScans);
    for (int i = 0; i < measurement.numberOfScans && i < 1000; ++i) {
        const LaserData &d = measurement.Data[i];
        if (d.scanDistance >= kMinRangeMm && d.scanDistance <= kMaxRangeMm)
            scan.append({d.scanAngle, d.scanDistance});
    }
    return scan;
}

QPointF scanPointLocal(const ScanPoint &p)
{
    const double a = -p.angleDeg * kPi / 180.0;
    return QPointF(p.distMm * std::cos(a), p.distMm * std::sin(a));
}

QPointF scanPointToWorld(const Pose &pose, const ScanPoint &p)
{
    const QPointF local = scanPointLocal(p);
    const Pose world = composePose(pose, Pose{local.x(), local.y(), 0.0});
    return world.point();
}

double frontClearance(const Scan &scan, double halfWidthMm)
{
    return corridorClearance(scan, halfWidthMm, 1.0);
}

double rearClearance(const Scan &scan, double halfWidthMm)
{
    return corridorClearance(scan, halfWidthMm, -1.0);
}
