#ifndef SCAN_H
#define SCAN_H

#include "geometry.h"
#include "rplidar.h"

#include <QVector>

// One lidar return. The RPLidar angle grows clockwise, 0 deg = robot forward.
struct ScanPoint
{
    double angleDeg = 0.0;
    double distMm = 0.0;
};
using Scan = QVector<ScanPoint>;

Scan toScan(const LaserMeasurement &measurement);

// Point in the robot frame (x forward, y left), mm.
QPointF scanPointLocal(const ScanPoint &p);
QPointF scanPointToWorld(const Pose &pose, const ScanPoint &p);

// Free distance along the robot's path: the nearest lidar point inside a corridor
// as wide as the robot, measured from the robot centre (forward or backward).
double frontClearance(const Scan &scan, double halfWidthMm);
double rearClearance(const Scan &scan, double halfWidthMm);

#endif // SCAN_H
