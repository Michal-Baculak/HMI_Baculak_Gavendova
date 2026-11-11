#ifndef GEOMETRY_H
#define GEOMETRY_H

#include <QMetaType>
#include <QPointF>
#include <cmath>

// All world coordinates in the HMI are millimetres in the map frame
// (x to the right, y up, heading in radians counter-clockwise from +x).

constexpr double kPi = 3.14159265358979323846;

inline double normalizeAngle(double a)
{
    while (a > kPi) a -= 2.0 * kPi;
    while (a < -kPi) a += 2.0 * kPi;
    return a;
}

struct Pose
{
    double x = 0.0;
    double y = 0.0;
    double theta = 0.0;

    QPointF point() const { return QPointF(x, y); }
};

// a (+) b : apply relative motion b expressed in the frame of a.
inline Pose composePose(const Pose &a, const Pose &b)
{
    const double c = std::cos(a.theta), s = std::sin(a.theta);
    return {a.x + c * b.x - s * b.y, a.y + s * b.x + c * b.y, normalizeAngle(a.theta + b.theta)};
}

// Motion that takes 'from' to 'to', expressed in the frame of 'from'.
inline Pose relativePose(const Pose &from, const Pose &to)
{
    const double c = std::cos(from.theta), s = std::sin(from.theta);
    const double dx = to.x - from.x, dy = to.y - from.y;
    return {c * dx + s * dy, -s * dx + c * dy, normalizeAngle(to.theta - from.theta)};
}

inline double distance(const QPointF &a, const QPointF &b)
{
    return std::hypot(a.x() - b.x(), a.y() - b.y());
}

// Sample published by the robot thread for every Kobuki packet.
struct RobotSample
{
    Pose odom;             // integrated wheel odometry, mm / rad
    bool batteryKnown = false; // the simulator reports 0 V: no battery model
    int batteryPercent = 0;
    double batteryVolts = 0.0;
    bool bumper = false;
    bool charging = false;
};

Q_DECLARE_METATYPE(Pose)
Q_DECLARE_METATYPE(RobotSample)

#endif // GEOMETRY_H
