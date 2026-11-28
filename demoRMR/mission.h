#ifndef MISSION_H
#define MISSION_H

#include <QPointF>
#include <QString>
#include <QVector>

class MapGrid;

// Robot footprint radius plus a safety margin; used for every collision check.
constexpr double kSafetyRadiusMm = 230.0;

// What the robot does at a point.
enum class PointType {
    Transit, // drives through without stopping
    Turn,    // Operation 1: full turn on the spot, beep and picture
    Wait,    // Operation 2: stops until the operator presses Continue
};

struct Waypoint
{
    QPointF pos;                         // mm, map frame
    PointType type = PointType::Transit;
    bool isOperation() const { return type != PointType::Transit; }
};

// Name of a point type in mission / recording files ("transit", "operation", "wait").
// Turn points keep the name "operation", so older files still load.
QString pointTypeName(PointType type);
PointType pointTypeFromName(const QString &name);

// Result of checking the route robot -> waypoint 1 -> ... -> waypoint n.
struct RouteCheck
{
    QVector<QPointF> collisions;   // first colliding point of every blocked leg
    QVector<int> blockedLegs;      // leg i ends at waypoint i
    bool ok() const { return collisions.isEmpty(); }
};

RouteCheck checkRoute(const MapGrid &map, const QPointF &start, bool hasStart,
                      const QVector<Waypoint> &points);

// Index at which a click at 'p' should be inserted: between the two waypoints whose
// connecting leg passes within 'toleranceMm', otherwise at the end.
int insertIndexFor(const QVector<Waypoint> &points, const QPointF &p, double toleranceMm);

// JSON mission file. Coordinates are stored in millimetres of the map frame.
bool saveMission(const QString &path, const QString &mapFile, const QVector<Waypoint> &points,
                 QString *error);
bool loadMission(const QString &path, QVector<Waypoint> *points, QString *mapFile, QString *error);

#endif // MISSION_H
