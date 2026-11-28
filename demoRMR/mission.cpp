#include "mission.h"

#include "geometry.h"
#include "mapgrid.h"

#include <QFile>
#include <QJsonArray>
#include <QJsonDocument>
#include <QJsonObject>
#include <algorithm>

QString pointTypeName(PointType type)
{
    switch (type) {
    case PointType::Turn: return "operation";
    case PointType::Wait: return "wait";
    case PointType::Transit: break;
    }
    return "transit";
}

PointType pointTypeFromName(const QString &name)
{
    if (name == "operation")
        return PointType::Turn;
    if (name == "wait")
        return PointType::Wait;
    return PointType::Transit;
}

// Walks a leg and reports its first unsafe point. When the robot itself stands
// closer to a wall than the safety radius, the unsafe stretch it starts in is skipped.
static bool legCollision(const MapGrid &map, const QPointF &from, const QPointF &to,
                         bool skipStartZone, QPointF *hit)
{
    const int steps = std::max(1, int(distance(from, to) / 20.0));
    bool leftStartZone = !skipStartZone;
    for (int i = 0; i <= steps; ++i) {
        const QPointF p = from + (to - from) * (double(i) / steps);
        const bool safe = map.isSafe(p, kSafetyRadiusMm);
        if (safe) {
            leftStartZone = true;
        } else if (leftStartZone) {
            *hit = p;
            return true;
        }
    }
    return false;
}

RouteCheck checkRoute(const MapGrid &map, const QPointF &start, bool hasStart,
                      const QVector<Waypoint> &points)
{
    RouteCheck result;
    for (int i = 0; i < points.size(); ++i) {
        QPointF hit;
        bool blocked = false;
        if (!map.isSafe(points[i].pos, kSafetyRadiusMm)) {
            hit = points[i].pos;
            blocked = true;
        } else if (i > 0) {
            blocked = legCollision(map, points[i - 1].pos, points[i].pos, false, &hit);
        } else if (hasStart) {
            blocked = legCollision(map, start, points[i].pos, true, &hit);
        }
        if (blocked) {
            result.collisions << hit;
            result.blockedLegs << i;
        }
    }
    return result;
}

static double distanceToSegment(const QPointF &p, const QPointF &a, const QPointF &b)
{
    const QPointF ab = b - a;
    const double len2 = QPointF::dotProduct(ab, ab);
    const double t = len2 > 0 ? std::clamp(QPointF::dotProduct(p - a, ab) / len2, 0.0, 1.0) : 0.0;
    return distance(p, a + ab * t);
}

int insertIndexFor(const QVector<Waypoint> &points, const QPointF &p, double toleranceMm)
{
    int best = points.size();
    double bestDistance = toleranceMm;
    for (int i = 1; i < points.size(); ++i) {
        const double d = distanceToSegment(p, points[i - 1].pos, points[i].pos);
        if (d < bestDistance) {
            bestDistance = d;
            best = i;
        }
    }
    return best;
}

bool saveMission(const QString &path, const QString &mapFile, const QVector<Waypoint> &points,
                 QString *error)
{
    QJsonArray list;
    for (const Waypoint &w : points) {
        QJsonObject o;
        o["x_mm"] = qRound(w.pos.x() * 10.0) / 10.0;
        o["y_mm"] = qRound(w.pos.y() * 10.0) / 10.0;
        o["type"] = pointTypeName(w.type);
        list.append(o);
    }
    QJsonObject root;
    root["format"] = "hmi-mission";
    root["version"] = 1;
    root["map"] = mapFile;
    root["waypoints"] = list;

    QFile file(path);
    if (!file.open(QIODevice::WriteOnly | QIODevice::Truncate)) {
        *error = file.errorString();
        return false;
    }
    file.write(QJsonDocument(root).toJson());
    return true;
}

bool loadMission(const QString &path, QVector<Waypoint> *points, QString *mapFile, QString *error)
{
    QFile file(path);
    if (!file.open(QIODevice::ReadOnly)) {
        *error = file.errorString();
        return false;
    }
    QJsonParseError parseError;
    const QJsonDocument doc = QJsonDocument::fromJson(file.readAll(), &parseError);
    const QJsonObject root = doc.object();
    if (doc.isNull() || root["format"].toString() != "hmi-mission") {
        *error = "Not a mission file.";
        return false;
    }
    QVector<Waypoint> loaded;
    for (const QJsonValue &v : root["waypoints"].toArray()) {
        const QJsonObject o = v.toObject();
        if (!o.contains("x_mm") || !o.contains("y_mm")) {
            *error = "A waypoint is missing coordinates.";
            return false;
        }
        loaded.append({QPointF(o["x_mm"].toDouble(), o["y_mm"].toDouble()),
                       pointTypeFromName(o["type"].toString())});
    }
    *points = loaded;
    *mapFile = root["map"].toString();
    return true;
}
