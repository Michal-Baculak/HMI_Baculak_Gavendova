#include "recording.h"

#include <QDir>
#include <QFileInfo>
#include <QJsonArray>
#include <QJsonDocument>
#include <QJsonObject>
#include <algorithm>

namespace {
constexpr qint64 kPoseIntervalMs = 50;    // 20 Hz
constexpr qint64 kCameraIntervalMs = 333; // 3 frames per second (JPEG encoding runs in the GUI thread)
constexpr qint64 kDetectionHoldMs = 400;  // playback shows a detector box this long after it was recorded

// Index of the last sample with time <= t, or -1.
template <typename T>
int indexAt(const QVector<Stamped<T>> &samples, qint64 t)
{
    auto it = std::upper_bound(samples.begin(), samples.end(), t,
                               [](qint64 time, const Stamped<T> &s) { return time < s.t; });
    return int(it - samples.begin()) - 1;
}

Pose parsePose(const QStringList &f, int first)
{
    return Pose{f.value(first).toDouble(), f.value(first + 1).toDouble(), f.value(first + 2).toDouble()};
}
} // namespace

bool Recorder::start(const QString &directory, const QString &mapPath, const QVector<Waypoint> &points,
                     QString *error)
{
    stop();
    if (!QDir().mkpath(directory + "/frames")) {
        *error = "Cannot create " + directory;
        return false;
    }
    QJsonArray list;
    for (const Waypoint &w : points)
        list.append(QJsonObject{{"x_mm", w.pos.x()}, {"y_mm", w.pos.y()},
                                {"type", pointTypeName(w.type)}});
    QFile meta(directory + "/meta.json");
    if (meta.open(QIODevice::WriteOnly))
        meta.write(QJsonDocument(QJsonObject{{"map", QFileInfo(mapPath).fileName()},
                                             {"map_path", mapPath}, {"waypoints", list}}).toJson());

    m_file.setFileName(directory + "/data.csv");
    if (!m_file.open(QIODevice::WriteOnly | QIODevice::Text)) {
        *error = m_file.errorString();
        return false;
    }
    m_out.setDevice(&m_file);
    m_directory = directory;
    m_frameNumber = 0;
    m_lastOdomMs = m_lastPoseMs = m_lastCameraMs = -1000;
    m_clock.start();
    return true;
}

void Recorder::stop()
{
    if (!m_file.isOpen())
        return;
    m_out << m_clock.elapsed() << ",END\n";
    m_out.flush();
    m_file.close();
}

void Recorder::writePose(const char *type, const Pose &pose, const QString &extra)
{
    m_out << m_clock.elapsed() << ',' << type << ',' << QString::number(pose.x, 'f', 1) << ','
          << QString::number(pose.y, 'f', 1) << ',' << QString::number(pose.theta, 'f', 4) << extra << '\n';
}

void Recorder::addOdometry(const Pose &odom, int batteryPercent)
{
    if (!isRecording() || m_clock.elapsed() - m_lastOdomMs < kPoseIntervalMs)
        return;
    m_lastOdomMs = m_clock.elapsed();
    writePose("ODOM", odom, ',' + QString::number(batteryPercent));
}

void Recorder::addAmcl(const Pose &pose)
{
    if (isRecording())
        writePose("AMCL", pose);
}

void Recorder::addPose(const Pose &pose)
{
    if (!isRecording() || m_clock.elapsed() - m_lastPoseMs < kPoseIntervalMs)
        return;
    m_lastPoseMs = m_clock.elapsed();
    writePose("POSE", pose);
}

void Recorder::addScan(const Scan &scan)
{
    if (!isRecording())
        return;
    m_out << m_clock.elapsed() << ",LIDAR," << scan.size();
    for (const ScanPoint &p : scan)
        m_out << ',' << QString::number(p.angleDeg, 'f', 2) << ',' << qRound(p.distMm);
    m_out << '\n';
}

void Recorder::addCamera(const QImage &frame)
{
    if (!isRecording() || frame.isNull() || m_clock.elapsed() - m_lastCameraMs < kCameraIntervalMs)
        return;
    m_lastCameraMs = m_clock.elapsed();
    const QString name = QString("frames/%1.jpg").arg(++m_frameNumber, 6, 10, QChar('0'));
    if (frame.save(m_directory + '/' + name, "JPG", 80))
        m_out << m_lastCameraMs << ",CAM," << name << '\n';
}

void Recorder::addEvent(const QString &text)
{
    if (!isRecording())
        return;
    QString clean = text;
    clean.replace('\n', ' ');
    m_out << m_clock.elapsed() << ",EVENT," << clean << '\n';
    m_out.flush();
}

void Recorder::addBall(const QPointF &position)
{
    if (!isRecording())
        return;
    m_out << m_clock.elapsed() << ",BALL," << qRound(position.x()) << ',' << qRound(position.y()) << '\n';
    m_out.flush();
}

void Recorder::addDetection(const QRectF &box)
{
    if (!isRecording())
        return;
    m_out << m_clock.elapsed() << ",DET," << QString::number(box.x(), 'f', 4) << ','
          << QString::number(box.y(), 'f', 4) << ',' << QString::number(box.width(), 'f', 4) << ','
          << QString::number(box.height(), 'f', 4) << '\n';
}

bool Recording::load(const QString &directory, QString *error)
{
    *this = Recording();
    QFile data(directory + "/data.csv");
    if (!data.open(QIODevice::ReadOnly | QIODevice::Text)) {
        *error = "No data.csv in " + QDir::toNativeSeparators(directory);
        return false;
    }
    m_directory = directory;

    QFile meta(directory + "/meta.json");
    if (meta.open(QIODevice::ReadOnly)) {
        const QJsonObject root = QJsonDocument::fromJson(meta.readAll()).object();
        m_mapFile = root["map"].toString();
        m_mapPath = root["map_path"].toString();
        for (const QJsonValue &v : root["waypoints"].toArray()) {
            const QJsonObject o = v.toObject();
            m_waypoints.append({QPointF(o["x_mm"].toDouble(), o["y_mm"].toDouble()),
                                pointTypeFromName(o["type"].toString())});
        }
    }

    QTextStream in(&data);
    while (!in.atEnd()) {
        const QString line = in.readLine();
        const int firstComma = line.indexOf(',');
        const int secondComma = line.indexOf(',', firstComma + 1);
        if (firstComma < 0)
            continue;
        const qint64 t = line.left(firstComma).toLongLong();
        const QString type = line.mid(firstComma + 1, secondComma < 0 ? -1 : secondComma - firstComma - 1);
        m_duration = std::max(m_duration, t);
        if (type == "EVENT")
            continue; // events stay in the file for reading, playback does not show them
        const QStringList f = line.split(',');
        if (type == "POSE") {
            m_poses.append({t, parsePose(f, 2)});
        } else if (type == "AMCL") {
            m_amcl.append({t, parsePose(f, 2)});
        } else if (type == "ODOM") {
            m_odom.append({t, parsePose(f, 2)});
            m_battery.append({t, f.value(5).toInt()});
        } else if (type == "LIDAR") {
            Scan scan;
            const int n = f.value(2).toInt();
            for (int i = 0; i < n && 4 + 2 * i < f.size(); ++i)
                scan.append({f[3 + 2 * i].toDouble(), f[4 + 2 * i].toDouble()});
            m_scans.append({t, scan});
        } else if (type == "CAM") {
            m_frames.append({t, f.value(2)});
        } else if (type == "BALL") {
            m_balls.append({t, QPointF(f.value(2).toDouble(), f.value(3).toDouble())});
        } else if (type == "DET") {
            m_detections.append({t, QRectF(f.value(2).toDouble(), f.value(3).toDouble(),
                                           f.value(4).toDouble(), f.value(5).toDouble())});
        }
    }
    if (m_duration == 0 && m_poses.isEmpty()) {
        *error = "The recording is empty.";
        return false;
    }
    return true;
}

Recording::Outcome Recording::outcomeOf(const QString &directory)
{
    QFile data(directory + "/data.csv");
    if (!data.open(QIODevice::ReadOnly))
        return Outcome::None;
    const QByteArray content = data.readAll();
    if (content.contains(",BALL,") || content.contains(",EVENT,Mission successful"))
        return Outcome::Success;
    if (content.contains(",EVENT,Mission failed") || content.contains(",EVENT,Mission started"))
        return Outcome::Failure;
    return Outcome::None;
}

bool Recording::poseAt(qint64 t, Pose *pose) const
{
    const int i = indexAt(m_poses, t);
    if (i < 0)
        return false;
    *pose = m_poses[i].value;
    return true;
}

bool Recording::amclAt(qint64 t, Pose *pose) const
{
    const int i = indexAt(m_amcl, t);
    if (i < 0)
        return false;
    *pose = m_amcl[i].value;
    return true;
}

bool Recording::odomAt(qint64 t, Pose *pose, int *batteryPercent) const
{
    const int i = indexAt(m_odom, t);
    if (i < 0)
        return false;
    *pose = m_odom[i].value;
    *batteryPercent = m_battery[i].value;
    return true;
}

Scan Recording::scanAt(qint64 t) const
{
    const int i = indexAt(m_scans, t);
    return i < 0 ? Scan() : m_scans[i].value;
}

QString Recording::framePathAt(qint64 t) const
{
    const int i = indexAt(m_frames, t);
    return i < 0 ? QString() : m_directory + '/' + m_frames[i].value;
}

QRectF Recording::detectionAt(qint64 t) const
{
    // The detector runs about 6 times per second and only sightings are recorded, so a
    // box older than kDetectionHoldMs means the ball was no longer seen.
    const int i = indexAt(m_detections, t);
    return i >= 0 && t - m_detections[i].t <= kDetectionHoldMs ? m_detections[i].value : QRectF();
}

QVector<QPointF> Recording::trailUntil(qint64 t) const
{
    QVector<QPointF> trail;
    const int last = indexAt(m_poses, t);
    for (int i = 0; i <= last; ++i)
        trail.append(m_poses[i].value.point());
    return trail;
}

QVector<QPointF> Recording::balls() const
{
    QVector<QPointF> balls;
    for (const Stamped<QPointF> &b : m_balls)
        balls.append(b.value);
    return balls;
}

qint64 Recording::ballFoundMs() const
{
    return m_balls.isEmpty() ? -1 : m_balls.first().t;
}
