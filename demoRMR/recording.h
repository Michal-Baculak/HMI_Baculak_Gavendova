#ifndef RECORDING_H
#define RECORDING_H

#include "geometry.h"
#include "mission.h"
#include "scan.h"

#include <QElapsedTimer>
#include <QFile>
#include <QImage>
#include <QRectF>
#include <QString>
#include <QStringList>
#include <QTextStream>
#include <QVector>

// A recording is a folder:
//   meta.json   map file and mission waypoints
//   data.csv    "t_ms,TYPE,..." lines, all stamped with one clock (ms since start):
//               ODOM x y theta battery%   wheel odometry (frame of the start position)
//               AMCL x y theta             AMCL estimate in the map frame
//               POSE x y theta             fused pose used for control
//               LIDAR n a1 d1 a2 d2 ...    raw scan (deg clockwise, mm)
//               CAM  frames/000001.jpg     camera frame saved next to the file
//               EVENT text                 mission / safety events
//               BALL x y                   ball found (map frame, mm)
//               DET x y w h                ball seen by the detector (normalized image box)
class Recorder
{
public:
    bool start(const QString &directory, const QString &mapPath, const QVector<Waypoint> &points,
               QString *error);
    void stop();
    bool isRecording() const { return m_file.isOpen(); }
    QString directory() const { return m_directory; }
    qint64 elapsedMs() const { return m_clock.elapsed(); }

    void addOdometry(const Pose &odom, int batteryPercent);
    void addAmcl(const Pose &pose);
    void addPose(const Pose &pose);
    void addScan(const Scan &scan);
    void addCamera(const QImage &frame);
    void addEvent(const QString &text);
    void addBall(const QPointF &position);
    void addDetection(const QRectF &box);

private:
    QFile m_file;
    QTextStream m_out;
    QElapsedTimer m_clock;
    QString m_directory;
    qint64 m_lastOdomMs = -1000;
    qint64 m_lastPoseMs = -1000;
    qint64 m_lastCameraMs = -1000;
    int m_frameNumber = 0;

    void writePose(const char *type, const Pose &pose, const QString &extra = QString());
};

template <typename T>
struct Stamped
{
    qint64 t = 0;
    T value;
};

class Recording
{
public:
    // Mission result of a recording: successful when the ball was found, failed when a
    // mission ran without finding it, None for a recording without a mission.
    enum class Outcome { None, Success, Failure };
    static Outcome outcomeOf(const QString &directory);

    bool load(const QString &directory, QString *error);
    bool isLoaded() const { return m_duration > 0 || !m_poses.isEmpty(); }

    QString directory() const { return m_directory; }
    QString mapFile() const { return m_mapFile; }
    QString mapPath() const { return m_mapPath; }
    const QVector<Waypoint> &waypoints() const { return m_waypoints; }
    qint64 durationMs() const { return m_duration; }

    // Latest sample at or before time t (false if there is none yet).
    bool poseAt(qint64 t, Pose *pose) const;
    bool amclAt(qint64 t, Pose *pose) const;
    bool odomAt(qint64 t, Pose *pose, int *batteryPercent) const;
    Scan scanAt(qint64 t) const;
    QString framePathAt(qint64 t) const;
    QVector<QPointF> trailUntil(qint64 t) const;
    // Found ball(s), for the whole recording: a successful mission shows its ball all the time.
    QVector<QPointF> balls() const;
    qint64 ballFoundMs() const; // when the ball was found, -1 if never
    // Detector box shown on the camera at time t; empty when the ball was not seen just before.
    QRectF detectionAt(qint64 t) const;

private:
    QString m_directory;
    QString m_mapFile;
    QString m_mapPath;
    QVector<Waypoint> m_waypoints;
    qint64 m_duration = 0;
    QVector<Stamped<Pose>> m_poses;
    QVector<Stamped<Pose>> m_amcl;
    QVector<Stamped<Pose>> m_odom;
    QVector<Stamped<int>> m_battery;
    QVector<Stamped<Scan>> m_scans;
    QVector<Stamped<QString>> m_frames;
    QVector<Stamped<QPointF>> m_balls;
    QVector<Stamped<QRectF>> m_detections;
};

#endif // RECORDING_H
