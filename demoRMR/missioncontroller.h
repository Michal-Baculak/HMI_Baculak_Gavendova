#ifndef MISSIONCONTROLLER_H
#define MISSIONCONTROLLER_H

#include "geometry.h"
#include "mission.h"

#include <QObject>
#include <QString>
#include <QVector>
#include <optional>

// Drives the robot through a list of waypoints using the localized pose.
// It is a pure state machine: MainWindow calls update() periodically and sends
// the returned command to the robot.
class MissionController : public QObject
{
    Q_OBJECT
public:
    // Operation: turn task in progress. Waiting: stopped at a wait point until continueFromWait().
    enum class State { Idle, Running, Paused, Obstacle, Operation, Waiting, Completed, Aborted };

    struct Command
    {
        double forward = 0.0;  // mm/s
        double rotation = 0.0; // rad/s, counter-clockwise positive
    };

    // Values from the last update(), used for the diagnostic log.
    struct Diagnostics
    {
        double distanceMm = 0.0;
        double headingError = 0.0;
        bool turningInPlace = false;
    };

    explicit MissionController(QObject *parent = nullptr);

    // finalHeading: rotate to this heading at the last point (used for docking).
    void start(const QVector<Waypoint> &points, std::optional<double> finalHeading = std::nullopt);
    void pause();
    void resume();
    void abort(const QString &reason);
    // The operator confirmed the wait point: drive on to the next point.
    void continueFromWait();

    Command update(const Pose &pose, double dtSec, double frontClearanceMm);

    State state() const { return m_state; }
    bool isActive() const;
    int targetIndex() const { return m_target; }
    int pointCount() const { return m_points.size(); }
    const QVector<Waypoint> &points() const { return m_points; }
    double remainingMm(const Pose &pose) const;
    const Diagnostics &diagnostics() const { return m_diag; }
    QString stateText() const;

    // Distance at which a lidar obstacle in front of the robot stops the mission.
    static constexpr double kStopDistanceMm = 450.0;

signals:
    void stateChanged(MissionController::State state);
    void waypointReached(int index, bool operation);
    void operationStarted(int index);
    void waitStarted(int index);

private:
    QVector<Waypoint> m_points;
    std::optional<double> m_finalHeading;
    State m_state = State::Idle;
    int m_target = 0;
    bool m_turningInPlace = false;
    bool m_aligning = false;
    double m_operationTurned = 0.0;
    double m_lastTheta = 0.0;
    double m_clearSeconds = 0.0;
    Command m_last;
    Diagnostics m_diag;
    QString m_abortReason;

    void setState(State s);
    Command driveTo(const Pose &pose, const QPointF &target, double dtSec, double frontClearanceMm);
    Command turnTo(const Pose &pose, double heading) const;
    Command ramp(Command wanted, double dtSec);
    void advance();
};

#endif // MISSIONCONTROLLER_H
