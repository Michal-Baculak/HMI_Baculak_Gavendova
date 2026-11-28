#include "missioncontroller.h"

#include <algorithm>
#include <cmath>

namespace {
constexpr double kMaxSpeed = 300.0;          // mm/s
constexpr double kMinSpeed = 60.0;           // mm/s, keeps the robot moving near a point
constexpr double kMaxRotation = 0.7;         // rad/s (faster turns degrade AMCL)
constexpr double kMinRotation = 0.25;        // rad/s, below this the base barely moves
constexpr double kAccel = 250.0;             // mm/s^2
constexpr double kRotAccel = 2.0;            // rad/s^2
constexpr double kTransitTolerance = 150.0;  // mm, pass-through points
constexpr double kStopTolerance = 90.0;      // mm, operation and final points
constexpr double kStartTurnAngle = 0.6;      // rad, turn in place above this error
constexpr double kStopTurnAngle = 0.12;      // rad, drive again below this error
constexpr double kOperationTurn = 2.0 * kPi; // operation task: one full turn
constexpr double kResumeAfter = 1.5;         // s of free path before resuming

double clampAbs(double v, double limit) { return std::clamp(v, -limit, limit); }

double rotationFor(double error)
{
    double w = clampAbs(1.6 * error, kMaxRotation);
    if (std::abs(w) < kMinRotation)
        w = std::copysign(kMinRotation, error);
    return w;
}
} // namespace

MissionController::MissionController(QObject *parent) : QObject(parent) {}

void MissionController::start(const QVector<Waypoint> &points, std::optional<double> finalHeading)
{
    m_points = points;
    m_finalHeading = finalHeading;
    m_target = 0;
    m_turningInPlace = false;
    m_aligning = false;
    m_last = {};
    m_abortReason.clear();
    setState(points.isEmpty() ? State::Completed : State::Running);
}

void MissionController::pause()
{
    if (m_state == State::Running || m_state == State::Obstacle || m_state == State::Operation
        || m_state == State::Waiting)
        setState(State::Paused);
}

void MissionController::continueFromWait()
{
    if (m_state != State::Waiting)
        return;
    m_last = {};
    emit waypointReached(m_target, true);
    advance();
}

void MissionController::resume()
{
    if (m_state == State::Paused) {
        m_last = {};
        setState(State::Running);
    }
}

void MissionController::abort(const QString &reason)
{
    if (!isActive())
        return;
    m_abortReason = reason;
    m_last = {};
    setState(State::Aborted);
}

bool MissionController::isActive() const
{
    return m_state == State::Running || m_state == State::Paused || m_state == State::Obstacle
           || m_state == State::Operation || m_state == State::Waiting;
}

void MissionController::setState(State s)
{
    if (s == m_state)
        return;
    m_state = s;
    emit stateChanged(s);
}

QString MissionController::stateText() const
{
    const QString progress = QString("%1/%2").arg(std::min(m_target + 1, int(m_points.size()))).arg(m_points.size());
    switch (m_state) {
    case State::Idle: return "No mission running";
    case State::Running: return m_aligning ? "Aligning at final point" : "Driving to point " + progress;
    case State::Paused: return "Paused at point " + progress;
    case State::Obstacle: return "Obstacle on route - waiting, point " + progress;
    case State::Operation: return "Operation task at point " + progress;
    case State::Waiting: return "Waiting for the operator at point " + progress;
    case State::Completed: return "Mission completed";
    case State::Aborted: return "Mission aborted: " + m_abortReason;
    }
    return QString();
}

double MissionController::remainingMm(const Pose &pose) const
{
    if (!isActive() || m_target >= m_points.size())
        return 0.0;
    double total = distance(pose.point(), m_points[m_target].pos);
    for (int i = m_target + 1; i < m_points.size(); ++i)
        total += distance(m_points[i - 1].pos, m_points[i].pos);
    return total;
}

MissionController::Command MissionController::update(const Pose &pose, double dtSec, double frontClearanceMm)
{
    m_diag = {};
    if (m_state == State::Paused || m_state == State::Waiting || !isActive())
        return m_last = {};

    if (m_state == State::Operation) {
        m_operationTurned += std::abs(normalizeAngle(pose.theta - m_lastTheta));
        m_lastTheta = pose.theta;
        if (m_operationTurned >= kOperationTurn) {
            emit waypointReached(m_target, true);
            advance();
            return m_last = {};
        }
        m_diag.turningInPlace = true;
        return ramp({0.0, kMaxRotation * 0.8}, dtSec);
    }

    if (m_aligning) {
        const double error = normalizeAngle(*m_finalHeading - pose.theta);
        m_diag.headingError = error;
        m_diag.turningInPlace = true;
        if (std::abs(error) < 0.06) {
            m_aligning = false;
            setState(State::Completed);
            return m_last = {};
        }
        return ramp(turnTo(pose, *m_finalHeading), dtSec);
    }

    const Waypoint &target = m_points[m_target];
    const bool stopsHere = target.isOperation() || m_target == m_points.size() - 1;
    const double dist = distance(pose.point(), target.pos);
    m_diag.distanceMm = dist;
    if (dist < (stopsHere ? kStopTolerance : kTransitTolerance)) {
        if (target.type == PointType::Turn) {
            m_operationTurned = 0.0;
            m_lastTheta = pose.theta;
            setState(State::Operation);
            emit operationStarted(m_target);
            return m_last = {};
        }
        if (target.type == PointType::Wait) {
            setState(State::Waiting);
            emit waitStarted(m_target);
            return m_last = {};
        }
        emit waypointReached(m_target, false);
        advance();
        return m_last = {};
    }

    // An obstacle matters only when the robot wants to drive towards it and it is
    // closer than the target. Turning in place is always allowed, so a robot facing
    // a wall can still turn back to its target.
    const Command cmd = driveTo(pose, target.pos, dtSec, frontClearanceMm);
    const bool blocked = cmd.forward > 0.0 && frontClearanceMm < kStopDistanceMm
                         && frontClearanceMm < dist + 200.0;
    if (blocked) {
        m_clearSeconds = 0.0;
        setState(State::Obstacle);
        return m_last = {};
    }
    if (m_state == State::Obstacle) {
        m_clearSeconds += dtSec;
        if (m_clearSeconds < kResumeAfter)
            return m_last = {};
        setState(State::Running);
    }
    return cmd;
}

MissionController::Command MissionController::driveTo(const Pose &pose, const QPointF &target,
                                                      double dtSec, double frontClearanceMm)
{
    const double dx = target.x() - pose.x;
    const double dy = target.y() - pose.y;
    const double error = normalizeAngle(std::atan2(dy, dx) - pose.theta);
    const double dist = std::hypot(dx, dy);
    m_diag.headingError = error;

    // Hysteresis between turning in place and driving avoids oscillation.
    if (std::abs(error) > kStartTurnAngle)
        m_turningInPlace = true;
    else if (std::abs(error) < kStopTurnAngle)
        m_turningInPlace = false;
    m_diag.turningInPlace = m_turningInPlace;

    if (m_turningInPlace)
        return ramp({0.0, rotationFor(error)}, dtSec);

    double speed = std::min(kMaxSpeed, kMinSpeed + 0.9 * dist);
    if (frontClearanceMm < 1000.0) // slow down when something is ahead
        speed = std::min(speed, std::max(kMinSpeed, frontClearanceMm - kStopDistanceMm + kMinSpeed));
    speed *= std::max(0.3, std::cos(error));
    const double rotation = clampAbs(2.0 * error, kMaxRotation * 0.7);
    return ramp({speed, std::abs(error) < 0.02 ? 0.0 : rotation}, dtSec);
}

MissionController::Command MissionController::turnTo(const Pose &pose, double heading) const
{
    return {0.0, rotationFor(normalizeAngle(heading - pose.theta))};
}

MissionController::Command MissionController::ramp(Command wanted, double dtSec)
{
    // Speed up gradually, but slow down immediately (safety first).
    auto limit = [dtSec](double previous, double target, double accel) {
        if (previous * target < 0.0)
            return 0.0; // reversing: stop first
        if (std::abs(target) < std::abs(previous))
            return target;
        return previous + clampAbs(target - previous, accel * dtSec);
    };
    m_last.forward = limit(m_last.forward, wanted.forward, kAccel);
    m_last.rotation = limit(m_last.rotation, wanted.rotation, kRotAccel);
    // Turning in place must reach a speed the base can execute.
    if (wanted.forward == 0.0 && wanted.rotation != 0.0 && std::abs(m_last.rotation) < kMinRotation)
        m_last.rotation = std::copysign(kMinRotation, wanted.rotation);
    return m_last;
}

void MissionController::advance()
{
    ++m_target;
    m_turningInPlace = false;
    if (m_target < m_points.size()) {
        setState(State::Running);
        return;
    }
    m_target = m_points.size() - 1;
    if (m_finalHeading) {
        m_aligning = true;
        setState(State::Running);
    } else {
        setState(State::Completed);
    }
}
