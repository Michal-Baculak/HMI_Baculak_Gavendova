#include "robot.h"

#include <algorithm>
#include <cmath>

namespace {
// Kobuki: encoder tick length and wheel base (see libRobot).
constexpr double kTickToMm = 0.085292090497737556558;
constexpr double kWheelBaseMm = 230.0;
// Kobuki battery reports 0.1 V units; 16.7 V is full, 13.2 V is empty.
constexpr double kBatteryFull = 16.7;
constexpr double kBatteryEmpty = 13.2;
constexpr int kCommandTimeoutMs = 500;
constexpr int kDetectionPeriodMs = 150;
} // namespace

robot::robot(QObject *parent) : QObject(parent)
{
    qRegisterMetaType<LaserMeasurement>("LaserMeasurement");
    qRegisterMetaType<RobotSample>("RobotSample");
    qRegisterMetaType<Pose>("Pose");
    qRegisterMetaType<BallSighting>("BallSighting");
}

robot::~robot()
{
    disconnectRobot();
}

void robot::connectTo(const std::string &ipaddress, const std::string &mapPath)
{
    disconnectRobot();
    m_hasEncoders = false;
    m_odom = Pose();
    setVelocity(0.0, 0.0);

    m_com = std::make_unique<libRobot>();
    m_threadCom = m_com.get();
    m_com->setLaserParameters(ipaddress, 52999, 5299, std::bind(&robot::processThisLidar, this, std::placeholders::_1));
    m_com->setRobotParameters(ipaddress, 53000, 5300, std::bind(&robot::processThisRobot, this, std::placeholders::_1));
#ifndef DISABLE_AMCL
    m_com->setAMCLParameters(mapPath, 1500, 0.01, 2,
                             std::bind(&robot::processThisAMCLPosition, this, std::placeholders::_1,
                                       std::placeholders::_2, std::placeholders::_3));
#endif
#ifndef DISABLE_OPENCV
    m_com->setCameraParameters("http://" + ipaddress + ":8000/stream.mjpg",
                               std::bind(&robot::processThisCamera, this, std::placeholders::_1));
#endif
    m_com->robotStart();
}

void robot::disconnectRobot()
{
    if (!m_com)
        return;
    setVelocity(0.0, 0.0);
    sendVelocity(0.0, 0.0);
    m_com.reset(); // joins the communication threads
    m_threadCom = nullptr;
}

void robot::setVelocity(double forwardMmPerSec, double rotationRadPerSec)
{
    std::lock_guard<std::mutex> lock(m_commandMutex);
    m_forward = forwardMmPerSec;
    m_rotation = rotationRadPerSec;
    m_commandTime = std::chrono::steady_clock::now();
}

void robot::beep(int frequencyHz, int durationMs)
{
    std::lock_guard<std::mutex> lock(m_commandMutex);
    m_beepHz = frequencyHz;
    m_beepMs = durationMs;
}

void robot::setLocalization(const Pose &pose)
{
#ifndef DISABLE_AMCL
    if (m_com)
        m_com->setAMCLPose(float(pose.x), float(pose.y), float(pose.theta), 60.0f, 0.08f);
#else
    Q_UNUSED(pose);
#endif
}

void robot::sendVelocity(double forward, double rotation)
{
    libRobot *com = m_threadCom;
    if (!com)
        return;
    const bool moving = std::abs(forward) >= 1.0;
    const bool turning = std::abs(rotation) >= 0.01;
    if (!moving && !turning) {
        com->setTranslationSpeed(0);
    } else if (!moving) {
        com->setRotationSpeed(rotation);
    } else if (!turning) {
        com->setTranslationSpeed(int(std::lround(forward)));
    } else {
        // Kobuki sends the arc radius as int16 (mm): nearly straight arcs would
        // overflow, very tight ones are better sent as pure rotation.
        const double radius = forward / rotation;
        if (std::abs(radius) > 30000.0)
            com->setTranslationSpeed(int(std::lround(forward)));
        else if (std::abs(radius) < 2.0)
            com->setRotationSpeed(rotation);
        else
            com->setArcSpeed(int(std::lround(forward)), int(std::lround(radius)));
    }
}

int robot::processThisRobot(const TKobukiData &robotdata)
{
    if (!m_hasEncoders) {
        m_prevLeft = robotdata.EncoderLeft;
        m_prevRight = robotdata.EncoderRight;
        m_hasEncoders = true;
    }
    // Unsigned 16-bit counters: the signed difference handles wrap-around.
    const short dl = short(robotdata.EncoderLeft - m_prevLeft);
    const short dr = short(robotdata.EncoderRight - m_prevRight);
    m_prevLeft = robotdata.EncoderLeft;
    m_prevRight = robotdata.EncoderRight;

    const double ds = (dl + dr) / 2.0 * kTickToMm;
    const double dtheta = (dr - dl) * kTickToMm / kWheelBaseMm;
    const double mid = m_odom.theta + dtheta / 2.0;
    m_odom.x += ds * std::cos(mid);
    m_odom.y += ds * std::sin(mid);
    m_odom.theta = normalizeAngle(m_odom.theta + dtheta);

    RobotSample sample;
    sample.odom = m_odom;
    sample.batteryKnown = robotdata.Battery > 0;
    sample.batteryVolts = robotdata.Battery / 10.0;
    sample.batteryPercent = int(std::clamp((sample.batteryVolts - kBatteryEmpty) / (kBatteryFull - kBatteryEmpty), 0.0, 1.0) * 100.0);
    sample.bumper = robotdata.BumperLeft || robotdata.BumperCenter || robotdata.BumperRight;
    sample.charging = robotdata.Charger != 0;
    emit robotData(sample);

    double forward, rotation;
    int beepHz, beepMs;
    {
        std::lock_guard<std::mutex> lock(m_commandMutex);
        const bool stale = std::chrono::steady_clock::now() - m_commandTime > std::chrono::milliseconds(kCommandTimeoutMs);
        forward = stale ? 0.0 : m_forward;
        rotation = stale ? 0.0 : m_rotation;
        beepHz = m_beepHz;
        beepMs = m_beepMs;
        m_beepHz = 0;
    }
    sendVelocity(forward, rotation);
    if (beepHz > 0 && m_threadCom)
        m_threadCom->setSound(beepHz, beepMs);
    return 0;
}

int robot::processThisLidar(const LaserMeasurement &laserData)
{
    emit lidarData(laserData);
    return 0;
}

int robot::processThisAMCLPosition(float x, float y, float theta)
{
    emit amclPose(Pose{x, y, normalizeAngle(theta)});
    return 0;
}

#ifndef DISABLE_OPENCV
int robot::processThisCamera(cv::Mat cameraData)
{
    if (cameraData.empty() || cameraData.type() != CV_8UC3)
        return 0;
    const QImage frame(cameraData.data, cameraData.cols, cameraData.rows, int(cameraData.step),
                       QImage::Format_BGR888);
    emit cameraFrame(frame.copy());
    // The detector runs here, in the camera thread, so the GUI thread stays free.
    const auto now = std::chrono::steady_clock::now();
    if (now - m_lastDetection >= std::chrono::milliseconds(kDetectionPeriodMs)) {
        m_lastDetection = now;
        emit ballSighting(m_detector->detect(cameraData));
    }
    return 0;
}
#endif
