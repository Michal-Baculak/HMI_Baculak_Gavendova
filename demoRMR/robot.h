#ifndef ROBOT_H
#define ROBOT_H

#include "balldetector.h"
#include "geometry.h"
#include "librobot.h"

#include <QImage>
#include <QObject>
#include <chrono>
#include <memory>
#include <mutex>

Q_DECLARE_METATYPE(LaserMeasurement)

// Qt facade over libRobot. libRobot calls back from its own threads; this class
// converts the data and re-emits it as signals (queued into the GUI thread).
class robot : public QObject
{
    Q_OBJECT
public:
    explicit robot(QObject *parent = nullptr);
    ~robot() override;

    // Starts communication with the robot/simulator; AMCL localizes in mapPath.
    void connectTo(const std::string &ipaddress, const std::string &mapPath);
    void disconnectRobot();

    // Thread-safe; the command is re-sent with every robot packet (about 50 Hz).
    // If it is not refreshed for kCommandTimeoutMs (GUI stalled), the robot stops.
    void setVelocity(double forwardMmPerSec, double rotationRadPerSec);
    void beep(int frequencyHz, int durationMs);
    // Re-seeds AMCL around a pose given by the operator.
    void setLocalization(const Pose &pose);

signals:
    void robotData(const RobotSample &sample);
    void amclPose(const Pose &pose);
    void lidarData(const LaserMeasurement &scan);
    void cameraFrame(const QImage &frame);
    // Result of the ball detector, about 6 times per second while the camera runs.
    void ballSighting(const BallSighting &sighting);

private:
    std::unique_ptr<libRobot> m_com;
    // Used by the libRobot threads; stays valid until those threads are joined.
    libRobot *m_threadCom = nullptr;

    std::mutex m_commandMutex;
    double m_forward = 0.0;
    double m_rotation = 0.0;
    std::chrono::steady_clock::time_point m_commandTime;
    int m_beepHz = 0;
    int m_beepMs = 0;

    // Wheel odometry (robot thread only).
    bool m_hasEncoders = false;
    unsigned short m_prevLeft = 0;
    unsigned short m_prevRight = 0;
    Pose m_odom;

    // Camera thread only.
    std::chrono::steady_clock::time_point m_lastDetection;
#ifndef DISABLE_OPENCV
    std::unique_ptr<BallDetector> m_detector = createBallDetector();
#endif

    int processThisRobot(const TKobukiData &robotdata);
    int processThisLidar(const LaserMeasurement &laserData);
    int processThisAMCLPosition(float x, float y, float theta);
#ifndef DISABLE_OPENCV
    int processThisCamera(cv::Mat cameraData);
#endif
    void sendVelocity(double forward, double rotation);
};

#endif // ROBOT_H
