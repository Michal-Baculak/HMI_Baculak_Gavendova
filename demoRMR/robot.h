#ifndef ROBOT_H
#define ROBOT_H

#include <QObject>
#include <QWidget>
#include "librobot.h"
#include "controller.hpp"
#include "gesture.hpp"
#include <mutex>
#include <QThread>
#include "navigation_worker.h"
#include "planning_worker.h"
#include "navigation_log.h"
#ifndef DISABLE_OPENCV

#include "opencv2/core/utility.hpp"
#include "opencv2/highgui/highgui.hpp"
#include "opencv2/imgcodecs.hpp"
#include "opencv2/imgproc/imgproc.hpp"
#include "opencv2/videoio.hpp"
#include <opencv2/core/core.hpp>
#include <opencv2/highgui/highgui.hpp>

Q_DECLARE_METATYPE(cv::Mat)
#endif
#ifndef DISABLE_SKELETON
Q_DECLARE_METATYPE(skeleton)
#endif
class robot : public QObject
{
    Q_OBJECT
public:
    const double M_TO_MM = 1000;

    GestureParser gesture_parser;
    bool startLoging;
    explicit robot(QObject *parent = nullptr);
    ~robot() override;

    void initAndStartRobot(std::string ipaddress);
    void setControlLimits(double speedScale, double accelScale,
                          double angularSpeedScale, double angularAccelScale);

    //tato funkcia len nastavuje hodnoty.. posielaju sa v callbacku(dobre, kvoli asynchronnosti a zabezpeceniu,ze sa poslu len raz pri viacero prepisoch vramci callu)
    void setSpeedVal(double forw,double rots);
    void setGestureControlEnabled(bool enabled);
    void setJoystickInput(double forward, double turn);
    void setAssistedControlEnabled(bool enabled);
    void configureNavigation(const NavigationSettings& settings);
    void clearNavigationMap();
#ifndef DISABLE_SKELETON
    void updateGestures(const skeleton& data);
#endif
    //tato funkcia fyzicky posiela hodnoty do robota
    void setSpeed(double forw,double rots);
signals:
    void publishPosition(double x, double y, double z);
    void publishAMCLPosition(double x, double y, double z);
    void publishLidar(const LaserMeasurement &lidata);
    void publishDeskewedLidar(const LidarFrame& frame);
    void publishNavigationStatus(const QString& text);
    void resetLidarDisplay();
    void resetMapDisplay();
    void navigationMapClearInput();
    void navigationRobotInput(const TKobukiData& data, qint64 received_ns);
    void navigationLidarInput(const LaserMeasurement& data, qint64 received_ns);
    void navigationSettingsInput(const NavigationSettings& settings);
    void planningInput(const PlanningRequest& request);
    void publishPlan(const PlanningResult& result);
    void publishControlStatus(const QString& text);
    void publishAppliedVelocity(double linear, double angular); // Outgoing SI setpoint, after bounds/guards.
    #ifndef DISABLE_OPENCV
    void publishCamera(const cv::Mat &camframe);
#endif
#ifndef DISABLE_SKELETON
void publishSkeleton(const skeleton &skeledata);
#endif
private:
    friend struct RobotSnapshotTestAccess;

    Controller controller;
    NavigationLog navigation_log_;
    quint64 logged_plan_id_ = 0;
    quint64 command_plan_id_ = 0;
    double logged_odometry_time_ = -1;
    std::mutex control_mutex_;
    // Snapshot publication must never wait for the controller computation.
    std::mutex snapshot_mutex_;
    bool gesture_control_enabled_ = true;
    bool joystick_control_ = false;
    bool assisted_control_enabled_ = true;
    bool planning_busy_ = false;
    bool received_robot_data_ = false;
    bool shutting_down_ = false;
    quint64 control_epoch_ = 0;
    quint64 expected_navigation_generation_ = 0;
    NavigationSettings navigation_settings_;
    std::unique_ptr<navigation::LocalController> local_controller_;
    NavigationSnapshot navigation_snapshot_;
    navigation::VelocityCommand last_intent_;
    navigation::VelocityCommand last_applied_command_;
    std::chrono::steady_clock::time_point last_robot_received_;
    std::chrono::steady_clock::time_point last_gesture_received_;
    std::chrono::steady_clock::time_point last_joystick_received_;
    std::chrono::steady_clock::time_point last_planning_request_;
    std::chrono::steady_clock::time_point last_control_status_;
    navigation::MotionLimits motionLimits() const;
    NavigationSnapshot navigationSnapshot();
    void acceptNavigationSnapshot(const NavigationSnapshot& snapshot);
    void acceptPlan(const PlanningResult& result);
    navigation::VelocityCommand assistedCommand(const navigation::VelocityCommand& intent,
        const navigation::MotionLimits& limits, double dt,
        std::chrono::steady_clock::time_point now, QString& status);

    std::atomic<double> speed_scale_{1.0};
    std::atomic<double> accel_scale_{1.0};
    std::atomic<double> angular_speed_scale_{1.0};
    std::atomic<double> angular_accel_scale_{1.0};

    QThread navigation_thread_;
    QThread planning_thread_;

    const double MAX_VEL = 1.0, MIN_VEL = -1.0, MAX_ANG_VEL = 1, MIN_ANG_VEL = -1;
    const double MAX_A = 2.0, MAX_E = 10 * PI;

    ///-----------------------------
    /// toto su rychlosti ktore sa nastavuju setSpeedVal a posielaju v processThisRobot
    double forwardspeed = 0.0;//mm/s
    double rotationspeed = 0.0;//omega/s

    ///toto su callbacky co sa sa volaju s novymi datami
    int processThisLidar(LaserMeasurement laserData);
    int processThisRobot(TKobukiData robotdata);
    int processThisAMCLPosition(float x,float y,float theta);
    #ifndef DISABLE_OPENCV
    int processThisCamera(cv::Mat cameraData);
#endif


    ///pomocne strukutry aby ste si trosku nerobili race conditions
    LaserMeasurement copyOfLaserData;
    #ifndef DISABLE_OPENCV
    cv::Mat frame[3];
#endif
    ///classa ktora riesi komunikaciu s robotom
    libRobot robotCom;


    ///pomocne premenne... moc nerieste naco su
    int datacounter = 0;
    #ifndef DISABLE_OPENCV
    bool useCamera1;
    int actIndex;
#endif


#ifndef DISABLE_SKELETON
int processThisSkeleton(skeleton skeledata);
int updateSkeletonPicture;
     skeleton skeleJoints;
#endif
#ifndef DISABLE_AMCL
public:
    Particle &getBestParticle(){return robotCom.getBestParticle();}
    GridMap &getAmclMap(){return robotCom.getAmclMap();}
    void getGridCoordinates(double realX,double realY, int &gX,int &gY){robotCom.getGridCoordinates(realX, realY, gX, gY);}

#endif

};

#endif // ROBOT_H
