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
Q_DECLARE_METATYPE(LaserMeasurement)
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
    void navigationRobotInput(const TKobukiData& data);
    void navigationLidarInput(const LaserMeasurement& data);
    void navigationSettingsInput(const NavigationSettings& settings);
    #ifndef DISABLE_OPENCV
    void publishCamera(const cv::Mat &camframe);
#endif
#ifndef DISABLE_SKELETON
void publishSkeleton(const skeleton &skeledata);
#endif
private:

    Controller controller;
    std::mutex control_mutex_;
    bool gesture_control_enabled_ = true;

    std::atomic<double> speed_scale_{1.0};
    std::atomic<double> accel_scale_{1.0};
    std::atomic<double> angular_speed_scale_{1.0};
    std::atomic<double> angular_accel_scale_{1.0};

    QThread navigation_thread_;

    const double MAX_VEL = 0.70, MIN_VEL = -1.0, MAX_ANG_VEL = 1, MIN_ANG_VEL = -1;
    const double MAX_A = 2.0, MAX_E = 5 * PI;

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
