#include "robot.h"
#include "controller.hpp"
#include <algorithm>

robot::robot(QObject *parent) : QObject(parent)
{
    startLoging=false;
    controller.init(MIN_VEL, MAX_VEL, MIN_ANG_VEL, MAX_ANG_VEL, MAX_A, MAX_E);
    qRegisterMetaType<LaserMeasurement>("LaserMeasurement");
    qRegisterMetaType<TKobukiData>("TKobukiData");
    qRegisterMetaType<NavigationSettings>("NavigationSettings");
    qRegisterMetaType<LidarFrame>("LidarFrame");
    NavigationWorker* navigation = new NavigationWorker;
    navigation->moveToThread(&navigation_thread_);
    connect(&navigation_thread_, &QThread::started, navigation, &NavigationWorker::start);
    connect(&navigation_thread_, &QThread::finished, navigation, &QObject::deleteLater);
    connect(this, &robot::navigationRobotInput, navigation, &NavigationWorker::processRobot, Qt::QueuedConnection);
    connect(this, &robot::navigationLidarInput, navigation, &NavigationWorker::processLidar, Qt::QueuedConnection);
    connect(this, &robot::navigationSettingsInput, navigation, &NavigationWorker::configure, Qt::QueuedConnection);
    connect(this, &robot::navigationMapClearInput, navigation, &NavigationWorker::clearMap, Qt::QueuedConnection);
    connect(navigation, &NavigationWorker::positionUpdated, this, &robot::publishPosition, Qt::QueuedConnection);
    connect(navigation, &NavigationWorker::lidarReady, this, &robot::publishDeskewedLidar, Qt::QueuedConnection);
    connect(navigation, &NavigationWorker::statusUpdated, this, &robot::publishNavigationStatus, Qt::QueuedConnection);
    connect(navigation, &NavigationWorker::displayReset, this, &robot::resetLidarDisplay, Qt::QueuedConnection);
    connect(navigation, &NavigationWorker::mapCleared, this, &robot::resetMapDisplay, Qt::QueuedConnection);
    navigation_thread_.setObjectName("Navigation");
    navigation_thread_.start();
    #ifndef DISABLE_OPENCV
    qRegisterMetaType<cv::Mat>("cv::Mat");
#endif
#ifndef DISABLE_SKELETON
qRegisterMetaType<skeleton>("skeleton");
#endif
}

robot::~robot()
{
    navigation_thread_.quit();
    navigation_thread_.wait();
}

void robot::configureNavigation(const NavigationSettings& settings)
{
    emit navigationSettingsInput(settings);
}

void robot::clearNavigationMap()
{
    emit navigationMapClearInput();
}

void robot::initAndStartRobot(std::string ipaddress)
{

    ///setovanie veci na komunikaciu s robotom/lidarom/kamerou.. su tam adresa porty a callback.. laser ma ze sa da dat callback aj ako lambda.
    /// lambdy su super, setria miesto a ak su rozumnej dlzky,tak aj prehladnost... ak ste o nich nic nepoculi poradte sa s vasim doktorom alebo lekarnikom...
    robotCom.setLaserParameters(ipaddress,52999,5299,/*[](LaserMeasurement dat)->int{std::cout<<"som z lambdy callback"<<std::endl;return 0;}*/std::bind(&robot::processThisLidar,this,std::placeholders::_1));
    robotCom.setRobotParameters(ipaddress,53000,5300,std::bind(&robot::processThisRobot,this,std::placeholders::_1));
    #ifndef DISABLE_AMCL
    robotCom.setAMCLParameters("mapa.txt",1500,0.01,2,std::bind(&robot::processThisAMCLPosition,this,std::placeholders::_1,std::placeholders::_2,std::placeholders::_3));
#endif
  #ifndef DISABLE_OPENCV
    robotCom.setCameraParameters("http://"+ipaddress+":8000/stream.mjpg",std::bind(&robot::processThisCamera,this,std::placeholders::_1));
#endif
   #ifndef DISABLE_SKELETON
      robotCom.setSkeletonParameters("127.0.0.1",23432,23432,std::bind(&robot::processThisSkeleton,this,std::placeholders::_1));
#endif
    ///ked je vsetko nasetovane tak to tento prikaz spusti (ak nieco nieje setnute,tak to normalne nenastavi.cize ak napr nechcete kameru,vklude vsetky info o nej vymazte)
    robotCom.robotStart();
}

void robot::setSpeedVal(double forw, double rots)
{
    std::lock_guard<std::mutex> lock(control_mutex_);
    forwardspeed=forw;
    rotationspeed=rots;
    gesture_control_enabled_ = false;
}

void robot::setGestureControlEnabled(bool enabled)
{
    std::lock_guard<std::mutex> lock(control_mutex_);
    gesture_control_enabled_ = enabled;
    forwardspeed = 0.0;
    rotationspeed = 0.0;
}

void robot::setJoystickInput(double forward, double turn)
{
    forward = std::max(-1.0, std::min(1.0, forward));
    turn = std::max(-1.0, std::min(1.0, turn));
    const double linear_limit = forward >= 0 ? MAX_VEL : -MIN_VEL;
    setSpeedVal(forward * linear_limit * speed_scale_.load() * M_TO_MM,
                turn * MAX_ANG_VEL * angular_speed_scale_.load());
}

#ifndef DISABLE_SKELETON
void robot::updateGestures(const skeleton& data)
{
    std::lock_guard<std::mutex> lock(control_mutex_);
    gesture_parser.process(data);
}
#endif

void robot::setSpeed(double forw, double rots)
{
    if(forw==0 && rots!=0)
        robotCom.setRotationSpeed(rots);
    else if(forw!=0 && rots==0)
        robotCom.setTranslationSpeed(forw);
    else if((forw!=0 && rots!=0))
        robotCom.setArcSpeed(forw,forw/rots);
    else
        robotCom.setTranslationSpeed(0);
}

///toto je calback na data z robota, ktory ste podhodili robotu vo funkcii initAndStartRobot
/// vola sa vzdy ked dojdu nove data z robota. nemusite nic riesit, proste sa to stane
int robot::processThisRobot(TKobukiData robotdata)
{
    emit navigationRobotInput(robotdata);


    ///tu mozete robit s datami z robota


    if(startLoging==true)
    {
        std::ofstream robotlog;
        robotlog.open("robot.log",std::ios::app);
        robotlog<<robotdata.synctimestamp<<" "<<robotdata.EncoderLeft<<" "<<robotdata.EncoderRight<<" "<<(double)(robotdata.GyroAngle/100.0)<<std::endl;
        robotlog.close();
    }


    double commandSpeed;
    double commandRotation;
    {
        std::lock_guard<std::mutex> lock(control_mutex_);
        const double speedScale = speed_scale_.load();
        const double angularSpeedScale = angular_speed_scale_.load();
        controller.setLimits(MIN_VEL * speedScale, MAX_VEL * speedScale,
                             MIN_ANG_VEL * angularSpeedScale, MAX_ANG_VEL * angularSpeedScale,
                             MAX_A * accel_scale_.load(), MAX_E * angular_accel_scale_.load());

        if (!gesture_control_enabled_) {
            controller.setLinVel(forwardspeed / M_TO_MM);
            controller.setAngVel(rotationspeed);
        } else if (!gesture_parser.isValid()) {
            controller.setLinVel(0);
            controller.setAngVel(0);
        } else {
            controller.setLinVel(gesture_parser.getRightHandDelta() * MAX_VEL * speedScale);
            controller.setAngVel(-gesture_parser.getLeftHandDelta() * MAX_ANG_VEL * angularSpeedScale);
        }
        controller.update(1 / 40.0);
        commandSpeed = controller.getCmdVel() * M_TO_MM;
        commandRotation = controller.getCmdAngVel();
    }
    setSpeed(commandSpeed, commandRotation);

    return 0;
}

int robot::processThisAMCLPosition(float x, float y, float theta)
{
    std::cout<<"moja amcl poloha je "<<x<<" "<<y<<" "<<theta<<std::endl;
    emit publishAMCLPosition(x,y,theta);
    return 0;
}

///toto je calback na data z lidaru, ktory ste podhodili robotu vo funkcii initAndStartRobot
/// vola sa ked dojdu nove data z lidaru
int robot::processThisLidar(LaserMeasurement laserData)
{
    if (laserData.numberOfScans <= 0 || laserData.numberOfScans > 1000) return -1;
    emit navigationLidarInput(laserData);

    if(startLoging==true)
    {
        std::ofstream robotlog;
        robotlog.open("laser.log",std::ios::app);
        for(int i=0;i<laserData.numberOfScans;i++)
        {
            robotlog<<laserData.Data[i].timestamp<<" "<<laserData.Data[i].scanDistance<<" "<<laserData.Data[i].scanAngle<<" "<<laserData.Data[i].scanQuality<<std::endl;
        }
        robotlog.close();
    }
    memcpy( &copyOfLaserData,&laserData,sizeof(LaserMeasurement));
    //tu mozete robit s datami z lidaru.. napriklad najst prekazky, zapisat do mapy. naplanovat ako sa prekazke vyhnut.
    // ale nic vypoctovo narocne - to iste vlakno ktore cita data z lidaru
   // updateLaserPicture=1;
    emit publishLidar(copyOfLaserData);
   // update();//tento prikaz prinuti prekreslit obrazovku.. zavola sa paintEvent funkcia


    return 0;

}

  #ifndef DISABLE_OPENCV
///toto je calback na data z kamery, ktory ste podhodili robotu vo funkcii initAndStartRobot
/// vola sa ked dojdu nove data z kamery
int robot::processThisCamera(cv::Mat cameraData)
{

    cameraData.copyTo(frame[(actIndex+1)%3]);//kopirujem do nasej strukury
    actIndex=(actIndex+1)%3;//aktualizujem kde je nova fotka

    emit publishCamera(frame[actIndex]);
    return 0;
}
#endif

  #ifndef DISABLE_SKELETON
/// vola sa ked dojdu nove data z trackera
int robot::processThisSkeleton(skeleton skeledata)
{

    memcpy(&skeleJoints,&skeledata,sizeof(skeleton));

    emit publishSkeleton(skeleJoints);
    return 0;
}
#endif

void robot::setControlLimits(double speedScale, double accelScale,
                             double angularSpeedScale, double angularAccelScale)
{
    speed_scale_.store(speedScale);
    accel_scale_.store(accelScale);
    angular_speed_scale_.store(angularSpeedScale);
    angular_accel_scale_.store(angularAccelScale);
}
