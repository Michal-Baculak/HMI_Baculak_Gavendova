#include "robot.h"
#include "controller.hpp"
#include <algorithm>
#include <QTimer>
#include <cmath>
#include <stdexcept>

namespace {
qint64 nowNanoseconds()
{
    return std::chrono::duration_cast<std::chrono::nanoseconds>(
        std::chrono::steady_clock::now().time_since_epoch()).count();
}
}

robot::robot(QObject *parent) : QObject(parent)
{
    startLoging=false;
    controller.init(MIN_VEL, MAX_VEL, MIN_ANG_VEL, MAX_ANG_VEL, MAX_A, MAX_E);
    qRegisterMetaType<LaserMeasurement>("LaserMeasurement");
    qRegisterMetaType<TKobukiData>("TKobukiData");
    qRegisterMetaType<NavigationSettings>("NavigationSettings");
    qRegisterMetaType<LidarFrame>("LidarFrame");
    qRegisterMetaType<PlanningRequest>("PlanningRequest");
    qRegisterMetaType<PlanningResult>("PlanningResult");
    PlanningWorker* planner = new PlanningWorker;
    planner->moveToThread(&planning_thread_);
    connect(&planning_thread_, &QThread::finished, planner, &QObject::deleteLater);
    connect(this, &robot::planningInput, planner, &PlanningWorker::makePlan, Qt::QueuedConnection);
    connect(planner, &PlanningWorker::planReady, this, &robot::acceptPlan, Qt::DirectConnection);
    planning_thread_.setObjectName("DWA preview");
    planning_thread_.start();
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
    connect(navigation, &NavigationWorker::snapshotReady, this, [this](const NavigationSnapshot& snapshot) {
        std::lock_guard<std::mutex> lock(control_mutex_);
        if (snapshot.generation == expected_navigation_generation_) navigation_snapshot_ = snapshot;
    }, Qt::DirectConnection);
    navigation_thread_.setObjectName("Navigation");
    navigation_thread_.start();
    QTimer* watchdog = new QTimer(this);
    connect(watchdog, &QTimer::timeout, this, [this]() {
        std::lock_guard<std::mutex> lock(control_mutex_);
        if (received_robot_data_ && std::chrono::steady_clock::now() - last_robot_received_ > std::chrono::milliseconds(250)) {
            // This host watchdog covers missing callbacks; a robot-side watchdog is
            // still required for a stalled process or failed connection.
            setSpeed(0, 0);
            controller.resetVelocity(0, 0);
            emit publishControlStatus("Stop requested: robot telemetry timeout");
        }
    });
    watchdog->start(50);
    #ifndef DISABLE_OPENCV
    qRegisterMetaType<cv::Mat>("cv::Mat");
#endif
#ifndef DISABLE_SKELETON
qRegisterMetaType<skeleton>("skeleton");
#endif
}

robot::~robot()
{
    {
        std::lock_guard<std::mutex> lock(control_mutex_);
        shutting_down_ = true;
        if (received_robot_data_) setSpeed(0, 0);
    }
    planning_thread_.quit();
    planning_thread_.wait();
    navigation_thread_.quit();
    navigation_thread_.wait();
}

void robot::configureNavigation(const NavigationSettings& settings)
{
    try {
        navigation::DwaController controller(settings.dwa, settings.planner);
        if (!navigation::validLimits(settings.motion)) throw std::invalid_argument("Invalid motion limits");
    } catch (const std::exception& error) {
        emit publishNavigationStatus(QString("Invalid navigation settings: %1").arg(error.what()));
        return;
    }
    {
        std::lock_guard<std::mutex> lock(control_mutex_);
        navigation_settings_ = settings;
        ++expected_navigation_generation_;
        ++control_epoch_;
        navigation_snapshot_ = NavigationSnapshot();
    }
    emit navigationSettingsInput(settings);
}

void robot::clearNavigationMap()
{
    {
        std::lock_guard<std::mutex> lock(control_mutex_);
        ++expected_navigation_generation_;
        ++control_epoch_;
        navigation_snapshot_ = NavigationSnapshot();
    }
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
    if (gesture_control_enabled_ || (forw == 0 && rots == 0) || forw * forwardspeed < 0) {
        ++control_epoch_;
    }
    forwardspeed=forw;
    rotationspeed=rots;
    gesture_control_enabled_ = false;
    joystick_control_ = false;
}

void robot::setGestureControlEnabled(bool enabled)
{
    std::lock_guard<std::mutex> lock(control_mutex_);
    gesture_control_enabled_ = enabled;
    joystick_control_ = false;
    forwardspeed = 0.0;
    rotationspeed = 0.0;
    ++control_epoch_;
}

void robot::setAssistedControlEnabled(bool enabled)
{
    std::lock_guard<std::mutex> lock(control_mutex_);
    assisted_control_enabled_ = enabled;
    ++control_epoch_;
    if (!enabled) {
        forwardspeed = 0;
        rotationspeed = 0;
        gesture_control_enabled_ = false;
    }
}

navigation::MotionLimits robot::motionLimits() const
{
    navigation::MotionLimits limits = navigation_settings_.motion;
    limits.max_forward = std::min(MAX_VEL, limits.max_forward) * speed_scale_.load();
    limits.max_reverse = std::min(-MIN_VEL, limits.max_reverse) * speed_scale_.load();
    limits.max_angular = std::min(limits.max_angular, navigation_settings_.dwa.max_angular) * angular_speed_scale_.load();
    limits.acceleration = std::min(limits.acceleration, MAX_A * accel_scale_.load());
    limits.braking = std::min(limits.braking, MAX_A * accel_scale_.load());
    limits.angular_acceleration = std::min(limits.angular_acceleration, MAX_E * angular_accel_scale_.load());
    return limits;
}

void robot::acceptPlan(const PlanningResult& result)
{
    {
        std::lock_guard<std::mutex> lock(control_mutex_);
        planning_busy_ = false;
        if (assisted_control_enabled_ || result.control_epoch != control_epoch_ ||
            result.map_generation != expected_navigation_generation_) return;
    }
    emit publishPlan(result);
}

navigation::VelocityCommand robot::assistedCommand(const navigation::VelocityCommand& intent,
    const navigation::MotionLimits& limits, double dt,
    std::chrono::steady_clock::time_point now, QString& status)
{
    const NavigationSnapshot& snapshot = navigation_snapshot_;
    const navigation::PlannerConfig& config = navigation_settings_.planner;
    navigation::VelocityCommand command;
    if (!snapshot.has_odometry || !snapshot.costmap || snapshot.generation != expected_navigation_generation_) {
        status = "Assisted: stop requested, waiting for odometry and costmap";
        return command;
    }
    const double odom_age = std::chrono::duration<double>(now - snapshot.robot_received).count();
    const double lidar_age = std::chrono::duration<double>(now - snapshot.lidar_received).count();
    if (odom_age > std::min(0.15, config.max_sensor_age) || lidar_age > config.max_sensor_age ||
        snapshot.state.timestamp - snapshot.costmap->timestamp > config.max_sensor_age) {
        status = "Assisted: stop requested, stale odometry or lidar";
        return command;
    }
    navigation::VelocityCommand target;
    const bool released = std::abs(intent.linear) < 1e-6 && std::abs(intent.angular) < 1e-6;
    const navigation::DwaResult selected = navigation::DwaController(navigation_settings_.dwa, config).compute(
        snapshot.state, intent, limits, *snapshot.costmap, dt);
    const double computation_time = std::chrono::duration<double>(std::chrono::steady_clock::now() - now).count();
    if (odom_age + computation_time > std::min(0.15, config.max_sensor_age) ||
        lidar_age + computation_time > config.max_sensor_age) {
        status = "Assisted DWA: stop requested, sensors became stale during calculation";
        return command;
    }
    if (!released && selected.plan.status == navigation::PlanStatus::Valid) target = selected.command;
    status = released ? "Assisted DWA: stopping on command release" : QString::fromStdString(selected.plan.reason);
    if (now - last_control_status_ > std::chrono::milliseconds(100)) {
        PlanningResult display;
        display.plan = selected.plan;
        display.intent = intent;
        display.limits = limits;
        display.control_epoch = control_epoch_;
        display.map_generation = snapshot.generation;
        display.position_error = selected.position_error;
        display.heading_error = selected.heading_error;
        emit publishPlan(display);
    }
    navigation::RobotState next = navigation::advanceMotion(snapshot.state, target, limits, dt);
    command.linear = next.linear_velocity;
    command.angular = next.angular_velocity;
    const double reaction = config.command_latency + odom_age + computation_time + dt;
    if (!navigation::safeCommand(snapshot.state, command, *snapshot.costmap, limits, config, reaction)) {
        next = navigation::advanceMotion(snapshot.state, navigation::VelocityCommand(), limits, dt);
        command.linear = next.linear_velocity;
        command.angular = next.angular_velocity;
        status = "Assisted DWA: braking, final cost/collision check rejected velocity command";
        if (!navigation::safeCommand(snapshot.state, command, *snapshot.costmap, limits, config, reaction, true)) {
            command = navigation::VelocityCommand();
            status = "Assisted: stop requested; no verified collision-free braking continuation";
        }
    }
    return command;
}

void robot::setJoystickInput(double forward, double turn)
{
    forward = std::max(-1.0, std::min(1.0, forward));
    turn = std::max(-1.0, std::min(1.0, turn));
    const double linear_limit = forward >= 0 ? MAX_VEL : -MIN_VEL;
    setSpeedVal(forward * linear_limit * speed_scale_.load() * M_TO_MM,
                turn * MAX_ANG_VEL * angular_speed_scale_.load());
    std::lock_guard<std::mutex> lock(control_mutex_);
    joystick_control_ = true;
    last_joystick_received_ = std::chrono::steady_clock::now();
}

#ifndef DISABLE_SKELETON
void robot::updateGestures(const skeleton& data)
{
    std::lock_guard<std::mutex> lock(control_mutex_);
    gesture_parser.process(data);
    last_gesture_received_ = std::chrono::steady_clock::now();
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
    const auto received = std::chrono::steady_clock::now();
    emit navigationRobotInput(robotdata, nowNanoseconds());
    if (startLoging) {
        std::ofstream log("robot.log", std::ios::app);
        log << robotdata.synctimestamp << " " << robotdata.EncoderLeft << " "
            << robotdata.EncoderRight << " " << robotdata.GyroAngle / 100.0 << std::endl;
    }

    PlanningRequest request;
    bool request_plan = false;
    {
        std::lock_guard<std::mutex> lock(control_mutex_);
        if (shutting_down_) { setSpeed(0, 0); return 0; }
        double dt = 0.025;
        if (received_robot_data_) dt = std::chrono::duration<double>(received - last_robot_received_).count();
        dt = std::max(0.005, std::min(0.1, dt));
        last_robot_received_ = received;
        received_robot_data_ = true;
        const auto now = std::chrono::steady_clock::now();
        const double speed_scale = speed_scale_.load();
        const double angular_scale = angular_speed_scale_.load();
        const navigation::MotionLimits limits = motionLimits();
        navigation::VelocityCommand intent;
        const bool joystick_expired = joystick_control_ && now - last_joystick_received_ > std::chrono::milliseconds(250);
        if (!gesture_control_enabled_ && !joystick_expired) {
            intent.linear = forwardspeed / M_TO_MM;
            intent.angular = rotationspeed;
        } else if (gesture_control_enabled_ && gesture_parser.isValid() &&
                   now - last_gesture_received_ < std::chrono::milliseconds(250)) {
            intent.linear = gesture_parser.getRightHandDelta() * MAX_VEL * speed_scale;
            intent.angular = -gesture_parser.getLeftHandDelta() * MAX_ANG_VEL * angular_scale;
        }
        if (!std::isfinite(intent.linear) || !std::isfinite(intent.angular)) intent = navigation::VelocityCommand();
        intent.linear = std::max(-limits.max_reverse, std::min(limits.max_forward, intent.linear));
        const double human_yaw_limit = std::min(limits.max_angular, MAX_ANG_VEL * angular_scale);
        intent.angular = std::max(-human_yaw_limit, std::min(human_yaw_limit, intent.angular));
        const bool released = std::abs(intent.linear) < 1e-6 && std::abs(intent.angular) < 1e-6;
        const bool was_moving = std::abs(last_intent_.linear) > 1e-6 || std::abs(last_intent_.angular) > 1e-6;
        if ((released && was_moving) || intent.linear * last_intent_.linear < 0) {
            ++control_epoch_;
        }
        last_intent_ = intent;

        const NavigationSnapshot& snapshot = navigation_snapshot_;
        const double odom_age = std::chrono::duration<double>(now - snapshot.robot_received).count();
        const double lidar_age = std::chrono::duration<double>(now - snapshot.lidar_received).count();
        if (!assisted_control_enabled_ && !planning_busy_ && snapshot.has_odometry && snapshot.costmap &&
            snapshot.generation == expected_navigation_generation_ && odom_age < 0.15 &&
            lidar_age < navigation_settings_.planner.max_sensor_age &&
            now - last_planning_request_ >= std::chrono::milliseconds(200)) {
            request.snapshot = snapshot;
            request.intent = intent;
            request.limits = limits;
            request.config = navigation_settings_.planner;
            request.dwa = navigation_settings_.dwa;
            request.control_epoch = control_epoch_;
            planning_busy_ = true;
            last_planning_request_ = now;
            request_plan = true;
        }

        QString status;
        navigation::VelocityCommand command;
        if (assisted_control_enabled_) {
            command = assistedCommand(intent, limits, dt, now, status);
            controller.resetVelocity(command.linear, command.angular);
        } else {
            controller.setLimits(-limits.max_reverse, limits.max_forward, -human_yaw_limit, human_yaw_limit,
                MAX_A * accel_scale_.load(), MAX_E * angular_accel_scale_.load());
            controller.setLinVel(intent.linear);
            controller.setAngVel(intent.angular);
            controller.update(dt);
            command.linear = controller.getCmdVel();
            command.angular = controller.getCmdAngVel();
            status = joystick_expired ? "Manual: joystick input timed out; stopping" : "Manual control; DWA preview only";
        }
        // Serialize output with the telemetry watchdog and shutdown stop.
        setSpeed(command.linear * M_TO_MM, command.angular);
        if (now - last_control_status_ > std::chrono::milliseconds(100)) {
            emit publishControlStatus(status);
            last_control_status_ = now;
        }
    }
    if (request_plan) emit planningInput(request);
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
    emit navigationLidarInput(laserData, nowNanoseconds());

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
    std::lock_guard<std::mutex> lock(control_mutex_);
    speed_scale_.store(speedScale);
    accel_scale_.store(accelScale);
    angular_speed_scale_.store(angularSpeedScale);
    angular_accel_scale_.store(angularAccelScale);
    ++control_epoch_;
}
