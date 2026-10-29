#include "robot.h"
#include "controller.hpp"
#include "navigation/hard_escape.hpp"
#include <algorithm>
#include <QTimer>
#include <cmath>
#include <stdexcept>
#include <QJsonArray>

namespace {
using namespace parameters::control;
qint64 nowNanoseconds()
{
    return std::chrono::duration_cast<std::chrono::nanoseconds>(
        std::chrono::steady_clock::now().time_since_epoch()).count();
}

QJsonArray loggedState(const navigation::RobotState& state)
{
    return {state.timestamp, state.pose.x, state.pose.y, state.pose.heading,
        state.linear_velocity, state.angular_velocity};
}

QJsonArray loggedPath(const navigation::Trajectory& trajectory)
{
    QJsonArray result;
    for (const auto& state : trajectory.states) result.append(loggedState(state));
    return result;
}

QJsonObject loggedCandidate(const navigation::CandidateDiagnostics& candidate)
{
    QJsonObject result{{"evaluated", candidate.evaluated}};
    if (!candidate.evaluated) return result;
    result["valid"] = candidate.valid;
    result["reason"] = QString::fromStdString(candidate.reason);
    result["first_command"] = QJsonArray{candidate.first_command.linear, candidate.first_command.angular};
    result["score"] = candidate.valid ? QJsonValue(candidate.score) : QJsonValue(QJsonValue::Null);
    if (candidate.valid) {
        result["mean_linear"] = candidate.mean_linear;
        result["costs"] = QJsonObject{{"position", candidate.position_cost}, {"heading", candidate.heading_cost},
            {"speed", candidate.speed_cost}, {"map", candidate.map_cost}, {"smooth", candidate.smooth_cost}};
    } else {
        result["check_time"] = candidate.check_time;
        result["raw_cost"] = candidate.raw_cost;
        result["padded_cost"] = candidate.padded_cost;
        result["allowed_cost"] = candidate.allowed_cost;
        result["padding"] = candidate.padding;
    }
    return result;
}
}

robot::robot(QObject *parent) : QObject(parent)
{
    startLoging=false;
    local_controller_ = navigation::createController(navigation_settings_.controller, navigation_settings_.dwa,
        navigation_settings_.mppi, navigation_settings_.planner);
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
    planning_thread_.setObjectName("Local controller preview");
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
    connect(navigation, &NavigationWorker::timestampRejected, this, [this](const QString& stream, quint32 raw) {
        navigation_log_.write({{"type", "timestamp_rejected"}, {"stream", stream}, {"raw", double(raw)}});
    }, Qt::DirectConnection);
    connect(navigation, &NavigationWorker::acquisitionClockReset, this, [this](quint64 generation) {
        std::lock_guard<std::mutex> lock(control_mutex_);
        ++expected_navigation_generation_;
        ++control_epoch_;
        {
            std::lock_guard<std::mutex> snapshot_lock(snapshot_mutex_);
            navigation_snapshot_ = NavigationSnapshot();
        }
        local_controller_->reset();
        controller.resetVelocity(0, 0);
        if (received_robot_data_) setSpeed(0, 0);
        navigation_log_.write({{"type", "clock_reset"}, {"generation", double(generation)}});
    }, Qt::DirectConnection);
    connect(navigation, &NavigationWorker::displayReset, this, &robot::resetLidarDisplay, Qt::QueuedConnection);
    connect(navigation, &NavigationWorker::mapCleared, this, &robot::resetMapDisplay, Qt::QueuedConnection);
    connect(navigation, &NavigationWorker::snapshotReady, this, [this](const NavigationSnapshot& snapshot) {
        acceptNavigationSnapshot(snapshot);
    }, Qt::DirectConnection);
    navigation_thread_.setObjectName("Navigation");
    navigation_thread_.start();
    QTimer* watchdog = new QTimer(this);
    connect(watchdog, &QTimer::timeout, this, [this]() {
        std::lock_guard<std::mutex> lock(control_mutex_);
        if (received_robot_data_ && std::chrono::steady_clock::now() - last_robot_received_ > std::chrono::milliseconds(parameters::timing::telemetry_timeout_ms)) {
            // This host watchdog covers missing callbacks; a robot-side watchdog is
            // still required for a stalled process or failed connection.
            setSpeed(0, 0);
            controller.resetVelocity(0, 0);
            local_controller_->reset();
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
    std::unique_ptr<navigation::LocalController> selected;
    try {
        selected = navigation::createController(settings.controller, settings.dwa, settings.mppi, settings.planner);
        if (!navigation::validLimits(settings.motion)) throw std::invalid_argument("Invalid motion limits");
    } catch (const std::exception& error) {
        emit publishNavigationStatus(QString("Invalid navigation settings: %1").arg(error.what()));
        return;
    }
    {
        std::lock_guard<std::mutex> lock(control_mutex_);
        navigation_settings_ = settings;
        local_controller_ = std::move(selected);
        ++expected_navigation_generation_;
        ++control_epoch_;
        {
            std::lock_guard<std::mutex> snapshot_lock(snapshot_mutex_);
            navigation_snapshot_ = NavigationSnapshot();
        }
    }
    emit navigationSettingsInput(settings);
}

void robot::clearNavigationMap()
{
    {
        std::lock_guard<std::mutex> lock(control_mutex_);
        ++expected_navigation_generation_;
        ++control_epoch_;
        {
            std::lock_guard<std::mutex> snapshot_lock(snapshot_mutex_);
            navigation_snapshot_ = NavigationSnapshot();
        }
        local_controller_->reset();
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
        local_controller_->reset();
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
    local_controller_->reset();
    joystick_control_ = false;
    forwardspeed = 0.0;
    rotationspeed = 0.0;
    ++control_epoch_;
}

void robot::setAssistedControlEnabled(bool enabled)
{
    std::lock_guard<std::mutex> lock(control_mutex_);
    assisted_control_enabled_ = enabled;
    local_controller_->reset();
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
    limits.wheel_separation = navigation_settings_.odometry.wheel_separation;
    limits.max_forward = std::min(MAX_VEL, limits.max_forward) * speed_scale_.load();
    limits.max_reverse = std::min(-MIN_VEL, limits.max_reverse) * speed_scale_.load();
    limits.max_angular = std::min(limits.max_angular, local_controller_->maxAngular()) * angular_speed_scale_.load();
    limits.acceleration = std::min(limits.acceleration, MAX_A * accel_scale_.load());
    limits.braking = std::min(limits.braking, MAX_A * accel_scale_.load());
    limits.angular_acceleration = std::min(limits.angular_acceleration, MAX_E * angular_accel_scale_.load());
    return limits;
}

void robot::acceptNavigationSnapshot(const NavigationSnapshot& snapshot)
{
    {
        std::lock_guard<std::mutex> lock(snapshot_mutex_);
        navigation_snapshot_ = snapshot;
    }
    // This callback runs only on the navigation thread. Logging stays outside
    // the snapshot lock and never waits for a planning/control lock.
    if (snapshot.has_odometry && snapshot.state.timestamp != logged_odometry_time_) {
        logged_odometry_time_ = snapshot.state.timestamp;
        const double received = std::chrono::duration<double>(snapshot.robot_received.time_since_epoch()).count();
        navigation_log_.write({{"type", "odometry"}, {"state", loggedState(snapshot.state)},
            {"received_time", received}, {"generation", double(snapshot.generation)},
            {"queue_ms", snapshot.odometry_queue_ms}, {"map_build_ms", snapshot.map_build_ms}});
    }
}

NavigationSnapshot robot::navigationSnapshot()
{
    std::lock_guard<std::mutex> lock(snapshot_mutex_);
    return navigation_snapshot_;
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
    const NavigationSnapshot snapshot = navigationSnapshot();
    const navigation::PlannerConfig& config = navigation_settings_.planner;
    navigation::VelocityCommand command;
    if (!snapshot.has_odometry || !snapshot.costmap || snapshot.generation != expected_navigation_generation_) {
        local_controller_->reset();
        status = "Assisted: stop requested, waiting for odometry and costmap";
        return command;
    }
    const double odom_age = std::chrono::duration<double>(now - snapshot.robot_received).count();
    const double lidar_age = std::chrono::duration<double>(now - snapshot.lidar_received).count();
    if (odom_age > std::min(parameters::timing::odometry_max_age, config.max_sensor_age) || lidar_age > config.max_sensor_age ||
        snapshot.state.timestamp - snapshot.costmap->timestamp > config.max_sensor_age) {
        local_controller_->reset();
        status = "Assisted: stop requested, stale odometry or lidar";
        return command;
    }
    const bool released = std::abs(intent.linear) < 1e-6 && std::abs(intent.angular) < 1e-6;
    local_controller_->setAppliedCommand(last_applied_command_);
    navigation::ControllerResult selected;
    if (parameters::escape::enabled && snapshot.costmap->costAt(snapshot.state.pose.x, snapshot.state.pose.y) >= 1) {
        local_controller_->reset();
        selected = navigation::hardEscapePlan(snapshot.state, intent, last_applied_command_, limits, *snapshot.costmap, dt);
    } else {
        selected = local_controller_->compute(snapshot.state, intent, limits, *snapshot.costmap, dt);
    }
    command_plan_id_ = ++logged_plan_id_;
    QJsonArray controls;
    for (const auto& control : selected.controls) controls.append(QJsonArray{control.linear, control.angular});
    QJsonObject selection;
    if (!selected.hard_escape && navigation_settings_.controller == navigation::ControllerKind::Mppi) {
        const char* source = "none";
        if (selected.plan.status == navigation::PlanStatus::Valid) {
            source = selected.used_safe_sample ? "best_safe_sample" : "weighted_mean";
        }
        selection = {{"human", loggedCandidate(selected.human_candidate)},
            {"best", loggedCandidate(selected.best_candidate)}, {"mean", loggedCandidate(selected.mean_candidate)},
            {"source", source},
            {"iterations", selected.iterations}, {"effective_samples", selected.effective_samples},
            {"temperature", navigation_settings_.mppi.temperature},
            {"linear_noise", navigation_settings_.mppi.linear_noise},
            {"angular_noise", navigation_settings_.mppi.angular_noise}};
    }
    navigation_log_.write({{"type", "plan"}, {"id", double(command_plan_id_)},
        {"controller", selected.hard_escape ? "escape" :
            (navigation_settings_.controller == navigation::ControllerKind::Mppi ? "mppi" : "dwa")},
        {"generation", double(snapshot.generation)}, {"state", loggedState(snapshot.state)},
        {"state_received_time", std::chrono::duration<double>(snapshot.robot_received.time_since_epoch()).count()},
        {"dt", dt}, {"intent", QJsonArray{intent.linear, intent.angular}},
        {"command", QJsonArray{selected.command.linear, selected.command.angular}},
        {"controls", controls}, {"path", loggedPath(selected.plan.trajectory)},
        {"reference", loggedPath(selected.plan.reference)}, {"reason", QString::fromStdString(selected.plan.reason)},
        {"compute_ms", selected.plan.milliseconds}, {"recovering", selected.recovering}, {"hard_escape", selected.hard_escape},
        {"score", selected.score}, {"position_error", selected.position_error},
        {"heading_error", selected.heading_error}, {"valid_samples", selected.valid_samples},
        {"evaluated_samples", selected.evaluated_samples},
        {"motion_limits", QJsonArray{limits.max_forward, limits.max_reverse, limits.max_angular,
            limits.acceleration, limits.braking, limits.angular_acceleration}},
        {"max_wheel_speed", limits.max_wheel_speed}, {"wheel_separation", limits.wheel_separation},
        {"budget_hit", selected.budget_hit}, {"safe_sample", selected.used_safe_sample}, {"selection", selection}});
    const double computation_time = std::chrono::duration<double>(std::chrono::steady_clock::now() - now).count();
    // Fresh snapshots can arrive during planning. Validate execution against the
    // newest state/map, while the plan log retains its original prediction input.
    const NavigationSnapshot latest = navigationSnapshot();
    const auto checked_at = std::chrono::steady_clock::now();
    const double execution_odom_age = std::chrono::duration<double>(checked_at - latest.robot_received).count();
    const double execution_lidar_age = std::chrono::duration<double>(checked_at - latest.lidar_received).count();
    navigation_log_.write({{"type", "control_timing"}, {"plan_id", double(command_plan_id_)},
        {"initial_odom_age_ms", odom_age * 1000}, {"execution_odom_age_ms", execution_odom_age * 1000},
        {"execution_lidar_age_ms", execution_lidar_age * 1000}, {"compute_total_ms", computation_time * 1000},
        {"odometry_queue_ms", latest.odometry_queue_ms}, {"map_build_ms", latest.map_build_ms}});
    if (!latest.has_odometry || !latest.costmap || latest.generation != expected_navigation_generation_ ||
        execution_odom_age > std::min(parameters::timing::odometry_max_age, config.max_sensor_age) ||
        execution_lidar_age > config.max_sensor_age ||
        latest.state.timestamp - latest.costmap->timestamp > config.max_sensor_age) {
        local_controller_->reset();
        status = "Assisted: stop requested, sensors became stale during calculation";
        return command;
    }
    status = released ? "Assisted: stopping on command release" : QString::fromStdString(selected.plan.reason);
    if (now - last_control_status_ > std::chrono::milliseconds(parameters::timing::status_interval_ms)) {
        PlanningResult display;
        display.assisted = true;
        display.plan = selected.plan;
        display.intent = intent;
        display.limits = limits;
        display.control_epoch = control_epoch_;
        display.map_generation = snapshot.generation;
        display.position_error = selected.position_error;
        display.heading_error = selected.heading_error;
        display.evaluated_samples = selected.evaluated_samples;
        display.valid_samples = selected.valid_samples;
        display.budget_hit = selected.budget_hit;
        emit publishPlan(display);
    }
    // A released control requests a firmware stop. Rebuilding a small braking
    // step from measured velocity on every callback can keep requesting motion
    // while delayed odometry still reports the previous velocity.
    command = selected.hard_escape ? selected.command : navigation::controllerSetpoint(latest.state, intent, selected, limits);
    if (released) {
        local_controller_->reset();
        return navigation::VelocityCommand();
    }
    if (command.angular != selected.command.angular) {
        local_controller_->reset();
    }
    if (selected.plan.status == navigation::PlanStatus::Valid) {
        command = navigation::rampCommand(last_applied_command_, command, limits, dt);
    }
    const double reaction = config.command_latency + execution_odom_age + dt;
    bool allowed = false;
    if (selected.hard_escape && selected.plan.status == navigation::PlanStatus::Valid) {
        allowed = navigation::safeHardEscapeCommand(latest.state, command, *latest.costmap, limits, reaction);
    } else if (selected.recovering && selected.plan.status == navigation::PlanStatus::Valid) {
        allowed = navigation::safeRecoveryCommand(latest.state, command, *latest.costmap, limits, config, reaction);
    } else {
        allowed = navigation::safeCommand(latest.state, command, *latest.costmap, limits, config, reaction);
    }
    if (!allowed) {
        local_controller_->reset();
        command = navigation::VelocityCommand();
        if (selected.hard_escape) status = selected.plan.status == navigation::PlanStatus::Valid ?
            "Escape stopped: final overlap check rejected motion" : QString::fromStdString(selected.plan.reason);
        else status = "Assisted: stop requested; final cost/collision check rejected velocity setpoint";
        if (!selected.hard_escape && !navigation::safeCommand(latest.state, command, *latest.costmap, limits, config, reaction, true)) {
            command = navigation::VelocityCommand();
            status = latest.costmap->costAt(latest.state.pose.x, latest.state.pose.y) >= 1.0f ?
                "Assisted: stop requested; current footprint is in hard inflation or unknown space" :
                "Assisted: stop requested; no verified collision-free braking continuation";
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
    navigation::VelocityCommand requested;
    requested.linear = forw / M_TO_MM;
    requested.angular = rots;
    const navigation::VelocityCommand bounded = navigation::boundedCommand(requested, motionLimits());
    forw = bounded.linear * M_TO_MM;
    rots = bounded.angular;
    robotCom.setVelocity(forw, rots);
    last_applied_command_ = bounded;
    emit publishAppliedVelocity(forw / M_TO_MM, rots);
    navigation_log_.write({{"type", "command"}, {"plan_id", double(command_plan_id_)},
        {"v", forw / M_TO_MM}, {"w", rots}});
    command_plan_id_ = 0;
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
        double dt = parameters::timing::control_dt_initial;
        if (received_robot_data_) dt = std::chrono::duration<double>(received - last_robot_received_).count();
        dt = std::max(parameters::timing::control_dt_min, std::min(parameters::timing::control_dt_max, dt));
        last_robot_received_ = received;
        received_robot_data_ = true;
        const auto now = std::chrono::steady_clock::now();
        const double speed_scale = speed_scale_.load();
        const double angular_scale = angular_speed_scale_.load();
        const navigation::MotionLimits limits = motionLimits();
        navigation::VelocityCommand intent;
        const bool joystick_expired = joystick_control_ && now - last_joystick_received_ > std::chrono::milliseconds(parameters::timing::input_timeout_ms);
        if (!gesture_control_enabled_ && !joystick_expired) {
            intent.linear = forwardspeed / M_TO_MM;
            intent.angular = rotationspeed;
        } else if (gesture_control_enabled_ && gesture_parser.isValid() &&
                   now - last_gesture_received_ < std::chrono::milliseconds(parameters::timing::input_timeout_ms)) {
            intent.linear = gesture_parser.getRightHandDelta() * MAX_VEL * speed_scale;
            intent.angular = -gesture_parser.getLeftHandDelta() * MAX_ANG_VEL * angular_scale;
        }
        if (!std::isfinite(intent.linear) || !std::isfinite(intent.angular)) intent = navigation::VelocityCommand();
        intent.linear = std::max(-limits.max_reverse, std::min(limits.max_forward, intent.linear));
        const double human_yaw_limit = std::min(limits.max_angular, MAX_ANG_VEL * angular_scale);
        intent.angular = std::max(-human_yaw_limit, std::min(human_yaw_limit, intent.angular));
        intent = navigation::boundedCommand(intent, limits);
        const bool released = std::abs(intent.linear) < 1e-6 && std::abs(intent.angular) < 1e-6;
        const bool was_moving = std::abs(last_intent_.linear) > 1e-6 || std::abs(last_intent_.angular) > 1e-6;
        if ((released && was_moving) || intent.linear * last_intent_.linear < 0) {
            ++control_epoch_;
        }
        last_intent_ = intent;

        const NavigationSnapshot snapshot = navigationSnapshot();
        const double odom_age = std::chrono::duration<double>(now - snapshot.robot_received).count();
        const double lidar_age = std::chrono::duration<double>(now - snapshot.lidar_received).count();
        if (!assisted_control_enabled_ && !planning_busy_ && snapshot.has_odometry && snapshot.costmap &&
            snapshot.generation == expected_navigation_generation_ && odom_age < parameters::timing::odometry_max_age &&
            lidar_age < navigation_settings_.planner.max_sensor_age &&
            now - last_planning_request_ >= std::chrono::milliseconds(parameters::timing::preview_interval_ms)) {
            request.snapshot = snapshot;
            request.intent = intent;
            request.limits = limits;
            request.config = navigation_settings_.planner;
            request.dwa = navigation_settings_.dwa;
            request.mppi = navigation_settings_.mppi;
            request.controller = navigation_settings_.controller;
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
            navigation::MotionLimits manual_limits = limits;
            manual_limits.acceleration = manual_limits.braking = MAX_A * accel_scale_.load();
            manual_limits.angular_acceleration = MAX_E * angular_accel_scale_.load();
            command = navigation::rampCommand(last_applied_command_, intent, manual_limits, dt);
            controller.resetVelocity(command.linear, command.angular);
            status = joystick_expired ? "Manual: joystick input timed out; stopping" : "Manual control; local prediction preview only";
        }
        // Serialize output with the telemetry watchdog and shutdown stop.
        const quint64 sent_plan_id = command_plan_id_;
        setSpeed(command.linear * M_TO_MM, command.angular);
        navigation_log_.write({{"type", "decision"}, {"plan_id", double(sent_plan_id)},
            {"assisted", assisted_control_enabled_}, {"intent", QJsonArray{intent.linear, intent.angular}},
            {"command", QJsonArray{command.linear, command.angular}}, {"reason", status}});
        if (now - last_control_status_ > std::chrono::milliseconds(parameters::timing::status_interval_ms)) {
            status += QString(" | intent v/w %1/%2 | output %3/%4 | measured %5/%6")
                .arg(intent.linear, 0, 'f', 3).arg(intent.angular, 0, 'f', 3)
                .arg(command.linear, 0, 'f', 3).arg(command.angular, 0, 'f', 3)
                .arg(snapshot.state.linear_velocity, 0, 'f', 3).arg(snapshot.state.angular_velocity, 0, 'f', 3);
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
    local_controller_->reset();
}
