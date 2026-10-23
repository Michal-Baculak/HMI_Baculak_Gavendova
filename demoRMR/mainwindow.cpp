#include "mainwindow.h"
#include "ui_mainwindow.h"
#include <QPainter>
#include <QComboBox>
#include <QDialog>
#include <QDialogButtonBox>
#include <QDoubleSpinBox>
#include <QFormLayout>
#include <QLabel>
#include <QMessageBox>
#include <QScrollArea>
#include <QSignalBlocker>
#include <QVBoxLayout>
#include <math.h>
///TOTO JE DEMO PROGRAM...AK SI HO NASIEL NA PC V LABAKU NEPREPISUJ NIC,ALE SKOPIRUJ SI MA NIEKAM DO INEHO FOLDERA
/// AK HO MAS Z GITU A ROBIS NA LABAKOVOM PC, TAK SI HO VLOZ DO FOLDERA KTORY JE JASNE ODLISITELNY OD TVOJICH KOLEGOV
/// NASLEDNE V POLOZKE Projects SKONTROLUJ CI JE VYPNUTY shadow build...
/// POTOM MIESTO TYCHTO PAR RIADKOV NAPIS SVOJE MENO ALEBO NEJAKY INY LUKRATIVNY IDENTIFIKATOR
/// KED SA NAJBLIZSIE PUSTIS DO PRACE, SKONTROLUJ CI JE MIESTO TOHTO TEXTU TVOJ IDENTIFIKATOR
/// AZ POTOM ZACNI ROBIT... AK TO NESPRAVIS, POJDU BODY DOLE... A NIE JEDEN,ALEBO DVA ALE BUDES RAD
/// AK SA DOSTANES NA SKUSKU


MainWindow::MainWindow(QWidget *parent) :
    QMainWindow(parent),
    ui(new Ui::MainWindow)
{

    //tu je napevno nastavena ip. treba zmenit na to co ste si zadali do text boxu alebo nejaku inu pevnu. co bude spravna
    // ipaddress = "192.168.1.11"; // "127.0.0.1"; //
    ipaddress = "127.0.0.1"; //"192.168.1.11"; //
    //"192.168.1.15";toto je na niektory realny robot.. na lokal budete davat "127.0.0.1"

    ui->setupUi(this);
    connect(&_robot, &robot::publishPosition, this, &MainWindow::setUiValues);
    connect(&_robot, &robot::publishPosition, ui->widget, &LidarView::setRobotPose);
    connect(&_robot, &robot::publishDeskewedLidar, ui->widget, &LidarView::setFrame);
    connect(&_robot, &robot::publishLidar, ui->widget, &LidarView::setRawScan);
    connect(&_robot, &robot::resetLidarDisplay, ui->widget, &LidarView::clearScan);
    connect(&_robot, &robot::resetMapDisplay, ui->widget, &LidarView::clearMap);
    connect(&_robot, &robot::publishPlan, ui->widget, &LidarView::setPlan);
    connect(&_robot, &robot::publishPlan, this, [this](const PlanningResult& result) {
        QString text = QString("%1 (%2 ms), pose error %3 m / %4 deg")
            .arg(QString::fromStdString(result.plan.reason)).arg(result.plan.milliseconds, 0, 'f', 1)
            .arg(result.position_error, 0, 'f', 3).arg(result.heading_error * 180.0 / PI, 0, 'f', 1);
        if (result.evaluated_samples > 0) text += QString(" | %1/%2 feasible samples%3")
            .arg(result.valid_samples).arg(result.evaluated_samples).arg(result.budget_hit ? " (sampling budget reached)" : "");
        ui->label_planning_status->setText(text);
    });
    connect(&_robot, &robot::publishControlStatus, ui->label_control_status, &QLabel::setText);
    connect(&_robot, &robot::publishNavigationStatus, this, [this](const QString& text) {
        ui->statusBar->showMessage(text);
        ui->label_navigation_status->setText(text);
    });
    connect(ui->checkBox_raw_lidar, &QCheckBox::toggled, ui->widget, &LidarView::setRawVisible);
    connect(ui->checkBox_deskewed_lidar, &QCheckBox::toggled, ui->widget, &LidarView::setDeskewedVisible);
    connect(ui->checkBox_occupancy_map, &QCheckBox::toggled, ui->widget, &LidarView::setMapVisible);
    connect(ui->checkBox_costmap, &QCheckBox::toggled, ui->widget, &LidarView::setCostmapVisible);
    connect(ui->checkBox_paths, &QCheckBox::toggled, ui->widget, &LidarView::setPathsVisible);
    connect(ui->checkBox_assisted_control, &QCheckBox::toggled, this, [this](bool enabled) {
        _robot.setAssistedControlEnabled(enabled);
        if (!enabled) ui->checkBox_gesture_control->setChecked(false);
    });
    connect(ui->button_clear_map, &QPushButton::clicked, &_robot, &robot::clearNavigationMap);
    connect(ui->button_lidar_settings, &QPushButton::clicked, this, &MainWindow::configureNavigation);
#ifndef DISABLE_OPENCV
    connect(&_robot, &robot::publishCamera, this, &MainWindow::paintThisCamera);
#endif
#ifndef DISABLE_SKELETON
    connect(&_robot, &robot::publishSkeleton, this, &MainWindow::paintThisSkeleton);
#endif
    connect(ui->checkBox_gesture_control, &QCheckBox::toggled,
            &_robot, &robot::setGestureControlEnabled);
    connect(ui->velocity_joystick, &VelocityJoystick::velocityChanged, this,
        [this](double forward, double turn) {
            ui->checkBox_gesture_control->setChecked(false);
            _robot.setJoystickInput(forward, turn);
        });
    connect(ui->checkBox_gesture_control, &QCheckBox::toggled, this, [this](bool enabled) {
        if (enabled) {
            const QSignalBlocker blocker(ui->velocity_joystick);
            ui->velocity_joystick->reset();
        }
    });
    QSlider *sliders[] = {
        ui->horizontalSlider_speed, ui->horizontalSlider_accel,
        ui->horizontalSlider_ang_vel, ui->horizontalSlider_ang_acc,
        ui->horizontalSlider_left_steepness, ui->horizontalSlider_right_steepness
    };
    for (QSlider *slider : sliders) {
        slider->setRange(50, 150);
        slider->setValue(100);
        slider->setTickPosition(QSlider::TicksBelow);
        slider->setTickInterval(50);
    }
    for (int i = 0; i < 4; ++i) {
        connect(sliders[i], &QSlider::valueChanged, this, &MainWindow::loadRegulatorLimits);
    }
    connect(ui->horizontalSlider_left_steepness, &QSlider::valueChanged,
            this, &MainWindow::loadGestureSettings);
    connect(ui->horizontalSlider_right_steepness, &QSlider::valueChanged,
            this, &MainWindow::loadGestureSettings);
    loadRegulatorLimits();
    loadGestureSettings();
#ifndef DISABLE_OPENCV
    useCamera1=false;

#endif


_robot.startLoging=false;

}

MainWindow::~MainWindow()
{
    delete ui;
}

/// toto je slot. niekde v kode existuje signal, ktory je prepojeny. pouziva sa napriklad (v tomto pripade) ak chcete dostat data z jedneho vlakna (robot) do ineho (ui)
/// prepojenie signal slot je vo funkcii  on_pushButton_9_clicked
void  MainWindow::setUiValues(double robotX,double robotY,double robotFi)
{
    ui->lineEdit_2->setText(QString::number(robotX));
    ui->lineEdit_3->setText(QString::number(robotY));
    ui->lineEdit_4->setText(QString::number(robotFi));
}
#ifndef DISABLE_AMCL
void MainWindow::setUiAMCLValues(double robotX, double robotY, double robotFi)
{
    std::cout<<"poloha z amcl dosla.. asi si to uprav"<<std::endl;
}
#endif

void MainWindow::on_pushButton_9_clicked() //start button
{
    //ziskanie joystickov


    //tu sa nastartuju vlakna ktore citaju data z lidaru a robota



    _robot.initAndStartRobot(ipaddress);
    ui->pushButton_9->setEnabled(false);

    #ifndef DISABLE_JOYSTICK
        instance = QJoysticks::getInstance();
    /// prepojenie joysticku s jeho callbackom... zas cez lambdu. neviem ci som to niekde spominal,ale lambdy su super. okrem toho mam este rad ternarne operatory a spolocneske hry ale to tiez nikoho nezaujima
    /// co vas vlastne zaujima? citanie komentov asi nie, inak by ste citali toto a ze tu je blbosti
    connect(
                instance, &QJoysticks::axisChanged,
                [this]( const int js, const int axis, const qreal value) {
        double forw=0, rot=0;
        if(/*js==0 &&*/ axis==1){forw=-value*300;}
        if(/*js==0 &&*/ axis==0){rot=-value*(3.14159/2.0);}
        ui->checkBox_gesture_control->setChecked(false);
        this->_robot.setSpeedVal(forw,rot);
    }
    );
#endif
}

void MainWindow::on_pushButton_2_clicked() //forward
{
    ui->checkBox_gesture_control->setChecked(false);
    _robot.setSpeedVal(500, 0);
}

void MainWindow::on_pushButton_3_clicked() //back
{
    ui->checkBox_gesture_control->setChecked(false);
    _robot.setSpeedVal(-500, 0);
}

void MainWindow::on_pushButton_6_clicked() //left
{
    ui->checkBox_gesture_control->setChecked(false);
    _robot.setSpeedVal(0, 3.14159 / 2);
}

void MainWindow::on_pushButton_5_clicked()//right
{
    ui->checkBox_gesture_control->setChecked(false);
    _robot.setSpeedVal(0, -3.14159 / 2);
}

void MainWindow::on_pushButton_4_clicked() //stop
{
    ui->checkBox_gesture_control->setChecked(false);
    _robot.setSpeedVal(0, 0);
}

void MainWindow::on_pushButton_clicked()
{
#ifndef DISABLE_OPENCV
    if(useCamera1==true)
    {
        useCamera1=false;

        ui->pushButton->setText("use camera");
        ui->widget->setCameraVisible(false);
    }
    else
    {
        useCamera1=true;

        ui->pushButton->setText("use laser");
        ui->widget->setCameraVisible(true);
    }
#endif
}





#ifndef DISABLE_OPENCV

///toto je calback na data z kamery, ktory ste podhodili robotu vo funkcii initAndStartRobot
/// vola sa ked dojdu nove data z kamery
int MainWindow::paintThisCamera(const cv::Mat &cameraData)
{

    const QImage image(cameraData.data, cameraData.cols, cameraData.rows,
                       static_cast<int>(cameraData.step), QImage::Format_RGB888);
    ui->widget->setCamera(image.rgbSwapped().copy());
    return 0;
}
#endif

#ifndef DISABLE_SKELETON
int MainWindow::paintThisSkeleton(const skeleton &skeledata)
{
    _robot.updateGestures(skeledata);
    std::vector<QPointF> points;
    for (int i = 0; i < 75; ++i) {
        const klb& joint = skeledata.joints[i];
        if (joint.x > 0 && joint.y > 0) points.push_back(QPointF(joint.x, joint.y));
    }
    ui->widget->setSkeletonPoints(points);
    return 0;
}
#endif

void MainWindow::on_pushButton_10_clicked()
{
    _robot.startLoging=!_robot.startLoging;
    if(_robot.startLoging==true)
        ui->pushButton_10->setText("Stop Logging");
    else
        ui->pushButton_10->setText("Start Logging");

}

void MainWindow::loadRegulatorLimits()
{
    const double speedScale = ui->horizontalSlider_speed->value() / 100.0;
    const double accelScale = ui->horizontalSlider_accel->value() / 100.0;
    const double angularSpeedScale = ui->horizontalSlider_ang_vel->value() / 100.0;
    const double angularAccelScale = ui->horizontalSlider_ang_acc->value() / 100.0;
    _robot.setControlLimits(speedScale, accelScale, angularSpeedScale, angularAccelScale);

    ui->label_4->setText(QString("Max Speed: +%1 / -%2 m/s")
                        .arg(speedScale, 0, 'f', 2).arg(speedScale, 0, 'f', 2));
    ui->label_5->setText(QString("Max Acceleration: %1 m/s²").arg(2.0 * accelScale, 0, 'f', 2));
    double assisted_yaw = navigation_settings_.dwa.max_angular;
    if (navigation_settings_.controller == navigation::ControllerKind::Mppi) assisted_yaw = navigation_settings_.mppi.max_angular;
    ui->label_6->setText(QString("Human yaw: %1; assist: %2 rad/s").arg(angularSpeedScale, 0, 'f', 2)
        .arg(assisted_yaw * angularSpeedScale, 0, 'f', 2));
    ui->label_7->setText(QString("Max Angular Acceleration: %1 rad/s²")
                        .arg(5.0 * PI * angularAccelScale, 0, 'f', 2));
}

void MainWindow::loadGestureSettings()
{
    const double leftStrength = LEFT_HAND_EXPONENTIAL_STRENGTH * ui->horizontalSlider_left_steepness->value() / 100.0;
    const double rightStrength = RIGHT_HAND_EXPONENTIAL_STRENGTH * ui->horizontalSlider_right_steepness->value() / 100.0;
    _robot.gesture_parser.setExponentialStrengths(leftStrength, rightStrength);
    ui->label_left_steepness->setText(QString("Left Hand Steepness: %1").arg(leftStrength, 0, 'f', 2));
    ui->label_right_steepness->setText(QString("Right Hand Steepness: %1").arg(rightStrength, 0, 'f', 2));
}

void MainWindow::configureNavigation()
{
    QDialog dialog(this);
    dialog.setWindowTitle("Navigation settings");
    dialog.resize(560, 640);
    QVBoxLayout* layout = new QVBoxLayout(&dialog);
    QScrollArea* scroll = new QScrollArea(&dialog);
    scroll->setWidgetResizable(true);
    QWidget* content = new QWidget(scroll);
    QFormLayout* form = new QFormLayout(content);
    scroll->setWidget(content);
    layout->addWidget(scroll);
    QLabel* note = new QLabel("Robot and lidar must use the same acquisition clock.\n"
                             "Applying settings resets odometry, pending scans, and map.", &dialog);
    form->addRow(note);
    QComboBox* units = new QComboBox(&dialog);
    units->addItem("Microseconds (verified default)", 0.000001);
    units->addItem("Milliseconds", 0.001);
    units->addItem("Seconds", 1.0);
    units->setCurrentIndex(units->findData(navigation_settings_.seconds_per_tick));
    form->addRow("Shared timestamp unit", units);
    QComboBox* direction = new QComboBox(&dialog);
    direction->addItem("Clockwise (existing convention)", -1.0);
    direction->addItem("Counterclockwise", 1.0);
    direction->setCurrentIndex(direction->findData(navigation_settings_.lidar_angle_sign));
    form->addRow("Positive lidar angles", direction);

    const auto number = [&](const QString& label, double value, double low, double high, int decimals) {
        QDoubleSpinBox* input = new QDoubleSpinBox(&dialog);
        input->setRange(low, high);
        input->setDecimals(decimals);
        input->setSingleStep(std::pow(10.0, -decimals));
        input->setValue(value);
        form->addRow(label, input);
        return input;
    };
    QDoubleSpinBox* mount_x = number("Laser forward offset (m)", navigation_settings_.deskew.laser_in_base.x, -2, 2, 3);
    QDoubleSpinBox* mount_y = number("Laser left offset (m)", navigation_settings_.deskew.laser_in_base.y, -2, 2, 3);
    QDoubleSpinBox* mount_yaw = number("Laser counterclockwise yaw (degrees)",
        navigation_settings_.deskew.laser_in_base.heading * 180.0 / PI, -180, 180, 1);
    QDoubleSpinBox* left_scale = number("Left encoder (mm/tick)",
        navigation_settings_.odometry.left_meters_per_tick * 1000, 0.001, 10, 8);
    QDoubleSpinBox* right_scale = number("Right encoder (mm/tick)",
        navigation_settings_.odometry.right_meters_per_tick * 1000, 0.001, 10, 8);
    QDoubleSpinBox* separation = number("Wheel separation (m)", navigation_settings_.odometry.wheel_separation, 0.05, 2, 3);
    QDoubleSpinBox* min_range = number("Minimum lidar range (m)", navigation_settings_.deskew.min_range, 0.01, 2, 2);
    QDoubleSpinBox* max_range = number("Maximum lidar range (m)", navigation_settings_.deskew.max_range, 0.1, 50, 2);
    QDoubleSpinBox* view_range = number("View half-range (m)", lidar_view_range_, 1, 30, 1);
    QDoubleSpinBox* map_size = number("Rolling map size (m)", navigation_settings_.mapping.size_meters, 4, 20, 1);
    QDoubleSpinBox* map_resolution = number("Map cell size (m)", navigation_settings_.mapping.resolution, 0.02, 0.2, 2);
    QDoubleSpinBox* map_lifetime = number("Map observation lifetime (s)", navigation_settings_.mapping.observation_lifetime, 1, 60, 1);
    QDoubleSpinBox* robot_radius = number("Robot footprint radius (m)", navigation_settings_.inflation.robot_radius, 0.05, 1, 2);
    QDoubleSpinBox* hard_margin = number("Hard inflation margin (m)", navigation_settings_.inflation.hard_margin, 0, 1, 2);
    QDoubleSpinBox* soft_inflation = number("Soft extent beyond hard inflation (m)", navigation_settings_.inflation.soft_inflation, 0, 3, 2);
    QDoubleSpinBox* cost_decay = number("Soft cost decay (1/m)", navigation_settings_.inflation.cost_decay, 0.1, 20, 1);
    QComboBox* algorithm = new QComboBox(&dialog);
    algorithm->addItem("DWA (default)", static_cast<int>(navigation::ControllerKind::Dwa));
    algorithm->addItem("MPPI (simplified)", static_cast<int>(navigation::ControllerKind::Mppi));
    algorithm->setCurrentIndex(algorithm->findData(static_cast<int>(navigation_settings_.controller)));
    form->addRow("Assisted controller", algorithm);
    QDoubleSpinBox* horizon = number("DWA rollout horizon (s)", navigation_settings_.dwa.horizon, 0.5, 3, 1);
    QDoubleSpinBox* lookahead = number("DWA future-pose lookahead (s)", navigation_settings_.dwa.pose_lookahead, 0.1, 3, 2);
    QDoubleSpinBox* position_weight = number("DWA position error weight", navigation_settings_.dwa.position_weight, 0, 100, 2);
    QDoubleSpinBox* heading_weight = number("DWA heading error weight", navigation_settings_.dwa.heading_weight, 0, 100, 2);
    QDoubleSpinBox* speed_weight = number("DWA speed error weight", navigation_settings_.dwa.speed_weight, 0, 100, 2);
    QDoubleSpinBox* cost_weight = number("DWA costmap weight", navigation_settings_.dwa.cost_weight, 0, 100, 2);
    QDoubleSpinBox* turn_weight = number("DWA turn command weight", navigation_settings_.dwa.turn_weight, 0, 100, 2);
    QDoubleSpinBox* smooth_weight = number("DWA turn smoothing weight", navigation_settings_.dwa.smooth_weight, 0, 100, 2);
    QDoubleSpinBox* linear_samples = number("DWA linear samples", navigation_settings_.dwa.linear_samples, 3, 15, 0);
    QDoubleSpinBox* angular_samples = number("DWA angular samples", navigation_settings_.dwa.angular_samples, 3, 31, 0);
    QDoubleSpinBox* yaw_limit = number("DWA maximum yaw rate (rad/s)", navigation_settings_.dwa.max_angular, 0.1, 1.5, 2);
    QDoubleSpinBox* mppi_horizon = number("MPPI rollout horizon (s)", navigation_settings_.mppi.horizon, 1, 5, 1);
    QDoubleSpinBox* mppi_lookahead = number("MPPI pose lookahead (s)", navigation_settings_.mppi.pose_lookahead, 0.1, 5, 2);
    QDoubleSpinBox* mppi_samples = number("MPPI samples per iteration", navigation_settings_.mppi.samples, 32, 1024, 0);
    QDoubleSpinBox* mppi_iterations = number("MPPI iterations", navigation_settings_.mppi.iterations, 1, 4, 0);
    QDoubleSpinBox* mppi_temperature = number("MPPI temperature", navigation_settings_.mppi.temperature, 0.01, 10, 2);
    QDoubleSpinBox* mppi_noise_v = number("MPPI linear noise (m/s)", navigation_settings_.mppi.linear_noise, 0.01, 1, 2);
    QDoubleSpinBox* mppi_noise_w = number("MPPI angular noise (rad/s)", navigation_settings_.mppi.angular_noise, 0.05, 2, 2);
    QDoubleSpinBox* mppi_yaw = number("MPPI maximum yaw rate (rad/s)", navigation_settings_.mppi.max_angular, 0.1, 1.5, 2);
    QDoubleSpinBox* mppi_budget = number("MPPI sampling budget (ms)", navigation_settings_.mppi.time_budget_ms, 1, 100, 0);
    QDoubleSpinBox* mppi_seed = number("MPPI random seed", navigation_settings_.mppi.seed, 1, 2147483647, 0);
    QDoubleSpinBox* mppi_position = number("MPPI position weight", navigation_settings_.mppi.position_weight, 0, 100, 2);
    QDoubleSpinBox* mppi_heading = number("MPPI heading weight", navigation_settings_.mppi.heading_weight, 0, 100, 2);
    QDoubleSpinBox* mppi_speed = number("MPPI speed weight", navigation_settings_.mppi.speed_weight, 0, 100, 2);
    QDoubleSpinBox* mppi_cost = number("MPPI costmap weight", navigation_settings_.mppi.cost_weight, 0, 100, 2);
    QDoubleSpinBox* mppi_smooth = number("MPPI smoothing weight", navigation_settings_.mppi.smooth_weight, 0, 100, 2);
    QDoubleSpinBox* slow_cost = number("Maximum cost at zero speed", navigation_settings_.planner.slow_cost, 0.01, 0.99, 2);
    QDoubleSpinBox* fast_cost = number("Maximum cost at 1 m/s", navigation_settings_.planner.fast_cost, 0.01, 0.99, 2);
    QDoubleSpinBox* acceleration = number("Assisted acceleration (m/s2)", navigation_settings_.motion.acceleration, 0.1, 2, 2);
    QDoubleSpinBox* braking = number("Assumed braking capability (m/s2)", navigation_settings_.motion.braking, 0.1, 2, 2);
    QDoubleSpinBox* yaw_acceleration = number("Assisted angular acceleration (rad/s2)", navigation_settings_.motion.angular_acceleration, 0.2, 8, 1);
    QDoubleSpinBox* latency = number("Command latency allowance (s)", navigation_settings_.planner.command_latency, 0, 1, 2);
    QCheckBox* gyro = new QCheckBox("Use gyro heading increments (0.01 degree units)", &dialog);
    gyro->setChecked(navigation_settings_.odometry.use_gyro_heading);
    form->addRow(gyro);
    QDialogButtonBox* buttons = new QDialogButtonBox(QDialogButtonBox::Ok | QDialogButtonBox::Cancel, &dialog);
    connect(buttons, &QDialogButtonBox::accepted, &dialog, &QDialog::accept);
    connect(buttons, &QDialogButtonBox::rejected, &dialog, &QDialog::reject);
    layout->addWidget(buttons);
    if (dialog.exec() != QDialog::Accepted) return;
    if (min_range->value() > max_range->value()) {
        QMessageBox::warning(this, "Invalid range", "Minimum range must not exceed maximum range.");
        return;
    }
    if (fast_cost->value() > slow_cost->value() || lookahead->value() > horizon->value() ||
        mppi_lookahead->value() > mppi_horizon->value()) {
        QMessageBox::warning(this, "Invalid controller settings",
            "Fast-speed cost tolerance must not exceed slow-speed tolerance.\n"
            "Pose lookahead must not exceed the rollout horizon.");
        return;
    }
    navigation_settings_.seconds_per_tick = units->currentData().toDouble();
    navigation_settings_.lidar_angle_sign = direction->currentData().toDouble();
    navigation_settings_.deskew.laser_in_base.x = mount_x->value();
    navigation_settings_.deskew.laser_in_base.y = mount_y->value();
    navigation_settings_.deskew.laser_in_base.heading = mount_yaw->value() * PI / 180.0;
    navigation_settings_.deskew.min_range = min_range->value();
    navigation_settings_.deskew.max_range = max_range->value();
    navigation_settings_.odometry.left_meters_per_tick = left_scale->value() / 1000;
    navigation_settings_.odometry.right_meters_per_tick = right_scale->value() / 1000;
    navigation_settings_.odometry.wheel_separation = separation->value();
    navigation_settings_.odometry.use_gyro_heading = gyro->isChecked();
    navigation_settings_.mapping.size_meters = map_size->value();
    navigation_settings_.mapping.resolution = map_resolution->value();
    navigation_settings_.mapping.observation_lifetime = map_lifetime->value();
    navigation_settings_.inflation.robot_radius = robot_radius->value();
    navigation_settings_.inflation.hard_margin = hard_margin->value();
    navigation_settings_.inflation.soft_inflation = soft_inflation->value();
    navigation_settings_.inflation.cost_decay = cost_decay->value();
    navigation_settings_.dwa.horizon = horizon->value();
    navigation_settings_.dwa.pose_lookahead = lookahead->value();
    navigation_settings_.dwa.position_weight = position_weight->value();
    navigation_settings_.dwa.heading_weight = heading_weight->value();
    navigation_settings_.dwa.speed_weight = speed_weight->value();
    navigation_settings_.dwa.cost_weight = cost_weight->value();
    navigation_settings_.dwa.turn_weight = turn_weight->value();
    navigation_settings_.dwa.smooth_weight = smooth_weight->value();
    navigation_settings_.dwa.linear_samples = static_cast<int>(linear_samples->value());
    navigation_settings_.dwa.angular_samples = static_cast<int>(angular_samples->value());
    navigation_settings_.dwa.max_angular = yaw_limit->value();
    navigation_settings_.controller = static_cast<navigation::ControllerKind>(algorithm->currentData().toInt());
    navigation_settings_.mppi.horizon = mppi_horizon->value();
    navigation_settings_.mppi.pose_lookahead = mppi_lookahead->value();
    navigation_settings_.mppi.samples = static_cast<int>(mppi_samples->value());
    navigation_settings_.mppi.iterations = static_cast<int>(mppi_iterations->value());
    navigation_settings_.mppi.temperature = mppi_temperature->value();
    navigation_settings_.mppi.linear_noise = mppi_noise_v->value();
    navigation_settings_.mppi.angular_noise = mppi_noise_w->value();
    navigation_settings_.mppi.max_angular = mppi_yaw->value();
    navigation_settings_.mppi.time_budget_ms = mppi_budget->value();
    navigation_settings_.mppi.seed = static_cast<std::uint32_t>(mppi_seed->value());
    navigation_settings_.mppi.position_weight = mppi_position->value();
    navigation_settings_.mppi.heading_weight = mppi_heading->value();
    navigation_settings_.mppi.speed_weight = mppi_speed->value();
    navigation_settings_.mppi.cost_weight = mppi_cost->value();
    navigation_settings_.mppi.smooth_weight = mppi_smooth->value();
    navigation_settings_.planner.slow_cost = slow_cost->value();
    navigation_settings_.planner.fast_cost = fast_cost->value();
    navigation_settings_.planner.command_latency = latency->value();
    navigation_settings_.motion.acceleration = acceleration->value();
    navigation_settings_.motion.braking = braking->value();
    navigation_settings_.motion.angular_acceleration = yaw_acceleration->value();
    lidar_view_range_ = view_range->value();
    ui->widget->setViewRange(lidar_view_range_);
    ui->widget->setNavigationSettings(navigation_settings_);
    _robot.configureNavigation(navigation_settings_);
    loadRegulatorLimits();
}
