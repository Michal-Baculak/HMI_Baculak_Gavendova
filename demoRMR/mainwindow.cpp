#include "mainwindow.h"
#include "ui_mainwindow.h"
#include "connectionwindow.h"
#include "camerawindow.h"
#include "theme.h"

#include <QApplication>
#include <QCloseEvent>
#include <QMessageBox>
#include <QPainter>
#include <QComboBox>
#include <QDialog>
#include <QDialogButtonBox>
#include <QDoubleSpinBox>
#include <QFormLayout>
#include <QLabel>
#include <QMessageBox>
#include <QPushButton>
#include <QResizeEvent>
#include <QVector>
#include <cmath>
#include <math.h>
///TOTO JE DEMO PROGRAM...AK SI HO NASIEL NA PC V LABAKU NEPREPISUJ NIC,ALE SKOPIRUJ SI MA NIEKAM DO INEHO FOLDERA
/// AK HO MAS Z GITU A ROBIS NA LABAKOVOM PC, TAK SI HO VLOZ DO FOLDERA KTORY JE JASNE ODLISITELNY OD TVOJICH KOLEGOV
/// NASLEDNE V POLOZKE Projects SKONTROLUJ CI JE VYPNUTY shadow build...
/// POTOM MIESTO TYCHTO PAR RIADKOV NAPIS SVOJE MENO ALEBO NEJAKY INY LUKRATIVNY IDENTIFIKATOR
/// KED SA NAJBLIZSIE PUSTIS DO PRACE, SKONTROLUJ CI JE MIESTO TOHTO TEXTU TVOJ IDENTIFIKATOR
/// AZ POTOM ZACNI ROBIT... AK TO NESPRAVIS, POJDU BODY DOLE... A NIE JEDEN,ALEBO DVA ALE BUDES RAD
/// AK SA DOSTANES NA SKUSKU

namespace {
using namespace parameters::ui;

bool isFront(double angleDeg)
{
    return angleDeg <= kFrontHalfAngle || angleDeg >= 360.0 - kFrontHalfAngle;
}
}

MainWindow::MainWindow(QWidget *parent) :
    QMainWindow(parent),
    ui(new Ui::MainWindow),
    m_connWin(nullptr),
    m_camWin(nullptr),
    m_skeletonSeen(false),
    m_connected(false),
    m_estop(false),
    m_signalsConnected(false),
    m_joystickConnected(false),
    m_hasLaser(false),
    m_commState(CommWaiting),
    m_gotData(false),
    m_obstacle(0)
{

    ipaddress="127.0.0.1";

    ui->setupUi(this);
    connect(&_robot, &robot::publishDeskewedLidar, this, &MainWindow::paintDeskewedLidar);
    connect(&_robot, &robot::resetLidarDisplay, this, [this] {
        m_hasDeskewed = false;
        m_hasDisplayPose = false;
        m_lidarFrame = LidarFrame();
        m_costmapImage = QImage();
        update();
    });
    connect(&_robot, &robot::resetMapDisplay, this, [this] {
        m_costmapImage = QImage();
        update();
    });
    datacounter=0;
    updateLaserPicture=0;
    timer=nullptr;
#ifndef DISABLE_SKELETON
    updateSkeletonPicture=0;
#endif

_robot.startLoging=false;

    m_connWin = new ConnectionWindow();
    m_camWin  = new CameraWindow();
    connect(&_robot, &robot::resetLidarDisplay, m_camWin, &CameraWindow::clearLidar);
    connect(&_robot, &robot::publishPlan, m_camWin, &CameraWindow::setPlan);
    connect(&_robot, &robot::publishAppliedVelocity, m_camWin, &CameraWindow::setAppliedVelocity);
    connect(&_robot, &robot::resetLidarDisplay, m_camWin, &CameraWindow::clearPrediction);
    connect(&_robot, &robot::resetMapDisplay, m_camWin, &CameraWindow::clearPrediction);

    m_watchdog = new QTimer(this);
    connect(m_watchdog, &QTimer::timeout, this, &MainWindow::onWatchdog);

    //okno pripojenia
    connect(m_connWin, &ConnectionWindow::connectRequested, this, &MainWindow::onConnectRequested);

    //safety stop
    connect(ui->btnStartStop, &QPushButton::clicked, this, &MainWindow::onEstopClicked);
    connect(ui->btnSteeringAssist, &QPushButton::clicked, this, &MainWindow::setSteeringAssist);
    connect(m_camWin, &CameraWindow::steeringAssistRequested, this, &MainWindow::setSteeringAssist);
    connect(m_camWin, &CameraWindow::stopStartRequested, this, &MainWindow::onEstopClicked);
    connect(m_camWin, &CameraWindow::lidarRequested,     this, &MainWindow::onLidarClicked);
    connect(m_camWin, &CameraWindow::disconnectRequested, this, &MainWindow::onDisconnectClicked);


    //ostatne tlacidla
    connect(ui->btnDisconnect, &QPushButton::clicked, this, &MainWindow::onDisconnectClicked);
    connect(ui->btnCamera,     &QPushButton::clicked, this, &MainWindow::onCameraClicked);

    //prepinanie dizajnu
    ui->btnMode->setText(Theme::toggleText());
    connect(ui->btnMode, &QPushButton::clicked, this, []() { Theme::instance().toggle(); });
    connect(&Theme::instance(), &Theme::changed, this, [this]() {
        update();
    });

    updateConnLabel();
    updateControls();
}

MainWindow::~MainWindow()
{
    stopMotion();
    delete m_camWin;
    delete m_connWin;
    delete ui;
}

void MainWindow::showConnection()
{
    m_connWin->setLocked(false);
    m_connWin->show();
}

void MainWindow::closeEvent(QCloseEvent *event)
{
    stopMotion();
    m_camWin->hide();
    m_connWin->hide();
    event->accept();
}

//kreslenie lidaru
void MainWindow::paintEvent(QPaintEvent *event)
{
    Q_UNUSED(event);
    const ThemeColors &c = Theme::instance().colors();

    QPainter painter(this);
    painter.fillRect(this->rect(), c.window);
    painter.setRenderHint(QPainter::Antialiasing, true);

    ///prekreslujem obrazovku len vtedy, ked viem ze mam nove data. paintevent sa
    /// moze pochopitelne zavolat aj z inych dovodov, napriklad zmena velkosti okna
    /// -> posledne data preto ostavaju ulozene (m_hasLaser) a kreslia sa pri kazdom prekresleni
    QRect area(ui->widget->mapTo(this, QPoint(0,0)), ui->widget->size());
    painter.fillRect(area, c.canvasBg);

    painter.save();
    painter.setClipRect(area);

    const QPointF centre = area.center();
    const double pxPerMm = 0.1;                                // povodna mierka: 1 px = 10 mm


    // Both the costmap and corrected rays are in odom. Rotate them into the
    // current robot frame: forward is up and left is left on the frontend canvas.
    const double scale = pxPerMm * 1000.0;
    const double cosine = std::cos(m_displayPose.heading);
    const double sine = std::sin(m_displayPose.heading);
    const QTransform odomToScreen(sine * scale, -cosine * scale,
        -cosine * scale, -sine * scale,
        centre.x() - sine * scale * m_displayPose.x + cosine * scale * m_displayPose.y,
        centre.y() + cosine * scale * m_displayPose.x + sine * scale * m_displayPose.y);
    if (m_hasDeskewed && !m_costmapImage.isNull()) {
        const auto& map = m_lidarFrame.costmap;
        painter.save();
        if (m_sinceDeskewed.elapsed() > parameters::display::scan_stale_ms) painter.setOpacity(0.3);
        painter.setWorldTransform(odomToScreen);
        painter.drawImage(QRectF(map.origin_x, map.origin_y,
            map.width * map.resolution, map.height * map.resolution), m_costmapImage);
        painter.restore();
    }

    // sledovany sektor pred robotom (vyplni sa farbou pri prekazke)
    {
        double r = kObstacleWarnMm*pxPerMm;
        QColor fill = Qt::transparent;
        if(m_connected && m_commState==CommOk && m_obstacle==2){ fill = c.pointDanger; fill.setAlpha(80); }
        else if(m_connected && m_commState==CommOk && m_obstacle==1){ fill = c.pointWarn; fill.setAlpha(70); }
        QPen sectorPen(c.muted);
        sectorPen.setStyle(Qt::DotLine);
        painter.setPen(sectorPen);
        painter.setBrush(fill);
        painter.drawPie(QRectF(centre.x()-r, centre.y()-r, 2*r, 2*r),
                        (90-static_cast<int>(kFrontHalfAngle))*16,
                        static_cast<int>(2*kFrontHalfAngle)*16);
    }

    if (m_hasDeskewed) {
        painter.save();
        if (m_sinceDeskewed.elapsed() > parameters::display::scan_stale_ms) painter.setOpacity(0.3);
        painter.setPen(Qt::NoPen);
        painter.setBrush(c.point);
        for (const auto& ray : m_lidarFrame.corrected.rays) {
            if (!ray.hit) continue;
            painter.drawEllipse(odomToScreen.map(QPointF(ray.endpoint.x, ray.endpoint.y)), 2.0, 2.0);
        }
        painter.restore();
    }

    // znacka robota v strede (kruh + ciara = smer jazdy hore)
    painter.setBrush(Qt::NoBrush);
    QPen robotPen(c.robot);
    robotPen.setWidth(3);
    painter.setPen(robotPen);
    painter.drawEllipse(centre, 15.0, 15.0);
    painter.drawLine(centre, QPointF(centre.x(), centre.y()-15));

    // indikator riadenia rychlosti gestami okolo robota (zvisly pruh = linearna, vodorovny = uhlova rychlost)
    if(m_connected)
        drawGestureAroundRobot(painter, c, centre, Theme::instance().scale(), m_gestureState);

    painter.restore();

    // textove stavy
    QFont big = painter.font();
    big.setPixelSize(qMax(11, qRound(20 * Theme::instance().scale())));
    big.setBold(true);
    painter.setFont(big);
    if(!m_connected)
    {
        painter.setPen(c.muted);
        painter.drawText(area, Qt::AlignCenter, "Not connected");
    }
    else if(!m_hasDeskewed)
    {
        painter.setPen(c.muted);
        painter.drawText(area, Qt::AlignCenter, "Waiting for deskewed lidar / pose coverage...");
    }
    else if(m_commState==CommLost)
    {
        painter.setPen(c.pointDanger);
        painter.drawText(area.adjusted(0,10,0,0), Qt::AlignHCenter|Qt::AlignTop, Icon::warn()+" DATA OUTDATED - communication lost");
    }
    else if (m_sinceDeskewed.elapsed() > parameters::display::scan_stale_ms) {
        painter.setPen(c.pointDanger);
        painter.drawText(area.adjusted(0,10,0,0), Qt::AlignHCenter|Qt::AlignTop,
            Icon::warn() + " Deskewed lidar data outdated");
    }

#ifndef DISABLE_SKELETON
    if(parameters::ui::show_skeleton && updateSkeletonPicture==1 )
    {
        painter.setPen(Qt::red);
        for(int i=0;i<75;i++)
        {
            int xp=area.width()-area.width() * skeleJoints.joints[i].x+area.topLeft().x();
            int yp= (area.height() *skeleJoints.joints[i].y)+area.topLeft().y();
            if(area.contains(xp,yp))
                painter.drawEllipse(QPoint(xp, yp),2,2);
        }
    }
#endif
}

void MainWindow::onConnectRequested(const QString &ip)
{
    if(m_connected)
        return;
    if (m_transportStarted && ip.toStdString() != ipaddress) {
        m_connWin->setStatus("Restart the application to connect to a different robot address.", "warn");
        return;
    }

    ipaddress = ip.toStdString();

    /// toto je slot. niekde v kode existuje signal, ktory je prepojeny. pouziva sa napriklad (v tomto pripade) ak chcete dostat data z jedneho vlakna (robot) do ineho (ui)
    /// signaly pripajame iba raz (pri opatovnom pripojeni by sa slot volal viackrat)
    if(!m_signalsConnected)
    {
        connect(&_robot,SIGNAL(publishPosition(double,double,double)),this,SLOT(setUiValues(double,double,double)));
        connect(&_robot,SIGNAL(publishLidar(const LaserMeasurement &)),this,SLOT(paintThisLidar(const LaserMeasurement &)));
#ifndef DISABLE_OPENCV
        connect(&_robot,SIGNAL(publishCamera(const cv::Mat &)),this,SLOT(paintThisCamera(const cv::Mat &)));
#endif
#ifndef DISABLE_SKELETON
        connect(&_robot,SIGNAL(publishSkeleton(const skeleton &)),this,SLOT(paintThisSkeleton(const skeleton &)));
#endif
#ifndef DISABLE_AMCL
        connect(&_robot,SIGNAL(publishAMCLPosition(double,double,double)),this,SLOT(setUiAMCLValues(double,double,double)));
#endif
        m_signalsConnected = true;
    }

    //tu sa nastartuju vlakna ktore citaju data z lidaru a robota
    if (!m_transportStarted) {
        _robot.initAndStartRobot(ipaddress);
        m_transportStarted = true;
    }
    // Startup checkbox defaults from the semi-autonomous UI: gestures enabled,
    // assistance disabled. NavigationSettings retains the accepted MPPI preset.
    _robot.setGestureControlEnabled(true);

#ifndef DISABLE_JOYSTICK
    if(!m_joystickConnected)
    {
        instance = QJoysticks::getInstance();
        /// prepojenie joysticku s jeho callbackom... zas cez lambdu.
        connect(
                    instance, &QJoysticks::axisChanged,
                    [this]( const int js, const int axis, const qreal value) {
            if(!canDrive()) return;                  // safety stop / strata spojenia blokuje aj joystick
            double forw=0, rot=0;
            if(/*js==0 &&*/ axis==1){forw=-value*300;}
            if(/*js==0 &&*/ axis==0){rot=-value*(3.14159/2.0);}
            this->_robot.setSpeedVal(forw,rot);
        }
        );
        m_joystickConnected = true;
    }
#endif

    m_connected = true;
    m_estop = false;
    m_gotData = false;
    m_hasLaser = false;
    m_hasDeskewed = false;
    m_hasDisplayPose = false;
    m_lidarFrame = LidarFrame();
    m_costmapImage = QImage();
    m_obstacle = 0;
    m_commState = CommWaiting;
    m_sinceConnect.restart();
    m_watchdog->start(500);

    m_connWin->setLocked(true);
    m_connWin->hide();

    updateConnLabel();
    updateControls();
    show();
    raise();
    activateWindow();
}

void MainWindow::onDisconnectClicked()
{
    if(!m_connected)
        return;

    stopMotion();
    m_camWin->clearLidar();

    m_connected = false;
    m_estop = false;
    m_hasLaser = false;
    m_hasDeskewed = false;
    m_hasDisplayPose = false;
    m_lidarFrame = LidarFrame();
    m_costmapImage = QImage();
    m_obstacle = 0;
    m_skeletonSeen = false;
    m_gestureState = GestureState();
    m_camWin->setGestureState(m_gestureState);
    m_watchdog->stop();

    m_camWin->hide();
    hide();

    m_connWin->setLocked(false);
    m_connWin->setStatus(Icon::warn()+" Disconnected from "+QString::fromStdString(ipaddress)+".", "warn");
    m_connWin->show();
    m_connWin->raise();
    m_connWin->activateWindow();

    updateConnLabel();
    updateControls();
}

bool MainWindow::canDrive() const
{
    return m_connected && !m_estop && m_commState==CommOk;
}

void MainWindow::drive(int forwardMmPerS, double rotRadPerS)
{
    if(!canDrive())
        return;
    _robot.setSpeedVal(forwardMmPerS, rotRadPerS);
}

void MainWindow::stopMotion()
{
    _robot.setGestureControlEnabled(false);
    _robot.setSpeedVal(0, 0);
    setGestureState(GestureState());
    m_camWin->clearPrediction();
}

void MainWindow::engageSafetyStop()
{
    if(!m_connected || m_estop)
        return;
    m_estop = true;
    stopMotion();
    updateConnLabel();
    updateControls();
}

void MainWindow::releaseSafetyStop()
{
    if (!m_connected || m_commState != CommOk) return;
    m_estop = false;
    _robot.setGestureControlEnabled(true);
    updateConnLabel();
    updateControls();
}

void MainWindow::onEstopClicked()
{
    if(!m_estop)
    {
        engageSafetyStop();
        return;
    }

    QMessageBox box(QApplication::activeWindow());
    box.setIcon(QMessageBox::Warning);
    box.setWindowTitle("Start robot");
    box.setText("Release the safety stop and enable driving?");
    box.setInformativeText("Make sure the area around the robot is clear.");
    box.setStandardButtons(QMessageBox::Yes | QMessageBox::Cancel);
    box.setDefaultButton(QMessageBox::Cancel);
    box.button(QMessageBox::Yes)->setText("Start");
    if(box.exec() == QMessageBox::Yes)
        releaseSafetyStop();
}

void MainWindow::onWatchdog()
{
    if(!m_connected)
        return;

    CommState ns;
    if(!m_gotData)
        ns = (m_sinceConnect.elapsed() > kFirstDataTimeoutMs) ? CommNoData : CommWaiting;
    else
        ns = (m_sinceData.elapsed() > kDataTimeoutMs) ? CommLost : CommOk;

    if(ns != m_commState)
    {
        m_commState = ns;
        if(ns==CommNoData || ns==CommLost)
            engageSafetyStop();
        updateConnLabel();
        updateControls();
    }

    // ak prestali chodit data zo skeletu, indikator gest sa vypne
    if(m_skeletonSeen && m_sinceSkeleton.elapsed() > 1000)
    {
        m_skeletonSeen = false;
        setGestureState(GestureState());
    }

    if(m_estop)
        stopMotion();
    update(); // Refresh scan age even when sensor callbacks have stopped.
}

/// zaznam, ze z robota prisli data
void MainWindow::markData()
{
    m_gotData = true;
    m_sinceData.restart();
    if(m_commState != CommOk)
    {
        m_commState = CommOk;
        updateConnLabel();
        updateControls();
    }
}

int MainWindow::evaluateObstacle()
{
    double minFront = -1;
    for(int k=0;k<copyOfLaserData.numberOfScans;k++)
    {
        double d = copyOfLaserData.Data[k].scanDistance;
        double a = copyOfLaserData.Data[k].scanAngle;
        if(d < kMinValidMm) continue;
        if(!isFront(a)) continue;
        if(minFront < 0 || d < minFront) minFront = d;
    }
    if(minFront < 0)               return 0;
    if(minFront < kObstacleStopMm) return 2;
    if(minFront < kObstacleWarnMm) return 1;
    return 0;
}

void MainWindow::setSteeringAssist(bool enabled)
{
    m_steeringAssist = enabled;
    _robot.setAssistedControlEnabled(enabled);
    m_camWin->clearPrediction();
    updateControls();
}

void MainWindow::updateControls()
{
    ui->btnSteeringAssist->setChecked(m_steeringAssist);
    ui->btnSteeringAssist->setEnabled(m_connected);
    ui->btnSteeringAssist->setText(m_steeringAssist ? "Steering assist\nON" : "Steering assist\nOFF");
    Theme::setProp(ui->btnSteeringAssist, "role", m_steeringAssist ? "ok" : "");
    m_camWin->setSteeringAssist(m_steeringAssist, m_connected);
    ui->btnDisconnect->setEnabled(m_connected);
    ui->btnStartStop->setEnabled(m_connected && (!m_estop || m_commState == CommOk));

    if(m_estop)
    {
        ui->btnStartStop->setText(QString(QChar(0x25B6))+" START");
        Theme::setProp(ui->btnStartStop, "role", "ok");
    }
    else
    {
        ui->btnStartStop->setText(Icon::stop()+" STOP");
        Theme::setProp(ui->btnStartStop, "role", "estop");
    }
    m_camWin->setStopped(m_estop);
}

void MainWindow::updateConnLabel()
{
    QString txt, state;
    const QString ip = QString::fromStdString(ipaddress);
    if(!m_connected)
    {
        txt = Icon::ring()+" Disconnected"; state = "off";
    }
    else
    {
        switch(m_commState)
        {
        case CommOk:
            txt = Icon::dot()+" Connected: "+ip;
            state = "ok";
            if (m_estop) { txt += " | Stopped - press START"; state = "warn"; }
            break;
        case CommWaiting: txt = Icon::dot()+" Connecting: "+ip;    state = "warn"; break;
        default:          txt = Icon::ring()+" No data: "+ip;      state = "err";  break;
        }
    }
    ui->labelConn->setText(txt);
    Theme::setProp(ui->labelConn, "state", state);
}

/// toto je slot. niekde v kode existuje signal, ktory je prepojeny. pouziva sa napriklad (v tomto pripade) ak chcete dostat data z jedneho vlakna (robot) do ineho (ui)
void  MainWindow::setUiValues(double robotX,double robotY,double robotFi)
{
    if(!m_connected) return;
    m_displayPose.x = robotX;
    m_displayPose.y = robotY;
    m_displayPose.heading = robotFi;
    m_hasDisplayPose = true;
    m_camWin->setRobotPose(robotX, robotY, robotFi);
    markData();
    update();
}
#ifndef DISABLE_AMCL
void MainWindow::setUiAMCLValues(double robotX, double robotY, double robotFi)
{
    std::cout<<"poloha z amcl dosla.. asi si to uprav"<<std::endl;
}
#endif

void MainWindow::paintDeskewedLidar(const LidarFrame& frame)
{
    if (!m_connected) return;
    m_camWin->setDeskewedLidar(frame);
    m_lidarFrame = frame;
    if (!m_hasDisplayPose) m_displayPose = frame.reference_pose;
    m_hasDeskewed = true;
    m_sinceDeskewed.restart();
    m_costmapImage = QImage();
    const auto& map = frame.costmap;
    if (map.width > 0 && map.height > 0 && map.resolution > 0 &&
        map.costs.size() == static_cast<std::size_t>(map.width) * map.height) {
        m_costmapImage = QImage(map.width, map.height, QImage::Format_ARGB32);
        if (!m_costmapImage.isNull()) {
            for (int y = 0; y < map.height; ++y) {
                QRgb* row = reinterpret_cast<QRgb*>(m_costmapImage.scanLine(y));
                for (int x = 0; x < map.width; ++x) {
                    const float cost = map.costs[y * map.width + x];
                    if (cost < 0) row[x] = qRgba(100, 110, 125, 35); // Unknown.
                    else if (cost >= 1) row[x] = qRgba(220, 55, 65, 150); // Hard forbidden.
                    else if (cost > 0) row[x] = qRgba(245, 165, 45, 30 + static_cast<int>(cost * 150));
                    else row[x] = qRgba(0, 0, 0, 0); // Free.
                }
            }
        }
    }
    update();
}

int MainWindow::paintThisLidar(const LaserMeasurement &laserData)
{
    if(!m_connected) return 0;                    // po odpojeni ignorujeme data z (este bezacich) vlakien

    if (laserData.numberOfScans < 0 || laserData.numberOfScans > 1000) return 0;
    memcpy( &copyOfLaserData,&laserData,sizeof(LaserMeasurement));
    updateLaserPicture=1;
    m_hasLaser = true;

    markData();

    QVector<ScanPoint> scan;
    scan.reserve(copyOfLaserData.numberOfScans);
    for(int k=0;k<copyOfLaserData.numberOfScans;k++)
    {
        ScanPoint sp;
        sp.angleDeg = copyOfLaserData.Data[k].scanAngle;
        sp.distMm   = copyOfLaserData.Data[k].scanDistance;
        if(sp.distMm > 0) scan.append(sp);
    }
    m_camWin->setScan(scan);

    m_obstacle = evaluateObstacle();

    update();
    return 0;
}

#ifndef DISABLE_OPENCV

///toto je calback na data z kamery, ktory ste podhodili robotu vo funkcii initAndStartRobot
/// vola sa ked dojdu nove data z kamery
int MainWindow::paintThisCamera(const cv::Mat &cameraData)
{
    if(!m_connected || cameraData.empty()) return 0;

    QImage image((uchar*)cameraData.data, cameraData.cols, cameraData.rows, static_cast<int>(cameraData.step), QImage::Format_RGB888);
    m_camWin->setImage(image.rgbSwapped());
    return 0;
}
#endif

#ifndef DISABLE_SKELETON
int MainWindow::paintThisSkeleton(const skeleton &skeledata)
{
    if (!m_connected) return 0;

    if (canDrive()) {
        _robot.updateGestures(skeledata);
    }
    // Waiting/lost telemetry must not switch the input source to manual mode.
    // stopMotion() and the telemetry watchdog own the explicit stop requests.

    {
        GestureState g;
        const bool valid = _robot.gesture_parser.isValid();
        g.rightTracked = g.leftTracked = valid;
        g.rightActive = valid && canDrive() && _robot.gesture_parser.isRightHandClosed();
        g.leftActive = valid && canDrive() && _robot.gesture_parser.isLeftHandClosed();
        if(valid)
        {
            g.linear  = g.rightActive ? _robot.gesture_parser.getRightHandDelta() : 0;   // prava ruka: hore = dopredu
            g.angular = g.leftActive ? _robot.gesture_parser.getLeftHandDelta() : 0;    // lava ruka: doprava = otacanie doprava
        }
        m_skeletonSeen = true;
        m_sinceSkeleton.restart();
        setGestureState(g);
    }

    memcpy(&skeleJoints, &skeledata, sizeof(skeleton));
    updateSkeletonPicture = 1;
    update();

    QVector<QPointF> points;
    for (int i = 0; i < 75; ++i) {
        const klb& joint = skeledata.joints[i];
        if (joint.x > 0 && joint.y > 0) points.push_back(QPointF(joint.x, joint.y));
    }
    m_camWin->setSkeleton(points);
    return 0;
}
#endif

void MainWindow::onCameraClicked()
{
    m_camWin->setGeometry(geometry());
    m_camWin->show();
    m_camWin->raise();
    m_camWin->activateWindow();
    hide();
}

void MainWindow::onLidarClicked()
{
    setGeometry(m_camWin->geometry());
    show();
    raise();
    activateWindow();
    m_camWin->hide();
}

// void MainWindow::onLoggingClicked()
// {
//     _robot.startLoging=!_robot.startLoging;
//     if(_robot.startLoging==true)
//     {
//         ui->btnLogging->setText(Icon::stop()+" Stop logging");
//         Theme::setProp(ui->btnLogging, "role", "primary");     // aktivny stav = vyplnene tlacidlo + zmena textu
//     }
//     else
//     {
//         ui->btnLogging->setText(Icon::dot()+" Start logging");
//         Theme::setProp(ui->btnLogging, "role", "");
//     }
// }

void MainWindow::setGestureState(const GestureState &state)
{
    m_gestureState = state;
    m_camWin->setGestureState(state);
    update();
}

void MainWindow::resizeEvent(QResizeEvent *event)
{
    QMainWindow::resizeEvent(event);
    Theme::instance().fitToWindow(event->size());
}

void MainWindow::configureNavigation() {}
void MainWindow::loadRegulatorLimits() {}
void MainWindow::loadGestureSettings() {}
