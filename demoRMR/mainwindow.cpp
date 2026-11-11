#include "mainwindow.h"

#include "replaypage.h"
#include "sensorview.h"
#include "theme.h"

#include <QButtonGroup>
#include <QCheckBox>
#include <QCloseEvent>
#include <QCoreApplication>
#include <QDateTime>
#include <QDir>
#include <QFileDialog>
#include <QFileInfo>
#include <QGridLayout>
#include <QHBoxLayout>
#include <QKeyEvent>
#include <QLabel>
#include <QLineEdit>
#include <QMessageBox>
#include <QProgressBar>
#include <QPushButton>
#include <QSettings>
#include <QShortcut>
#include <QStackedWidget>
#include <QVBoxLayout>
#include <algorithm>
#include <cmath>

namespace {
constexpr int kControlPeriodMs = 50;          // 20 Hz control loop
constexpr qint64 kDataTimeoutMs = 1000;       // no robot packet for this long = connection lost
constexpr qint64 kScanTimeoutMs = 1000;
constexpr double kCorridorHalfWidthMm = 210.0;
constexpr double kManualStopMm = 380.0;       // manual drive stops this far from an obstacle (from centre)
constexpr double kManualSpeed = 250.0;        // mm/s
constexpr double kManualReverse = 150.0;      // mm/s
constexpr double kManualRotation = 0.8;       // rad/s
// Share of lidar points that lie on a mapped wall. Measured in the simulator: a correct
// pose gives 0.94-1.0, a wrong pose 0.3-0.65.
constexpr double kMapFitGood = 0.85;          // localized above this
constexpr double kMapFitBad = 0.70;           // map mismatch / robot lost below this
constexpr double kWallMatchMm = 150.0;        // lidar point explained by a wall within this distance
constexpr double kOffRouteMm = 600.0;
constexpr double kAmclJumpMm = 400.0;         // AMCL estimates further from the tracked pose are outliers
constexpr double kAmclJumpRad = 0.5;
constexpr int kLowBattery = 25;
constexpr int kCriticalBattery = 10;

QString appDir(const QString &name)
{
    const QString path = QCoreApplication::applicationDirPath() + '/' + name;
    QDir().mkpath(path);
    return path;
}

QPushButton *makeButton(const QString &text, const QString &tooltip, QWidget *parent)
{
    auto *b = new QPushButton(text, parent);
    b->setToolTip(tooltip);
    // Buttons never take keyboard focus: Space is the safety stop and must never
    // "click" the last pressed button (for example Start mission).
    b->setFocusPolicy(Qt::NoFocus);
    return b;
}

QFrame *makeCard(QWidget *parent)
{
    auto *card = new QFrame(parent);
    card->setProperty("role", "card");
    return card;
}

QLabel *makeTitle(const QString &text, QWidget *parent)
{
    auto *l = new QLabel(text, parent);
    l->setProperty("role", "title");
    return l;
}

// libRobot talks to the robot with inet_addr(), so only dotted IPv4 is accepted.
bool isValidIpv4(const QString &text)
{
    const QStringList parts = text.split('.');
    if (parts.size() != 4)
        return false;
    for (const QString &part : parts) {
        bool ok = false;
        const int value = part.toInt(&ok);
        if (!ok || part.isEmpty() || part.size() > 3 || value < 0 || value > 255)
            return false;
    }
    return true;
}

double distanceToSegment(const QPointF &p, const QPointF &a, const QPointF &b)
{
    const QPointF ab = b - a;
    const double len2 = QPointF::dotProduct(ab, ab);
    const double t = len2 > 0 ? std::clamp(QPointF::dotProduct(p - a, ab) / len2, 0.0, 1.0) : 0.0;
    return distance(p, a + ab * t);
}
} // namespace

// ============================================================ construction

MainWindow::MainWindow(QWidget *parent) : QMainWindow(parent)
{
    setWindowTitle("Kobuki HMI – Supervisory control");
    // Only the width is forced; the minimum height follows from the layout, so
    // widgets can never be squeezed on top of each other.
    setMinimumWidth(1000);
    resize(1280, 800);

    m_pages = new QStackedWidget(this);
    setCentralWidget(m_pages);
    buildSelectPage();
    buildOperatorPage();
    m_replayPage = new ReplayPage(appDir("recordings"), appDir("maps"), this);
    m_pages->addWidget(m_replayPage);
    connect(m_replayPage, &ReplayPage::backRequested, this, [this] { m_pages->setCurrentWidget(m_operatorPage); });
    m_pages->setCurrentWidget(m_selectPage);

    connect(&m_robot, &robot::robotData, this, &MainWindow::onRobotData);
    connect(&m_robot, &robot::amclPose, this, &MainWindow::onAmclPose);
    connect(&m_robot, &robot::lidarData, this, &MainWindow::onLidar);
    connect(&m_robot, &robot::cameraFrame, this, &MainWindow::onCameraFrame);

    connect(&m_mission, &MissionController::stateChanged, this, &MainWindow::onMissionState);
    connect(&m_mission, &MissionController::waypointReached, this, [this](int index, bool operation) {
        logEvent(QString("Point %1 reached%2").arg(index + 1).arg(operation ? " (operation done)" : ""));
    });
    connect(&m_mission, &MissionController::operationStarted, this, [this](int index) {
        m_robot.beep(880, 40);
        logEvent(QString("Operation task at point %1: full turn + beep").arg(index + 1));
    });

    // Space / Esc: safety stop from anywhere in the window.
    for (auto key : {Qt::Key_Space, Qt::Key_Escape}) {
        auto *shortcut = new QShortcut(QKeySequence(key), this);
        shortcut->setContext(Qt::ApplicationShortcut);
        connect(shortcut, &QShortcut::activated, this, [this] { engageSafetyStop("operator (keyboard)"); });
    }

    m_toastTimer.setSingleShot(true);
    connect(&m_toastTimer, &QTimer::timeout, m_toast, &QLabel::hide);

    m_controlTimer.setInterval(kControlPeriodMs);
    connect(&m_controlTimer, &QTimer::timeout, this, &MainWindow::controlTick);
    m_controlClock.start();
    m_controlTimer.start();
    connect(&Theme::instance(), &Theme::changed, this, [this] { update(); });
}

MainWindow::~MainWindow()
{
    m_controlTimer.stop();
    stopRecording();
    m_robot.disconnectRobot();
}

void MainWindow::buildSelectPage()
{
    m_selectPage = new QWidget(this);
    auto *hero = new QLabel("NO MAP LOADED", m_selectPage);
    hero->setProperty("role", "hero");
    hero->setAlignment(Qt::AlignCenter);
    auto *hint = new QLabel("Select the map of the environment to plan and supervise a mission.", m_selectPage);
    hint->setProperty("role", "muted");
    hint->setAlignment(Qt::AlignCenter);

    auto *browse = makeButton("\U0001F4C1   SELECT MAP…", "Open a map file (AMCL occupancy grid .txt)", m_selectPage);
    browse->setProperty("role", "primary");
    browse->setMinimumSize(280, 64);
    connect(browse, &QPushButton::clicked, this, [this] {
        const QString path = QFileDialog::getOpenFileName(this, "Select map", appDir("maps"),
                                                          "Map files (*.txt);;All files (*)");
        if (!path.isEmpty())
            loadMap(path);
    });

    auto *quick = new QHBoxLayout;
    quick->addStretch(1);
    const QFileInfoList maps = QDir(appDir("maps")).entryInfoList({"*.txt"}, QDir::Files, QDir::Name);
    for (const QFileInfo &info : maps) {
        auto *b = makeButton(info.completeBaseName(), "Load " + info.fileName(), m_selectPage);
        b->setMinimumHeight(48);
        connect(b, &QPushButton::clicked, this, [this, info] { loadMap(info.absoluteFilePath()); });
        quick->addWidget(b);
    }
    quick->addStretch(1);

    m_selectError = new QLabel(m_selectPage);
    m_selectError->setProperty("state", "err");
    m_selectError->setAlignment(Qt::AlignCenter);
    m_selectError->setWordWrap(true);

    auto *layout = new QVBoxLayout(m_selectPage);
    layout->addStretch(2);
    layout->addWidget(hero);
    layout->addWidget(hint);
    layout->addSpacing(28);
    layout->addWidget(browse, 0, Qt::AlignHCenter);
    layout->addSpacing(12);
    if (!maps.isEmpty())
        layout->addWidget(new QLabel("Bundled maps:", m_selectPage), 0, Qt::AlignHCenter);
    layout->addLayout(quick);
    layout->addWidget(m_selectError);
    layout->addStretch(3);
    m_pages->addWidget(m_selectPage);
}

QWidget *MainWindow::buildTopBar()
{
    auto *bar = new QWidget(this);
    auto *layout = new QHBoxLayout(bar);
    layout->setContentsMargins(0, 0, 0, 0);

    struct ToolDef { MapView::Tool tool; const char *text; const char *tip; };
    const ToolDef tools[] = {
        {MapView::Tool::AddTransit, "+ Transit", "Add a transit point: tap the map. Tapping on a route leg inserts the point there."},
        {MapView::Tool::AddOperation, "+ Operation", "Add an operation point (robot turns and beeps there)."},
        {MapView::Tool::Remove, "− Remove", "Remove a point: tap it."},
        {MapView::Tool::Move, "✥ Move", "Move a point: drag it."},
        {MapView::Tool::SetPose, "⌖ Set pose", "Tell AMCL where the robot is: press at the robot, drag towards its heading."},
        {MapView::Tool::SetDock, "⌂ Set dock", "Place the docking station: press at the dock, drag towards the docking heading."},
    };
    m_tools = new QButtonGroup(this);
    m_tools->setExclusive(false);
    for (const ToolDef &t : tools) {
        auto *b = makeButton(t.text, t.tip, bar);
        b->setCheckable(true);
        b->setProperty("role", "tool");
        m_tools->addButton(b, int(t.tool));
        layout->addWidget(b);
        if (t.tool == MapView::Tool::Move)
            layout->addSpacing(14);
    }
    // Exclusive group that also allows "no tool": clicking the active tool turns it off.
    connect(m_tools, &QButtonGroup::idClicked, this, [this](int id) {
        const bool on = m_tools->button(id)->isChecked();
        for (QAbstractButton *b : m_tools->buttons())
            if (b != m_tools->button(id))
                b->setChecked(false);
        m_mapView->setTool(on ? MapView::Tool(id) : MapView::Tool::None);
    });

    layout->addStretch(1);
    m_sensorButton = makeButton("\U0001F4F7 Camera", "Switch the sensor view between camera and LiDAR", bar);
    m_sensorButton->setMinimumWidth(130);
    connect(m_sensorButton, &QPushButton::clicked, this, [this] {
        const bool toLidar = m_sensorView->mode() == SensorView::Mode::Camera;
        m_sensorView->setMode(toLidar ? SensorView::Mode::Lidar : SensorView::Mode::Camera);
        m_sensorButton->setText(toLidar ? "◎ LiDAR" : "\U0001F4F7 Camera");
    });
    layout->addWidget(m_sensorButton);
    return bar;
}

QWidget *MainWindow::buildLeftColumn()
{
    auto *column = new QWidget(this);
    column->setFixedWidth(210);
    auto *layout = new QVBoxLayout(column);
    layout->setContentsMargins(0, 0, 0, 0);

    auto *card = makeCard(column);
    auto *c = new QVBoxLayout(card);
    c->addWidget(makeTitle("ROBOT CONNECTION", card));
    m_ipEdit = new QLineEdit(QSettings().value("robot/ip", "127.0.0.1").toString(), card);
    m_ipEdit->setToolTip("Robot IP address (can be changed only while disconnected)");
    m_ipEdit->setPlaceholderText("IP address");
    c->addWidget(m_ipEdit);
    m_connectButton = makeButton("Connect", "Connect to the robot / simulator", card);
    m_connectButton->setProperty("role", "primary");
    connect(m_connectButton, &QPushButton::clicked, this, &MainWindow::toggleConnection);
    c->addWidget(m_connectButton);
    m_connectionLabel = new QLabel(card);
    m_localizationLabel = new QLabel(card);
    m_localizationLabel->setWordWrap(true);
    m_poseLabel = new QLabel(card);
    m_poseLabel->setProperty("role", "muted");
    c->addWidget(m_connectionLabel);
    c->addWidget(m_localizationLabel);
    c->addWidget(m_poseLabel);
    m_mapLabel = new QLabel(card);
    m_mapLabel->setProperty("role", "muted");
    m_mapLabel->setWordWrap(true);
    m_changeMapButton = makeButton("Change map", "Select another map (only while disconnected)", card);
    connect(m_changeMapButton, &QPushButton::clicked, this, [this] {
        m_selectError->clear();
        m_pages->setCurrentWidget(m_selectPage);
    });
    c->addWidget(m_mapLabel);
    c->addWidget(m_changeMapButton);
    layout->addWidget(card);
    layout->addStretch(1);

    // Bottom-left button stack from the design drawing.
    m_stopButton = makeButton("STOP", "Safety stop: stops the robot immediately (Space / Esc)", column);
    m_stopButton->setProperty("role", "stop");
    connect(m_stopButton, &QPushButton::clicked, this, [this] {
        if (m_safetyStop)
            releaseSafetyStop();
        else
            engageSafetyStop("operator");
    });
    m_themeButton = makeButton("PINK / BLUE MODE", "Switch the colour design", column);
    connect(m_themeButton, &QPushButton::clicked, this, [] { Theme::instance().setPink(!Theme::instance().isPink()); });
    m_recordButton = makeButton("●  RECORD", "Start / stop recording (odometry, AMCL, LiDAR, camera)", column);
    m_recordButton->setProperty("role", "record");
    connect(m_recordButton, &QPushButton::clicked, this, &MainWindow::toggleRecording);
    m_recordingsButton = makeButton("RECORDINGS", "Open the recordings window (playback)", column);
    connect(m_recordingsButton, &QPushButton::clicked, this, [this] {
        if (m_mission.isActive() || std::abs(m_command.forward) > 0 || std::abs(m_command.rotation) > 0) {
            showToast("Stop the robot / mission before opening recordings.", true);
            return;
        }
        m_replayPage->refreshList();
        m_pages->setCurrentWidget(m_replayPage);
    });
    for (QPushButton *b : {m_stopButton, m_themeButton, m_recordButton, m_recordingsButton}) {
        b->setMinimumHeight(b == m_stopButton ? 64 : 44);
        layout->addWidget(b);
    }
    return column;
}

QWidget *MainWindow::buildRightColumn()
{
    auto *column = new QWidget(this);
    column->setFixedWidth(330);
    auto *layout = new QVBoxLayout(column);
    layout->setContentsMargins(0, 0, 0, 0);

    // The sensor view takes the height left over by the cards below it.
    m_sensorView = new SensorView(column);
    layout->addWidget(m_sensorView, 1);

    auto *mission = makeCard(column);
    auto *m = new QGridLayout(mission);
    m->addWidget(makeTitle("MISSION", mission), 0, 0, 1, 3);
    m_missionLabel = new QLabel(mission);
    m_missionLabel->setWordWrap(true);
    m->addWidget(m_missionLabel, 1, 0, 1, 3);
    m_progress = new QProgressBar(mission);
    m_progress->setRange(0, 100);
    m->addWidget(m_progress, 2, 0, 1, 3);
    m_startButton = makeButton("▶ Start", "Start the mission from the robot's position", mission);
    m_startButton->setProperty("role", "primary");
    m_pauseButton = makeButton("❚❚ Pause", "Pause / resume the mission", mission);
    m_abortButton = makeButton("■ Abort", "Abort the mission (robot stops)", mission);
    m_dockButton = makeButton("⌂ Return to dock", "Drive back to the docking station", mission);
    m_dockAfterMission = new QCheckBox("then dock", mission);
    m_dockAfterMission->setToolTip("Return to the dock automatically when the mission is completed");
    m_dockAfterMission->setFocusPolicy(Qt::NoFocus);
    m_saveButton = makeButton("Save", "Save the route to a file", mission);
    m_loadButton = makeButton("Load", "Load a route from a file", mission);
    m_clearButton = makeButton("Clear", "Remove all points", mission);
    m->addWidget(m_startButton, 3, 0);
    m->addWidget(m_pauseButton, 3, 1);
    m->addWidget(m_abortButton, 3, 2);
    m->addWidget(m_dockButton, 4, 0, 1, 2);
    m->addWidget(m_dockAfterMission, 4, 2);
    m->addWidget(m_saveButton, 5, 0);
    m->addWidget(m_loadButton, 5, 1);
    m->addWidget(m_clearButton, 5, 2);
    connect(m_startButton, &QPushButton::clicked, this, &MainWindow::startMission);
    connect(m_pauseButton, &QPushButton::clicked, this, &MainWindow::togglePause);
    connect(m_abortButton, &QPushButton::clicked, this, &MainWindow::abortMission);
    connect(m_dockButton, &QPushButton::clicked, this, &MainWindow::returnToDock);
    connect(m_saveButton, &QPushButton::clicked, this, &MainWindow::saveMissionFile);
    connect(m_loadButton, &QPushButton::clicked, this, &MainWindow::loadMissionFile);
    connect(m_clearButton, &QPushButton::clicked, this, &MainWindow::clearMission);
    layout->addWidget(mission);

    // Manual drive: hold a button (or arrow keys / WASD) to drive, release to stop.
    // Inverted-T layout like the arrow keys.
    auto *drive = makeCard(column);
    auto *d = new QGridLayout(drive);
    d->addWidget(makeTitle("MANUAL DRIVE  (hold to drive)", drive), 0, 0, 1, 3);
    struct PadDef { const char *text; int row; int col; double forward; double rotation; };
    const PadDef pads[] = {
        {"▲", 1, 1, kManualSpeed, 0.0},
        {"◀", 2, 0, 0.0, kManualRotation},
        {"▼", 2, 1, -kManualReverse, 0.0},
        {"▶", 2, 2, 0.0, -kManualRotation},
    };
    for (const PadDef &p : pads) {
        auto *b = makeButton(p.text, "Hold to drive (arrow keys / WASD work too)", drive);
        b->setProperty("role", "pad");
        const double forward = p.forward, rotation = p.rotation;
        connect(b, &QPushButton::pressed, this, [this, forward, rotation] { setManual(forward, rotation); });
        connect(b, &QPushButton::released, this, [this] { setManual(0.0, 0.0); });
        d->addWidget(b, p.row, p.col);
        m_padButtons << b;
    }
    layout->addWidget(drive);
    return column;
}

void MainWindow::buildOperatorPage()
{
    m_operatorPage = new QWidget(this);

    m_mapView = new MapView(m_operatorPage);
    connect(m_mapView, &MapView::addRequested, this, &MainWindow::addPoint);
    connect(m_mapView, &MapView::removeRequested, this, &MainWindow::removePoint);
    connect(m_mapView, &MapView::moveRequested, this, &MainWindow::movePoint);
    // Set pose / Set dock are one-shot tools.
    connect(m_mapView, &MapView::poseRequested, this, [this](const Pose &pose) {
        clearTool();
        setLocalization(pose);
    });
    connect(m_mapView, &MapView::dockRequested, this, [this](const Pose &pose) {
        clearTool();
        setDock(pose);
    });

    // Overlays drawn over the map: alarm banner (top), feedback (bottom), battery (bottom-right).
    m_banner = new QLabel(m_operatorPage);
    m_banner->setProperty("role", "banner");
    m_banner->setWordWrap(true);
    m_banner->hide();
    m_toast = new QLabel(m_operatorPage);
    m_toast->setProperty("role", "toast");
    m_toast->setWordWrap(true);
    m_toast->hide();
    m_battery = new BatteryWidget(m_operatorPage);

    auto *mapArea = new QGridLayout;
    mapArea->addWidget(m_mapView, 0, 0, 3, 3);
    mapArea->addWidget(m_banner, 0, 0, 1, 3, Qt::AlignTop);
    mapArea->addWidget(m_toast, 2, 1, Qt::AlignBottom | Qt::AlignHCenter);
    mapArea->addWidget(m_battery, 2, 2, Qt::AlignBottom | Qt::AlignRight);
    mapArea->setRowStretch(1, 1);
    mapArea->setColumnStretch(1, 1);
    mapArea->setContentsMargins(0, 0, 0, 0);

    auto *body = new QHBoxLayout;
    body->addWidget(buildLeftColumn());
    body->addLayout(mapArea, 1);
    body->addWidget(buildRightColumn());

    auto *layout = new QVBoxLayout(m_operatorPage);
    layout->setContentsMargins(10, 8, 10, 10);
    layout->addWidget(buildTopBar());
    layout->addLayout(body, 1);
    m_pages->addWidget(m_operatorPage);
}

// ============================================================ map and mission editing

void MainWindow::clearTool()
{
    for (QAbstractButton *b : m_tools->buttons())
        b->setChecked(false);
    m_mapView->setTool(MapView::Tool::None);
}

bool MainWindow::loadMap(const QString &path)
{
    if (m_connected) {
        m_selectError->setText("Disconnect from the robot before changing the map.");
        return false;
    }
    MapGrid map;
    QString error;
    if (!map.load(path, &error)) {
        m_selectError->setText("Cannot use this file as a map: " + error);
        return false;
    }
    const bool sameMap = m_map.isLoaded() && QFileInfo(m_map.path()) == QFileInfo(path);
    m_map = map;
    if (!sameMap) {
        m_points.clear();
        m_hasDock = false;
        m_trail.clear();
    }
    m_mapView->setMap(&m_map);
    m_mapLabel->setText(QString("Map: %1\n%2 × %3 m, cell %4 cm")
                            .arg(QFileInfo(path).fileName())
                            .arg(m_map.worldBounds().width() / 1000.0, 0, 'f', 1)
                            .arg(m_map.worldBounds().height() / 1000.0, 0, 'f', 1)
                            .arg(m_map.cellMm() / 10.0, 0, 'f', 0));
    QSettings().setValue("map/last", path);
    updateRoute();
    m_pages->setCurrentWidget(m_operatorPage);
    return true;
}

QString MainWindow::rejectionReason(const QPointF &world) const
{
    const QPoint cell = m_map.worldToCell(world);
    if (!m_map.contains(cell))
        return "outside the map";
    if (m_map.occupied(cell))
        return "the cell is occupied by a wall";
    const double clearance = m_map.clearanceMm(world);
    if (clearance < kSafetyRadiusMm)
        return QString("too close to a wall (%1 cm free, the robot needs %2 cm)")
            .arg(qRound(clearance / 10.0)).arg(qRound(kSafetyRadiusMm / 10.0));
    return QString();
}

void MainWindow::addPoint(const QPointF &world, bool operation)
{
    if (m_mission.isActive()) {
        showToast("The route cannot be edited while a mission is running.", true);
        return;
    }
    const QString reason = rejectionReason(world);
    if (!reason.isEmpty()) {
        m_mapView->showRejected(world);
        showToast("Point rejected: " + reason + ".", true);
        return;
    }
    if (!m_route.ok()) {
        m_mapView->showRejected(world);
        showToast(QString("Fix the blocked route first: move or remove point %1.").arg(m_route.blockedLegs.first() + 1), true);
        return;
    }
    // Tapping near an existing leg inserts the point into that leg.
    const double toleranceMm = 18.0 / std::max(1e-6, m_mapView->toWidget(QPointF(1000, 0)).x() - m_mapView->toWidget(QPointF(0, 0)).x()) * 1000.0;
    const int index = insertIndexFor(m_points, world, toleranceMm);
    m_points.insert(index, Waypoint{world, operation});
    updateRoute();
    if (!m_route.ok())
        showToast(QString("The route to point %1 crosses a wall (red mark). Move or remove the point.")
                      .arg(m_route.blockedLegs.first() + 1), true);
    else
        showToast(QString("%1 point %2 added.").arg(operation ? "Operation" : "Transit").arg(index + 1));
}

void MainWindow::removePoint(int index)
{
    if (m_mission.isActive()) {
        showToast("The route cannot be edited while a mission is running.", true);
        return;
    }
    if (index < 0 || index >= m_points.size()) {
        showToast("Tap directly on a point to remove it.");
        return;
    }
    m_points.removeAt(index);
    updateRoute();
    showToast(QString("Point %1 removed.").arg(index + 1));
}

void MainWindow::movePoint(int index, const QPointF &world)
{
    if (m_mission.isActive()) {
        showToast("The route cannot be edited while a mission is running.", true);
        return;
    }
    if (index < 0 || index >= m_points.size()) {
        showToast("Press on a point and drag it to move it.");
        return;
    }
    const QString reason = rejectionReason(world);
    if (!reason.isEmpty()) {
        m_mapView->showRejected(world);
        showToast(QString("Point %1 not moved: %2.").arg(index + 1).arg(reason), true);
        return;
    }
    m_points[index].pos = world;
    updateRoute();
    showToast(QString("Point %1 moved.").arg(index + 1));
}

void MainWindow::updateRoute()
{
    if (!m_map.isLoaded())
        return;
    // During a mission the controller owns the remaining route; while planning the
    // first leg starts at the robot.
    if (m_mission.isActive())
        m_route = RouteCheck();
    else
        m_route = checkRoute(m_map, m_pose.point(), m_hasPose && m_localized, m_points);
}

void MainWindow::saveMissionFile()
{
    if (m_points.isEmpty()) {
        showToast("There are no points to save.");
        return;
    }
    const QString path = QFileDialog::getSaveFileName(this, "Save route", appDir("missions") + "/mission.json",
                                                      "Mission (*.json)");
    if (path.isEmpty())
        return;
    QString error;
    if (saveMission(path, QFileInfo(m_map.path()).fileName(), m_points, &error))
        showToast(QString("Route with %1 points saved to %2.").arg(m_points.size()).arg(QFileInfo(path).fileName()));
    else
        showToast("Saving failed: " + error, true);
}

void MainWindow::loadMissionFile()
{
    if (m_mission.isActive()) {
        showToast("Stop the mission before loading another route.", true);
        return;
    }
    const QString path = QFileDialog::getOpenFileName(this, "Load route", appDir("missions"), "Mission (*.json)");
    if (path.isEmpty())
        return;
    QVector<Waypoint> points;
    QString mapName, error;
    if (!loadMission(path, &points, &mapName, &error)) {
        showToast("Loading failed: " + error, true);
        return;
    }
    m_points = points;
    updateRoute();
    QString text = QString("Route with %1 points loaded.").arg(points.size());
    if (!mapName.isEmpty() && mapName != QFileInfo(m_map.path()).fileName())
        text += QString(" Warning: it was made for map %1.").arg(mapName);
    if (!m_route.ok())
        text += " Some legs collide (red marks) - fix them before starting.";
    showToast(text, !m_route.ok());
}

void MainWindow::clearMission()
{
    if (m_mission.isActive()) {
        showToast("Stop the mission before clearing the route.", true);
        return;
    }
    if (m_points.isEmpty())
        return;
    if (QMessageBox::question(this, "Clear route", QString("Remove all %1 points?").arg(m_points.size()))
        != QMessageBox::Yes)
        return;
    m_points.clear();
    updateRoute();
}

// ============================================================ robot

void MainWindow::toggleConnection()
{
    if (m_connected) {
        if (m_mission.isActive()
            && QMessageBox::question(this, "Disconnect", "A mission is running. Abort it and disconnect?")
                   != QMessageBox::Yes)
            return;
        m_mission.abort("robot disconnected");
        setManual(0.0, 0.0);
        m_robot.disconnectRobot();
        m_connected = false;
        m_hasSample = m_hasAmcl = m_hasPose = m_localized = false;
        m_scan.clear();
        m_trail.clear();
        m_sensorView->setFrame(QImage());
        m_sensorView->setScan(Scan());
        m_obstacles.clear();
        logEvent("Disconnected");
        updateRoute();
        return;
    }
    const QString ip = m_ipEdit->text().trimmed();
    if (!isValidIpv4(ip)) {
        showToast("\"" + ip + "\" is not a valid IP address.", true);
        return;
    }
    QSettings().setValue("robot/ip", ip);
    m_robot.connectTo(ip.toStdString(), QFile::encodeName(m_map.path()).toStdString());
    m_connected = true;
    m_connectClock.start();
    m_mapFit = 0.0;
    m_fitChanged.start();
    m_trail.clear();
    logEvent("Connecting to " + ip);
}

bool MainWindow::dataFresh() const
{
    return m_connected && m_hasSample && m_lastSample.elapsed() < kDataTimeoutMs;
}

void MainWindow::onRobotData(const RobotSample &sample)
{
    if (!m_connected)
        return;
    if (!m_hasSample)
        logEvent("Robot data received");
    m_sample = sample;
    m_hasSample = true;
    m_lastSample.start();
    m_recorder.addOdometry(sample.odom, sample.batteryKnown ? sample.batteryPercent : -1);
    if (sample.bumper && !m_safetyStop)
        engageSafetyStop("bumper pressed");
}

void MainWindow::onAmclPose(const Pose &pose)
{
    if (!m_connected)
        return;
    m_recorder.addAmcl(pose);
    // The AMCL best particle sometimes jumps metres away for an update or two, mostly
    // while the robot turns in place. As long as the current pose explains the lidar
    // scan, such estimates are ignored and the filter is pulled back to the pose.
    if (m_hasAmcl && m_localized) {
        const Pose predicted = composePose(m_amcl, relativePose(m_odomAtAmcl, m_sample.odom));
        const bool jumped = distance(predicted.point(), pose.point()) > kAmclJumpMm
                            || std::abs(normalizeAngle(pose.theta - predicted.theta)) > kAmclJumpRad;
        if (jumped) {
            ++m_amclRejected;
            if (m_amclRejected % 3 == 0 && m_mapFit >= kMapFitGood)
                m_robot.setLocalization(predicted);
            return;
        }
    }
    m_amclRejected = 0;
    m_amcl = pose;
    m_odomAtAmcl = m_sample.odom;
    m_hasAmcl = true;
}

void MainWindow::onLidar(const LaserMeasurement &measurement)
{
    if (!m_connected)
        return;
    m_scan = toScan(measurement);
    m_lastScan.start();
    m_sensorView->setScan(m_scan);
    m_recorder.addScan(m_scan);
    if (!m_hasPose || m_scan.isEmpty())
        return;

    // How well does the scan fit the map at the current pose? Points far from any
    // wall are either unmapped obstacles or a sign of bad localization.
    int matched = 0;
    QVector<QPointF> unexplained;
    for (const ScanPoint &p : m_scan) {
        const QPointF w = scanPointToWorld(m_pose, p);
        if (m_map.clearanceMm(w) <= kWallMatchMm)
            ++matched;
        else if (p.distMm < 1500.0)
            unexplained << w;
    }
    const double fit = double(matched) / m_scan.size();
    m_mapFit = 0.7 * m_mapFit + 0.3 * fit;

    // Hysteresis: the state flips only after the fit stayed on the other side for a while.
    const bool wantsChange = m_localized ? m_mapFit < kMapFitBad : m_mapFit >= kMapFitGood;
    if (!wantsChange) {
        m_fitChanged.start();
    } else if (m_fitChanged.elapsed() > (m_localized ? 3000 : 1500)) {
        m_localized = !m_localized;
        m_fitChanged.start();
        logEvent(m_localized ? "Robot localized in the map" : "Localization lost / map mismatch");
        m_trail.clear();
    }

    // Cluster unexplained points close to the robot into a few warning markers.
    m_obstacles.clear();
    if (m_localized) {
        for (const QPointF &u : unexplained) {
            bool merged = false;
            for (const QPointF &o : m_obstacles)
                merged = merged || distance(o, u) < 400.0;
            if (!merged && m_obstacles.size() < 6)
                m_obstacles << u;
        }
    }
}

void MainWindow::onCameraFrame(const QImage &frame)
{
    if (!m_connected)
        return;
    // The stream runs at up to 30 fps; 10 fps on screen keeps the GUI thread free for control.
    if (!m_lastFrameShown.isValid() || m_lastFrameShown.elapsed() >= 100) {
        m_lastFrameShown.start();
        m_sensorView->setFrame(frame);
    }
    m_recorder.addCamera(frame);
}

void MainWindow::setLocalization(const Pose &pose)
{
    if (!m_connected) {
        showToast("Connect to the robot first, then set its pose.", true);
        return;
    }
    if (!m_map.isSafe(pose.point(), 100.0)) {
        m_mapView->showRejected(pose.point());
        showToast("The robot cannot stand there: " + rejectionReason(pose.point()) + ".", true);
        return;
    }
    m_robot.setLocalization(pose);
    m_amcl = pose;
    m_odomAtAmcl = m_sample.odom;
    m_hasAmcl = true;
    m_amclRejected = 0;
    m_trail.clear();
    m_fitChanged.start();
    if (!m_hasDock)
        setDock(pose); // the robot usually starts on its docking station
    logEvent(QString("Operator set pose x=%1 y=%2 m").arg(pose.x / 1000, 0, 'f', 2).arg(pose.y / 1000, 0, 'f', 2));
    showToast("Pose sent to AMCL. Wait until the status shows \"Localized\".");
}

void MainWindow::setDock(const Pose &pose)
{
    if (!m_map.isSafe(pose.point(), 100.0)) {
        m_mapView->showRejected(pose.point());
        showToast("Dock rejected: " + rejectionReason(pose.point()) + ".", true);
        return;
    }
    m_dock = pose;
    m_hasDock = true;
    logEvent(QString("Dock set at x=%1 y=%2 m").arg(pose.x / 1000, 0, 'f', 2).arg(pose.y / 1000, 0, 'f', 2));
}

// ============================================================ mission execution

bool MainWindow::canMove(QString *reason) const
{
    if (!m_connected)
        *reason = "connect to the robot first";
    else if (!dataFresh())
        *reason = "no data from the robot";
    else if (m_safetyStop)
        *reason = "release the safety stop first";
    else if (!m_localized)
        *reason = "the robot is not localized (use ⌖ Set pose or wait)";
    else
        return true;
    return false;
}

void MainWindow::startMission()
{
    if (m_mission.state() == MissionController::State::Paused) {
        togglePause();
        return;
    }
    if (m_mission.isActive())
        return;
    QString reason;
    updateRoute();
    if (m_points.isEmpty())
        reason = "add at least one point to the map";
    else if (canMove(&reason) && !m_route.ok())
        reason = QString("the route to point %1 collides with a wall").arg(m_route.blockedLegs.first() + 1);
    if (!reason.isEmpty()) {
        showToast("Mission not started: " + reason + ".", true);
        return;
    }
    if (!m_hasDock)
        setDock(m_pose);
    clearTool();
    setManual(0.0, 0.0);
    m_missionIsDocking = false;
    m_atDock = false;
    if (!m_recorder.isRecording())
        startRecording(true);
    openDiagnostics();
    m_mission.start(m_points);
    logEvent(QString("Mission started: %1 points").arg(m_points.size()));
}

void MainWindow::togglePause()
{
    if (m_mission.state() == MissionController::State::Paused) {
        QString reason;
        if (!canMove(&reason)) {
            showToast("Cannot resume: " + reason + ".", true);
            return;
        }
        m_mission.resume();
        logEvent("Mission resumed");
    } else if (m_mission.isActive()) {
        m_mission.pause();
        logEvent("Mission paused by operator");
    }
}

void MainWindow::abortMission()
{
    if (!m_mission.isActive())
        return;
    m_mission.abort("stopped by the operator");
}

void MainWindow::returnToDock()
{
    QString reason;
    if (!m_hasDock)
        reason = "no dock position is known (use ⌂ Set dock)";
    else if (m_mission.isActive())
        reason = "a mission is running - abort it first";
    else
        canMove(&reason);
    if (!reason.isEmpty()) {
        showToast("Return to dock not possible: " + reason + ".", true);
        return;
    }
    // Go back along the mission points (their legs were collision free) and take the
    // shortest tail of that chain that is free from the robot's position; the
    // last candidate is the direct way to the dock.
    QVector<Waypoint> chain;
    for (int i = m_points.size() - 1; i >= 0; --i)
        chain << Waypoint{m_points[i].pos, false};
    chain << Waypoint{m_dock.point(), false};
    QVector<Waypoint> path;
    for (int k = chain.size() - 1; k >= 0 && path.isEmpty(); --k)
        if (checkRoute(m_map, m_pose.point(), true, chain.mid(k)).ok())
            path = chain.mid(k);
    if (path.isEmpty()) {
        showToast("No collision-free way back to the dock found - drive the robot closer manually.", true);
        return;
    }
    setManual(0.0, 0.0);
    m_missionIsDocking = true;
    m_atDock = false;
    if (!m_recorder.isRecording())
        startRecording(true);
    if (!m_diagFile.isOpen())
        openDiagnostics();
    m_mission.start(path, m_dock.theta);
    logEvent("Returning to dock");
}

void MainWindow::onMissionState(MissionController::State state)
{
    using State = MissionController::State;
    const bool finished = state == State::Completed || state == State::Aborted;
    if (state == State::Obstacle)
        logEvent(m_scanFresh ? "Obstacle on route - robot stopped and waits"
                             : "LiDAR data missing - robot stopped and waits");
    if (!finished)
        return;

    if (state == State::Completed) {
        m_robot.beep(660, 60);
        logEvent(m_missionIsDocking ? "Robot reached the dock" : "Mission completed");
        showToast(m_missionIsDocking ? "Robot is at the dock." : "Mission completed successfully.");
    } else {
        logEvent(m_mission.stateText());
        showToast(m_mission.stateText(), true);
    }
    const bool continueToDock = state == State::Completed && !m_missionIsDocking && m_dockAfterMission->isChecked();
    // Deferred: this slot runs inside MissionController::update().
    QTimer::singleShot(0, this, [this, continueToDock] {
        if (continueToDock)
            returnToDock();
        if (m_mission.isActive())
            return;
        m_atDock = m_missionIsDocking && m_mission.state() == State::Completed;
        m_missionIsDocking = false;
        m_diagFile.close();
        if (m_autoRecording)
            stopRecording();
        updateRoute();
    });
}

void MainWindow::openDiagnostics()
{
    m_diagFile.close();
    m_diagFile.setFileName(appDir("logs") + "/mission_" + QDateTime::currentDateTime().toString("yyyyMMdd_HHmmss") + ".csv");
    if (!m_diagFile.open(QIODevice::WriteOnly | QIODevice::Text))
        return;
    m_diag.setDevice(&m_diagFile);
    m_diag << "t_ms,state,target,x_mm,y_mm,theta_deg,odom_x,odom_y,scan_age_ms,dist_mm,heading_err_deg,"
              "turning,cmd_v_mm_s,cmd_w_rad_s,front_mm,map_fit,amcl_rejected\n";
    m_missionClock.start();
}

void MainWindow::writeDiagnostics(double frontClearance)
{
    if (!m_diagFile.isOpen())
        return;
    const auto &d = m_mission.diagnostics();
    m_diag << m_missionClock.elapsed() << ',' << int(m_mission.state()) << ',' << m_mission.targetIndex() << ','
           << QString::number(m_pose.x, 'f', 1) << ',' << QString::number(m_pose.y, 'f', 1) << ','
           << QString::number(m_pose.theta * 180 / kPi, 'f', 1) << ','
           << QString::number(m_sample.odom.x, 'f', 1) << ',' << QString::number(m_sample.odom.y, 'f', 1) << ','
           << (m_hasAmcl ? m_lastScan.elapsed() : -1) << ',' << QString::number(d.distanceMm, 'f', 0) << ','
           << QString::number(d.headingError * 180 / kPi, 'f', 1) << ',' << int(d.turningInPlace) << ','
           << QString::number(m_command.forward, 'f', 0) << ',' << QString::number(m_command.rotation, 'f', 3) << ','
           << (std::isinf(frontClearance) ? -1 : qRound(frontClearance)) << ','
           << QString::number(m_mapFit, 'f', 2) << ',' << m_amclRejected << '\n';
    m_diag.flush(); // keep the log readable while the mission runs
}

// ============================================================ safety, manual drive, recording

void MainWindow::engageSafetyStop(const QString &reason)
{
    m_robot.setVelocity(0.0, 0.0);
    m_command = {};
    setManual(0.0, 0.0);
    if (m_mission.isActive())
        m_mission.pause();
    if (m_safetyStop)
        return;
    m_safetyStop = true;
    m_safetyReason = reason;
    m_stopButton->setText("RELEASE\nSTOP");
    Theme::setProperty(m_stopButton, "latched", true);
    logEvent("SAFETY STOP: " + reason);
}

void MainWindow::releaseSafetyStop()
{
    if (m_hasSample && m_sample.bumper) {
        showToast("The bumper is still pressed - free the robot first.", true);
        return;
    }
    m_safetyStop = false;
    m_stopButton->setText("STOP");
    Theme::setProperty(m_stopButton, "latched", false);
    logEvent("Safety stop released");
    showToast(m_mission.state() == MissionController::State::Paused
                  ? "Safety stop released. Press ▶ Resume to continue the mission."
                  : "Safety stop released.");
}

void MainWindow::setManual(double forward, double rotation)
{
    if (forward != 0.0 || rotation != 0.0) {
        // Manual drive does not need localization, only a live robot.
        QString reason;
        if (m_mission.isActive())
            reason = "a mission is running (abort it first)";
        else if (!dataFresh())
            reason = "not connected to the robot";
        else if (m_safetyStop)
            reason = "release the safety stop first";
        if (!reason.isEmpty()) {
            showToast("Cannot drive: " + reason + ".", true);
            return;
        }
    }
    m_manualForward = forward;
    m_manualRotation = rotation;
}

void MainWindow::keyPressEvent(QKeyEvent *event)
{
    if (event->isAutoRepeat())
        return;
    switch (event->key()) {
    case Qt::Key_Up: case Qt::Key_W: setManual(kManualSpeed, 0.0); break;
    case Qt::Key_Down: case Qt::Key_S: setManual(-kManualReverse, 0.0); break;
    case Qt::Key_Left: case Qt::Key_A: setManual(0.0, kManualRotation); break;
    case Qt::Key_Right: case Qt::Key_D: setManual(0.0, -kManualRotation); break;
    default: QMainWindow::keyPressEvent(event);
    }
}

void MainWindow::keyReleaseEvent(QKeyEvent *event)
{
    if (event->isAutoRepeat())
        return;
    switch (event->key()) {
    case Qt::Key_Up: case Qt::Key_W: case Qt::Key_Down: case Qt::Key_S:
    case Qt::Key_Left: case Qt::Key_A: case Qt::Key_Right: case Qt::Key_D:
        setManual(0.0, 0.0);
        break;
    default: QMainWindow::keyReleaseEvent(event);
    }
}

void MainWindow::toggleRecording()
{
    if (m_recorder.isRecording())
        stopRecording();
    else
        startRecording(false);
}

void MainWindow::startRecording(bool automatic)
{
    const QString dir = appDir("recordings") + '/' + QDateTime::currentDateTime().toString("yyyy-MM-dd_HH-mm-ss");
    QString error;
    if (!m_recorder.start(dir, m_map.path(), m_points, &error)) {
        showToast("Recording failed: " + error, true);
        return;
    }
    m_autoRecording = automatic;
    Theme::setProperty(m_recordButton, "recording", true);
    m_recorder.addEvent(automatic ? "Recording started with the mission" : "Recording started");
}

void MainWindow::stopRecording()
{
    if (!m_recorder.isRecording())
        return;
    m_recorder.addEvent("Recording stopped");
    m_recorder.stop();
    m_autoRecording = false;
    Theme::setProperty(m_recordButton, "recording", false);
    m_recordButton->setText("●  RECORD");
    showToast("Recording saved: " + QFileInfo(m_recorder.directory()).fileName());
}

void MainWindow::logEvent(const QString &text)
{
    m_recorder.addEvent(text);
}

// ============================================================ periodic

void MainWindow::controlTick()
{
    const double dt = std::min(0.2, m_controlClock.restart() / 1000.0);

    // Fused pose: AMCL estimate moved by the odometry measured since that estimate.
    m_hasPose = m_connected && m_hasAmcl && m_hasSample;
    if (m_hasPose) {
        m_pose = composePose(m_amcl, relativePose(m_odomAtAmcl, m_sample.odom));
        m_recorder.addPose(m_pose);
        if (m_localized && (m_trail.isEmpty() || distance(m_trail.last(), m_pose.point()) > 50.0)) {
            m_trail << m_pose.point();
            if (m_trail.size() > 600)
                m_trail.removeFirst();
        }
    }

    // Without a recent scan nothing is known about obstacles: report zero clearance.
    m_scanFresh = m_connected && m_lastScan.isValid() && m_lastScan.elapsed() < kScanTimeoutMs;
    const double front = m_scanFresh ? frontClearance(m_scan, kCorridorHalfWidthMm) : 0.0;
    const double rear = m_scanFresh ? rearClearance(m_scan, kCorridorHalfWidthMm) : 0.0;
    m_manualBlocked = false;

    MissionController::Command cmd;
    QString reason;
    if (m_mission.isActive() && m_mission.state() != MissionController::State::Paused && !canMove(&reason)) {
        // Lost connection, safety stop or lost localization: never keep driving.
        m_mission.pause();
        logEvent("Mission paused: " + reason);
        showToast("Mission paused: " + reason + ".", true);
    }
    if (!m_connected || !dataFresh() || m_safetyStop) {
        cmd = {};
    } else if (m_mission.isActive()) {
        cmd = m_mission.update(m_pose, dt, front);
    } else {
        cmd.forward = m_manualForward;
        cmd.rotation = m_manualRotation;
        // Collision protection for manual drive.
        const double free = cmd.forward > 0 ? front : rear;
        m_manualBlocked = cmd.forward != 0.0 && free < kManualStopMm;
        if (m_manualBlocked)
            cmd.forward = 0.0;
        else if (cmd.forward != 0.0 && free < 800.0)
            cmd.forward = std::copysign(std::min(std::abs(cmd.forward), std::max(60.0, free - kManualStopMm + 60.0)), cmd.forward);
    }
    m_command = cmd;
    m_robot.setVelocity(cmd.forward, cmd.rotation);
    if (m_mission.isActive())
        writeDiagnostics(front);

    updateRoute();
    refreshUi();
}

void MainWindow::refreshUi()
{
    using State = MissionController::State;
    const bool active = m_mission.isActive();

    // ---- alarms, most severe first
    QStringList danger, warn, info;
    if (m_safetyStop)
        danger << "SAFETY STOP (" + m_safetyReason + ") – press RELEASE STOP when safe";
    if (m_connected && m_hasSample && !dataFresh())
        danger << QString("Connection lost – no robot data for %1 s").arg(m_lastSample.elapsed() / 1000);
    if (m_connected && !m_hasSample && m_connectClock.elapsed() > 3000)
        danger << "No data from the robot – check the IP address and that the robot is on";
    const bool lidarMissing = dataFresh() && !m_scanFresh;
    if (lidarMissing)
        danger << "No LiDAR data – the robot does not drive towards anything until the scan stream returns";
    else if (m_mission.state() == State::Obstacle)
        danger << "Obstacle on the route – robot stopped, it continues when the way is free";
    if (m_hasSample && m_sample.batteryKnown && m_sample.batteryPercent <= kCriticalBattery)
        danger << QString("Battery critical (%1 %)").arg(m_sample.batteryPercent);
    else if (m_hasSample && m_sample.batteryKnown && m_sample.batteryPercent <= kLowBattery)
        warn << QString("Battery low (%1 %)").arg(m_sample.batteryPercent);
    if (!m_route.ok())
        danger << QString("Route blocked at point %1 – move or remove it").arg(m_route.blockedLegs.first() + 1);
    if (m_connected && m_hasPose && !m_localized && m_connectClock.elapsed() > 4000)
        warn << QString("Robot out of mission map – LiDAR does not match the map (%1 % match). "
                        "Map changed or robot lost: use ⌖ Set pose")
                    .arg(qRound(m_mapFit * 100));
    if (active && m_mission.state() == State::Running && m_mission.targetIndex() > 0) {
        const int t = m_mission.targetIndex();
        const double off = distanceToSegment(m_pose.point(), m_mission.points()[t - 1].pos, m_mission.points()[t].pos);
        if (off > kOffRouteMm)
            warn << QString("Robot is %1 m off the planned route").arg(off / 1000.0, 0, 'f', 1);
    }
    if (m_manualBlocked && !lidarMissing)
        warn << "Obstacle too close – manual drive in that direction blocked";
    if (!m_obstacles.isEmpty() && !active)
        info << "Unmapped obstacle near the robot (blinking triangle)";
    if (m_mission.state() == State::Paused)
        info << "Mission paused – press ▶ Resume to continue";

    const QStringList all = danger + warn + info;
    if (all.isEmpty()) {
        m_banner->hide();
    } else {
        m_banner->setText((danger.isEmpty() ? (warn.isEmpty() ? "ℹ  " : "⚠  ") : "⛔  ") + all.join("\n"));
        Theme::setProperty(m_banner, "level", !danger.isEmpty() ? "danger" : !warn.isEmpty() ? "warn" : "info");
        m_banner->show();
    }

    // ---- connection / localization
    m_ipEdit->setEnabled(!m_connected);
    m_changeMapButton->setEnabled(!m_connected);
    m_connectButton->setText(m_connected ? "Disconnect" : "Connect");
    Theme::setProperty(m_connectButton, "role", m_connected ? "" : "primary");
    if (!m_connected) {
        m_connectionLabel->setText("○ Disconnected");
        Theme::setProperty(m_connectionLabel, "state", "off");
    } else if (dataFresh()) {
        m_connectionLabel->setText("● Connected");
        Theme::setProperty(m_connectionLabel, "state", "ok");
    } else {
        m_connectionLabel->setText(m_hasSample ? "✖ Connection lost" : "◌ Connecting…");
        Theme::setProperty(m_connectionLabel, "state", m_hasSample ? "err" : "warn");
    }
    if (!m_connected) {
        m_localizationLabel->clear();
        m_poseLabel->clear();
    } else {
        m_localizationLabel->setText(m_localized ? QString("✔ Localized (%1 % match)").arg(qRound(m_mapFit * 100))
                                                 : QString("⚠ Localizing… (%1 % match)").arg(qRound(m_mapFit * 100)));
        Theme::setProperty(m_localizationLabel, "state", m_localized ? "ok" : "warn");
        m_poseLabel->setText(m_hasPose ? QString("x %1 m  y %2 m  θ %3°")
                                             .arg(m_pose.x / 1000, 0, 'f', 2)
                                             .arg(m_pose.y / 1000, 0, 'f', 2)
                                             .arg(qRound(m_pose.theta * 180 / kPi))
                                       : QString());
    }
    m_battery->setLevel(m_sample.batteryPercent, m_connected && m_hasSample && m_sample.batteryKnown, m_sample.charging);

    // ---- mission card
    const double remaining = m_mission.remainingMm(m_pose);
    QString status = active || m_mission.state() == State::Completed || m_mission.state() == State::Aborted
        ? m_mission.stateText()
        : QString("%1 points planned (%2 operation)")
              .arg(m_points.size())
              .arg(std::count_if(m_points.begin(), m_points.end(), [](const Waypoint &w) { return w.operation; }));
    if (m_missionIsDocking && active)
        status = "Returning to dock – " + status;
    else if (!active && m_atDock && m_mission.state() == State::Completed)
        status = "Robot is at the dock";
    if (active)
        status += QString("\nRemaining %1 m  •  %2 mm/s").arg(remaining / 1000.0, 0, 'f', 1).arg(qRound(m_command.forward));
    m_missionLabel->setText(status);
    const int total = std::max(1, int(m_mission.pointCount()));
    m_progress->setValue(m_mission.state() == State::Completed ? 100 : active ? 100 * m_mission.targetIndex() / total : 0);
    m_progress->setFormat(active ? QString("point %1 / %2").arg(m_mission.targetIndex() + 1).arg(total) : "%p %");
    m_startButton->setText(m_mission.state() == State::Paused ? "▶ Resume" : "▶ Start");
    m_startButton->setEnabled(!active || m_mission.state() == State::Paused);
    m_pauseButton->setEnabled(active && m_mission.state() != State::Paused);
    m_abortButton->setEnabled(active);
    m_dockButton->setEnabled(!active);
    for (QPushButton *b : {m_saveButton, m_loadButton, m_clearButton})
        b->setEnabled(!active);
    for (QAbstractButton *b : m_tools->buttons())
        b->setEnabled(!active || m_tools->id(b) == int(MapView::Tool::SetPose));
    for (QPushButton *b : m_padButtons)
        b->setEnabled(m_connected && !active && !m_safetyStop);
    m_recordingsButton->setEnabled(!active);
    if (m_recorder.isRecording()) {
        const qint64 s = m_recorder.elapsedMs() / 1000;
        m_recordButton->setText(QString("■  STOP REC  %1:%2").arg(s / 60, 2, 10, QChar('0')).arg(s % 60, 2, 10, QChar('0')));
    }

    // ---- map scene
    MapView::Scene scene;
    scene.points = active ? m_mission.points() : m_points;
    scene.activeIndex = active ? m_mission.targetIndex() : -1;
    scene.hasRobot = m_hasPose;
    scene.robot = m_pose;
    scene.trail = m_trail;
    if (m_hasPose)
        for (const ScanPoint &p : m_scan)
            scene.lidar << scanPointToWorld(m_pose, p);
    scene.collisions = m_route.collisions;
    scene.blockedLegs = m_route.blockedLegs;
    scene.obstacles = m_obstacles;
    scene.hasDock = m_hasDock;
    scene.dock = m_dock;
    m_mapView->setScene(scene);
}

void MainWindow::showToast(const QString &text, bool danger)
{
    m_toast->setText(text);
    Theme::setProperty(m_toast, "level", danger ? "danger" : "");
    // Fixed width, height from the wrapped text, so long messages are never clipped.
    m_toast->setMinimumSize(0, 0);
    m_toast->setMaximumSize(QWIDGETSIZE_MAX, QWIDGETSIZE_MAX);
    const int width = std::min(m_toast->sizeHint().width(), std::max(300, m_mapView->width() - 180));
    m_toast->setFixedWidth(width);
    m_toast->setFixedHeight(m_toast->heightForWidth(width));
    m_toast->show();
    m_toast->raise();
    m_toastTimer.start(danger ? 5000 : 3000);
}

void MainWindow::closeEvent(QCloseEvent *event)
{
    if (m_mission.isActive()
        && QMessageBox::question(this, "Quit", "A mission is running. Stop the robot and quit?") != QMessageBox::Yes) {
        event->ignore();
        return;
    }
    m_mission.abort("application closed");
    m_robot.setVelocity(0.0, 0.0);
    event->accept();
}
