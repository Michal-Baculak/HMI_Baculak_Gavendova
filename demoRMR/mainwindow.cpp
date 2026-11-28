#include "mainwindow.h"

#include "outcomeoverlay.h"
#include "replaypage.h"
#include "sensorview.h"
#include "theme.h"

#include <QButtonGroup>
#include <QCloseEvent>
#include <QCoreApplication>
#include <QDateTime>
#include <QDir>
#include <QFileDialog>
#include <QFileInfo>
#include <QFrame>
#include <QIcon>
#include <QPainter>
#include <QPixmap>
#include <QGridLayout>
#include <QHBoxLayout>
#include <QKeyEvent>
#include <QLabel>
#include <QLineEdit>
#include <QMessageBox>
#include <QProgressBar>
#include <QPushButton>
#include <QScreen>
#include <QSettings>
#include <QShortcut>
#include <QStackedWidget>
#include <QVBoxLayout>
#include <algorithm>
#include <cmath>
#include <limits>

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
constexpr double kBallRadiusMm = 110.0;       // searched ball (simulator / lab ball), used for the range estimate
constexpr double kBallMaxRangeMm = 4000.0;    // farther detections are too inaccurate to place on the map
constexpr int kBallConfirmations = 3;         // consecutive sightings before the ball counts as found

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

// Round icon of a route editor tool. Transit / Operation 1 / Operation 2 look like the points
// on the map: a ring, a full circle and a full rounded square in the primary colour.
QIcon toolIcon(MapView::Tool tool)
{
    const ThemeColors &c = Theme::instance().colors();
    QColor fill = c.primary;
    QString glyph = "+";
    bool ring = false;
    bool square = false;
    switch (tool) {
    case MapView::Tool::AddTransit: ring = true; break;
    case MapView::Tool::AddOperation: break;
    case MapView::Tool::AddWait: square = true; break;
    case MapView::Tool::Move: fill = c.muted; glyph = "✥"; break;
    case MapView::Tool::Remove: fill = c.danger; glyph = "−"; break;
    case MapView::Tool::SetPose: fill = c.text; glyph = "⌖"; break;
    case MapView::Tool::SetDock: fill = c.ok; glyph = "⌂"; break;
    default: return QIcon();
    }
    const qreal dpr = 2.0;
    QPixmap pixmap(QSize(20, 20) * dpr);
    pixmap.setDevicePixelRatio(dpr);
    pixmap.fill(Qt::transparent);
    QPainter p(&pixmap);
    p.setRenderHint(QPainter::Antialiasing);
    if (ring) {
        p.setPen(QPen(fill, 2.2));
        p.setBrush(Qt::white);
        p.drawEllipse(QRectF(1.6, 1.6, 16.8, 16.8));
    } else if (square) {
        p.setPen(Qt::NoPen);
        p.setBrush(fill);
        p.drawRoundedRect(QRectF(1, 1, 18, 18), 3.5, 3.5);
    } else {
        p.setPen(Qt::NoPen);
        p.setBrush(fill);
        p.drawEllipse(QRectF(0.5, 0.5, 19, 19));
    }
    QFont f;
    f.setBold(true);
    f.setPixelSize(13);
    p.setFont(f);
    p.setPen(ring ? fill : QColor(Qt::white));
    p.drawText(QRectF(0, 0, 20, 20), Qt::AlignCenter, glyph);
    return QIcon(pixmap);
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
#ifdef HMI_DEV_MODE
    setWindowTitle("Kobuki HMI – Supervisory control  [development mode]");
#else
    setWindowTitle("Kobuki HMI – Supervisory control");
#endif
    // Only the width is forced; the minimum height follows from the layout, so
    // widgets can never be squeezed on top of each other.
    setMinimumWidth(1000);
    resize(1280, 800);
    m_operationImage = QImage(":/assets/hi.jpg");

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
    connect(&m_robot, &robot::ballSighting, this, &MainWindow::onBallSighting);

    connect(&m_mission, &MissionController::stateChanged, this, &MainWindow::onMissionState);
    connect(&m_mission, &MissionController::waypointReached, this, [this](int index, bool operation) {
        logEvent(QString("Point %1 reached%2").arg(index + 1).arg(operation ? ", operation done" : ""));
    });
    connect(&m_mission, &MissionController::operationStarted, this, [this](int index) {
        m_robot.beep(880, 40);
        m_mapView->setPopup(m_operationImage);
        logEvent(QString("Operation task at point %1: full turn + beep").arg(index + 1));
    });
    connect(&m_mission, &MissionController::waitStarted, this, [this](int index) {
        m_robot.beep(520, 60);
        logEvent(QString("Wait point %1: robot waits for the operator").arg(index + 1));
        showToast(QString("Robot waits at point %1 – press ▶ Continue to drive on.").arg(index + 1));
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

    // Content block, centred both ways on the whole page.
    auto *content = new QVBoxLayout;
    content->addStretch(1);
    content->addWidget(hero);
    content->addWidget(hint);
    content->addSpacing(28);
    content->addWidget(browse, 0, Qt::AlignHCenter);
    if (!maps.isEmpty()) {
        content->addSpacing(20);
        content->addWidget(new QLabel("Bundled maps:", m_selectPage), 0, Qt::AlignHCenter);
        content->addLayout(quick);
    }
    content->addWidget(m_selectError);
    content->addStretch(1);

    // Colour mode switch in the bottom-left corner, as on the operator page. It shares the
    // grid cell with the content, so it does not push the centred block off centre.
    auto *theme = makeButton("PINK / BLUE", "Switch the colour design", m_selectPage);
    theme->setMinimumHeight(40);
    theme->setFixedWidth(180); // same width as the operator page's left column
    connect(theme, &QPushButton::clicked, this, [] { Theme::instance().setPink(!Theme::instance().isPink()); });

    auto *layout = new QGridLayout(m_selectPage);
    layout->setContentsMargins(10, 8, 10, 10); // same margins as the operator page
    layout->addLayout(content, 0, 0);
    layout->addWidget(theme, 0, 0, Qt::AlignLeft | Qt::AlignBottom);
    m_pages->addWidget(m_selectPage);
}

QWidget *MainWindow::buildConnectionBox()
{
    // Disconnected: a large red box with the IP field and Connect. Connected: a small
    // status line only (the connection lasts until the application closes).
    m_connectionBox = new QFrame(this);
    m_connectionBox->setProperty("role", "conn");
    auto *layout = new QHBoxLayout(m_connectionBox);
    layout->setContentsMargins(10, 4, 6, 4);
    m_connectionLabel = new QLabel(m_connectionBox);
    m_ipEdit = new QLineEdit(QSettings().value("robot/ip", "127.0.0.1").toString(), m_connectionBox);
    m_ipEdit->setToolTip("Robot IP address, editable only while disconnected");
    m_ipEdit->setPlaceholderText("IP address");
    m_ipEdit->setFixedWidth(140);
    m_connectButton = makeButton("Connect", "Connect to the robot / simulator", m_connectionBox);
    connect(m_connectButton, &QPushButton::clicked, this, &MainWindow::connectToRobot);
    layout->addWidget(m_connectionLabel);
    layout->addWidget(m_ipEdit);
    layout->addWidget(m_connectButton);
    return m_connectionBox;
}

QWidget *MainWindow::buildTopPanel()
{
    // One row: connection (left), mission control (middle), battery (right).
    auto *panel = new QFrame(this);
    panel->setProperty("role", "toppanel");
    auto *row = new QHBoxLayout(panel);
    row->setContentsMargins(8, 6, 8, 6);
    row->setSpacing(8);
    m_missionSeparator = new QFrame(panel);
    m_missionSeparator->setProperty("role", "vsep");

    m_startButton = makeButton("▶ Start mission", "Start the mission from the robot's position", panel);
    m_startButton->setProperty("role", "primary");
    m_pauseButton = makeButton("❚❚ Pause", "Pause / resume the mission", panel);
    m_abortButton = makeButton("■ Abort", "Abort the mission, the robot stops", panel);
    m_dockButton = makeButton("⌂ Return to dock", "Drive back to the docking station", panel);
    connect(m_startButton, &QPushButton::clicked, this, &MainWindow::startMission);
    connect(m_pauseButton, &QPushButton::clicked, this, &MainWindow::togglePause);
    connect(m_abortButton, &QPushButton::clicked, this, &MainWindow::abortMission);
    connect(m_dockButton, &QPushButton::clicked, this, &MainWindow::returnToDock);
    m_battery = new BatteryWidget(panel);
    m_battery->setAlignRight(true); // as far right in the top bar as possible

    row->addWidget(buildConnectionBox(), 0, Qt::AlignVCenter);
    row->addStretch(1);
    row->addWidget(m_startButton);
    row->addWidget(m_pauseButton);
    row->addWidget(m_abortButton);
    row->addWidget(m_missionSeparator);
    row->addWidget(m_dockButton);
    row->addStretch(1);
    row->addWidget(m_battery, 0, Qt::AlignVCenter);
    return panel;
}

QWidget *MainWindow::buildLeftColumn()
{
    // The only side column: camera, mission, route editor and the fixed buttons; the map
    // takes the rest of the width.
    auto *column = new QWidget(this);
    column->setFixedWidth(300); // wide enough for "Operation 1" / "Operation 2"
    auto *layout = new QVBoxLayout(column);
    layout->setContentsMargins(0, 0, 0, 0); // the bottom margin is set by alignLeftColumn()
    layout->setSpacing(8);
    m_leftLayout = layout;

    // View switch above the small view; its top is in line with the map.
    m_viewButton = makeButton("\U0001F4F7 Camera view", "Swap the large view between the map and the camera", column);
    m_viewButton->setMinimumWidth(150);
    connect(m_viewButton, &QPushButton::clicked, this, &MainWindow::swapViews);
    layout->addWidget(m_viewButton, 0, Qt::AlignLeft);

    // Small view: the camera, or the map after the views were swapped. 210 px normally;
    // it may shrink when the column would otherwise be taller than the map.
    m_sensorView = new SensorView(column);
    auto *slot = new QWidget(column);
    slot->setMinimumHeight(100);
    slot->setMaximumHeight(210);
    m_sideSlot = new QVBoxLayout(slot);
    m_sideSlot->setContentsMargins(0, 0, 0, 0);
    m_sideSlot->addWidget(m_sensorView);
    layout->addWidget(slot);

    auto *card = makeCard(column);
    auto *c = new QVBoxLayout(card);
    c->setContentsMargins(8, 8, 8, 8);
    c->addWidget(makeTitle("MISSION", card));
    m_missionLabel = new QLabel(card);
    m_missionLabel->setWordWrap(true);
    c->addWidget(m_missionLabel);
    m_progress = new QProgressBar(card);
    m_progress->setRange(0, 100);
    c->addWidget(m_progress);
    m_ballLabel = new QLabel(card);
    m_ballLabel->setProperty("role", "ball");
    m_ballLabel->setWordWrap(true);
    c->addWidget(m_ballLabel);
    m_missionCard = card;
    layout->addWidget(card);

    // Changing the map is possible only before connecting (the map is sent to AMCL then),
    // so the button is shown only while disconnected, when the mission block is hidden.
    m_changeMapButton = makeButton("Change map", "Select another map", column);
    m_changeMapButton->setMinimumHeight(40);
    connect(m_changeMapButton, &QPushButton::clicked, this, [this] {
        m_selectError->clear();
        m_pages->setCurrentWidget(m_selectPage);
    });
    layout->addWidget(m_changeMapButton);

    m_routeEditor = buildRouteEditor(column);
    layout->addWidget(m_routeEditor);

#ifdef HMI_DEV_MODE
    // Manual drive (development mode only): hold a button, or the arrow keys / WASD.
    auto *drive = makeCard(column);
    auto *d = new QGridLayout(drive);
    d->addWidget(makeTitle("MANUAL DRIVE", drive), 0, 0, 1, 3);
    struct PadDef { const char *text; int row; int col; double forward; double rotation; };
    const PadDef pads[] = {
        {"▲", 1, 1, kManualSpeed, 0.0},
        {"◀", 2, 0, 0.0, kManualRotation},
        {"▼", 2, 1, -kManualReverse, 0.0},
        {"▶", 2, 2, 0.0, -kManualRotation},
    };
    for (const PadDef &p : pads) {
        auto *b = makeButton(p.text, "Hold to drive; arrow keys / WASD work too", drive);
        b->setProperty("role", "pad");
        const double forward = p.forward, rotation = p.rotation;
        connect(b, &QPushButton::pressed, this, [this, forward, rotation] { setManual(forward, rotation); });
        connect(b, &QPushButton::released, this, [this] { setManual(0.0, 0.0); });
        d->addWidget(b, p.row, p.col);
        m_padButtons << b;
    }
    layout->addWidget(drive);
#endif
    layout->addStretch(1);

    // Bottom: PINK / BLUE and RECORDINGS side by side, STOP under them.
    m_stopButton = makeButton("STOP", "Safety stop: stops the robot immediately (Space / Esc)", column);
    m_stopButton->setProperty("role", "stop");
    connect(m_stopButton, &QPushButton::clicked, this, [this] {
        if (m_safetyStop)
            releaseSafetyStop();
        else
            engageSafetyStop("operator");
    });
    m_themeButton = makeButton("PINK / BLUE", "Switch the colour design", column);
    connect(m_themeButton, &QPushButton::clicked, this, [] { Theme::instance().setPink(!Theme::instance().isPink()); });
    m_recordingsButton = makeButton("RECORDINGS", "Open the recordings window for playback", column);
    connect(m_recordingsButton, &QPushButton::clicked, this, [this] {
        if (m_mission.isActive() || std::abs(m_command.forward) > 0 || std::abs(m_command.rotation) > 0) {
            showToast("Stop the robot / mission before opening recordings.", true);
            return;
        }
        m_replayPage->refreshList();
        m_pages->setCurrentWidget(m_replayPage);
    });
    auto *pair = new QHBoxLayout;
    pair->setSpacing(10);
    for (QPushButton *b : {m_themeButton, m_recordingsButton}) {
        b->setMinimumHeight(36);
        pair->addWidget(b);
    }
    layout->addLayout(pair);
    m_stopButton->setMinimumHeight(52);
    layout->addWidget(m_stopButton);
    return column;
}

QWidget *MainWindow::buildRouteEditor(QWidget *parent)
{
    // Map editing tools (points, robot pose and dock) and the route file buttons.
    auto *card = makeCard(parent);
    auto *grid = new QGridLayout(card);
    grid->setContentsMargins(10, 10, 10, 10);
    grid->setHorizontalSpacing(8);
    grid->setVerticalSpacing(6);
    auto section = [card](const QString &text) {
        auto *l = new QLabel(text, card);
        l->setProperty("role", "section");
        return l;
    };

    struct ToolDef { MapView::Tool tool; const char *text; const char *tip; };
    const ToolDef tools[] = {
        {MapView::Tool::AddTransit, "Transit", "Add a transit point: tap the map. Tapping on a route leg inserts the point there."},
        {MapView::Tool::AddOperation, "Operation 1", "Add an operation point: the robot turns a full circle there. Tap an existing point to turn it into this type."},
        {MapView::Tool::AddWait, "Operation 2", "Add a wait point: the robot stops there until you press Continue. Tap an existing point to turn it into this type."},
        {MapView::Tool::Move, "Move", "Move a point: drag it."},
        {MapView::Tool::Remove, "Remove", "Remove a point or the dock: tap it."},
        {MapView::Tool::SetPose, "Set pose", "Tell AMCL where the robot is: press at the robot, drag towards its heading."},
        {MapView::Tool::SetDock, "Set dock", "Place the docking station: press at the dock, drag towards the docking heading."},
    };
    m_tools = new QButtonGroup(this);
    m_tools->setExclusive(false);
    QList<QPushButton *> toolButtons;
    for (const ToolDef &t : tools) {
        auto *b = makeButton(t.text, t.tip, card);
        b->setCheckable(true);
        b->setProperty("role", "tool");
        b->setIconSize(QSize(20, 20));
        m_tools->addButton(b, int(t.tool));
        toolButtons << b;
    }
    // Exclusive group that also allows "no tool": clicking the active tool turns it off.
    connect(m_tools, &QButtonGroup::idClicked, this, [this](int id) {
        const bool on = m_tools->button(id)->isChecked();
        for (QAbstractButton *b : m_tools->buttons())
            if (b != m_tools->button(id))
                b->setChecked(false);
        m_mapView->setTool(on ? MapView::Tool(id) : MapView::Tool::None);
    });
    // The icons use the theme colours, so they are redrawn when the colour mode changes.
    auto updateIcons = [this] {
        for (QAbstractButton *b : m_tools->buttons())
            b->setIcon(toolIcon(MapView::Tool(m_tools->id(b))));
    };
    updateIcons();
    connect(&Theme::instance(), &Theme::changed, this, updateIcons);

    m_saveButton = makeButton("Save", "Save the route to a file", card);
    m_loadButton = makeButton("Load", "Load a route from a file", card);
    m_clearButton = makeButton("Clear", "Remove all points", card);
    connect(m_saveButton, &QPushButton::clicked, this, &MainWindow::saveMissionFile);
    connect(m_loadButton, &QPushButton::clicked, this, &MainWindow::loadMissionFile);
    connect(m_clearButton, &QPushButton::clicked, this, &MainWindow::clearMission);
    auto *files = new QHBoxLayout;
    files->setSpacing(8);
    for (QPushButton *b : {m_saveButton, m_loadButton, m_clearButton}) {
        b->setProperty("role", "small"); // slimmer than normal buttons, the column is tall
        files->addWidget(b);
    }

    // Four equal columns, every button spans two of them. Transit sits alone on its row,
    // above Operation 1 and aligned with its left edge.
    for (int col = 0; col < 4; ++col)
        grid->setColumnStretch(col, 1);
    grid->addWidget(makeTitle("ROUTE EDITOR", card), 0, 0, 1, 4);
    grid->addWidget(section("POINTS"), 1, 0, 1, 4);
    grid->addWidget(toolButtons[0], 2, 0, 1, 2); // Transit
    grid->addWidget(toolButtons[1], 3, 0, 1, 2); // Operation 1
    grid->addWidget(toolButtons[2], 3, 2, 1, 2); // Operation 2
    grid->addWidget(toolButtons[3], 4, 0, 1, 2); // Move
    grid->addWidget(toolButtons[4], 4, 2, 1, 2); // Remove
    grid->addWidget(section("ROBOT & DOCK"), 5, 0, 1, 4);
    grid->addWidget(toolButtons[5], 6, 0, 1, 2); // Set pose
    grid->addWidget(toolButtons[6], 6, 2, 1, 2); // Set dock
    grid->addWidget(section("ROUTE FILE"), 7, 0, 1, 4);
    grid->addLayout(files, 8, 0, 1, 4);
    return card;
}

void MainWindow::swapViews()
{
    // The map and the camera trade places; the overlays stay on the large view.
    m_cameraMain = !m_cameraMain;
    QWidget *large = m_cameraMain ? static_cast<QWidget *>(m_sensorView) : m_mapView;
    QWidget *small = m_cameraMain ? static_cast<QWidget *>(m_mapView) : m_sensorView;
    m_mainArea->removeWidget(small);
    m_sideSlot->removeWidget(large);
    m_mainArea->addWidget(large, 0, 0, 3, 3);
    m_sideSlot->addWidget(small);
    for (QWidget *overlay : {static_cast<QWidget *>(m_banner), static_cast<QWidget *>(m_toast),
                             static_cast<QWidget *>(m_outcome)})
        overlay->raise();
    m_viewButton->setText(m_cameraMain ? "\U0001F5FA Map view" : "\U0001F4F7 Camera view");
    alignLeftColumn();
}

int MainWindow::mapBottomGap() const
{
    // Free space under the map in the large view (the map keeps its aspect ratio and is
    // anchored to the top). The camera fills the whole large view, so there is none then.
    if (m_cameraMain)
        return 0;
    const QRectF r = m_mapView->mapRect();
    return r.isEmpty() ? 0 : std::max(0, m_mapView->height() - qRound(r.bottom()));
}

void MainWindow::alignLeftColumn()
{
    // The column gets the free space under the map as a bottom margin, so STOP ends where
    // the map ends.
    if (!m_leftLayout)
        return; // still being built
    // A margin counts towards the column's minimum height, so it is capped by the room the
    // column really has; otherwise it could make the window grow, which would make the gap
    // (and the margin) grow again.
    const int current = m_leftLayout->contentsMargins().bottom();
    const int content = m_leftLayout->minimumSize().height() - current;
    const int room = std::max(0, m_leftLayout->parentWidget()->height() - content);
    const QMargins margins(0, 0, 0, std::min(mapBottomGap(), room));
    if (m_leftLayout->contentsMargins() != margins)
        m_leftLayout->setContentsMargins(margins);
}

void MainWindow::fitWindowToMap()
{
    // A freshly loaded map is usually limited by the window width, which leaves free space
    // under it: the window gets shorter by that much (not when maximized / full screen).
    if (isMaximized() || isFullScreen() || m_pages->currentWidget() != m_operatorPage)
        return;
    const int gap = mapBottomGap();
    if (gap > 0)
        resize(width(), height() - gap);
    // The side column may need more height than the map has, so the window cannot get that
    // short: then it gets wider instead, and the map (limited by the width) grows down to
    // where the column ends. Checked after the layout has applied the new size.
    QTimer::singleShot(0, this, [this] {
        const int rest = mapBottomGap();
        const QRectF r = m_mapView->mapRect();
        if (rest <= 0 || r.isEmpty() || isMaximized() || isFullScreen())
            return;
        const int extra = qRound(rest * r.width() / r.height());
        const int maxWidth = screen() ? screen()->availableGeometry().width() : width() + extra;
        resize(std::min(width() + extra, maxWidth), height());
    });
}

void MainWindow::buildOperatorPage()
{
    m_operatorPage = new QWidget(this);

    m_mapView = new MapView(m_operatorPage);
    connect(m_mapView, &MapView::addRequested, this, &MainWindow::addPoint);
    connect(m_mapView, &MapView::removeRequested, this, &MainWindow::removePoint);
    connect(m_mapView, &MapView::typeChangeRequested, this, &MainWindow::setPointType);
    connect(m_mapView, &MapView::moveRequested, this, &MainWindow::movePoint);
    connect(m_mapView, &MapView::dockRemoveRequested, this, &MainWindow::removeDock);
    connect(m_mapView, &MapView::mapRectChanged, this, &MainWindow::alignLeftColumn);
    // Set pose / Set dock are one-shot tools.
    connect(m_mapView, &MapView::poseRequested, this, [this](const Pose &pose) {
        clearTool();
        setLocalization(pose);
    });
    connect(m_mapView, &MapView::dockRequested, this, [this](const Pose &pose) {
        clearTool();
        setDock(pose);
    });

    // Overlays drawn over the large view: alarm banner (top), feedback (bottom),
    // and the mission outcome animation (everything).
    m_banner = new QLabel(m_operatorPage);
    m_banner->setProperty("role", "banner");
    m_banner->setWordWrap(true);
    m_banner->hide();
    m_toast = new QLabel(m_operatorPage);
    m_toast->setProperty("role", "toast");
    m_toast->setWordWrap(true);
    m_toast->hide();
    m_outcome = new OutcomeOverlay(m_operatorPage);

    m_mainArea = new QGridLayout;
    m_mainArea->addWidget(m_mapView, 0, 0, 3, 3);
    m_mainArea->addWidget(m_banner, 0, 0, 1, 3, Qt::AlignTop);
    m_mainArea->addWidget(m_toast, 2, 1, Qt::AlignBottom | Qt::AlignHCenter);
    m_mainArea->addWidget(m_outcome, 0, 0, 3, 3);
    m_mainArea->setRowStretch(1, 1);
    m_mainArea->setColumnStretch(1, 1);
    m_mainArea->setContentsMargins(0, 0, 0, 0);

    auto *body = new QHBoxLayout;
    body->setSpacing(12);
    body->addWidget(buildLeftColumn());
    body->addLayout(m_mainArea, 1);

    auto *layout = new QVBoxLayout(m_operatorPage);
    layout->setContentsMargins(10, 8, 10, 10);
    layout->setSpacing(10);
    layout->addWidget(buildTopPanel());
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
        m_lastRoute.clear();
        m_hasDock = false;
        m_ballFound = false;
        m_trail.clear();
    }
    m_mapView->setMap(&m_map);
    QSettings().setValue("map/last", path);
    updateRoute();
    m_pages->setCurrentWidget(m_operatorPage);
    // After the layout has placed the map (next event loop pass), drop the free space under it.
    QTimer::singleShot(0, this, &MainWindow::fitWindowToMap);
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

// Point type as the route editor buttons name it.
static QString pointLabel(PointType type)
{
    switch (type) {
    case PointType::Turn: return "Operation 1";
    case PointType::Wait: return "Operation 2";
    case PointType::Transit: break;
    }
    return "Transit";
}

void MainWindow::addPoint(const QPointF &world, PointType type)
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
    m_points.insert(index, Waypoint{world, type});
    updateRoute();
    if (!m_route.ok())
        showToast(QString("The route to point %1 crosses a wall (red mark). Move or remove the point.")
                      .arg(m_route.blockedLegs.first() + 1), true);
    else
        showToast(QString("%1 point %2 added.").arg(pointLabel(type)).arg(index + 1));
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

void MainWindow::setPointType(int index, PointType type)
{
    if (m_mission.isActive()) {
        showToast("The route cannot be edited while a mission is running.", true);
        return;
    }
    if (index < 0 || index >= m_points.size() || m_points[index].type == type)
        return;
    const PointType old = m_points[index].type;
    m_points[index].type = type;
    updateRoute();
    showToast(QString("Point %1 changed from %2 to %3.").arg(index + 1).arg(pointLabel(old), pointLabel(type)));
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

void MainWindow::connectToRobot()
{
    if (m_connected)
        return;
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
    m_lastFrame = frame;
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
    logEvent(QString("Operator set pose x=%1 y=%2 m").arg(pose.x / 1000, 0, 'f', 2).arg(pose.y / 1000, 0, 'f', 2));
    showToast("Pose sent to AMCL.");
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

void MainWindow::removeDock()
{
    if (m_mission.isActive() && m_missionIsDocking) {
        showToast("The robot is driving to the dock - abort first.", true);
        return;
    }
    m_hasDock = false;
    m_atDock = false;
    logEvent("Dock removed");
    showToast("Dock removed. Use Set dock to place it again.");
}

// ============================================================ object (ball) search

void MainWindow::onBallSighting(const BallSighting &sighting)
{
    if (!m_connected)
        return;
    m_detectionBox = sighting.found ? sighting.box : QRectF();
    m_detectionAge.start();
    m_sensorView->setDetection(m_detectionBox);

    // The ball is searched for during a mission (not while returning to the dock),
    // and only a localized robot can place it on the map.
    const bool searching = m_mission.isActive() && !m_missionIsDocking && m_hasPose && m_localized;
    if (!sighting.found || !searching)
        return;

    // Range: depth from the LiDAR return in the ball's direction. If that return is much
    // farther than the ball's size in the image allows, the ball is below the scan plane
    // and the LiDAR sees the wall behind it: then the size-based estimate is used.
    const double sizeRange = kBallRadiusMm / std::tan(std::max(1e-3, sighting.angularRadiusRad));
    const double bearingDeg = sighting.bearingRad * 180.0 / kPi;
    const double halfWidthDeg = std::max(2.0, sighting.angularRadiusRad * 180.0 / kPi);
    double lidarRange = std::numeric_limits<double>::infinity();
    for (const ScanPoint &p : m_scan) {
        // RPLidar angles grow clockwise, the bearing counter-clockwise.
        const double diff = std::abs(normalizeAngle((-p.angleDeg - bearingDeg) * kPi / 180.0)) * 180.0 / kPi;
        if (diff <= halfWidthDeg && p.distMm > 100.0)
            lidarRange = std::min(lidarRange, p.distMm);
    }
    double range = sizeRange;
    if (std::isfinite(lidarRange) && lidarRange < 2.0 * sizeRange)
        range = lidarRange + kBallRadiusMm;
    if (range > kBallMaxRangeMm)
        return;
    const double heading = m_pose.theta + sighting.bearingRad;
    const QPointF position = m_pose.point() + QPointF(std::cos(heading), std::sin(heading)) * range;

    // A detection counts after a few consistent sightings in a row.
    if (!m_lastSighting.isValid() || m_lastSighting.elapsed() > 1000
        || (!m_ballCandidates.isEmpty() && distance(m_ballCandidates.last(), position) > 500.0))
        m_ballCandidates.clear();
    m_lastSighting.start();
    m_ballCandidates << position;
    if (m_ballCandidates.size() < kBallConfirmations)
        return;
    QPointF mean;
    for (const QPointF &c : m_ballCandidates)
        mean += c;
    mean /= m_ballCandidates.size();
    m_ballCandidates.clear();
    confirmBall(mean);
}

void MainWindow::confirmBall(const QPointF &position)
{
    if (m_ballFound) {
        // Already reported: later sightings of the same ball refine its position;
        // a sighting far away is something else and is ignored.
        if (distance(m_ball, position) < 500.0)
            m_ball = 0.7 * m_ball + 0.3 * position;
        return;
    }
    m_ballFound = true;
    m_ball = position;
    m_robot.beep(1320, 120);
    m_recorder.addBall(position);
    logEvent(QString("Ball found at x=%1 y=%2 m").arg(position.x() / 1000, 0, 'f', 2).arg(position.y() / 1000, 0, 'f', 2));

    // Photo of the moment of detection, with the ball marked.
    QString photoName;
    if (!m_lastFrame.isNull()) {
        QImage photo = m_lastFrame.convertToFormat(QImage::Format_RGB888);
        QPainter p(&photo);
        p.setRenderHint(QPainter::Antialiasing);
        const QRectF box(m_detectionBox.left() * photo.width(), m_detectionBox.top() * photo.height(),
                         m_detectionBox.width() * photo.width(), m_detectionBox.height() * photo.height());
        p.setPen(QPen(QColor(224, 16, 16), 3));
        p.drawEllipse(box.adjusted(-5, -5, 5, 5));
        p.fillRect(QRectF(0, 0, photo.width(), 28), QColor(0, 0, 0, 170));
        p.setPen(Qt::white);
        p.drawText(QRectF(8, 4, photo.width() - 16, 20), Qt::AlignLeft | Qt::AlignVCenter,
                   QString("Ball  x %1 m  y %2 m   %3").arg(position.x() / 1000, 0, 'f', 2)
                       .arg(position.y() / 1000, 0, 'f', 2)
                       .arg(QDateTime::currentDateTime().toString("yyyy-MM-dd HH:mm:ss")));
        p.end();
        photoName = "ball_" + QDateTime::currentDateTime().toString("yyyyMMdd_HHmmss") + ".jpg";
        if (!photo.save(appDir("photos") + '/' + photoName, "JPG", 90))
            photoName.clear();
    }
    showToast(photoName.isEmpty() ? QString("Ball found – shown on the map.")
                                  : QString("Ball found – shown on the map, photo saved: photos/%1").arg(photoName));
}

void MainWindow::showOutcome(bool success, const QString &reason)
{
    if (success)
        m_outcome->play(OutcomeOverlay::Kind::Success, "MISSION SUCCESSFUL",
                        QString("Ball found at x %1 m, y %2 m").arg(m_ball.x() / 1000, 0, 'f', 2).arg(m_ball.y() / 1000, 0, 'f', 2));
    else
        m_outcome->play(OutcomeOverlay::Kind::Failure, "MISSION FAILED", reason);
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
        *reason = "the robot is not localized – use Set pose";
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
    if (m_mission.state() == MissionController::State::Waiting) {
        continueFromWait();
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
    clearTool();
    setManual(0.0, 0.0);
    m_ballFound = false;
    m_ballCandidates.clear();
    m_missionIsDocking = false;
    m_atDock = false;
    if (!m_recorder.isRecording())
        startRecording();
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

void MainWindow::continueFromWait()
{
    if (m_mission.state() != MissionController::State::Waiting)
        return;
    QString reason;
    if (!canMove(&reason)) {
        showToast("Cannot continue: " + reason + ".", true);
        return;
    }
    logEvent(QString("Operator confirmed wait point %1").arg(m_mission.targetIndex() + 1));
    m_mission.continueFromWait();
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
        reason = "no dock position is known – use Set dock";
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
    // After a completed mission the points are cleared, so its route is used instead.
    const QVector<Waypoint> &route = m_points.isEmpty() ? m_lastRoute : m_points;
    QVector<Waypoint> chain;
    for (int i = route.size() - 1; i >= 0; --i)
        chain << Waypoint{route[i].pos};
    chain << Waypoint{m_dock.point()};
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
        startRecording();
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

    if (state != State::Operation)
        m_mapView->setPopup(QImage());
    if (!finished)
        return;

    if (state == State::Completed) {
        m_robot.beep(660, 60);
        logEvent(m_missionIsDocking ? "Robot reached the dock" : "Mission completed");
        showToast(m_missionIsDocking ? "Robot is at the dock." : "Mission completed.");
    } else {
        logEvent(m_mission.stateText());
        showToast(m_mission.stateText(), true);
    }
    // A mission is successful when the ball was found.
    if (!m_missionIsDocking) {
        logEvent(m_ballFound ? "Mission successful: ball found" : "Mission failed: ball not found");
        showOutcome(m_ballFound, state == State::Completed ? "All points visited, the ball was not found."
                                                           : m_mission.stateText() + ". The ball was not found.");
    }
    // Deferred: this slot runs inside MissionController::update().
    QTimer::singleShot(0, this, [this] {
        if (m_mission.isActive())
            return;
        // A completed mission clears its points; the route is kept for Return to dock.
        if (!m_missionIsDocking && m_mission.state() == State::Completed && !m_points.isEmpty()) {
            m_lastRoute = m_points;
            m_points.clear();
            logEvent("Route cleared after the completed mission");
        }
        m_atDock = m_missionIsDocking && m_mission.state() == State::Completed;
        m_missionIsDocking = false;
        m_diagFile.close();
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

// Arrow keys / WASD drive the robot only in development mode (see HMI_DEV_MODE in CMake).
void MainWindow::keyPressEvent(QKeyEvent *event)
{
#ifdef HMI_DEV_MODE
    if (event->isAutoRepeat())
        return;
    switch (event->key()) {
    case Qt::Key_Up: case Qt::Key_W: setManual(kManualSpeed, 0.0); return;
    case Qt::Key_Down: case Qt::Key_S: setManual(-kManualReverse, 0.0); return;
    case Qt::Key_Left: case Qt::Key_A: setManual(0.0, kManualRotation); return;
    case Qt::Key_Right: case Qt::Key_D: setManual(0.0, -kManualRotation); return;
    default: break;
    }
#endif
    QMainWindow::keyPressEvent(event);
}

void MainWindow::keyReleaseEvent(QKeyEvent *event)
{
#ifdef HMI_DEV_MODE
    if (event->isAutoRepeat())
        return;
    switch (event->key()) {
    case Qt::Key_Up: case Qt::Key_W: case Qt::Key_Down: case Qt::Key_S:
    case Qt::Key_Left: case Qt::Key_A: case Qt::Key_Right: case Qt::Key_D:
        setManual(0.0, 0.0);
        return;
    default: break;
    }
#endif
    QMainWindow::keyReleaseEvent(event);
}

// Every mission (and return to dock) is recorded automatically; the recording stops when it ends.
void MainWindow::startRecording()
{
    const QString dir = appDir("recordings") + '/' + QDateTime::currentDateTime().toString("yyyy-MM-dd_HH-mm-ss");
    QString error;
    if (!m_recorder.start(dir, m_map.path(), m_points, &error)) {
        showToast("Recording failed: " + error, true);
        return;
    }
    m_recorder.addEvent("Recording started with the mission");
}

void MainWindow::stopRecording()
{
    if (!m_recorder.isRecording())
        return;
    m_recorder.addEvent("Recording stopped");
    m_recorder.stop();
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
        danger << "SAFETY STOP: " + m_safetyReason + " – press RELEASE STOP when safe";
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
        warn << QString("Robot out of mission map – LiDAR matches the map only by %1 %. "
                        "Map changed or robot lost: use Set pose")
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
        info << "Unmapped obstacle near the robot";
    if (m_mission.state() == State::Paused)
        info << "Mission paused – press ▶ Resume to continue";
    if (m_mission.state() == State::Waiting)
        info << QString("Robot waits at point %1 – press ▶ Continue to drive on").arg(m_mission.targetIndex() + 1);

    const QStringList all = danger + warn + info;
    if (all.isEmpty()) {
        m_banner->hide();
    } else {
        m_banner->setText(all.join("\n")); // the colour shows the level, no symbol
        Theme::setProperty(m_banner, "level", !danger.isEmpty() ? "danger" : !warn.isEmpty() ? "warn" : "info");
        m_banner->show();
    }

    // ---- connection (no Disconnect button: the connection lasts until the application closes)
    m_ipEdit->setVisible(!m_connected);
    m_connectButton->setVisible(!m_connected);
    // Mission planning and control appear only after connecting; before that, only the
    // connection, the map (with Change map) and the camera are shown.
    m_changeMapButton->setVisible(!m_connected);
    for (QWidget *w : {static_cast<QWidget *>(m_missionCard), m_routeEditor, static_cast<QWidget *>(m_startButton),
                       static_cast<QWidget *>(m_pauseButton), static_cast<QWidget *>(m_abortButton),
                       static_cast<QWidget *>(m_missionSeparator), static_cast<QWidget *>(m_dockButton)})
        w->setVisible(m_connected);
    QString connState;
    if (!m_connected) {
        m_connectionLabel->setText("ROBOT NOT CONNECTED");
        connState = "offline"; // amber, same as a lost connection
    } else if (dataFresh()) {
        m_connectionLabel->setText("Connected  " + m_ipEdit->text());
        Theme::setProperty(m_connectionLabel, "state", "ok");
        connState = "ok";
    } else if (m_hasSample) {
        m_connectionLabel->setText("CONNECTION LOST");
        connState = "offline"; // same look as "ROBOT NOT CONNECTED"; the banner over the map still warns
    } else {
        m_connectionLabel->setText("Connecting to " + m_ipEdit->text() + "…");
        connState = "warn";
    }
    Theme::setProperty(m_connectionBox, "state", connState);
    m_battery->setLevel(m_sample.batteryPercent, m_connected && m_hasSample && m_sample.batteryKnown, m_sample.charging);

    // ---- mission card
    const double remaining = m_mission.remainingMm(m_pose);
    QString status = active || m_mission.state() == State::Completed || m_mission.state() == State::Aborted
        ? m_mission.stateText()
        : QString("%1 points planned").arg(m_points.size());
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
    m_startButton->setText(m_mission.state() == State::Paused    ? "▶ Resume"
                           : m_mission.state() == State::Waiting ? "▶ Continue"
                                                                 : "▶ Start mission");
    m_startButton->setEnabled(!active || m_mission.state() == State::Paused || m_mission.state() == State::Waiting);
    m_pauseButton->setEnabled(active && m_mission.state() != State::Paused);
    m_abortButton->setEnabled(active);
    m_dockButton->setEnabled(!active);
    // Object search indication: during the mission and after it ended.
    if (m_ballFound) {
        m_ballLabel->setText(QString("BALL FOUND\nx %1 m  y %2 m").arg(m_ball.x() / 1000, 0, 'f', 2).arg(m_ball.y() / 1000, 0, 'f', 2));
    } else {
        const bool searching = active && !m_missionIsDocking;
        m_ballLabel->setText(searching ? "Searching for the ball…" : "Ball: not found");
    }
    Theme::setProperty(m_ballLabel, "found", m_ballFound);
    if (m_detectionAge.isValid() && m_detectionAge.elapsed() > 800 && !m_detectionBox.isEmpty()) {
        m_detectionBox = QRectF(); // the camera stopped delivering detector results
        m_sensorView->setDetection(m_detectionBox);
    }
    for (QPushButton *b : {m_saveButton, m_loadButton, m_clearButton})
        b->setEnabled(!active);
    for (QAbstractButton *b : m_tools->buttons())
        b->setEnabled(!active || m_tools->id(b) == int(MapView::Tool::SetPose));
    for (QPushButton *b : m_padButtons)
        b->setEnabled(m_connected && !active && !m_safetyStop);
    m_recordingsButton->setEnabled(!active);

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
    if (m_ballFound)
        scene.balls << m_ball;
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
