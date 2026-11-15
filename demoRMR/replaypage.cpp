#include "replaypage.h"

#include "mapview.h"
#include "sensorview.h"

#include <QComboBox>
#include <QDir>
#include <QFileDialog>
#include <QFileInfo>
#include <QHBoxLayout>
#include <QLabel>
#include <QListWidget>
#include <QPushButton>
#include <QSlider>
#include <QVBoxLayout>
#include <cmath>

namespace {
QString formatTime(qint64 ms)
{
    const qint64 s = ms / 1000;
    return QString("%1:%2").arg(s / 60, 2, 10, QChar('0')).arg(s % 60, 2, 10, QChar('0'));
}

QPushButton *makeButton(const QString &text, QWidget *parent)
{
    auto *b = new QPushButton(text, parent);
    b->setFocusPolicy(Qt::NoFocus);
    return b;
}
} // namespace

ReplayPage::ReplayPage(const QString &recordingsDir, const QString &mapsDir, QWidget *parent)
    : QWidget(parent), m_recordingsDir(recordingsDir), m_mapsDir(mapsDir)
{
    auto *back = makeButton("←  Back to map", this);
    m_title = new QLabel("Select a recording", this);
    m_title->setProperty("role", "title");

    m_list = new QListWidget(this);
    m_list->setMinimumWidth(190);
    m_list->setMaximumWidth(260);
    auto *folder = makeButton("\U0001F4C1  Open folder…", this);
    folder->setToolTip("Open a recording folder from another location");

    m_mapView = new MapView(this);
    m_camera = new SensorView(this);
    m_camera->setNoSignalText("No camera frame");
    m_camera->setMinimumWidth(240);
    m_camera->setMaximumSize(360, 270);
    m_info = new QLabel(this);
    m_info->setTextFormat(Qt::RichText);
    m_info->setAlignment(Qt::AlignTop | Qt::AlignLeft);
    m_info->setMinimumWidth(240);

    m_slider = new QSlider(Qt::Horizontal, this);
    m_slider->setFocusPolicy(Qt::NoFocus);
    m_timeLabel = new QLabel("00:00 / 00:00", this);
    auto *rewind = makeButton("↺  −5 s", this);
    m_playButton = makeButton("▶  Play", this);
    m_playButton->setProperty("role", "primary");
    m_playButton->setMinimumWidth(120);
    auto *forward = makeButton("+5 s  ↻", this);
    m_speed = new QComboBox(this);
    m_speed->setFocusPolicy(Qt::NoFocus);
    for (double s : {0.25, 0.5, 1.0, 2.0, 4.0})
        m_speed->addItem(QString("%1×").arg(s), s);
    m_speed->setCurrentIndex(2);

    auto *header = new QHBoxLayout;
    header->addWidget(back);
    header->addSpacing(12);
    header->addWidget(m_title, 1);

    auto *left = new QVBoxLayout;
    auto *listTitle = new QLabel("Recordings", this);
    listTitle->setProperty("role", "title");
    left->addWidget(listTitle);
    left->addWidget(m_list, 1);
    left->addWidget(folder);

    auto *right = new QVBoxLayout;
    right->addWidget(m_camera);
    right->addWidget(m_info, 1);

    auto *body = new QHBoxLayout;
    body->addLayout(left);
    body->addWidget(m_mapView, 1);
    body->addLayout(right);

    auto *timeline = new QHBoxLayout;
    timeline->addWidget(m_slider, 1);
    timeline->addWidget(m_timeLabel);

    // Playback controls centred under the map.
    auto *controls = new QHBoxLayout;
    controls->addStretch(1);
    controls->addWidget(rewind);
    controls->addWidget(m_playButton);
    controls->addWidget(forward);
    controls->addSpacing(16);
    controls->addWidget(new QLabel("Speed", this));
    controls->addWidget(m_speed);
    controls->addStretch(1);

    auto *layout = new QVBoxLayout(this);
    layout->addLayout(header);
    layout->addLayout(body, 1);
    layout->addLayout(timeline);
    layout->addLayout(controls);

    connect(back, &QPushButton::clicked, this, [this] {
        stopPlayback();
        emit backRequested();
    });
    connect(folder, &QPushButton::clicked, this, &ReplayPage::chooseFolder);
    connect(m_list, &QListWidget::currentRowChanged, this, [this](int row) {
        if (row >= 0)
            openRecording(m_list->item(row)->data(Qt::UserRole).toString());
    });
    connect(rewind, &QPushButton::clicked, this, [this] { seek(m_time - 5000); });
    connect(forward, &QPushButton::clicked, this, [this] { seek(m_time + 5000); });
    connect(m_playButton, &QPushButton::clicked, this, &ReplayPage::togglePlay);
    connect(m_slider, &QSlider::sliderMoved, this, [this](int v) { seek(v); });
    connect(m_slider, &QSlider::valueChanged, this, [this](int v) {
        if (v != int(m_time))
            seek(v);
    });

    m_timer.setInterval(40);
    connect(&m_timer, &QTimer::timeout, this, &ReplayPage::advance);
    render();
}

void ReplayPage::refreshList()
{
    m_list->blockSignals(true);
    m_list->clear();
    QDir dir(m_recordingsDir);
    const QFileInfoList entries = dir.entryInfoList(QDir::Dirs | QDir::NoDotAndDotDot, QDir::Name | QDir::Reversed);
    for (const QFileInfo &info : entries) {
        if (!QFileInfo::exists(info.absoluteFilePath() + "/data.csv"))
            continue;
        auto *item = new QListWidgetItem(info.fileName().replace('_', "  "), m_list);
        item->setData(Qt::UserRole, info.absoluteFilePath());
        if (info.absoluteFilePath() == m_recording.directory())
            m_list->setCurrentItem(item);
    }
    if (m_list->count() == 0)
        m_list->addItem("(no recordings yet)");
    m_list->blockSignals(false);
}

void ReplayPage::chooseFolder()
{
    const QString dir = QFileDialog::getExistingDirectory(this, "Open recording", m_recordingsDir);
    if (!dir.isEmpty())
        openRecording(dir);
}

void ReplayPage::openRecording(const QString &directory)
{
    if (directory.isEmpty())
        return;
    stopPlayback();
    QString error;
    if (!m_recording.load(directory, &error)) {
        m_title->setText("Cannot open recording: " + error);
        return;
    }
    // Map: original path first, then a map of the same name in the maps folder.
    QString mapPath = m_recording.mapPath();
    if (!QFileInfo::exists(mapPath))
        mapPath = m_mapsDir + '/' + m_recording.mapFile();
    if (!m_map.load(mapPath, &error))
        m_map = MapGrid();
    m_mapView->setMap(&m_map);
    m_title->setText(QString("%1   •   map: %2   •   %3")
                         .arg(QFileInfo(directory).fileName(),
                              m_map.isLoaded() ? m_recording.mapFile() : "not found",
                              formatTime(m_recording.durationMs())));
    m_slider->setRange(0, int(m_recording.durationMs()));
    seek(0);
}

void ReplayPage::togglePlay()
{
    if (!m_recording.isLoaded())
        return;
    if (m_timer.isActive()) {
        stopPlayback();
        return;
    }
    if (m_time >= m_recording.durationMs())
        seek(0);
    m_tick.start();
    m_timer.start();
    m_playButton->setText("⏸  Pause");
}

void ReplayPage::stopPlayback()
{
    m_timer.stop();
    m_playButton->setText("▶  Play");
}

void ReplayPage::seek(qint64 t)
{
    m_time = std::clamp<qint64>(t, 0, m_recording.durationMs());
    render();
}

void ReplayPage::advance()
{
    const double speed = m_speed->currentData().toDouble();
    const qint64 step = qint64(std::llround(m_tick.restart() * speed));
    seek(m_time + step);
    if (m_time >= m_recording.durationMs())
        stopPlayback();
}

void ReplayPage::render()
{
    m_slider->blockSignals(true);
    m_slider->setValue(int(m_time));
    m_slider->blockSignals(false);
    m_timeLabel->setText(formatTime(m_time) + " / " + formatTime(m_recording.durationMs()));

    MapView::Scene scene;
    scene.points = m_recording.waypoints();
    scene.routeFromRobot = false;
    scene.hasRobot = m_recording.poseAt(m_time, &scene.robot);
    scene.hasGhost = m_recording.amclAt(m_time, &scene.ghost);
    scene.trail = m_recording.trailUntil(m_time);
    scene.balls = m_recording.ballsUntil(m_time);
    const Scan scan = m_recording.scanAt(m_time);
    if (scene.hasRobot)
        for (const ScanPoint &p : scan)
            scene.lidar.append(scanPointToWorld(scene.robot, p));
    m_mapView->setScene(scene);

    const QString frame = m_recording.framePathAt(m_time);
    if (frame != m_framePath) {
        m_framePath = frame;
        m_camera->setFrame(frame.isEmpty() ? QImage() : QImage(frame));
    }

    // One quantity per row. On the real robot the true position is unknown: the map shows
    // the fused pose (AMCL + odometry, used for control) and the raw AMCL estimate (dashed).
    auto row = [](const QString &name, const QString &value) {
        return QString("<tr><td style='padding:3px 10px 3px 0'><b>%1</b></td><td style='padding:3px 0'>%2</td></tr>")
            .arg(name, value);
    };
    auto xyt = [](const Pose &p) {
        return QString("x %1 m<br>y %2 m<br>θ %3°").arg(p.x / 1000, 0, 'f', 2).arg(p.y / 1000, 0, 'f', 2)
            .arg(p.theta * 180 / kPi, 0, 'f', 0);
    };
    Pose odom;
    int battery = 0;
    QString html = "<table>";
    html += row("Time", formatTime(m_time));
    html += row("AMCL estimate", scene.hasGhost ? xyt(scene.ghost) : "–");
    html += row("Fused pose", scene.hasRobot ? xyt(scene.robot) : "–");
    if (m_recording.odomAt(m_time, &odom, &battery)) {
        html += row("Odometry", xyt(odom));
        html += row("Battery", battery < 0 ? QString("n/a") : QString("%1 %").arg(battery));
    }
    html += row("LiDAR points", QString::number(scan.size()));
    html += row("Ball", scene.balls.isEmpty() ? QString("not found yet")
                                              : QString("found at x %1 m, y %2 m")
                                                    .arg(scene.balls.last().x() / 1000, 0, 'f', 2)
                                                    .arg(scene.balls.last().y() / 1000, 0, 'f', 2));
    html += "</table>";
    m_info->setText(m_recording.isLoaded() ? html : "Choose a recording on the left.");
}
