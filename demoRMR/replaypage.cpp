#include "replaypage.h"

#include "mapview.h"
#include "sensorview.h"
#include "theme.h"

#include <QComboBox>
#include <QDir>
#include <QFileDialog>
#include <QFileInfo>
#include <QFrame>
#include <QGridLayout>
#include <QHBoxLayout>
#include <QIcon>
#include <QLabel>
#include <QListWidget>
#include <QPainter>
#include <QPixmap>
#include <QPushButton>
#include <QSlider>
#include <QStyledItemDelegate>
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

// Round badge with a check mark (successful mission) or a cross (failed mission).
QIcon outcomeIcon(Recording::Outcome outcome)
{
    if (outcome == Recording::Outcome::None)
        return QIcon();
    const ThemeColors &c = Theme::instance().colors();
    const qreal dpr = 2.0;
    QPixmap pixmap(QSize(20, 20) * dpr);
    pixmap.setDevicePixelRatio(dpr);
    pixmap.fill(Qt::transparent);
    QPainter p(&pixmap);
    p.setRenderHint(QPainter::Antialiasing);
    p.setPen(QPen(Qt::white, 1.5));
    p.setBrush(outcome == Recording::Outcome::Success ? c.ok : c.danger);
    p.drawEllipse(QRectF(1, 1, 18, 18));
    p.setPen(QPen(Qt::white, 2.4, Qt::SolidLine, Qt::RoundCap, Qt::RoundJoin));
    if (outcome == Recording::Outcome::Success) {
        p.drawPolyline(QPolygonF{QPointF(5.5, 10.5), QPointF(8.8, 13.6), QPointF(14.5, 6.8)});
    } else {
        p.drawLine(QPointF(6.5, 6.5), QPointF(13.5, 13.5));
        p.drawLine(QPointF(13.5, 6.5), QPointF(6.5, 13.5));
    }
    return QIcon(pixmap);
}

QString outcomeText(Recording::Outcome outcome)
{
    switch (outcome) {
    case Recording::Outcome::Success: return "Mission successful: the ball was found";
    case Recording::Outcome::Failure: return "Mission failed: the ball was not found";
    default: return "No mission in this recording";
    }
}

// Shows the outcome badge after the recording name instead of before it.
class BadgeAfterNameDelegate : public QStyledItemDelegate
{
public:
    using QStyledItemDelegate::QStyledItemDelegate;

protected:
    void initStyleOption(QStyleOptionViewItem *option, const QModelIndex &index) const override
    {
        QStyledItemDelegate::initStyleOption(option, index);
        option->decorationPosition = QStyleOptionViewItem::Right;
    }
};
} // namespace

ReplayPage::ReplayPage(const QString &recordingsDir, const QString &mapsDir, QWidget *parent)
    : QWidget(parent), m_recordingsDir(recordingsDir), m_mapsDir(mapsDir)
{
    auto *back = makeButton("←  Back", this);
    m_title = new QLabel("Select a recording", this);

    m_list = new QListWidget(this);
    m_list->setIconSize(QSize(20, 20));
    m_list->setItemDelegate(new BadgeAfterNameDelegate(m_list));
    auto *folder = makeButton("\U0001F4C1  Open folder…", this);
    folder->setToolTip("Open a recording folder from another location");

    m_mapView = new MapView(this);
    m_camera = new SensorView(this);
    m_camera->setNoSignalText("No camera frame");
    m_viewButton = makeButton("\U0001F4F7 Camera view", this);
    m_viewButton->setToolTip("Swap the large view between the map and the camera");
    m_viewButton->setMinimumWidth(150);

    // Playback state: time, battery (symbol) and the ball.
    m_info = new QWidget(this);
    m_info->setProperty("role", "plain"); // no own background inside its card
    auto *infoGrid = new QGridLayout(m_info);
    infoGrid->setContentsMargins(0, 4, 0, 0);
    infoGrid->setHorizontalSpacing(14);
    infoGrid->setVerticalSpacing(8);
    auto addRow = [this, infoGrid](const QString &name, QWidget *value) {
        auto *label = new QLabel("<b>" + name + "</b>", m_info);
        const int row = infoGrid->rowCount();
        infoGrid->addWidget(label, row, 0, Qt::AlignLeft | Qt::AlignVCenter);
        infoGrid->addWidget(value, row, 1, Qt::AlignLeft | Qt::AlignVCenter);
    };
    m_timeValue = new QLabel(m_info);
    m_battery = new BatteryWidget(m_info);
    m_battery->setFixedSize(84, 28); // 70 % of the operator-page symbol
    m_ballValue = new QLabel(m_info);
    m_ballValue->setWordWrap(true);
    addRow("Time", m_timeValue);
    addRow("Battery", m_battery);
    addRow("Ball", m_ballValue);
    infoGrid->setColumnStretch(1, 1);
    infoGrid->setRowStretch(infoGrid->rowCount(), 1);
    m_infoHint = new QLabel("Choose a recording on the left.", this);
    m_infoHint->setAlignment(Qt::AlignTop | Qt::AlignLeft);

    m_slider = new QSlider(Qt::Horizontal, this);
    m_slider->setFocusPolicy(Qt::NoFocus);
    m_timeLabel = new QLabel("00:00 / 00:00", this);
    auto *rewind = makeButton("◀◀  5 s", this);
    m_playButton = makeButton("▶  Play", this);
    m_playButton->setProperty("role", "primary");
    m_playButton->setMinimumWidth(120);
    auto *forward = makeButton("5 s  ▶▶", this);
    m_speed = new QComboBox(this);
    m_speed->setFocusPolicy(Qt::NoFocus);
    for (double s : {0.25, 0.5, 1.0, 2.0, 4.0})
        m_speed->addItem(QString("%1×").arg(s), s);
    m_speed->setCurrentIndex(2);

    // Top panel framed like the one on the operator page: back button and recording name.
    auto *headerPanel = new QFrame(this);
    headerPanel->setProperty("role", "toppanel");
    auto *header = new QHBoxLayout(headerPanel);
    header->setContentsMargins(8, 6, 8, 6);
    header->addWidget(back);
    header->addSpacing(12);
    header->addWidget(m_title, 1);
    m_title->setProperty("role", "headline");

    // One column on the left (as on the operator page): view switch, camera, the list of
    // recordings (it takes the free height) and the playback state. The map takes the rest.
    auto *column = new QWidget(this);
    column->setFixedWidth(300);
    m_column = new QVBoxLayout(column);
    m_column->setContentsMargins(0, 0, 0, 0); // the bottom margin is set by alignColumn()
    m_column->setSpacing(10);
    m_column->addWidget(m_viewButton, 0, Qt::AlignLeft);

    // Small view slot: the camera, or the map after a swap.
    auto *smallView = new QWidget(column);
    smallView->setMinimumHeight(120);
    smallView->setMaximumHeight(210);
    m_smallSlot = new QVBoxLayout(smallView);
    m_smallSlot->setContentsMargins(0, 0, 0, 0);
    m_smallSlot->addWidget(m_camera);
    m_column->addWidget(smallView);

    auto makeCard = [column] {
        auto *card = new QFrame(column);
        card->setProperty("role", "card");
        return card;
    };
    auto *listCard = makeCard();
    auto *listLayout = new QVBoxLayout(listCard);
    listLayout->setContentsMargins(10, 10, 10, 10);
    auto *listTitle = new QLabel("RECORDINGS", listCard);
    listTitle->setProperty("role", "title");
    listLayout->addWidget(listTitle);
    listLayout->addWidget(m_list, 1);
    listLayout->addWidget(folder);
    m_column->addWidget(listCard, 1);

    auto *infoCard = makeCard();
    auto *infoLayout = new QVBoxLayout(infoCard);
    infoLayout->setContentsMargins(10, 8, 10, 10);
    infoLayout->addWidget(m_info);
    infoLayout->addWidget(m_infoHint);
    m_column->addWidget(infoCard);

    m_largeSlot = new QVBoxLayout;
    m_largeSlot->setContentsMargins(0, 0, 0, 0);
    m_largeSlot->addWidget(m_mapView);

    auto *body = new QHBoxLayout;
    body->setSpacing(12);
    body->addWidget(column);
    body->addLayout(m_largeSlot, 1);
    connect(m_mapView, &MapView::mapRectChanged, this, &ReplayPage::alignColumn);

    auto *timeline = new QHBoxLayout;
    timeline->addWidget(m_slider, 1);
    timeline->addWidget(m_timeLabel);

    // Playback controls: Play / Pause exactly in the middle, the speed selector to the right.
    // Both sides of the grid get the same stretch, so the middle column stays centred.
    auto *speedBox = new QHBoxLayout;
    speedBox->addSpacing(16);
    speedBox->addWidget(new QLabel("Speed", this));
    speedBox->addWidget(m_speed);
    speedBox->addStretch(1);
    auto *buttons = new QHBoxLayout;
    buttons->addWidget(rewind);
    buttons->addWidget(m_playButton);
    buttons->addWidget(forward);
    auto *controls = new QGridLayout;
    controls->addLayout(buttons, 0, 1);
    controls->addLayout(speedBox, 0, 2);
    controls->setColumnStretch(0, 1);
    controls->setColumnStretch(2, 1);

    auto *layout = new QVBoxLayout(this);
    layout->addWidget(headerPanel);
    layout->addLayout(body, 1);
    layout->addLayout(timeline);
    layout->addLayout(controls);

    connect(back, &QPushButton::clicked, this, [this] {
        stopPlayback();
        emit backRequested();
    });
    connect(folder, &QPushButton::clicked, this, &ReplayPage::chooseFolder);
    connect(m_viewButton, &QPushButton::clicked, this, &ReplayPage::swapViews);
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
        const Recording::Outcome outcome = Recording::outcomeOf(info.absoluteFilePath());
        item->setIcon(outcomeIcon(outcome));
        item->setToolTip(outcomeText(outcome));
    }
    m_list->blockSignals(false);
    if (m_list->count() == 0) {
        m_list->addItem("(no recordings yet)");
        return;
    }
    // The window always opens with the latest recording (first in the list) loaded.
    m_list->setCurrentRow(0);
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

void ReplayPage::swapViews()
{
    // Same switch as on the operator page: the map and the camera trade places.
    m_cameraMain = !m_cameraMain;
    QWidget *toLarge = m_cameraMain ? static_cast<QWidget *>(m_camera) : m_mapView;
    QWidget *toSmall = m_cameraMain ? static_cast<QWidget *>(m_mapView) : m_camera;
    m_largeSlot->removeWidget(toSmall);
    m_smallSlot->removeWidget(toLarge);
    m_largeSlot->addWidget(toLarge);
    m_smallSlot->addWidget(toSmall);
    m_viewButton->setText(m_cameraMain ? "\U0001F5FA Map view" : "\U0001F4F7 Camera view");
    alignColumn();
}

void ReplayPage::alignColumn()
{
    // The column ends where the map ends (the map keeps its aspect ratio and is anchored to
    // the top). The margin is capped by the room the column has, so it never makes the
    // window grow. The camera fills the whole large view, so no margin then.
    int gap = 0;
    if (!m_cameraMain) {
        const QRectF r = m_mapView->mapRect();
        if (!r.isEmpty())
            gap = std::max(0, m_mapView->height() - qRound(r.bottom()));
    }
    const int current = m_column->contentsMargins().bottom();
    const int content = m_column->minimumSize().height() - current;
    const int room = std::max(0, m_column->parentWidget()->height() - content);
    const QMargins margins(0, 0, 0, std::min(gap, room));
    if (m_column->contentsMargins() != margins)
        m_column->setContentsMargins(margins);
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
    m_playButton->setText("❚❚  Pause"); // same symbol as the mission card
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
    scene.balls = m_recording.balls(); // shown for the whole playback of a successful mission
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
    m_camera->setDetection(m_recording.detectionAt(m_time));

    const bool loaded = m_recording.isLoaded();
    m_info->setVisible(loaded);
    m_infoHint->setVisible(!loaded);
    if (!loaded)
        return;
    Pose odom;
    int battery = -1;
    const bool hasBattery = m_recording.odomAt(m_time, &odom, &battery) && battery >= 0;
    m_timeValue->setText(formatTime(m_time));
    m_battery->setLevel(hasBattery ? battery : 0, hasBattery, false);
    m_ballValue->setText(scene.balls.isEmpty()
                             ? QString("not found")
                             : QString("found at %1\nx %2 m, y %3 m")
                                   .arg(formatTime(m_recording.ballFoundMs()))
                                   .arg(scene.balls.last().x() / 1000, 0, 'f', 2)
                                   .arg(scene.balls.last().y() / 1000, 0, 'f', 2));
}
