#include "camerawindow.h"
#include "theme.h"
#include "planning_worker.h"
#include "camera_path.h"
#include "navigation_worker.h"
#include <algorithm>

#include <QCloseEvent>
#include <QResizeEvent>
#include <QElapsedTimer>
#include <QGridLayout>
#include <QPainter>
#include <QPainterPath>
#include <QPushButton>
#include <QDateTime>
#include <QTimer>
#include <QtMath>
#include <QVBoxLayout>
#include <math.h>

namespace {
const double kMinValidMm   = 130.0;   // blizke body ignorujeme
const double kWarnMm       = 600.0;   // < 60 cm varovanie
const double kStopMm       = 300.0;   // < 30 cm nebezpecenstvo

const double kLidarHeightCm  = 21.0;    // Z   - vyska lidaru nad zemou
const double kCameraHeightCm = 11.5;    // Y_D - vyska kamery nad zemou
const double kCameraOffsetCm = -14.5;   // Z_D - posun kamery voci lidaru v smere jazdy
const double kCameraHFovDeg  = 64.0;    // horizontalne zorne pole kamery
const double kMinDepthCm     = 5.0;     // body blizsie ako toto pred kamerou nepremietame
const int    kSectorDeg    = 10;      // sirka sektora pre indikaciu
const int    kSectors      = 360 / kSectorDeg;

class LevelHold
{
public:
    explicit LevelHold(int n = 0) : m_level(n, 0), m_since(n, -1) {}
    void update(int i, int newLevel, qint64 holdMs = 700)
    {
        const qint64 now = QDateTime::currentMSecsSinceEpoch();
        if (newLevel >= m_level[i]) { m_level[i] = newLevel; m_since[i] = -1; }
        else if (m_since[i] < 0)    { m_since[i] = now; }
        else if (now - m_since[i] >= holdMs) { m_level[i] = newLevel; m_since[i] = -1; }
    }
    int  level(int i) const { return m_level[i]; }
    void clear() { for (int i = 0; i < m_level.size(); ++i) { m_level[i] = 0; m_since[i] = -1; } }
private:
    QVector<int>    m_level;
    QVector<qint64> m_since;
};

QVector<ScanPoint> sectorNearest(const QVector<ScanPoint> &scan)
{
    QVector<ScanPoint> m(kSectors, ScanPoint{0.0, -1.0});
    for (const ScanPoint &p : scan) {
        if (p.distMm < kMinValidMm) continue;
        double a = fmod(p.angleDeg, 360.0);
        if (a < 0) a += 360.0;
        const int s = static_cast<int>(a / kSectorDeg) % kSectors;
        if (m[s].distMm < 0 || p.distMm < m[s].distMm) m[s] = p;
    }
    return m;
}

bool projectLidarPoint(const ScanPoint &pt, const QSize &img, QPointF *out)
{
    const double D     = pt.distMm / 10.0;
    const double alpha = qDegreesToRadians(-pt.angleDeg);
    const double X     = D * cos(alpha);
    const double Y     = D * sin(alpha);
    const double depth = X + kCameraOffsetCm;
    if (depth < kMinDepthCm) return false;

    const double f = (img.width() / 2.0) / tan(qDegreesToRadians(kCameraHFovDeg / 2.0));
    const double u = img.width() / 2.0 - f * Y / depth;
    const double v = img.height() / 2.0 + f * (-kLidarHeightCm + kCameraHeightCm) / depth;
    if (u < 0.0 || u >= img.width()) return false;
    *out = QPointF(u, v);
    return true;
}
}

//Obraz z kamery
class ImageView : public QWidget
{
public:
    explicit ImageView(QWidget *parent = nullptr) : QWidget(parent)
    {
        setObjectName("cameraImageView");
        setMinimumSize(320, 240);
        setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Expanding);
        m_hold = LevelHold(kSectors);
        m_rep = QVector<ScanPoint>(kSectors, ScanPoint{0.0, -1.0});
        auto *t = new QTimer(this);
        QObject::connect(t, &QTimer::timeout, this, [this]() {
            if (m_scanAge.isValid() && m_scanAge.elapsed() > 1500)
                m_hold.clear();
            update();
        });
        t->start(500);
        QObject::connect(&Theme::instance(), &Theme::changed, this, [this]() { update(); });
    }

    void setImage(const QImage &img) { m_img = img; m_age.restart(); update(); }
    void setScan(const QVector<ScanPoint> &scan)
    {
        const QVector<ScanPoint> nearest = sectorNearest(scan);
        for (int s = 0; s < kSectors; ++s) {
            if (nearest[s].distMm >= 0)
                m_rep[s] = nearest[s];
            m_hold.update(s, levelFor(nearest[s].distMm));
        }
        m_scanAge.restart();
        update();
    }
    void setPlan(const PlanningResult& result)
    {
        if (m_stopped || (result.assisted && result.plan.status != navigation::PlanStatus::Valid)) {
            clearPrediction();
            return;
        }
        m_path = result.assisted ? result.plan.trajectory : result.plan.reference;
        m_reverse = result.intent.linear < -0.001;
        m_turn = result.intent.angular;
        m_predictionAge.restart();
        m_computeMs = result.plan.milliseconds;
        update();
    }
    void setRobotPose(double x, double y, double heading)
    {
        m_robotPose.x = x;
        m_robotPose.y = y;
        m_robotPose.heading = heading;
        m_poseAge.restart();
        update();
    }
    void clearPrediction() { m_path.states.clear(); m_predictionAge.invalidate(); update(); }
    void setStopped(bool stopped) { m_stopped = stopped; if (stopped) clearPrediction(); }
    void setAppliedVelocity(double linear, double angular)
    {
        m_outputKnown = true;
        m_appliedTurn = angular;
        m_outputStopped = std::abs(linear) < 1e-6 && std::abs(angular) < 1e-6;
        if (m_outputStopped) clearPrediction();
        else update();
    }
    void setSkeleton(const QVector<QPointF> &pts) { m_skel = pts; update(); }

protected:
    void paintEvent(QPaintEvent *) override
    {
        const ThemeColors &c = Theme::instance().colors();
        QPainter p(this);
        p.setRenderHint(QPainter::SmoothPixmapTransform, true);
        p.setRenderHint(QPainter::Antialiasing, true);

        p.fillRect(rect(), c.canvasBg);

        const bool has = !m_img.isNull();
        const bool stale = has && (!m_age.isValid() || m_age.elapsed() > 2000);
        const QRect target = rect();
        const QSize imgSize = has ? m_img.size() : QSize(640, 480);
        const int cut = has ? qMax(2, imgSize.height() / 100) : 0;
        const QRect src(cut, cut, imgSize.width() - 2 * cut, imgSize.height() - 2 * cut);
        QSize s = src.size();
        s.scale(target.size(), Qt::KeepAspectRatioByExpanding);
        QRect t(QPoint(0, 0), s);
        t.moveCenter(target.center());
        if (has) {
            p.drawImage(t, m_img, src);
            if (stale)
                p.fillRect(target, QColor(0, 0, 0, 140));
        }

        QTransform imgToWidget;
        imgToWidget.translate(t.left() - src.left() * t.width() / double(src.width()),
                              t.top()  - src.top()  * t.height() / double(src.height()));
        imgToWidget.scale(t.width() / double(src.width()), t.height() / double(src.height()));

        p.save();
        p.setClipRect(target);
        drawObstacles(p, target, imgSize, imgToWidget, c);
        drawTrack(p, target, c);
        drawSkeleton(p, target, c);
        p.restore();

        QString msg;
        if (!has)
            msg = "No camera image yet";
        else if (stale)
            msg = Icon::warn() + " Camera signal lost - showing last frame";
        if (!msg.isEmpty()) {
            QFont f = font();
            f.setPixelSize(qMax(12, qRound(22 * Theme::instance().scale())));
            f.setBold(true);
            p.setFont(f);
            p.setPen(has ? QColor(Qt::white) : c.muted);
            p.drawText(rect(), Qt::AlignCenter, msg);
        }
    }

private:
    /// 0 = nic, 1 = do 60 cm (jantarova), 2 = do 30 cm (cervena)
    static int levelFor(double d)
    {
        if (d < 0) return 0;
        if (d < kStopMm) return 2;
        if (d < kWarnMm) return 1;
        return 0;
    }

    void drawObstacles(QPainter &p, const QRect &r, const QSize &img, const QTransform &imgToWidget, const ThemeColors &c)
    {
        const QPointF ctr = r.center();
        const double R = qMin(r.width(), r.height()) * 0.40;
        const QRectF circle(ctr.x() - R, ctr.y() - R, 2 * R, 2 * R);
        p.setPen(QPen(QColor(255, 255, 255, 150), 3));
        p.setBrush(Qt::NoBrush);
        p.drawEllipse(circle);

        const double size = qBound(26.0, r.height() * 0.09, 48.0);
        const double arcW = qBound(8.0, R * 0.09, 16.0);
        for (int s = 0; s < kSectors; ++s) {
            const int level = m_hold.level(s);
            if (level <= 0 || m_rep[s].distMm < 0) continue;
            const QColor col = level >= 2 ? c.pointDanger : c.pointWarn;

            QPointF uv;
            if (projectLidarPoint(m_rep[s], img, &uv)) {
                const QPointF w = imgToWidget.map(uv);
                if (w.x() >= r.left() && w.x() <= r.right()) {
                    drawWarningTriangle(p, QPointF(w.x(), qBound(r.top() + size, w.y(), r.bottom() - size)), col, size);
                    continue;
                }
            }
            p.setPen(QPen(col, arcW, Qt::SolidLine, Qt::FlatCap));
            p.drawArc(circle, static_cast<int>((90.0 - s * kSectorDeg - kSectorDeg) * 16), kSectorDeg * 16);
        }
    }

    static void drawWarningTriangle(QPainter &p, const QPointF &centre, const QColor &col, double size)
    {
        QPolygonF tri;
        tri << QPointF(centre.x(), centre.y() - size / 2)
            << QPointF(centre.x() + size / 2, centre.y() + size / 2)
            << QPointF(centre.x() - size / 2, centre.y() + size / 2);
        p.setPen(QPen(Qt::white, 3, Qt::SolidLine, Qt::RoundCap, Qt::RoundJoin));
        p.setBrush(col);
        p.drawPolygon(tri);
        QFont f = p.font();
        f.setPixelSize(static_cast<int>(size * 0.6));
        f.setBold(true);
        p.setFont(f);
        p.setPen(col == QColor("#FFB000") || col == QColor("#D98200") ? QColor("#1A1300") : QColor(Qt::white));
        p.drawText(QRectF(centre.x() - size / 2, centre.y() - size / 4, size, size * 0.75), Qt::AlignCenter, "!");
    }

    void drawSkeleton(QPainter &p, const QRect &r, const ThemeColors &)
    {
        if (m_skel.isEmpty())
            return;
        p.setPen(Qt::red);
        p.setBrush(Qt::NoBrush);
        for (const QPointF &pt : m_skel)
            p.drawEllipse(QPoint(static_cast<int>(r.left() + (1.0 - pt.x()) * r.width()),
                                 static_cast<int>(r.top()  + pt.y() * r.height())), 2, 2);
    }

    void drawTrack(QPainter &p, const QRect &r, const ThemeColors &c)
    {
        // Do not show a trajectory after its plan or odometry has gone stale.
        if (m_stopped || m_outputStopped || !m_predictionAge.isValid() || m_predictionAge.elapsed() + m_computeMs > 750 ||
            !m_poseAge.isValid() || m_poseAge.elapsed() > 250 || m_path.states.size() < 2) return;
        const CameraTrack track = projectCameraTrack(m_path, m_robotPose, r, 0.12);
        p.save();
        QColor color = c.robot;
        color.setAlpha(230);
        p.setPen(QPen(color, 5, Qt::DashLine, Qt::RoundCap, Qt::RoundJoin));
        p.setBrush(Qt::NoBrush);
        if (!m_reverse && !track.left.isEmpty()) {
            for (const auto& edge : {track.left, track.right}) {
                QPainterPath line(edge.front());
                for (int i = 1; i < edge.size(); ++i) line.lineTo(edge[i]);
                p.drawPath(line);
            }
        } else {
            QString text;
            if (m_reverse) text = "Reverse: path behind camera";
            else {
                const double turn = m_outputKnown ? m_appliedTurn : m_turn;
                if (std::abs(turn) > 0.01) text = turn > 0 ? "Turning left in place" : "Turning right in place";
            }
            if (!text.isEmpty()) {
                p.setPen(c.robot);
                p.drawText(r.adjusted(0, 0, 0, -20), Qt::AlignHCenter | Qt::AlignBottom, text);
            }
        }
        p.restore();
    }

    QImage          m_img;
    QElapsedTimer   m_age;
    LevelHold       m_hold;
    QVector<ScanPoint> m_rep;      // najblizsi bod v kazdom sektore (posledny znamy)
    QElapsedTimer   m_scanAge;
    QVector<QPointF> m_skel;
    navigation::Trajectory m_path;
    navigation::Pose2D m_robotPose;
    QElapsedTimer m_predictionAge;
    QElapsedTimer m_poseAge;
    double m_computeMs = 0;
    double m_turn = 0;
    bool m_reverse = false;
    bool m_stopped = false;
    bool m_outputKnown = false;
    bool m_outputStopped = false;
    double m_appliedTurn = 0;
};

//parkovaci asistent
class ParkingView : public QWidget
{
public:
    explicit ParkingView(QWidget *parent = nullptr) : QWidget(parent)
    {
        setObjectName("parkingView");
        setAttribute(Qt::WA_NoSystemBackground, true);
        setSizePolicy(QSizePolicy::Fixed, QSizePolicy::Fixed);
        m_hold = LevelHold(8);
        QObject::connect(&Theme::instance(), &Theme::changed, this, [this]() { update(); });
        QObject::connect(&Theme::instance(), &Theme::scaleChanged, this, [this]() { updateGeometry(); update(); });
    }

    QSize sizeHint() const override
    {
        const int s = qRound(210 * Theme::instance().scale());
        return QSize(s, s);
    }
    QSize minimumSizeHint() const override { return sizeHint(); }

    void setScan(const QVector<ScanPoint> &scan)
    {
        QVector<double> nearest(8, -1.0);
        for (const ScanPoint &p : scan) {
            if (p.distMm < kMinValidMm) continue;
            double a = fmod(p.angleDeg + 22.5, 360.0);
            if (a < 0) a += 360.0;
            int s = static_cast<int>(a / 45.0) % 8;
            if (nearest[s] < 0 || p.distMm < nearest[s]) nearest[s] = p.distMm;
        }
        const double limits[3] = {1500.0, 900.0, 450.0};
        for (int s = 0; s < 8; ++s) {
            const double d = nearest[s];
            m_hold.update(s, d < 0 ? 0 : (d < limits[2] ? 3 : (d < limits[1] ? 2 : (d < limits[0] ? 1 : 0))));
        }
        update();
    }

protected:
    void paintEvent(QPaintEvent *) override
    {
        const ThemeColors &c = Theme::instance().colors();
        QPainter p(this);
        p.setRenderHint(QPainter::Antialiasing, true);

        const QPointF ctr(width() / 2.0, height() / 2.0);
        const double unit = qMin(width(), height()) / 2.0;

        const double thick = unit * 0.12, gap = unit * 0.035, inner0 = unit * 0.46;

        for (int s = 0; s < 8; ++s) {
            const int level = m_hold.level(s);
            QColor lit = level == 1 ? c.ok : (level == 2 ? c.pointWarn : c.pointDanger);
            QColor off(255, 255, 255, 70);

            for (int band = 0; band < 3; ++band) {
                const double rOut = inner0 + (3 - band) * thick + (2 - band) * gap;
                const double rIn  = rOut - thick;
                p.setPen(Qt::NoPen);
                p.setBrush(band < level ? lit : off);
                p.drawPath(wedge(ctr, rIn, rOut, s * 45.0, 38.0));
            }
        }

        p.setBrush(Qt::NoBrush);
        QPen robotPen(c.robot);
        robotPen.setWidthF(qMax(2.0, unit * 0.04));
        p.setPen(robotPen);
        const double rr = unit * 0.22;
        p.drawEllipse(ctr, rr, rr);
        p.drawLine(ctr, QPointF(ctr.x(), ctr.y() - rr));
    }

private:
    /// vysec medzikruzia: stred sektora v stupnoch (0 = hore, hodinovo), sirka v stupnoch
    static QPainterPath wedge(const QPointF &ctr, double rIn, double rOut, double centreDeg, double spanDeg)
    {
        const double start = 90.0 - centreDeg - spanDeg / 2.0;
        const QRectF outer(ctr.x() - rOut, ctr.y() - rOut, 2 * rOut, 2 * rOut);
        const QRectF inner(ctr.x() - rIn,  ctr.y() - rIn,  2 * rIn,  2 * rIn);
        QPainterPath path;
        path.arcMoveTo(outer, start);
        path.arcTo(outer, start, spanDeg);
        path.arcTo(inner, start + spanDeg, -spanDeg);
        path.closeSubpath();
        return path;
    }

    LevelHold m_hold;
};

// Robot-centred top-down inset; uses corrected odometry-frame endpoints only.
class CameraLidarView : public QWidget
{
public:
    CameraLidarView()
    {
        setObjectName("cameraLidarView");
        auto* timer = new QTimer(this);
        connect(timer, &QTimer::timeout, this, QOverload<>::of(&CameraLidarView::update));
        timer->start(100);
        connect(&Theme::instance(), &Theme::changed, this, [this] { update(); });
        connect(&Theme::instance(), &Theme::scaleChanged, this, [this] { updateGeometry(); update(); });
        setSizePolicy(QSizePolicy::Fixed, QSizePolicy::Fixed);
    }
    QSize sizeHint() const override
    {
        const int side = qRound(230 * Theme::instance().scale());
        return QSize(side, side);
    }
    QSize minimumSizeHint() const override { return sizeHint(); }
    void setFrame(const LidarFrame& frame)
    {
        m_points.clear();
        for (const auto& ray : frame.corrected.rays) m_points.push_back(ray.endpoint);
        if (!m_poseAge.isValid()) m_pose = frame.reference_pose;
        m_scanAge.restart();
        update();
    }
    void setPose(double x, double y, double heading)
    {
        m_pose.x = x; m_pose.y = y; m_pose.heading = heading;
        m_poseAge.restart();
        update();
    }
    void setPlan(const PlanningResult& plan)
    {
        m_reference = plan.plan.reference;
        m_selected = plan.assisted && plan.plan.status == navigation::PlanStatus::Valid ?
            plan.plan.trajectory : navigation::Trajectory();
        m_planAge.restart();
        m_computeMs = plan.plan.milliseconds;
        update();
    }
    void clearPlan() { m_reference.states.clear(); m_selected.states.clear(); m_planAge.invalidate(); update(); }
    void clearScan() { m_points.clear(); m_scanAge.invalidate(); m_poseAge.invalidate(); clearPlan(); }
    void setStopped(bool stopped) { m_stopped = stopped; if (stopped) clearPlan(); else update(); }
    void setAppliedVelocity(double linear, double angular)
    {
        m_outputStopped = std::abs(linear) < 1e-6 && std::abs(angular) < 1e-6;
        if (m_outputStopped) clearPlan();
        else update();
    }
protected:
    void paintEvent(QPaintEvent*) override
    {
        const auto& colors = Theme::instance().colors();
        QPainter painter(this);
        painter.setRenderHint(QPainter::Antialiasing);
        painter.fillRect(rect(), colors.canvasBg);
        painter.setPen(colors.muted);
        painter.drawRect(rect().adjusted(0, 0, -1, -1));
        QFont text = font();
        text.setPixelSize(qMax(10, qRound(11 * Theme::instance().scale())));
        painter.setFont(text);
        const QRectF plot(12, 28, width() - 24, height() - 66);
        const QPointF center = plot.center();
        const double scale = std::min(plot.width(), plot.height()) / 6.0;
        const auto screen = [&](const navigation::Point2D& point) {
            const double dx = point.x - m_pose.x;
            const double dy = point.y - m_pose.y;
            const double forward = std::cos(m_pose.heading) * dx + std::sin(m_pose.heading) * dy;
            const double left = -std::sin(m_pose.heading) * dx + std::cos(m_pose.heading) * dy;
            return QPointF(center.x() - left * scale, center.y() - forward * scale);
        };
        painter.save();
        painter.setClipRect(plot);
        painter.setPen(QPen(QColor(120, 140, 150, 60), 1));
        for (int meter = -3; meter <= 3; ++meter) {
            painter.drawLine(QPointF(plot.left(), center.y() + meter * scale), QPointF(plot.right(), center.y() + meter * scale));
            painter.drawLine(QPointF(center.x() + meter * scale, plot.top()), QPointF(center.x() + meter * scale, plot.bottom()));
        }
        const bool stale = m_scanAge.isValid() && m_scanAge.elapsed() > 500;
        painter.setOpacity(stale ? 0.3 : 1.0);
        painter.setPen(QPen(colors.point, 3, Qt::SolidLine, Qt::RoundCap));
        for (const auto& point : m_points) {
            if (std::isfinite(point.x) && std::isfinite(point.y)) painter.drawPoint(screen(point));
        }
        painter.setOpacity(1);
        if (!m_stopped && !m_outputStopped && m_planAge.isValid() && m_planAge.elapsed() + m_computeMs <= 750 &&
            m_poseAge.isValid() && m_poseAge.elapsed() <= 250) {
            const auto drawPath = [&](const navigation::Trajectory& trajectory, QColor color, Qt::PenStyle style) {
                QPainterPath path;
                bool first = true;
                for (const auto& state : trajectory.states) {
                    if (!std::isfinite(state.pose.x) || !std::isfinite(state.pose.y)) break;
                    navigation::Point2D point;
                    point.x = state.pose.x; point.y = state.pose.y;
                    if (first) { path.moveTo(screen(point)); first = false; }
                    else path.lineTo(screen(point));
                }
                painter.setPen(QPen(color, 2, style));
                painter.drawPath(path);
            };
            drawPath(m_reference, QColor(100, 190, 255), Qt::DashLine);
            drawPath(m_selected, QColor(80, 255, 180), Qt::SolidLine);
        }
        painter.setPen(QPen(colors.robot, 2));
        painter.setBrush(colors.canvasBg);
        painter.drawEllipse(center, 4, 4);
        painter.drawLine(center, center + QPointF(0, -10));
        painter.restore();
        painter.setPen(stale ? colors.pointDanger : colors.muted);
        painter.drawText(QRect(8, 4, width() - 16, 22), Qt::AlignLeft | Qt::AlignVCenter,
            !m_scanAge.isValid() ? "LiDAR: waiting for deskewed scan" : stale ? "Deskewed LiDAR: outdated" : "Deskewed LiDAR | Forward up");
        painter.setPen(QColor(100, 190, 255));
        painter.drawText(8, height() - 22, "Dashed: request");
        painter.setPen(QColor(80, 255, 180));
        painter.drawText(8, height() - 7, "Solid: assisted | Grid: 1 m");
    }
private:
    bool m_stopped = false;
    bool m_outputStopped = false;
    std::vector<navigation::Point2D> m_points;
    navigation::Pose2D m_pose;
    navigation::Trajectory m_reference, m_selected;
    QElapsedTimer m_scanAge, m_poseAge, m_planAge;
    double m_computeMs = 0;
};

//okno kamery
CameraWindow::CameraWindow(QWidget *parent) : QWidget(parent)
{
    setAttribute(Qt::WA_StyledBackground, true);
    setWindowTitle("Robot HMI - Camera");
    setMinimumSize(360, 300);
    resize(1020, 700);

    m_view = new ImageView;
    m_parking = new ParkingView;
    m_lidarView = new CameraLidarView;
    m_gesture = new GestureControlView;

    m_stopStart = new QPushButton;
    m_stopStart->setProperty("role", "estop");
    m_stopStart->setProperty("big", true);
    m_lidar = new QPushButton("LiDAR");
    m_mode = new QPushButton(Theme::toggleText());
    m_disconnect = new QPushButton("Disconnect");
    const QList<QPushButton *> btns = {m_stopStart, m_lidar, m_mode, m_disconnect};
    for (QPushButton *b : btns)
        b->setProperty("side", true);
    setStopped(false);

    // lavy stlpec: tlacidla dole
    auto *left = new QVBoxLayout;
    left->setSpacing(10);
    left->setContentsMargins(20, 20, 10, 20);
    left->addWidget(m_lidarView, 0, Qt::AlignTop | Qt::AlignLeft);
    left->addStretch(1);
    left->addWidget(m_stopStart);
    left->addWidget(m_lidar);
    left->addWidget(m_mode);
    left->addWidget(m_disconnect);

    // pravy stlpec: parkovaci asistent hore, indikator gest dole
    auto *right = new QVBoxLayout;
    right->setSpacing(10);
    right->setContentsMargins(10, 20, 20, 20);
    right->addWidget(m_parking, 0, Qt::AlignTop | Qt::AlignRight);
    right->addStretch(1);
    right->addWidget(m_gesture, 0, Qt::AlignBottom | Qt::AlignRight);

    auto *lay = new QGridLayout(this);
    lay->setContentsMargins(0, 0, 0, 0);
    lay->setSpacing(10);
    lay->addWidget(m_view, 0, 0, 1, 3);
    lay->addLayout(left, 0, 0);
    lay->addLayout(right, 0, 2);
    lay->setRowStretch(0, 1);
    lay->setColumnStretch(1, 1);
    m_view->lower();

    connect(m_stopStart, &QPushButton::clicked, this, &CameraWindow::stopStartRequested);
    connect(m_lidar, &QPushButton::clicked, this, &CameraWindow::lidarRequested);
    connect(m_mode, &QPushButton::clicked, this, []() { Theme::instance().toggle(); });
    connect(m_disconnect, &QPushButton::clicked, this, &CameraWindow::disconnectRequested);
}

void CameraWindow::setImage(const QImage &image) { m_view->setImage(image); }

void CameraWindow::setScan(const QVector<ScanPoint> &scan)
{
    m_view->setScan(scan);
    m_parking->setScan(scan);
}

void CameraWindow::setSkeleton(const QVector<QPointF> &points) { m_view->setSkeleton(points); }

void CameraWindow::setDeskewedLidar(const LidarFrame& frame) { m_lidarView->setFrame(frame); }
void CameraWindow::clearLidar() { m_lidarView->clearScan(); }
void CameraWindow::setPlan(const PlanningResult& plan) { m_view->setPlan(plan); m_lidarView->setPlan(plan); }
void CameraWindow::setRobotPose(double x, double y, double heading) { m_view->setRobotPose(x, y, heading); m_lidarView->setPose(x, y, heading); }
void CameraWindow::clearPrediction() { m_view->clearPrediction(); m_lidarView->clearPlan(); }
void CameraWindow::setAppliedVelocity(double linear, double angular)
{
    m_view->setAppliedVelocity(linear, angular);
    m_lidarView->setAppliedVelocity(linear, angular);
}

void CameraWindow::setGestureState(const GestureState &state)
{
    m_gesture->setState(state);
}

void CameraWindow::setStopped(bool stopped)
{
    m_lidarView->setStopped(stopped);
    m_view->setStopped(stopped);
    if (stopped) {
        m_stopStart->setText(QString(QChar(0x25B6)) + " START");
        Theme::setProp(m_stopStart, "role", "ok");
    } else {
        m_stopStart->setText(Icon::stop() + " STOP");
        Theme::setProp(m_stopStart, "role", "estop");
    }
}

void CameraWindow::closeEvent(QCloseEvent *event)
{
    event->ignore();
    emit lidarRequested();
}

void CameraWindow::resizeEvent(QResizeEvent *event)
{
    QWidget::resizeEvent(event);
    Theme::instance().fitToWindow(event->size());
}
