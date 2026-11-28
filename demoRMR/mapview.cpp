#include "mapview.h"

#include "mapgrid.h"
#include "theme.h"

#include <QMouseEvent>
#include <QPainter>
#include <QPainterPath>
#include <cmath>

namespace {
constexpr double kPointRadiusPx = 12.0;
constexpr double kHitRadiusPx = 22.0;   // generous for touch
constexpr double kRobotRadiusMm = 177.0; // Kobuki footprint
constexpr int kRejectedMs = 2500;
constexpr double kBallRadiusMm = 110.0;
} // namespace

MapView::MapView(QWidget *parent) : QWidget(parent)
{
    setMouseTracking(true);
    setMinimumSize(200, 150);
    setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Expanding);
    m_blinkTimer.setInterval(450);
    connect(&m_blinkTimer, &QTimer::timeout, this, [this] {
        m_blinkOn = !m_blinkOn;
        update();
    });
    m_blinkTimer.start();
    connect(&Theme::instance(), &Theme::changed, this, [this] {
        buildUnsafeImage();
        update();
    });
}

void MapView::setMap(const MapGrid *map)
{
    m_map = map && map->isLoaded() ? map : nullptr;
    buildUnsafeImage();
    update();
    emit mapRectChanged();
}

void MapView::resizeEvent(QResizeEvent *event)
{
    QWidget::resizeEvent(event);
    emit mapRectChanged();
}

void MapView::setScene(const Scene &scene)
{
    m_scene = scene;
    update();
}

void MapView::setTool(Tool tool)
{
    m_tool = tool;
    m_dragIndex = -1;
    m_settingPose = false;
    setCursor(tool == Tool::None ? Qt::ArrowCursor
              : tool == Tool::Move ? Qt::OpenHandCursor
                                   : Qt::CrossCursor);
    update();
}

void MapView::showRejected(const QPointF &world)
{
    m_rejected = world;
    m_rejectedClock.start();
    update();
}

void MapView::setPopup(const QImage &image)
{
    m_popup = image;
    update();
}

void MapView::buildUnsafeImage()
{
    m_unsafeImage = QImage();
    if (!m_map)
        return;
    // Free cells where the robot centre may not go are tinted, so the operator
    // can see in advance where a point would be rejected.
    m_unsafeImage = QImage(m_map->width(), m_map->height(), QImage::Format_ARGB32);
    m_unsafeImage.fill(Qt::transparent);
    const QRgb tint = Theme::instance().colors().unsafeZone.rgba();
    for (int r = 0; r < m_map->height(); ++r)
        for (int c = 0; c < m_map->width(); ++c) {
            const QPoint cell(c, r);
            if (!m_map->occupied(cell) && !m_map->isSafe(m_map->cellCenter(cell), kSafetyRadiusMm))
                m_unsafeImage.setPixel(c, r, tint);
        }
}

QRectF MapView::mapRect() const
{
    if (!m_map)
        return QRectF();
    const QRectF world = m_map->worldBounds();
    // Anchored to the top (in line with the side columns), centred horizontally.
    const QRectF area = QRectF(rect()).adjusted(8, 0, -8, 0);
    const double s = std::min(area.width() / world.width(), area.height() / world.height());
    const QSizeF size(world.width() * s, world.height() * s);
    return QRectF(QPointF(area.center().x() - size.width() / 2, area.top()), size);
}

double MapView::pixelsPerMm() const
{
    return m_map ? mapRect().width() / m_map->worldBounds().width() : 1.0;
}

QPointF MapView::toWidget(const QPointF &world) const
{
    if (!m_map)
        return QPointF();
    const QRectF w = m_map->worldBounds();
    const QRectF r = mapRect();
    const double s = pixelsPerMm();
    // World y grows upwards, widget y downwards.
    return QPointF(r.left() + (world.x() - w.left()) * s, r.top() + (w.bottom() - world.y()) * s);
}

QPointF MapView::toWorld(const QPointF &widgetPos) const
{
    if (!m_map)
        return QPointF();
    const QRectF w = m_map->worldBounds();
    const QRectF r = mapRect();
    const double s = pixelsPerMm();
    return QPointF(w.left() + (widgetPos.x() - r.left()) / s, w.bottom() - (widgetPos.y() - r.top()) / s);
}

int MapView::pointAt(const QPointF &widgetPos) const
{
    int best = -1;
    double bestDistance = kHitRadiusPx;
    for (int i = 0; i < m_scene.points.size(); ++i) {
        const double d = distance(toWidget(m_scene.points[i].pos), widgetPos);
        if (d <= bestDistance) {
            bestDistance = d;
            best = i;
        }
    }
    return best;
}

int MapView::convertiblePointAt(const QPointF &widgetPos) const
{
    if (m_tool != Tool::AddOperation && m_tool != Tool::AddWait)
        return -1;
    const PointType toolType = m_tool == Tool::AddWait ? PointType::Wait : PointType::Turn;
    const int index = pointAt(widgetPos);
    return index >= 0 && m_scene.points[index].type != toolType ? index : -1;
}

bool MapView::dockAt(const QPointF &widgetPos) const
{
    return m_scene.hasDock && distance(toWidget(m_scene.dock.point()), widgetPos) <= kHitRadiusPx;
}

void MapView::paintEvent(QPaintEvent *)
{
    const ThemeColors &c = Theme::instance().colors();
    QPainter p(this);
    p.fillRect(rect(), c.background);
    if (!m_map)
        return;
    p.setRenderHint(QPainter::Antialiasing);

    const QRectF r = mapRect();
    p.fillRect(r, c.mapFree);

    // 1 m grid
    p.setPen(QPen(c.grid, 1));
    const QRectF w = m_map->worldBounds();
    for (double x = std::ceil(w.left() / 1000.0) * 1000.0; x <= w.right(); x += 1000.0)
        p.drawLine(toWidget(QPointF(x, w.top())), toWidget(QPointF(x, w.bottom())));
    for (double y = std::ceil(w.top() / 1000.0) * 1000.0; y <= w.bottom(); y += 1000.0)
        p.drawLine(toWidget(QPointF(w.left(), y)), toWidget(QPointF(w.right(), y)));

    p.setRenderHint(QPainter::SmoothPixmapTransform, false);
    p.drawImage(r, m_unsafeImage);
    p.drawImage(r, m_map->wallImage());
    p.setRenderHint(QPainter::SmoothPixmapTransform, true);

    if (m_scene.hasDock) {
        const QPointF d = toWidget(m_scene.dock.point());
        p.setPen(QPen(c.ok, 2));
        p.setBrush(QColor(30, 123, 52, 40));
        p.drawRoundedRect(QRectF(d - QPointF(16, 16), QSizeF(32, 32)), 5, 5);
        p.setPen(c.ok);
        QFont f = font();
        f.setBold(true);
        f.setPixelSize(11);
        p.setFont(f);
        p.drawText(QRectF(d - QPointF(30, 32), QSizeF(60, 14)), Qt::AlignCenter, "DOCK");
    }

    // Trail of the robot
    if (m_scene.trail.size() > 1) {
        QPolygonF trail;
        for (const QPointF &t : m_scene.trail)
            trail << toWidget(t);
        p.setPen(QPen(QColor(c.muted.red(), c.muted.green(), c.muted.blue(), 140), 2, Qt::DotLine));
        p.setBrush(Qt::NoBrush);
        p.drawPolyline(trail);
    }

    drawRoute(p);

    p.setPen(Qt::NoPen);
    p.setBrush(c.lidar);
    for (const QPointF &l : m_scene.lidar)
        p.drawEllipse(toWidget(l), 2.0, 2.0);

    drawPoints(p);

    // Found ball: full red circle at its real size (never smaller than a few pixels).
    for (const QPointF &b : m_scene.balls) {
        const double radius = std::max(7.0, kBallRadiusMm * pixelsPerMm());
        p.setPen(QPen(QColor(90, 0, 0), 1.5));
        p.setBrush(c.ball);
        p.drawEllipse(toWidget(b), radius, radius);
    }

    if (m_scene.hasGhost)
        drawRobot(p, m_scene.ghost, c.muted, false);
    if (m_scene.hasRobot)
        drawRobot(p, m_scene.robot, c.robot, true);

    if (m_blinkOn)
        for (const QPointF &o : m_scene.obstacles)
            drawWarning(p, toWidget(o), 26);

    // Dragged point preview
    if (m_dragIndex >= 0) {
        const bool safe = m_map->isSafe(toWorld(m_dragWidget), kSafetyRadiusMm);
        p.setPen(QPen(safe ? c.ok : c.danger, 3, Qt::DashLine));
        p.setBrush(Qt::NoBrush);
        p.drawEllipse(m_dragWidget, kPointRadiusPx + 4, kPointRadiusPx + 4);
    }

    // Placement preview: green when the robot fits, red when the point would be rejected
    const bool adding = m_tool == Tool::AddTransit || m_tool == Tool::AddOperation || m_tool == Tool::AddWait;
    const int convertIndex = m_hovering ? convertiblePointAt(m_hoverWidget) : -1;
    if (convertIndex >= 0) {
        // Conversion preview: ring around the point whose type would change.
        p.setPen(QPen(c.ok, 3));
        p.setBrush(Qt::NoBrush);
        p.drawEllipse(toWidget(m_scene.points[convertIndex].pos), kPointRadiusPx + 5, kPointRadiusPx + 5);
    } else if (adding && m_hovering && r.contains(m_hoverWidget)) {
        const bool safe = m_map->isSafe(toWorld(m_hoverWidget), kSafetyRadiusMm);
        const QColor col = safe ? c.ok : c.danger;
        p.setPen(QPen(col, 2));
        p.setBrush(QColor(col.red(), col.green(), col.blue(), 50));
        const double radius = std::max(kPointRadiusPx, kRobotRadiusMm * pixelsPerMm());
        p.drawEllipse(m_hoverWidget, radius, radius);
    }

    if (m_settingPose) {
        const QColor col = m_tool == Tool::SetDock ? c.ok : c.primary;
        p.setPen(QPen(col, 3));
        p.setBrush(Qt::NoBrush);
        p.drawEllipse(m_poseStart, kRobotRadiusMm * pixelsPerMm(), kRobotRadiusMm * pixelsPerMm());
        p.drawLine(m_poseStart, m_poseEnd);
    }

    if (m_rejectedClock.isValid() && m_rejectedClock.elapsed() < kRejectedMs) {
        const QPointF x = toWidget(m_rejected);
        p.setPen(QPen(c.danger, 4, Qt::SolidLine, Qt::RoundCap));
        p.drawLine(x + QPointF(-10, -10), x + QPointF(10, 10));
        p.drawLine(x + QPointF(-10, 10), x + QPointF(10, -10));
        p.setBrush(Qt::NoBrush);
        p.drawEllipse(x, 16, 16);
    }

    // Operation task picture: centred, half of the map size.
    if (!m_popup.isNull()) {
        const QSizeF size = QSizeF(m_popup.size()).scaled(r.size() / 2.0, Qt::KeepAspectRatio);
        const QRectF box(r.center() - QPointF(size.width() / 2, size.height() / 2), size);
        p.setPen(QPen(c.primary, 4));
        p.setBrush(Qt::NoBrush);
        p.drawImage(box, m_popup);
        p.drawRect(box);
    }
}

void MapView::drawRoute(QPainter &p)
{
    const ThemeColors &c = Theme::instance().colors();
    const QVector<Waypoint> &pts = m_scene.points;
    if (pts.isEmpty())
        return;
    const int first = m_scene.activeIndex >= 0 ? m_scene.activeIndex : 0;

    // Legs already driven are faded.
    p.setPen(QPen(QColor(c.muted.red(), c.muted.green(), c.muted.blue(), 90), 2));
    for (int i = 1; i <= first && i < pts.size(); ++i)
        p.drawLine(toWidget(pts[i - 1].pos), toWidget(pts[i].pos));

    for (int i = first; i < pts.size(); ++i) {
        QPointF from;
        if (i == first) {
            if (!m_scene.hasRobot || !m_scene.routeFromRobot)
                continue;
            from = m_scene.robot.point();
        } else {
            from = pts[i - 1].pos;
        }
        const bool blocked = m_scene.blockedLegs.contains(i);
        p.setPen(QPen(blocked ? c.danger : c.route, blocked ? 3 : 2.5, blocked ? Qt::DashLine : Qt::SolidLine,
                      Qt::RoundCap));
        p.drawLine(toWidget(from), toWidget(pts[i].pos));
    }

    // Collision markers: thick red bar across the route, as in the design drawing
    for (const QPointF &hit : m_scene.collisions) {
        const QPointF h = toWidget(hit);
        p.setPen(Qt::NoPen);
        p.setBrush(QColor(c.danger.red(), c.danger.green(), c.danger.blue(), m_blinkOn ? 230 : 140));
        p.drawEllipse(h, 11, 11);
        p.setPen(QPen(Qt::white, 3, Qt::SolidLine, Qt::RoundCap));
        p.drawLine(h + QPointF(0, -6), h + QPointF(0, 2));
        p.drawPoint(h + QPointF(0, 6));
    }
}

void MapView::drawPoints(QPainter &p)
{
    const ThemeColors &c = Theme::instance().colors();
    QFont f = font();
    f.setBold(true);
    f.setPixelSize(12);
    p.setFont(f);
    for (int i = 0; i < m_scene.points.size(); ++i) {
        const Waypoint &w = m_scene.points[i];
        const QPointF center = (i == m_dragIndex) ? m_dragWidget : toWidget(w.pos);
        const bool done = m_scene.activeIndex >= 0 && i < m_scene.activeIndex;
        QColor color = c.routePoint;
        if (done)
            color.setAlpha(110);
        if (i == m_scene.activeIndex) {
            p.setPen(QPen(color, 3));
            p.setBrush(Qt::NoBrush);
            p.drawEllipse(center, kPointRadiusPx + 6, kPointRadiusPx + 6);
        }
        const QRectF box(center - QPointF(kPointRadiusPx, kPointRadiusPx), QSizeF(2 * kPointRadiusPx, 2 * kPointRadiusPx));
        if (w.type == PointType::Turn) {
            // Operation 1 (turn): full circle with a white number.
            p.setPen(QPen(color, 2.5));
            p.setBrush(color);
            p.drawEllipse(box);
            p.setPen(Qt::white);
        } else if (w.type == PointType::Wait) {
            // Operation 2 (wait): full rounded square with a white number.
            p.setPen(QPen(color, 2.5));
            p.setBrush(color);
            p.drawRoundedRect(box, 3.5, 3.5);
            p.setPen(Qt::white);
        } else {
            // Transit point: hollow circle (white inside) with the number in the point colour.
            p.setPen(QPen(color, 2.5));
            p.setBrush(QColor(255, 255, 255, done ? 150 : 255));
            p.drawEllipse(box.adjusted(1.25, 1.25, -1.25, -1.25));
            p.setPen(color);
        }
        p.drawText(box, Qt::AlignCenter, QString::number(i + 1));
    }
}

void MapView::drawRobot(QPainter &p, const Pose &pose, const QColor &color, bool filled)
{
    const QPointF center = toWidget(pose.point());
    const double radius = std::max(9.0, kRobotRadiusMm * pixelsPerMm());
    p.setPen(QPen(color, filled ? 3 : 2, filled ? Qt::SolidLine : Qt::DashLine));
    p.setBrush(filled ? QColor(255, 255, 255, 200) : QBrush(Qt::NoBrush));
    p.drawEllipse(center, radius, radius);
    // Heading line; widget y is flipped, so the angle is negated.
    const QPointF tip = center + QPointF(std::cos(pose.theta), -std::sin(pose.theta)) * radius;
    p.drawLine(center, tip);
}

void MapView::drawWarning(QPainter &p, const QPointF &center, double size)
{
    const ThemeColors &c = Theme::instance().colors();
    QPainterPath triangle;
    triangle.moveTo(center + QPointF(0, -size * 0.55));
    triangle.lineTo(center + QPointF(size * 0.5, size * 0.4));
    triangle.lineTo(center + QPointF(-size * 0.5, size * 0.4));
    triangle.closeSubpath();
    p.setPen(QPen(c.danger, 2.5, Qt::SolidLine, Qt::RoundCap, Qt::RoundJoin));
    p.setBrush(QColor(255, 255, 255, 230));
    p.drawPath(triangle);
    p.setPen(QPen(c.danger, 3, Qt::SolidLine, Qt::RoundCap));
    p.drawLine(center + QPointF(0, -size * 0.22), center + QPointF(0, size * 0.1));
    p.drawPoint(center + QPointF(0, size * 0.26));
}

void MapView::mousePressEvent(QMouseEvent *event)
{
    if (!m_map || event->button() != Qt::LeftButton)
        return;
    const QPointF pos = event->position();
    if (m_tool == Tool::Move) {
        m_dragIndex = pointAt(pos);
        m_dragWidget = pos;
        if (m_dragIndex >= 0)
            setCursor(Qt::ClosedHandCursor);
        else
            emit moveRequested(-1, toWorld(pos));
    } else if (m_tool == Tool::SetPose || m_tool == Tool::SetDock) {
        m_settingPose = true;
        m_poseStart = m_poseEnd = pos;
    }
    update();
}

void MapView::mouseMoveEvent(QMouseEvent *event)
{
    m_hovering = true;
    m_hoverWidget = event->position();
    if (m_dragIndex >= 0)
        m_dragWidget = event->position();
    if (m_settingPose)
        m_poseEnd = event->position();
    update();
}

void MapView::mouseReleaseEvent(QMouseEvent *event)
{
    if (!m_map || event->button() != Qt::LeftButton)
        return;
    const QPointF pos = event->position();
    switch (m_tool) {
    case Tool::AddTransit:
        emit addRequested(toWorld(pos), PointType::Transit);
        break;
    case Tool::AddOperation:
    case Tool::AddWait: {
        // Tapping an existing point of another type changes it to this operation type.
        const PointType type = m_tool == Tool::AddWait ? PointType::Wait : PointType::Turn;
        const int index = convertiblePointAt(pos);
        if (index >= 0)
            emit typeChangeRequested(index, type);
        else
            emit addRequested(toWorld(pos), type);
        break;
    }
    case Tool::Remove:
        if (pointAt(pos) < 0 && dockAt(pos))
            emit dockRemoveRequested();
        else
            emit removeRequested(pointAt(pos));
        break;
    case Tool::Move:
        if (m_dragIndex >= 0) {
            const int index = m_dragIndex;
            m_dragIndex = -1;
            setCursor(Qt::OpenHandCursor);
            emit moveRequested(index, toWorld(pos));
        }
        break;
    case Tool::SetPose:
    case Tool::SetDock:
        if (m_settingPose) {
            m_settingPose = false;
            const QPointF start = toWorld(m_poseStart);
            const QPointF end = toWorld(pos);
            // A drag gives the heading; a plain tap keeps heading 0 (pointing right).
            const double theta = distance(start, end) > 50.0 ? std::atan2(end.y() - start.y(), end.x() - start.x()) : 0.0;
            const Pose pose{start.x(), start.y(), theta};
            if (m_tool == Tool::SetPose)
                emit poseRequested(pose);
            else
                emit dockRequested(pose);
        }
        break;
    case Tool::None:
        break;
    }
    update();
}

void MapView::leaveEvent(QEvent *)
{
    m_hovering = false;
    update();
}
