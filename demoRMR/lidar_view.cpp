#include "lidar_view.h"
#include "theme.h"

#include <QPainter>
#include <QTimer>
#include <algorithm>
#include <cmath>

LidarView::LidarView(QWidget* parent) : QWidget(parent)
{
    setMinimumSize(600, 450);
    connect(&Theme::instance(), &Theme::changed, this, QOverload<>::of(&LidarView::update));
    QTimer* timer = new QTimer(this);
    connect(timer, &QTimer::timeout, this, QOverload<>::of(&LidarView::update));
    timer->start(100);
}

void LidarView::setFrame(const LidarFrame& frame)
{
    frame_ = frame;
    const navigation::OccupancyGrid& map = frame.map;
    if (map.width > 0 && map.height > 0 &&
        map.cells.size() == static_cast<std::size_t>(map.width * map.height)) {
        map_image_ = QImage(map.width, map.height, QImage::Format_ARGB32);
        for (int y = 0; y < map.height; ++y) {
            QRgb* row = reinterpret_cast<QRgb*>(map_image_.scanLine(y));
            for (int x = 0; x < map.width; ++x) {
                const navigation::CellState cell = map.cells[y * map.width + x];
                if (cell == navigation::CellState::Occupied) row[x] = qRgb(230, 190, 110);
                else if (cell == navigation::CellState::Free) row[x] = qRgb(38, 58, 72);
                else row[x] = qRgba(0, 0, 0, 0);
            }
        }
    } else map_image_ = QImage();
    costmap_image_ = QImage();
    if (frame.costmap.width == map.width && frame.costmap.height == map.height &&
        map.width > 0 && map.height > 0 && frame.costmap.costs.size() == map.cells.size()) {
        costmap_image_ = QImage(map.width, map.height, QImage::Format_ARGB32);
        for (int y = 0; y < map.height; ++y) {
            QRgb* row = reinterpret_cast<QRgb*>(costmap_image_.scanLine(y));
            for (int x = 0; x < map.width; ++x) {
                const float cost = frame.costmap.costs[y * map.width + x];
                if (cost >= 1.0f) row[x] = qRgba(220, 55, 65, 170);
                else if (cost > 0.0f) row[x] = qRgba(245, 165, 45, 30 + static_cast<int>(cost * 150));
                else row[x] = qRgba(0, 0, 0, 0);
            }
        }
    }
    has_frame_ = true;
    frame_age_.restart();
    update();
}

void LidarView::clearScan()
{
    frame_ = LidarFrame();
    plan_ = PlanningResult();
    has_frame_ = false;
    has_raw_ = false;
    raw_base_points_.clear();
    map_image_ = QImage();
    costmap_image_ = QImage();
    robot_pose_ = navigation::Pose2D();
    update();
}

void LidarView::clearMap()
{
    map_image_ = QImage();
    costmap_image_ = QImage();
    frame_.map = navigation::OccupancyGrid();
    frame_.costmap = navigation::Costmap();
    plan_ = PlanningResult();
    update();
}

void LidarView::setMapVisible(bool visible) { show_map_ = visible; update(); }
void LidarView::setCostmapVisible(bool visible) { show_costmap_ = visible; update(); }
void LidarView::setPathsVisible(bool visible) { show_paths_ = visible; update(); }
void LidarView::setPlan(const PlanningResult& plan)
{
    plan_ = plan;
    plan_age_.restart();
    update();
}

void LidarView::setRawScan(const LaserMeasurement& scan)
{
    raw_base_points_.clear();
    if (scan.numberOfScans <= 0 || scan.numberOfScans > 1000) {
        has_raw_ = false;
        update();
        return;
    }
    const navigation::Pose2D& mount = settings_.deskew.laser_in_base;
    for (int i = 0; i < scan.numberOfScans; ++i) {
        const double range = scan.Data[i].scanDistance * 0.001;
        const double angle = mount.heading + settings_.lidar_angle_sign * scan.Data[i].scanAngle *
            3.14159265358979323846 / 180.0;
        if (!std::isfinite(range) || !std::isfinite(angle) ||
            range < settings_.deskew.min_range || range > settings_.deskew.max_range) continue;
        navigation::Point2D point;
        point.x = mount.x + range * std::cos(angle);
        point.y = mount.y + range * std::sin(angle);
        raw_base_points_.push_back(point);
    }
    has_raw_ = true;
    raw_age_.restart();
    update();
}

void LidarView::setNavigationSettings(const NavigationSettings& settings)
{
    settings_ = settings;
    clearScan();
}

void LidarView::setRobotPose(double x, double y, double heading)
{
    robot_pose_.x = x;
    robot_pose_.y = y;
    robot_pose_.heading = heading;
    update();
}

void LidarView::setRawVisible(bool visible) { show_raw_ = visible; update(); }
void LidarView::setDeskewedVisible(bool visible) { show_deskewed_ = visible; update(); }
void LidarView::setViewRange(double meters) { view_range_ = std::max(0.5, meters); update(); }
void LidarView::setCamera(const QImage& image) { camera_ = image; update(); }
void LidarView::setCameraVisible(bool visible) { show_camera_ = visible; update(); }
void LidarView::setSkeletonPoints(const std::vector<QPointF>& points) { skeleton_points_ = points; update(); }

void LidarView::paintEvent(QPaintEvent*)
{
    QPainter painter(this);
    const ThemeColors& colors = Theme::instance().colors();
    painter.setRenderHint(QPainter::Antialiasing);
    painter.fillRect(rect(), colors.canvasBg);
    if (show_camera_ && !camera_.isNull()) {
        painter.drawImage(rect(), camera_);
    } else {
        const QPointF center(width() / 2.0, height() / 2.0);
        const double scale = std::min(width(), height()) / (2.0 * view_range_);
        const double cosine = std::cos(robot_pose_.heading);
        const double sine = std::sin(robot_pose_.heading);
        const auto screen = [&](const navigation::Point2D& point) {
            const double dx = point.x - robot_pose_.x;
            const double dy = point.y - robot_pose_.y;
            const double forward = cosine * dx + sine * dy;
            const double left = -sine * dx + cosine * dy;
            return QPointF(center.x() - left * scale, center.y() - forward * scale);
        };
        if ((show_map_ && !map_image_.isNull()) || (show_costmap_ && !costmap_image_.isNull())) {
            painter.save();
            if (frame_age_.elapsed() > parameters::display::scan_stale_ms) painter.setOpacity(0.3);
            const QTransform world_to_screen(sine * scale, -cosine * scale,
                -cosine * scale, -sine * scale,
                center.x() - sine * scale * robot_pose_.x + cosine * scale * robot_pose_.y,
                center.y() + cosine * scale * robot_pose_.x + sine * scale * robot_pose_.y);
            painter.setWorldTransform(world_to_screen);
            const navigation::OccupancyGrid& map = frame_.map;
            const QRectF area(map.origin_x, map.origin_y,
                map.width * map.resolution, map.height * map.resolution);
            if (show_map_ && !map_image_.isNull()) painter.drawImage(area, map_image_);
            if (show_costmap_ && !costmap_image_.isNull()) painter.drawImage(area, costmap_image_);
            painter.restore();
        }
        painter.setPen(colors.grid);
        for (int meter = -static_cast<int>(view_range_); meter <= static_cast<int>(view_range_); ++meter) {
            painter.drawLine(QPointF(center.x() + meter * scale, 0), QPointF(center.x() + meter * scale, height()));
            painter.drawLine(QPointF(0, center.y() + meter * scale), QPointF(width(), center.y() + meter * scale));
        }
        if (show_raw_) {
            if (has_raw_ && raw_age_.elapsed() > parameters::display::scan_stale_ms) painter.setOpacity(0.3);
            painter.setPen(Qt::NoPen);
            painter.setBrush(QColor(95, 175, 255));
            // Raw points are in base and require no timestamp or odometry history.
            for (const navigation::Point2D& point : raw_base_points_) {
                painter.drawEllipse(QPointF(center.x() - point.y * scale,
                                           center.y() - point.x * scale), 2.5, 2.5);
            }
            painter.setOpacity(1.0);
        }
        const bool stale = has_frame_ && frame_age_.elapsed() > parameters::display::scan_stale_ms;
        if (show_deskewed_) {
            if (stale) painter.setOpacity(0.3);
            painter.setPen(Qt::NoPen);
            painter.setBrush(colors.point);
            for (const navigation::DeskewedRay& ray : frame_.corrected.rays) {
                if (ray.hit) painter.drawEllipse(screen(ray.endpoint), 1.8, 1.8);
            }
        }
        painter.setOpacity(1.0);
        if (show_paths_) {
            if (plan_age_.isValid() && plan_age_.elapsed() + plan_.plan.milliseconds > settings_.planner.max_plan_age * 1000) {
                painter.setOpacity(0.3);
            }
            const auto draw_path = [&](const navigation::Trajectory& trajectory, const QColor& color, Qt::PenStyle style) {
                painter.setPen(QPen(color, 2, style));
                for (std::size_t i = 1; i < trajectory.states.size(); ++i) {
                    navigation::Point2D previous;
                    previous.x = trajectory.states[i - 1].pose.x;
                    previous.y = trajectory.states[i - 1].pose.y;
                    navigation::Point2D next;
                    next.x = trajectory.states[i].pose.x;
                    next.y = trajectory.states[i].pose.y;
                    painter.drawLine(screen(previous), screen(next));
                }
            };
            draw_path(plan_.plan.reference, colors.robot, Qt::DashLine);
            draw_path(plan_.plan.trajectory, colors.ok, Qt::SolidLine);
            painter.setOpacity(1.0);
        }
        painter.setPen(QPen(colors.robot, 2));
        painter.setBrush(Qt::NoBrush);
        painter.drawEllipse(center, settings_.inflation.robot_radius * scale, settings_.inflation.robot_radius * scale);
        painter.drawLine(center, QPointF(center.x(), center.y() - 0.4 * scale));
        painter.setPen(colors.text);
        painter.drawText(12, 22, "Blue: raw | Theme accent: deskewed | Grid: 1 m | Forward: up");
        painter.drawText(12, 40, "Map: amber occupied | blue-gray free | dark unknown");
        if (show_costmap_) painter.drawText(12, 58, "Inflation: red forbidden | amber soft cost (speed-independent)");
        if (show_paths_) painter.drawText(12, 76, "Intent: dashed accent | Selected prediction: solid green");
        const QString raw_state = !has_raw_ ? "Raw: waiting for lidar packets" :
            QString("Raw: %1 points, age %2 ms").arg(static_cast<int>(raw_base_points_.size())).arg(raw_age_.elapsed());
        const QString deskew_state = !has_frame_ ? "Deskew: waiting for pose coverage" :
            QString("Deskew: %1 points, age %2 ms%3").arg(static_cast<int>(frame_.corrected.rays.size()))
                .arg(frame_age_.elapsed()).arg(stale ? " (stale)" : "");
        painter.drawText(12, height() - 30, raw_state);
        painter.drawText(12, height() - 12, deskew_state);
    }
    painter.setPen(Qt::NoPen);
    painter.setBrush(QColor(255, 100, 100));
    for (const QPointF& point : skeleton_points_) {
        painter.drawEllipse(QPointF((1 - point.x()) * width(), point.y() * height()), 2.0, 2.0);
    }
}
