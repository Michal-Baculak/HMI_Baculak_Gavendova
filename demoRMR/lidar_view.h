#pragma once

#include "navigation_worker.h"
#include "planning_worker.h"
#include <QElapsedTimer>
#include <QImage>
#include <QWidget>

class LidarView : public QWidget {
public:
    explicit LidarView(QWidget* parent = nullptr);
    void setFrame(const LidarFrame& frame);
    void setRawScan(const LaserMeasurement& scan);
    void setNavigationSettings(const NavigationSettings& settings);
    void clearScan();
    void clearMap();
    void setMapVisible(bool visible);
    void setCostmapVisible(bool visible);
    void setPlan(const PlanningResult& plan);
    void setPathsVisible(bool visible);
    void setRobotPose(double x, double y, double heading);
    void setRawVisible(bool visible);
    void setDeskewedVisible(bool visible);
    void setViewRange(double meters);
    void setCamera(const QImage& image);
    void setCameraVisible(bool visible);
    void setSkeletonPoints(const std::vector<QPointF>& points);

protected:
    void paintEvent(QPaintEvent* event) override;

private:
    LidarFrame frame_;
    navigation::Pose2D robot_pose_;
    QElapsedTimer frame_age_;
    QElapsedTimer raw_age_;
    NavigationSettings settings_;
    std::vector<navigation::Point2D> raw_base_points_;
    bool has_raw_ = false;
    bool has_frame_ = false;
    bool show_raw_ = true;
    bool show_deskewed_ = true;
    bool show_camera_ = false;
    double view_range_ = parameters::display::lidar_half_range;
    QImage camera_;
    QImage map_image_;
    QImage costmap_image_;
    bool show_map_ = true;
    bool show_costmap_ = true;
    bool show_paths_ = true;
    PlanningResult plan_;
    QElapsedTimer plan_age_;
    std::vector<QPointF> skeleton_points_;
};
