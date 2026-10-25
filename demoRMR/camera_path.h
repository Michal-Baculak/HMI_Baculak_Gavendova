#pragma once

#include "navigation/trajectory_planner.hpp"
#include <QPointF>
#include <QRectF>
#include <QVector>

struct CameraTrack {
    QVector<QPointF> left;
    QVector<QPointF> right;
};

// Schematic ground-plane perspective, not a calibrated camera projection.
CameraTrack projectCameraTrack(const navigation::Trajectory& path,
    const navigation::Pose2D& robot_pose, const QRectF& viewport, double half_width);
