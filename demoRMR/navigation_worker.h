#pragma once

#include "librobot.h"
#include "navigation/odometry.hpp"
#include "navigation/scan_deskewer.hpp"
#include "navigation/timestamp_converter.hpp"
#include "navigation/local_mapper.hpp"
#include "navigation/costmap.hpp"
#include "navigation/trajectory_planner.hpp"
#include "navigation/controller_selection.hpp"

#include <QObject>
#include <QString>
#include <chrono>
#include <deque>
#include <memory>

struct NavigationSettings {
    NavigationSettings()
    {
        // Live tuning accepted on 2026-10-24. The settings dialog reads this preset.
        odometry.left_meters_per_tick = 0.00008529209;
        odometry.right_meters_per_tick = 0.00008529209;
        mapping.observation_lifetime = 4.9;
        inflation.robot_radius = 0.12;
        inflation.hard_margin = 0.0;
        inflation.soft_inflation = 0.0;
        planner.slow_cost = 0.99;
        planner.fast_cost = 0.35;
        mppi.horizon = 2.0;
        mppi.pose_lookahead = 1.0;
        mppi.samples = 1024;
        mppi.temperature = 0.10;
        mppi.linear_noise = 0.20;
        mppi.position_weight = 1.0;
        mppi.heading_weight = 1.0;
        mppi.speed_weight = 1.0;
        mppi.smooth_weight = 6.0;
        motion.max_forward = 1.0;
        motion.max_wheel_speed = 0.7;
        motion.max_angular = 1.5;
        motion.acceleration = 1.0;
    }
    // Shared acquisition clock uses microseconds, verified on the live setup.
    double seconds_per_tick = 0.000001;
    double lidar_angle_sign = -1.0;
    navigation::OdometryConfig odometry;
    navigation::DeskewConfig deskew;
    navigation::MapperConfig mapping;
    navigation::CostmapConfig inflation;
    navigation::PlannerConfig planner;
    navigation::DwaConfig dwa;
    navigation::MppiConfig mppi;
    navigation::ControllerKind controller = navigation::ControllerKind::Mppi;
    navigation::MotionLimits motion;
};

struct NavigationSnapshot {
    navigation::RobotState state;
    std::shared_ptr<const navigation::Costmap> costmap;
    std::chrono::steady_clock::time_point robot_received;
    std::chrono::steady_clock::time_point lidar_received;
    quint64 generation = 0;
    bool has_odometry = false;
    double odometry_queue_ms = 0;
    double map_build_ms = 0;
};

struct LidarFrame {
    navigation::DeskewedScan corrected;
    std::vector<navigation::Point2D> raw_points;
    navigation::Pose2D reference_pose;
    double timestamp = 0.0;
    navigation::OccupancyGrid map;
    navigation::Costmap costmap;
};

Q_DECLARE_METATYPE(TKobukiData)
Q_DECLARE_METATYPE(LaserMeasurement)
Q_DECLARE_METATYPE(NavigationSettings)
Q_DECLARE_METATYPE(LidarFrame)
Q_DECLARE_METATYPE(NavigationSnapshot)

// Owns all navigation state on one QThread. Hardware callbacks only enqueue data.
class NavigationWorker : public QObject {
    Q_OBJECT
public:
    explicit NavigationWorker(QObject* parent = nullptr);

public slots:
    void start();
    void configure(const NavigationSettings& settings);
    void processRobot(const TKobukiData& data, qint64 received_ns = 0);
    void processLidar(const LaserMeasurement& data, qint64 received_ns = 0);
    void clearMap();

signals:
    void positionUpdated(double x, double y, double heading);
    void lidarReady(const LidarFrame& frame);
    void statusUpdated(const QString& text);
    void displayReset();
    void mapCleared();
    void snapshotReady(const NavigationSnapshot& snapshot);
    void timestampRejected(const QString& stream, quint32 raw);
    void acquisitionClockReset(quint64 generation);

private slots:
    void processPendingScans();

private:
    struct PendingScan {
        navigation::RawScan scan;
        std::chrono::steady_clock::time_point received;
    };

    NavigationSettings settings_;
    navigation::TimestampConverter clock_;
    navigation::Odometry odometry_;
    navigation::PoseHistory poses_;
    navigation::ScanDeskewer deskewer_;
    navigation::LocalMapper mapper_;
    navigation::CostmapBuilder costmap_builder_;
    std::deque<PendingScan> pending_;
    double last_published_time_ = -1e100;
    unsigned dropped_scans_ = 0;
    double robot_interval_ = 0.0;
    bool robot_clock_rejected_ = false;
    int clock_reset_samples_ = 0;
    quint32 clock_reset_raw_ = 0;
    double clock_reset_received_ = 0;
    bool recoverClockReset(quint32 raw, double received);
    NavigationSnapshot snapshot_;
};
