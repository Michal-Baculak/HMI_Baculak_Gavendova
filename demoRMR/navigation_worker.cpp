#include "navigation_worker.h"

#include <QTimer>
#include <algorithm>
#include <cmath>
#include <limits>
#include <utility>
#include <stdexcept>

namespace {
const double pi = 3.14159265358979323846;
const std::size_t max_pending_scans = parameters::timing::pending_scan_limit;
const std::chrono::milliseconds max_scan_wait(parameters::timing::pending_scan_wait_ms);
std::chrono::steady_clock::time_point receiveTime(qint64 nanoseconds)
{
    if (nanoseconds == 0) return std::chrono::steady_clock::now();
    return std::chrono::steady_clock::time_point(std::chrono::duration_cast<std::chrono::steady_clock::duration>(
        std::chrono::nanoseconds(nanoseconds)));
}
}

NavigationWorker::NavigationWorker(QObject* parent)
    : QObject(parent), clock_(settings_.seconds_per_tick),
      odometry_(settings_.odometry), deskewer_(settings_.deskew), mapper_(settings_.mapping),
      costmap_builder_(settings_.inflation)
{
}

void NavigationWorker::start()
{
    QTimer* timer = new QTimer(this);
    connect(timer, &QTimer::timeout, this, &NavigationWorker::processPendingScans);
    timer->start(parameters::timing::scan_retry_ms);
    emit statusUpdated("Waiting for odometry and lidar (timestamps: microseconds)");
}

void NavigationWorker::configure(const NavigationSettings& settings)
{
    // Construct before replacing live state so an invalid configuration is atomic.
    try {
        navigation::TimestampConverter clock(settings.seconds_per_tick);
        navigation::Odometry odometry(settings.odometry);
        navigation::ScanDeskewer deskewer(settings.deskew);
        navigation::LocalMapper mapper(settings.mapping);
        navigation::CostmapBuilder costmap_builder(settings.inflation);
        auto controller = navigation::createController(settings.controller, settings.dwa, settings.mppi, settings.planner);
        if (!navigation::validLimits(settings.motion)) throw std::invalid_argument("Invalid motion limits");
        if (settings.lidar_angle_sign != 1.0 && settings.lidar_angle_sign != -1.0) {
            emit statusUpdated("Invalid lidar angle direction");
            return;
        }
        settings_ = settings;
        clock_ = clock;
        odometry_ = odometry;
        deskewer_ = deskewer;
        mapper_ = std::move(mapper);
        costmap_builder_ = costmap_builder;
    } catch (const std::exception& error) {
        emit statusUpdated(QString("Invalid navigation settings: %1").arg(error.what()));
        return;
    }
    poses_.clear();
    pending_.clear();
    dropped_scans_ = 0;
    last_published_time_ = -1e100;
    robot_interval_ = 0.0;
    robot_clock_rejected_ = false;
    clock_reset_samples_ = 0;
    const quint64 generation = snapshot_.generation + 1;
    snapshot_ = NavigationSnapshot();
    snapshot_.generation = generation;
    emit snapshotReady(snapshot_);
    emit displayReset();
    emit positionUpdated(0, 0, 0);
    emit statusUpdated("Navigation reset; waiting for fresh odometry and lidar");
}

void NavigationWorker::processRobot(const TKobukiData& data, qint64 received_ns)
{
    const auto processing_started = std::chrono::steady_clock::now();
    navigation::WheelSample sample;
    navigation::TimestampConverter candidate_clock = clock_;
    const double received = std::chrono::duration<double>(receiveTime(received_ns).time_since_epoch()).count();
    bool clock_valid = candidate_clock.toSecondsChecked(data.synctimestamp, received, sample.timestamp) &&
        (!odometry_.initialized() || sample.timestamp > odometry_.state().timestamp);
    if (!clock_valid && recoverClockReset(data.synctimestamp, received)) {
        candidate_clock = clock_;
        clock_valid = candidate_clock.toSecondsChecked(data.synctimestamp, received, sample.timestamp);
    }
    if (!clock_valid) {
        robot_clock_rejected_ = true;
        emit timestampRejected("robot", data.synctimestamp);
        emit statusUpdated("Rejected robot clock discontinuity; waiting for valid data or confirmation of a device clock restart");
        return;
    }
    clock_reset_samples_ = 0;
    sample.left_encoder = data.EncoderLeft;
    sample.right_encoder = data.EncoderRight;
    sample.has_gyro_heading = true;
    sample.gyro_heading = data.GyroAngle * pi / 18000.0;
    const bool had_previous = odometry_.initialized();
    const double previous_time = odometry_.state().timestamp;
    if (!odometry_.update(sample)) {
        emit timestampRejected("robot", data.synctimestamp);
        emit statusUpdated(QString("Rejected robot timestamp %1 (raw %2); check acquisition clock")
            .arg(sample.timestamp, 0, 'f', 3).arg(data.synctimestamp));
        return;
    }
    clock_ = candidate_clock;
    if (robot_clock_rejected_) {
        robot_clock_rejected_ = false;
        emit statusUpdated("Robot clock recovered; odometry and deskewing resumed");
    }
    poses_.add(odometry_.state());
    mapper_.expire(sample.timestamp);
    if (had_previous) robot_interval_ = sample.timestamp - previous_time;
    snapshot_.state = odometry_.state();
    snapshot_.robot_received = receiveTime(received_ns);
    snapshot_.odometry_queue_ms = std::chrono::duration<double, std::milli>(
        processing_started - snapshot_.robot_received).count();
    snapshot_.has_odometry = true;
    emit snapshotReady(snapshot_);
    const navigation::Pose2D& pose = odometry_.state().pose;
    emit positionUpdated(pose.x, pose.y, pose.heading);
    processPendingScans();
}

bool NavigationWorker::recoverClockReset(quint32 raw, double received)
{
    // Called when a robot sample fails clock consistency or monotonicity.
    // Confirm a coherent replacement epoch in the raw robot counter itself.
    // Signed wraparound interpretation cannot tell us the direction of a reset,
    // and the first received packet need not be near zero after a device restart.
    // Normal uint32 rollover already passes the converter and never comes here.
    if (!odometry_.initialized()) {
        clock_reset_samples_ = 0;
        return false;
    }
    const double host_delta = received - clock_reset_received_;
    const double clock_delta = (static_cast<double>(raw) - clock_reset_raw_) * settings_.seconds_per_tick;
    const bool progressing = clock_reset_samples_ > 0 && host_delta > 0 && host_delta <= parameters::timing::clock_reset_max_interval &&
        clock_delta > 0 && clock_delta <= parameters::timing::clock_reset_max_interval && std::abs(clock_delta - host_delta) <= parameters::timing::clock_reset_jitter;
    clock_reset_samples_ = progressing ? clock_reset_samples_ + 1 : 1;
    clock_reset_raw_ = raw;
    clock_reset_received_ = received;
    if (clock_reset_samples_ < parameters::timing::clock_reset_samples) return false;

    const auto last_pose = odometry_.state().pose;
    clock_.reset();
    odometry_.reset(last_pose); // Re-seed encoders; never integrate across epochs.
    poses_.clear();
    pending_.clear();
    mapper_ = navigation::LocalMapper(settings_.mapping);
    last_published_time_ = -1e100;
    robot_interval_ = 0;
    const quint64 generation = snapshot_.generation + 1;
    snapshot_ = NavigationSnapshot();
    snapshot_.generation = generation;
    emit acquisitionClockReset(generation);
    emit snapshotReady(snapshot_);
    emit displayReset();
    emit mapCleared();
    emit statusUpdated("Confirmed device clock restart; stopped control and rebuilding pose history and map");
    return true;
}

void NavigationWorker::processLidar(const LaserMeasurement& data, qint64 received_ns)
{
    if (data.numberOfScans <= 0 || data.numberOfScans > 1000) {
        emit statusUpdated("Rejected invalid lidar packet length");
        return;
    }
    PendingScan pending;
    pending.received = receiveTime(received_ns);
    const double received = std::chrono::duration<double>(pending.received.time_since_epoch()).count();
    navigation::TimestampConverter candidate_clock = clock_;
    pending.scan.beams.reserve(data.numberOfScans);
    for (int i = 0; i < data.numberOfScans; ++i) {
        const LaserData& input = data.Data[i];
        navigation::LaserBeam beam;
        if (!candidate_clock.toSecondsChecked(input.timestamp, received, beam.timestamp)) {
            emit timestampRejected("lidar", input.timestamp);
            emit statusUpdated("Rejected lidar packet with an implausible acquisition timestamp");
            return; // Do not let a rejected packet modify the shared clock.
        }
        beam.range = input.scanDistance * 0.001;
        beam.angle = settings_.lidar_angle_sign * input.scanAngle * pi / 180.0;
        const bool no_return = input.scanDistance == 0 ||
            (std::isinf(input.scanDistance) && input.scanDistance > 0);
        if (settings_.deskew.clear_no_return && no_return) {
            beam.range = settings_.deskew.no_return_range;
            beam.hit = false;
        }
        pending.scan.beams.push_back(beam);
    }
    clock_ = candidate_clock;
    if (pending_.size() == max_pending_scans) {
        pending_.pop_front();
        ++dropped_scans_;
    }
    pending_.push_back(std::move(pending));
    processPendingScans();
}

void NavigationWorker::processPendingScans()
{
    const auto now = std::chrono::steady_clock::now();
    for (auto item = pending_.begin(); item != pending_.end();) {
        LidarFrame frame;
        const navigation::DeskewStatus status = deskewer_.deskew(item->scan, poses_, frame.corrected);
        QString missing_reason;
        if (status == navigation::DeskewStatus::MissingPose) {
            double scan_start = std::numeric_limits<double>::infinity();
            double scan_end = -std::numeric_limits<double>::infinity();
            for (const navigation::LaserBeam& beam : item->scan.beams) {
                scan_start = std::min(scan_start, beam.timestamp);
                scan_end = std::max(scan_end, beam.timestamp);
            }
            double oldest = 0;
            double newest = 0;
            if (!poses_.timeRange(oldest, newest)) missing_reason = "no odometry received";
            else {
                const QString reason = scan_start < oldest ? "scan older than pose history" :
                    scan_end > newest ? "waiting for newer odometry" : QString("odometry interpolation gap exceeds %1 s").arg(parameters::timing::pose_interpolation_gap);
                missing_reason = QString("%1; scan [%2, %3], odom [%4, %5], robot dt %6 s")
                    .arg(reason).arg(scan_start, 0, 'f', 3).arg(scan_end, 0, 'f', 3)
                    .arg(oldest, 0, 'f', 3).arg(newest, 0, 'f', 3).arg(robot_interval_, 0, 'f', 4);
            }
        }
        if (status == navigation::DeskewStatus::MissingPose && now - item->received < max_scan_wait) {
            emit statusUpdated(QString("Deskew waiting: %1; dropped %2").arg(missing_reason).arg(dropped_scans_));
            ++item;
            continue;
        }
        if (status != navigation::DeskewStatus::Success) {
            ++dropped_scans_;
            emit statusUpdated(QString("Dropped lidar scan: %1; total %2")
                .arg(status == navigation::DeskewStatus::MissingPose ? missing_reason : "no valid returns")
                .arg(dropped_scans_));
            item = pending_.erase(item);
            continue;
        }

        frame.timestamp = -std::numeric_limits<double>::infinity();
        for (const navigation::DeskewedRay& ray : frame.corrected.rays) {
            frame.timestamp = std::max(frame.timestamp, ray.timestamp);
        }
        poses_.poseAt(frame.timestamp, frame.reference_pose);
        if (frame.timestamp > last_published_time_) {
            // Raw comparison freezes all beams at the last valid beam's pose.
            const double c = std::cos(frame.reference_pose.heading);
            const double s = std::sin(frame.reference_pose.heading);
            const navigation::Pose2D& mount = settings_.deskew.laser_in_base;
            const double origin_x = frame.reference_pose.x + c * mount.x - s * mount.y;
            const double origin_y = frame.reference_pose.y + s * mount.x + c * mount.y;
            for (const navigation::LaserBeam& beam : item->scan.beams) {
                if (!std::isfinite(beam.range) || !std::isfinite(beam.angle) ||
                    beam.range < settings_.deskew.min_range || beam.range > settings_.deskew.max_range) continue;
                const double angle = frame.reference_pose.heading + mount.heading + beam.angle;
                navigation::Point2D point;
                point.x = origin_x + beam.range * std::cos(angle);
                point.y = origin_y + beam.range * std::sin(angle);
                frame.raw_points.push_back(point);
            }
            last_published_time_ = frame.timestamp;
            const auto map_started = std::chrono::steady_clock::now();
            mapper_.integrate(frame.corrected, odometry_.state().pose);
            frame.map = mapper_.snapshot();
            frame.costmap = costmap_builder_.build(frame.map);
            snapshot_.costmap = std::make_shared<const navigation::Costmap>(frame.costmap);
            snapshot_.map_build_ms = std::chrono::duration<double, std::milli>(
                std::chrono::steady_clock::now() - map_started).count();
            snapshot_.lidar_received = item->received;
            emit snapshotReady(snapshot_);
            emit lidarReady(frame);
            emit statusUpdated(QString("Deskew + map + costmap active: %1 rays, t=%2 s, dropped %3")
                .arg(static_cast<int>(frame.corrected.rays.size())).arg(frame.timestamp, 0, 'f', 3)
                .arg(dropped_scans_));
        }
        item = pending_.erase(item);
    }
}

void NavigationWorker::clearMap()
{
    mapper_.clear();
    ++snapshot_.generation;
    snapshot_.costmap.reset();
    snapshot_.lidar_received = std::chrono::steady_clock::time_point();
    emit snapshotReady(snapshot_);
    emit mapCleared();
    emit statusUpdated("Map cleared; odometry retained");
}
