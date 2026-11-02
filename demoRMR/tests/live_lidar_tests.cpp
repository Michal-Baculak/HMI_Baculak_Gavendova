#include "lidar_view.h"
#include "theme.h"
#include "navigation_worker.h"
#include "velocity_joystick.h"
#include "planning_worker.h"

#include <QApplication>
#include <QImage>
#include <QThread>
#include <QKeyEvent>
#include <QMouseEvent>
#include <cmath>
#include <iostream>
#include <limits>
#include <stdexcept>

namespace {
void check(bool condition, const char* message)
{
    if (!condition) throw std::runtime_error(message);
}

bool hasColor(const QImage& image, const QColor& expected, const QPoint& point)
{
    for (int dx = -3; dx <= 3; ++dx) {
        for (int dy = -3; dy <= 3; ++dy) {
            if (image.pixelColor(point + QPoint(dx, dy)) == expected) return true;
        }
    }
    return false;
}

LaserMeasurement scanAt(std::uint32_t timestamp)
{
    LaserMeasurement scan = {};
    scan.numberOfScans = 1;
    scan.Data[0].timestamp = timestamp;
    scan.Data[0].scanDistance = 2000;
    scan.Data[0].scanAngle = 0;
    return scan;
}

QImage render(LidarView& view)
{
    QImage image(view.size(), QImage::Format_ARGB32);
    image.fill(Qt::transparent);
    view.render(&image);
    return image;
}

void testRawWithoutOdometry(const QString& snapshot)
{
    LidarView view;
    view.resize(600, 450);
    view.setRawScan(scanAt(123));
    // 6 m half-range, forward point at 2 m: center (300,225) -> (300,150).
    QImage image = render(view);
    check(hasColor(image, QColor(95, 175, 255), QPoint(300, 150)),
          "Raw point must render without any odometry or deskewed frame");
    view.setRobotPose(100, -20, 1.5);
    image = render(view);
    check(hasColor(image, QColor(95, 175, 255), QPoint(300, 150)),
          "Raw robot-local points must not be displaced by odometry");
    if (!snapshot.isEmpty()) check(image.save(snapshot), "Save raw-rendering snapshot");
    view.setRawVisible(false);
    check(!hasColor(render(view), QColor(95, 175, 255), QPoint(300, 150)), "Raw visibility toggle");
    view.setRawVisible(true);
    view.clearScan();
    check(!hasColor(render(view), QColor(95, 175, 255), QPoint(300, 150)), "Reset clears old raw points");
}

void testMicrosecondDefault()
{
    NavigationSettings settings;
    check(settings.seconds_per_tick == 0.000001, "Live default must be microseconds");
    NavigationWorker worker;
    int frames = 0;
    LidarFrame frame;
    QObject::connect(&worker, &NavigationWorker::lidarReady,
        [&](const LidarFrame& value) { ++frames; frame = value; });
    TKobukiData data = {};
    const auto host_origin = std::chrono::steady_clock::now().time_since_epoch();
    const qint64 origin_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(host_origin).count();
    // Advance host receive time alongside synthetic acquisition time.
    // More than three seconds of 30 ms telemetry exercises history pruning too.
    for (int i = 0; i < 150; ++i) {
        data.synctimestamp = 1000000 + i * 30000;
        data.EncoderLeft = static_cast<unsigned short>(i * 100);
        data.EncoderRight = static_cast<unsigned short>(i * 100);
        worker.processRobot(data, origin_ns + qint64(i) * 30000000);
    }
    worker.processLidar(scanAt(data.synctimestamp - 15000), origin_ns + 149LL * 30000000);
    check(frames == 1, "30 ms telemetry must retain bracketing poses for deskewing");
    check(std::abs(frame.timestamp - 4.455) < 1e-9, "Acquisition time must be seconds, not 4455 s");
    check(frame.corrected.rays.size() == 1, "Default clock must produce a corrected ray");
}

void testLiveAdapter()
{
    NavigationWorker worker;
    int frames = 0;
    LidarFrame last;
    QString status;
    QObject::connect(&worker, &NavigationWorker::lidarReady, [&](const LidarFrame& frame) { ++frames; last = frame; });
    QObject::connect(&worker, &NavigationWorker::statusUpdated, [&](const QString& value) { status = value; });
    TKobukiData data = {};
    data.synctimestamp = 1000000;
    worker.processRobot(data);
    worker.processLidar(scanAt(1010000));
    check(frames == 0 && status.contains("waiting for newer odometry"), "Scan waits for a bracketing robot sample");
    data.synctimestamp = 1020000;
    data.EncoderLeft = 100;
    data.EncoderRight = 100;
    worker.processRobot(data);
    check(frames == 1, "New robot data must release a pending scan");
    check(last.corrected.rays.size() == 1, "One corrected ray");
    int map_x = 0;
    int map_y = 0;
    check(last.map.worldToCell(last.corrected.rays[0].endpoint.x,
        last.corrected.rays[0].endpoint.y, map_x, map_y), "Mapped endpoint lies inside rolling window");
    check(last.map.cells[map_y * last.map.width + map_x] == navigation::CellState::Occupied,
          "Live deskewed ray must update occupancy map");
    check(std::abs(last.corrected.rays[0].endpoint.x - 2.0042646045) < 1e-8,
          "Packet units and per-beam interpolation");

    LidarView view;
    view.resize(600, 450);
    view.setFrame(last);
    view.setRobotPose(last.reference_pose.x, last.reference_pose.y, last.reference_pose.heading);
    check(hasColor(render(view), Theme::instance().colors().point, QPoint(300, 150)), "Corrected point must render");

    NavigationSettings settings;
    worker.configure(settings);
    frames = 0;
    data = TKobukiData();
    data.synctimestamp = 1000000;
    worker.processRobot(data);
    data.synctimestamp = 1250000;
    worker.processRobot(data);
    worker.processLidar(scanAt(1100000));
    check(frames == 0 && status.contains("interpolation gap"), "Report a clock-scale or dropped-data gap");

    worker.configure(settings);
    worker.processLidar(scanAt(2000000));
    check(status.contains("no odometry received"), "Report missing robot telemetry");
    worker.configure(settings);
    data.synctimestamp = 2000000;
    worker.processRobot(data);
    worker.processLidar(scanAt(1900000));
    check(status.contains("older than pose history"), "Report scans that cannot be interpolated");
}

void testRejectedClockRecovery()
{
    NavigationWorker worker;
    NavigationSnapshot latest;
    int rejected = 0;
    int frames = 0;
    QObject::connect(&worker, &NavigationWorker::snapshotReady,
        [&](const NavigationSnapshot& snapshot) { latest = snapshot; });
    QObject::connect(&worker, &NavigationWorker::timestampRejected,
        [&](const QString&, quint32) { ++rejected; });
    QObject::connect(&worker, &NavigationWorker::lidarReady, [&](const LidarFrame&) { ++frames; });
    TKobukiData data = {};
    data.synctimestamp = 1000000;
    worker.processRobot(data);
    data.synctimestamp = 1030000;
    data.EncoderLeft = data.EncoderRight = 100;
    worker.processRobot(data);
    const auto before = latest.state;
    data.synctimestamp = 1916000000;
    data.EncoderLeft = data.EncoderRight = 30000;
    worker.processRobot(data);
    check(rejected == 1 && latest.state.timestamp == before.timestamp && latest.state.pose.x == before.pose.x,
        "Bad robot timestamp leaves clock, pose and encoder anchor unchanged");
    auto scan = scanAt(1045000);
    scan.numberOfScans = 2;
    scan.Data[1] = scan.Data[0];
    scan.Data[1].timestamp = 1916000000;
    worker.processLidar(scan);
    check(rejected == 2 && frames == 0, "One bad beam rejects the whole packet without publishing");
    data.synctimestamp = 1060000;
    data.EncoderLeft = data.EncoderRight = 200;
    worker.processRobot(data);
    check(std::abs(latest.state.timestamp - 0.06) < 1e-9 && latest.state.pose.x > before.pose.x &&
        latest.state.pose.x < 0.02, "Next normal sample resumes odometry without a reset or pose jump");
    worker.processLidar(scanAt(1045000));
    check(frames == 1, "Deskewing resumes automatically after rejected timestamps");
}

void testDeviceClockRestart(std::uint32_t original_counter, std::uint32_t restarted_counter)
{
    NavigationWorker worker;
    NavigationSnapshot latest;
    int resets = 0;
    int frames = 0;
    QObject::connect(&worker, &NavigationWorker::snapshotReady,
        [&](const NavigationSnapshot& snapshot) { latest = snapshot; });
    QObject::connect(&worker, &NavigationWorker::acquisitionClockReset, [&](quint64) { ++resets; });
    QObject::connect(&worker, &NavigationWorker::lidarReady, [&](const LidarFrame&) { ++frames; });
    const qint64 host = 100000000000LL;
    TKobukiData data = {};
    data.synctimestamp = original_counter;
    worker.processRobot(data, host);
    data.synctimestamp += 30000;
    data.EncoderLeft = data.EncoderRight = 100;
    worker.processRobot(data, host + 30000000);
    worker.processLidar(scanAt(original_counter + 15000), host + 30000000);
    check(frames == 1 && latest.costmap, "Pre-restart map is populated");
    const auto pose = latest.state.pose;
    // A zero packet on its own must not trigger recovery.
    data.synctimestamp = 0;
    worker.processRobot(data, host + 60000000);
    check(resets == 0, "An isolated zero timestamp cannot reset navigation");
    data.synctimestamp = original_counter + 90000;
    worker.processRobot(data, host + 90000000);
    check(resets == 0, "Normal data cancels restart confirmation");
    for (int i = 0; i < 5; ++i) {
        data.synctimestamp = restarted_counter + i * 30000;
        data.EncoderLeft = data.EncoderRight = static_cast<unsigned short>(30000 + i * 100);
        worker.processRobot(data, host + 120000000 + qint64(i) * 30000000);
        if (i < 4) check(resets == 0, "Restart requires five coherent robot timestamps");
    }
    check(resets == 1 && latest.generation == 1 && latest.has_odometry && !latest.costmap,
        "Confirmed reset changes generation and invalidates old map");
    check(std::abs(latest.state.pose.x - pose.x) < 1e-9 && latest.state.linear_velocity == 0,
        "Clock restart preserves last pose without integrating reset encoders");
    worker.processLidar(scanAt(original_counter + 105000), host + 250000000);
    check(frames == 1 && !latest.costmap, "Delayed old-epoch scan cannot repopulate the reset map");
    const auto before = latest.state.timestamp;
    data.synctimestamp += 30000;
    data.EncoderLeft += 100;
    data.EncoderRight += 100;
    worker.processRobot(data, host + 270000000);
    worker.processLidar(scanAt(data.synctimestamp - 15000), host + 270000000);
    check(frames == 2 && latest.costmap && latest.state.timestamp > before,
        "Deskewing and map publication resume in the new clock epoch");
}

void testCounterRollover()
{
    NavigationWorker worker;
    NavigationSnapshot latest;
    int resets = 0;
    QObject::connect(&worker, &NavigationWorker::snapshotReady,
        [&](const NavigationSnapshot& snapshot) { latest = snapshot; });
    QObject::connect(&worker, &NavigationWorker::acquisitionClockReset, [&](quint64) { ++resets; });
    TKobukiData data = {};
    const qint64 host = 100000000000LL;
    data.synctimestamp = 0xffff0000u;
    worker.processRobot(data, host);
    data.synctimestamp += 30000u;
    data.EncoderLeft = data.EncoderRight = 100;
    worker.processRobot(data, host + 30000000);
    data.synctimestamp += 60000u; // Natural uint32 rollover.
    data.EncoderLeft = data.EncoderRight = 200;
    worker.processRobot(data, host + 90000000);
    check(resets == 0 && latest.generation == 0 && std::abs(latest.state.timestamp - 0.09) < 1e-9,
        "Natural counter rollover is continuous and does not reset navigation");
    check(latest.state.pose.x > 0.01, "Rollover retains encoder continuity");
}

void testNoReturnClearing()
{
    NavigationWorker worker;
    int frames = 0;
    LidarFrame last;
    QObject::connect(&worker, &NavigationWorker::lidarReady,
        [&](const LidarFrame& frame) { ++frames; last = frame; });
    TKobukiData data = {};
    data.synctimestamp = 1000000;
    worker.processRobot(data);
    data.synctimestamp = 1030000;
    worker.processRobot(data);
    auto scan = scanAt(1015000);
    scan.numberOfScans = 5;
    for (int i = 1; i < 5; ++i) scan.Data[i] = scan.Data[0];
    scan.Data[0].scanDistance = 0; // Explicit RPLIDAR no-return.
    scan.Data[1].scanAngle = 90;
    scan.Data[1].scanDistance = 800;
    scan.Data[2].scanAngle = 180;
    scan.Data[2].scanDistance = std::numeric_limits<float>::infinity();
    scan.Data[3].scanAngle = 270;
    scan.Data[3].scanDistance = -1; // Corrupt/invalid, not a no-return.
    scan.Data[4].scanAngle = 45;
    scan.Data[4].scanDistance = std::numeric_limits<float>::quiet_NaN();
    worker.processLidar(scan);
    check(frames == 1 && last.corrected.rays.size() == 3, "Only explicit no-returns become clearing rays");
    check(!last.corrected.rays[0].hit && last.corrected.rays[1].hit && !last.corrected.rays[2].hit,
        "No-return endpoints never become obstacle hits");
    check(std::abs(last.corrected.rays[0].endpoint.x - 2.0) < 1e-9, "No-return clearing range is 2 m");
    const auto cell = [&](double x, double y) {
        int column = 0, row = 0;
        check(last.map.worldToCell(x, y, column, row), "Clearing test point is inside map");
        return last.map.cells[row * last.map.width + column];
    };
    check(cell(1, 0) == navigation::CellState::Free && cell(2, 0) == navigation::CellState::Free,
        "No-return ray clears its path including the endpoint");
    check(cell(2.3, 0) == navigation::CellState::Unknown, "No-return ray does not clear past 2 m");
    check(cell(0, -0.8) == navigation::CellState::Occupied, "Real hit is still occupied");
    check(cell(0, -1.5) == navigation::CellState::Unknown, "Real hit does not clear behind its obstacle");
    check(cell(0, 1) == navigation::CellState::Unknown, "Invalid negative reading does not clear space");

    scan = scanAt(1025000);
    scan.numberOfScans = 2;
    scan.Data[0].scanDistance = 0;
    scan.Data[1] = scan.Data[0];
    scan.Data[1].scanDistance = 1000;
    worker.processLidar(scan);
    check(frames == 2 && cell(1, 0) == navigation::CellState::Occupied,
        "Real obstacle wins over overlapping no-return clearing in the same scan");

    NavigationSettings settings;
    settings.deskew.clear_no_return = false;
    worker.configure(settings);
    data.synctimestamp = 1000000;
    worker.processRobot(data);
    data.synctimestamp = 1030000;
    worker.processRobot(data);
    scan = scanAt(1015000);
    scan.Data[0].scanDistance = 0;
    worker.processLidar(scan);
    check(frames == 2, "No-return interpretation can be disabled in parameters");
}

void testMapRendering()
{
    LidarView view;
    view.resize(600, 450);
    LidarFrame frame;
    frame.map.width = 2;
    frame.map.height = 2;
    frame.map.resolution = 1;
    frame.map.origin_x = 1;
    frame.map.origin_y = 1;
    frame.map.cells = {navigation::CellState::Occupied, navigation::CellState::Free,
        navigation::CellState::Unknown, navigation::CellState::Unknown};
    view.setFrame(frame);
    // Occupied cell centered at odom (1.5, 1.5), with forward up and left to screen left.
    const QPoint occupied_pixel(244, 169);
    check(hasColor(render(view), QColor(230, 190, 110), occupied_pixel), "Map cell transform and color");
    view.setMapVisible(false);
    check(!hasColor(render(view), QColor(230, 190, 110), occupied_pixel), "Map visibility toggle");
    view.setMapVisible(true);
    view.clearMap();
    check(!hasColor(render(view), QColor(230, 190, 110), occupied_pixel), "Map-only reset clears rendering");
}

void testJoystick()
{
    VelocityJoystick joystick;
    joystick.resize(200, 200);
    double forward = 0;
    double turn = 0;
    QObject::connect(&joystick, &VelocityJoystick::velocityChanged,
        [&](double v, double w) { forward = v; turn = w; });
    QMouseEvent press(QEvent::MouseButtonPress, QPointF(100, 24), Qt::LeftButton,
                      Qt::LeftButton, Qt::NoModifier);
    QApplication::sendEvent(&joystick, &press);
    check(std::abs(forward - 1) < 1e-9 && std::abs(turn) < 1e-9, "Joystick forward input");
    QMouseEvent move(QEvent::MouseMove, QPointF(176, 100), Qt::NoButton,
                     Qt::LeftButton, Qt::NoModifier);
    QApplication::sendEvent(&joystick, &move);
    check(std::abs(forward) < 1e-9 && std::abs(turn + 1) < 1e-9, "Joystick right turn sign");
    QMouseEvent outside(QEvent::MouseMove, QPointF(-200, -200), Qt::NoButton,
                        Qt::LeftButton, Qt::NoModifier);
    QApplication::sendEvent(&joystick, &outside);
    check(forward > 0 && turn > 0 && std::hypot(forward, turn) <= 1.000000001,
          "Joystick deflection is bounded outside the circle");
    QMouseEvent release(QEvent::MouseButtonRelease, QPointF(-200, -200), Qt::LeftButton,
                        Qt::NoButton, Qt::NoModifier);
    QApplication::sendEvent(&joystick, &release);
    check(forward == 0 && turn == 0, "Releasing joystick requests stop");
    QApplication::sendEvent(&joystick, &press);
    QKeyEvent escape(QEvent::KeyPress, Qt::Key_Escape, Qt::NoModifier);
    QApplication::sendEvent(&joystick, &escape);
    check(forward == 0 && turn == 0, "Escape requests stop");
    QApplication::sendEvent(&joystick, &press);
    QEvent deactivate(QEvent::WindowDeactivate);
    QApplication::sendEvent(&joystick, &deactivate);
    check(forward == 0 && turn == 0, "Window deactivation requests stop");
}

void testPlanningWorkerAndPaths()
{
    navigation::OccupancyGrid map;
    map.width = 100;
    map.height = 100;
    map.resolution = 0.1;
    map.origin_x = -5;
    map.origin_y = -5;
    map.cells.assign(10000, navigation::CellState::Free);
    PlanningRequest request;
    request.snapshot.has_odometry = true;
    request.snapshot.generation = 7;
    request.snapshot.costmap = std::make_shared<const navigation::Costmap>(navigation::CostmapBuilder().build(map));
    request.intent.linear = 0.5;
    request.dwa.horizon = 1;
    request.dwa.pose_lookahead = 1;
    request.control_epoch = 42;
    PlanningWorker worker;
    PlanningResult result;
    int results = 0;
    QObject::connect(&worker, &PlanningWorker::planReady, [&](const PlanningResult& value) { result = value; ++results; });
    worker.makePlan(request);
    check(results == 1 && result.plan.status == navigation::PlanStatus::Valid, "Planner worker returns feasible path");
    check(result.plan.reason == "DWA direct velocity assistance" && result.plan.trajectory.states.size() == 11,
          "Preview worker uses DWA configuration, not beam search");
    check(result.control_epoch == 42 && result.map_generation == 7, "Planner preserves invalidation metadata");
    request.controller = navigation::ControllerKind::Mppi;
    request.mppi.samples = 32;
    request.mppi.time_budget_ms = 0;
    worker.makePlan(request);
    check(results == 2 && result.plan.status == navigation::PlanStatus::Valid && result.evaluated_samples > 0,
          "Same worker interface supports MPPI preview");
    request.snapshot.costmap.reset();
    worker.makePlan(request);
    check(results == 3 && result.plan.trajectory.states.empty(), "Missing map returns no executable trajectory");

    LidarView view;
    view.resize(600, 450);
    navigation::RobotState first;
    first.pose.x = 1;
    first.pose.y = 1.5;
    navigation::RobotState second = first;
    second.pose.x = 2;
    second.timestamp = 1;
    result.plan.trajectory.states = {first, second};
    result.plan.milliseconds = 0;
    view.setPlan(result);
    check(hasColor(render(view), Theme::instance().colors().ok, QPoint(244, 169)), "Replanned trajectory overlay");
    view.setPathsVisible(false);
    check(!hasColor(render(view), Theme::instance().colors().ok, QPoint(244, 169)), "Path visibility toggle");

    NavigationWorker navigation_worker;
    NavigationSnapshot snapshot;
    QObject::connect(&navigation_worker, &NavigationWorker::snapshotReady,
        [&](const NavigationSnapshot& value) { snapshot = value; });
    navigation_worker.configure(NavigationSettings());
    check(snapshot.generation == 1 && !snapshot.costmap && !snapshot.has_odometry, "Config resets navigation snapshot");
    TKobukiData data = {};
    data.synctimestamp = 1000000;
    navigation_worker.processRobot(data);
    check(snapshot.has_odometry && snapshot.generation == 1, "Odometry snapshot becomes available");
    navigation_worker.clearMap();
    check(snapshot.generation == 2 && snapshot.has_odometry && !snapshot.costmap,
          "Map reset invalidates planning generation while retaining odometry");
}
}

int main(int argc, char** argv)
{
    QApplication app(argc, argv);
    Theme::instance().load();
    try {
        testRawWithoutOdometry(app.arguments().value(1));
        testMicrosecondDefault();
        testLiveAdapter();
        testRejectedClockRecovery();
        testDeviceClockRestart(100000000u, 20587u); // Reset looks backward after unwrapping.
        testDeviceClockRestart(3000000000u, 20587u); // Same reset looks forward after unwrapping.
        testDeviceClockRestart(3000000000u, 15000000u); // First received packet is 15 s into the new epoch.
        testDeviceClockRestart(500000u, 20587u); // Short reset stays inside the clock-skew allowance.
        testCounterRollover();
        testNoReturnClearing();
        testMapRendering();
        testJoystick();
        testPlanningWorkerAndPaths();
        std::cout << "Raw and deskewed rendering, pending scan, and timing diagnostics checks passed.\n";
    } catch (const std::exception& error) {
        std::cerr << error.what() << '\n';
        return 1;
    }
    return 0;
}
