#include "lidar_view.h"
#include "navigation_worker.h"

#include <QApplication>
#include <QImage>
#include <QThread>
#include <cmath>
#include <iostream>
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
    // More than three seconds of 30 ms telemetry exercises history pruning too.
    for (int i = 0; i < 150; ++i) {
        data.synctimestamp = 1000000 + i * 30000;
        data.EncoderLeft = static_cast<unsigned short>(i * 100);
        data.EncoderRight = static_cast<unsigned short>(i * 100);
        worker.processRobot(data);
    }
    worker.processLidar(scanAt(data.synctimestamp - 15000));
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
    check(hasColor(render(view), QColor(80, 235, 155), QPoint(300, 150)), "Corrected point must render");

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
}

int main(int argc, char** argv)
{
    QApplication app(argc, argv);
    try {
        testRawWithoutOdometry(app.arguments().value(1));
        testMicrosecondDefault();
        testLiveAdapter();
        testMapRendering();
        std::cout << "Raw and deskewed rendering, pending scan, and timing diagnostics checks passed.\n";
    } catch (const std::exception& error) {
        std::cerr << error.what() << '\n';
        return 1;
    }
    return 0;
}
