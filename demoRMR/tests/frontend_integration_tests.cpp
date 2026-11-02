#include "mainwindow.h"
#include "connectionwindow.h"
#include "camerawindow.h"
#include "theme.h"
#include "camera_path.h"
#include <QApplication>
#include <QCheckBox>
#include <QDir>
#include <QFontDatabase>
#include <QPushButton>
#include <QSettings>
#include <QEventLoop>
#include <QTimer>
#include <cmath>
#include <iostream>
#include <stdexcept>

void check(bool condition, const char* message)
{
    if (!condition) throw std::runtime_error(message);
}

// Exercise the real frontend renderer without opening robot sockets.
struct RobotSnapshotTestAccess {
    static bool assistanceEnabled(robot& instance)
    {
        std::lock_guard<std::mutex> lock(instance.control_mutex_);
        return instance.assisted_control_enabled_;
    }
    static bool gesturesEnabled(robot& instance)
    {
        std::lock_guard<std::mutex> lock(instance.control_mutex_);
        return instance.gesture_control_enabled_;
    }
};

class FrontendIntegrationTestAccess {
public:
    static void connectDisplay(MainWindow& window)
    {
        window.m_connected = true;
        window.m_commState = MainWindow::CommWaiting;
        window.setUiValues(10, 20, 0);
    }
    static void showFrame(MainWindow& window, const LidarFrame& frame) { window.paintDeskewedLidar(frame); }
    static void showRaw(MainWindow& window, const LaserMeasurement& scan) { window.paintThisLidar(scan); }
    static void clearMap(MainWindow& window) { window._robot.resetMapDisplay(); }
    static void clearScan(MainWindow& window) { window._robot.resetLidarDisplay(); }
    static void testSteeringAssist(MainWindow& window)
    {
        auto* main_toggle = window.findChild<QPushButton*>("btnSteeringAssist");
        auto* camera_toggle = window.m_camWin->findChild<QPushButton*>("btnSteeringAssist");
        auto* stop = window.findChild<QPushButton*>("btnStartStop");
        check(main_toggle && camera_toggle && main_toggle->isCheckable() && camera_toggle->isCheckable(),
            "Both views have a checkable steering assist control");
        check(main_toggle->isChecked() == parameters::control::assisted_enabled &&
            RobotSnapshotTestAccess::assistanceEnabled(window._robot) == main_toggle->isChecked(),
            "Toggle starts at the configured backend default");
        check(main_toggle->geometry().bottom() < stop->geometry().top(), "Steering assist is above STOP");
        // STOP has a thicker border; both controls use the same themed content width.
        check(std::abs(main_toggle->width() - stop->width()) <= 4, "Steering assist matches side button width");
        main_toggle->click();
        check(RobotSnapshotTestAccess::assistanceEnabled(window._robot) == main_toggle->isChecked() &&
            camera_toggle->isChecked() == main_toggle->isChecked(), "Main toggle updates backend and camera");
        camera_toggle->click();
        check(RobotSnapshotTestAccess::assistanceEnabled(window._robot) == main_toggle->isChecked() &&
            camera_toggle->isChecked() == main_toggle->isChecked(), "Camera toggle updates backend and main view");
        check(RobotSnapshotTestAccess::gesturesEnabled(window._robot), "Disabling assistance preserves gesture control");
        window.engageSafetyStop();
        main_toggle->click();
        check(window.m_estop && !RobotSnapshotTestAccess::gesturesEnabled(window._robot),
            "Changing assist mode cannot release a safety stop");
        window.releaseSafetyStop();
        window.setSteeringAssist(parameters::control::assisted_enabled);
    }
    static void testCommunicationRecovery(MainWindow& window)
    {
#ifndef DISABLE_SKELETON
        window.m_connected = true;
        window.m_estop = false;
        window.m_commState = MainWindow::CommWaiting;
        window._robot.setGestureControlEnabled(true);
        skeleton data = {};
        window.paintThisSkeleton(data);
        check(RobotSnapshotTestAccess::gesturesEnabled(window._robot),
            "Skeleton input while waiting for telemetry does not disable gestures");
#endif
        connectDisplay(window);
        window.releaseSafetyStop();
        check(!window.m_estop, "Connected robot can be started");
        QEventLoop loss_wait;
        QTimer::singleShot(2100, &loss_wait, &QEventLoop::quit);
        loss_wait.exec(); // Exercise the real watchdog timeout.
        window.onWatchdog(); // The display-only fixture never starts transport timers.
        check(window.m_estop, "Communication loss is an explicit safety stop");
        window.releaseSafetyStop();
        check(window.m_estop, "Start is rejected before communication recovers");
        window.markData();
        check(window.m_estop, "Communication recovery does not silently restart motion");
        auto* start = window.findChild<QPushButton*>("btnStartStop");
        check(start && start->isEnabled() && start->text().contains("START"), "Recovery visibly offers START");
        window.releaseSafetyStop();
        check(!window.m_estop && start->text().contains("STOP"), "One Start resumes driving after recovery");
        check(RobotSnapshotTestAccess::gesturesEnabled(window._robot), "Start restores the gesture input source");
    }
};

bool hasColor(const QImage& image, QPoint point, QColor color)
{
    for (int y = -3; y <= 3; ++y) {
        for (int x = -3; x <= 3; ++x) {
            const QPoint sample = point + QPoint(x, y);
            if (image.rect().contains(sample) && image.pixelColor(sample) == color) return true;
        }
    }
    return false;
}

void testProcessedLidar(MainWindow& window, const QString& output)
{
    FrontendIntegrationTestAccess::connectDisplay(window);
    QWidget* canvas = window.findChild<QWidget*>("widget");
    const QRect area(canvas->mapTo(&window, QPoint(0, 0)), canvas->size());
    const QPoint centre = area.center();
    LaserMeasurement raw = {};
    raw.numberOfScans = 1;
    raw.Data[0].scanDistance = 2000;
    raw.Data[0].scanAngle = 0;
    FrontendIntegrationTestAccess::showRaw(window, raw);
    check(!hasColor(window.grab().toImage(), centre + QPoint(0, -200), Theme::instance().colors().point),
        "Raw measurements are not substituted for missing deskewed points");

    LidarFrame frame;
    frame.reference_pose.x = 10;
    frame.reference_pose.y = 20;
    navigation::DeskewedRay ray;
    ray.endpoint.x = 11;
    ray.endpoint.y = 20.5;
    frame.corrected.rays.push_back(ray);
    frame.costmap.width = frame.costmap.height = 4;
    frame.costmap.resolution = 0.5;
    frame.costmap.origin_x = 10;
    frame.costmap.origin_y = 19;
    frame.costmap.costs.assign(16, 0);
    frame.costmap.costs[1 * 4 + 2] = 1;
    FrontendIntegrationTestAccess::showFrame(window, frame);
    const QImage image = window.grab().toImage();
    check(hasColor(image, centre + QPoint(-50, -100), Theme::instance().colors().point),
        "Deskewed odom-frame point renders forward/up and left/left");
    const QColor hard = image.pixelColor(centre + QPoint(25, -125));
    check(hard.red() > hard.green() + 40 && hard.green() < 200, "Costmap hard cell uses the same transform");
    check(image.save(output + "/deskewed-costmap.png"), "Save processed lidar preview");

    window.setUiValues(10, 20, 3.14159265358979323846 / 2);
    FrontendIntegrationTestAccess::showFrame(window, frame);
    const QImage rotated = window.grab().toImage();
    check(hasColor(rotated, centre + QPoint(100, -50), Theme::instance().colors().point),
        "Deskewed scan follows current odometry, not the scan reference pose");
    check(!hasColor(rotated, centre + QPoint(-50, -100), Theme::instance().colors().point), "Old point position clears after rotation");
    window.setUiValues(10, 20, 0);
    FrontendIntegrationTestAccess::clearMap(window);
    const QColor cleared = window.grab().toImage().pixelColor(centre + QPoint(25, -125));
    check(!(cleared.red() > cleared.green() + 40 && cleared.green() < 200), "Map reset clears the costmap overlay");
    FrontendIntegrationTestAccess::showFrame(window, frame);
    QEventLoop wait;
    QTimer::singleShot(550, &wait, &QEventLoop::quit);
    wait.exec();
    check(!hasColor(window.grab().toImage(), centre + QPoint(-50, -100), Theme::instance().colors().point),
        "Stale deskewed data fades instead of appearing live");
    FrontendIntegrationTestAccess::clearScan(window);
    check(!hasColor(window.grab().toImage(), centre + QPoint(-50, -100), Theme::instance().colors().point),
        "Navigation reset clears corrected scan points");
}

navigation::Trajectory cameraFixture(double turn)
{
    navigation::Trajectory path;
    for (int i = 0; i <= 20; ++i) {
        navigation::RobotState state;
        const double t = i * 0.1;
        state.timestamp = t;
        state.pose.x = std::abs(turn) < 1e-9 ? t : std::sin(turn * t) / turn;
        state.pose.y = std::abs(turn) < 1e-9 ? 0 : (1 - std::cos(turn * t)) / turn;
        state.pose.heading = turn * t;
        path.states.push_back(state);
    }
    return path;
}

void testCameraPrediction(CameraWindow& camera, const QString& output)
{
    const QRectF viewport(0, 0, 1020, 700);
    const auto straight = projectCameraTrack(cameraFixture(0), navigation::Pose2D(), viewport, 0.12);
    const auto left = projectCameraTrack(cameraFixture(1), navigation::Pose2D(), viewport, 0.12);
    const auto right = projectCameraTrack(cameraFixture(-1), navigation::Pose2D(), viewport, 0.12);
    check(straight.left.size() == 21 && left.left.size() == 21, "Project the supplied prediction samples");
    check(straight.left.back().y() < straight.left.front().y(), "Forward motion recedes up the camera image");
    check(straight.right.back().x() - straight.left.back().x() < straight.right.front().x() - straight.left.front().x(),
        "Track width narrows with perspective");
    const double left_end = (left.left.back().x() + left.right.back().x()) / 2;
    const double right_end = (right.left.back().x() + right.right.back().x()) / 2;
    check(left_end < viewport.center().x() && right_end > viewport.center().x(), "Turn directions match robot yaw");
    check(std::abs(left_end + right_end - 2 * viewport.center().x()) < 1e-8, "Left/right turns mirror consistently");
    auto transformed = cameraFixture(1);
    for (auto& state : transformed.states) {
        const double old_x = state.pose.x;
        state.pose.x = 10 - state.pose.y;
        state.pose.y = 20 + old_x;
        state.pose.heading += 3.14159265358979323846 / 2;
    }
    navigation::Pose2D pose;
    pose.x = 10; pose.y = 20; pose.heading = 3.14159265358979323846 / 2;
    const auto world = projectCameraTrack(transformed, pose, viewport, 0.12);
    check(std::abs(world.left.back().x() - left.left.back().x()) < 1e-8 &&
        std::abs(world.left.back().y() - left.left.back().y()) < 1e-8, "Projection follows current odometry");
    auto reverse = cameraFixture(0);
    for (auto& state : reverse.states) state.pose.x = -state.pose.x;
    check(projectCameraTrack(reverse, navigation::Pose2D(), viewport, 0.12).left.isEmpty(), "Reverse is not a fake forward track");
    auto rotation = cameraFixture(1);
    for (auto& state : rotation.states) state.pose.x = state.pose.y = 0;
    check(projectCameraTrack(rotation, navigation::Pose2D(), viewport, 0.12).left.isEmpty(), "In-place rotation is not forward travel");

    QImage background(800, 600, QImage::Format_RGB32);
    background.fill(QColor(70, 80, 90));
    camera.setImage(background);
    camera.setRobotPose(0, 0, 0);
    camera.setAppliedVelocity(0.5, 0.5);
    QWidget* image_view = camera.findChild<QWidget*>("cameraImageView");
    check(image_view != nullptr, "Camera image renderer is present");
    camera.clearPrediction();
    const QImage without = image_view->grab().toImage();
    PlanningResult plan;
    plan.assisted = true;
    plan.plan.status = navigation::PlanStatus::Valid;
    plan.intent.linear = 0.5;
    plan.intent.angular = 0.5;
    plan.plan.trajectory = cameraFixture(1);
    plan.plan.reference = cameraFixture(0);
    camera.setPlan(plan);
    const QImage assisted = image_view->grab().toImage();
    check(assisted != without, "Camera draws the actual selected prediction");
    camera.setGestureState(GestureState());
    check(image_view->grab().toImage() == assisted, "Gesture display cannot overwrite the predicted track");
    check(camera.grab().save(output + "/camera-prediction.png"), "Save trajectory overlay preview");
    plan.assisted = false;
    camera.setPlan(plan);
    check(image_view->grab().toImage() != assisted, "Manual mode displays its requested arc, not an unexecuted avoidance plan");
    camera.setAppliedVelocity(0, 0);
    check(image_view->grab().toImage() == without, "A guarded zero output clears the movement indicator");
}

void testCameraLidar(CameraWindow& camera, const QString& output)
{
    auto* inset = camera.findChild<QWidget*>("cameraLidarView");
    check(inset && inset->isVisible(), "Top-left camera lidar inset is visible");
    camera.clearLidar();
    camera.setRobotPose(10, 20, 0);
    LidarFrame frame;
    navigation::DeskewedRay ray;
    ray.endpoint.x = 11;
    ray.endpoint.y = 20.5;
    frame.corrected.rays.push_back(ray);
    camera.setDeskewedLidar(frame);
    const double scale = std::min(inset->width() - 4, inset->height() - 4) / 6.0;
    const QPointF center(inset->width() / 2.0, inset->height() / 2.0);
    const QPoint point = (center + QPointF(-0.5 * scale, -scale)).toPoint();
    check(hasColor(inset->grab().toImage(), point, Theme::instance().colors().point),
        "Camera inset shows corrected world points in the current robot frame");
    camera.setRobotPose(10, 20, 3.14159265358979323846 / 2);
    check(hasColor(inset->grab().toImage(), (center + QPointF(scale, -0.5 * scale)).toPoint(),
        Theme::instance().colors().point), "Inset rotates corrected points with robot heading");
    camera.setRobotPose(0, 0, 0);
    camera.setAppliedVelocity(0.5, 0.5);
    frame.corrected.rays.clear();
    for (int i = -10; i <= 10; ++i) {
        ray.endpoint.x = 2;
        ray.endpoint.y = i * 0.15;
        frame.corrected.rays.push_back(ray);
    }
    camera.setDeskewedLidar(frame);
    PlanningResult plan;
    plan.assisted = true;
    plan.plan.status = navigation::PlanStatus::Valid;
    plan.plan.reference = cameraFixture(0);
    plan.plan.trajectory = cameraFixture(1);
    const auto without_path = inset->grab().toImage();
    camera.setPlan(plan);
    check(inset->grab().toImage() != without_path, "Inset displays requested and selected trajectories");
    check(camera.grab().save(output + "/camera-lidar-inset.png"), "Save camera lidar and trajectory preview");
    camera.setAppliedVelocity(0, 0);
    check(inset->grab().toImage() == without_path, "Zero command clears inset trajectories");
    camera.clearLidar();
    check(!hasColor(inset->grab().toImage(), point, Theme::instance().colors().point), "Reset clears inset scan");
}

template<class T> T* topLevel()
{
    for (QWidget* widget : QApplication::topLevelWidgets()) {
        if (auto* found = qobject_cast<T*>(widget)) return found;
    }
    return nullptr;
}

int main(int argc, char** argv)
{
    QApplication app(argc, argv);
    // The Windows offscreen plugin does not enumerate system fonts reliably.
#ifdef _WIN32
    QFontDatabase::addApplicationFont("C:/Windows/Fonts/segoeui.ttf");
    QFontDatabase::addApplicationFont("C:/Windows/Fonts/consola.ttf");
    app.setFont(QFont("Segoe UI"));
#endif
    app.setQuitOnLastWindowClosed(false);
    QCoreApplication::setOrganizationName("HMI-Frontend-Tests");
    QCoreApplication::setApplicationName("MergedUI");
    const QString output = app.arguments().value(1, QDir::currentPath());
    QDir().mkpath(output);
    QSettings::setDefaultFormat(QSettings::IniFormat);
    QSettings::setPath(QSettings::IniFormat, QSettings::UserScope, output);
    Theme::instance().load();
    Theme::instance().setPink(false);
    try {
        MainWindow window;
        window.showConnection();
        app.processEvents();
        auto* connection = topLevel<ConnectionWindow>();
        check(connection && connection->isVisible(), "Frontend connection screen is the entry point");
        check(connection->grab().save(output + "/connection-blue.png"), "Save connection preview");

        // Exercise the UI without starting any robot transport or sending motion.
        window.show();
        connection->hide();
        app.processEvents();
        for (const char* name : {"btnStartStop", "btnCamera", "btnMode", "btnDisconnect", "labelConn", "widget"}) {
            check(window.findChild<QWidget*>(name) != nullptr, "Complete frontend screen is present");
        }
        check(window.findChildren<QCheckBox*>().isEmpty(), "No MPPI checkboxes are added to the frontend");
        check(window.findChild<QWidget*>("navigationPanel") == nullptr, "No navigation sidebar is added");
        check(window.findChild<QWidget*>("velocity_joystick") == nullptr, "No old joystick is added to the frontend");
        NavigationSettings defaults;
        check(defaults.controller == navigation::ControllerKind::Mppi && defaults.mppi.samples == 1024 &&
            defaults.mppi.smooth_weight == 6 && defaults.mppi.horizon == 2 && defaults.inflation.robot_radius == 0.12,
            "Accepted MPPI backend defaults are unchanged");
        check(window.grab().save(output + "/navigation-blue.png"), "Save main preview");
        testProcessedLidar(window, output);
        FrontendIntegrationTestAccess::testCommunicationRecovery(window);
        FrontendIntegrationTestAccess::testSteeringAssist(window);
        Theme::instance().setPink(true);
        app.processEvents();
        check(window.grab().save(output + "/navigation-pink.png"), "Save alternate theme preview");

        window.findChild<QPushButton*>("btnCamera")->click();
        app.processEvents();
        auto* camera = topLevel<CameraWindow>();
        check(camera && camera->isVisible() && !window.isVisible(), "Camera button changes frontend screens");
        testCameraPrediction(*camera, output);
        testCameraLidar(*camera, output);
        check(camera->grab().save(output + "/camera-pink.png"), "Save camera preview");
        camera->close();
        app.processEvents();
        check(window.isVisible() && !camera->isVisible(), "Closing camera returns to live lidar view");
        window.close();
        std::cout << "Frontend screens, MPPI defaults, deskewed/costmap transforms, themes and camera return checks passed\n";
    } catch (const std::exception& error) {
        std::cerr << error.what() << '\n';
        return 1;
    }
}
