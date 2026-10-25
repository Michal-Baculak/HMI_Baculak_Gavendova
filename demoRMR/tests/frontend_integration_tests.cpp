#include "mainwindow.h"
#include "connectionwindow.h"
#include "camerawindow.h"
#include "theme.h"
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
        Theme::instance().setPink(true);
        app.processEvents();
        check(window.grab().save(output + "/navigation-pink.png"), "Save alternate theme preview");

        window.findChild<QPushButton*>("btnCamera")->click();
        app.processEvents();
        auto* camera = topLevel<CameraWindow>();
        check(camera && camera->isVisible() && !window.isVisible(), "Camera button changes frontend screens");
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
