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
#include <iostream>
#include <stdexcept>

void check(bool condition, const char* message)
{
    if (!condition) throw std::runtime_error(message);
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
        std::cout << "Complete frontend screens, unchanged MPPI defaults, themes and camera return checks passed\n";
    } catch (const std::exception& error) {
        std::cerr << error.what() << '\n';
        return 1;
    }
}
