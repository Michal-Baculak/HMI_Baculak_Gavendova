#include "mainwindow.h"
#include "theme.h"

#include <QApplication>

int main(int argc, char *argv[])
{
    QApplication app(argc, argv);
    QCoreApplication::setOrganizationName("FEI STU");
    QCoreApplication::setApplicationName("Kobuki HMI");
    Theme::instance(); // applies the stylesheet

    MainWindow window;
    window.show();
    return app.exec();
}
