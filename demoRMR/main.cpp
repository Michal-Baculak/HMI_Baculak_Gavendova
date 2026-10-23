#include <QApplication>
#include "mainwindow.h"
#include "theme.h"

int main(int argc, char *argv[])
{
    QApplication a(argc, argv);
    //QCoreApplication::setOrganizationName("HMI");
    //QCoreApplication::setApplicationName("RobotHMI");

    Theme::instance().load();   // nacita ulozenu temu a nastavi globalny Stylesheet

    MainWindow w;
    w.showConnection();         // aplikacia sa zacina oknom "pripojenie"

    return a.exec();
}
