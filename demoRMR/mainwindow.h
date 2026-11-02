#ifndef MAINWINDOW_H
#define MAINWINDOW_H

#include <QMainWindow>
#include <QImage>
#include <QTimer>
#include <QElapsedTimer>
#include "gesturecontrolview.h"
#ifdef _WIN32
#define NOMINMAX
#include<windows.h>
#endif
#include<iostream>
//#include<arpa/inet.h>
//#include<unistd.h>
//#include<sys/socket.h>
#include<sys/types.h>
#include<stdio.h>
#include<string.h>
#include<stdlib.h>
#include<vector>
//#include "ckobuki.h"
//#include "rplidar.h"

#define DISABLE_AMCL
#include "robot.h"
#ifndef DISABLE_JOYSTICK
#include <QJoysticks.h>
#endif

class ConnectionWindow;
class CameraWindow;

namespace Ui {
class MainWindow;
}

class MainWindow : public QMainWindow
{
    Q_OBJECT

public:
    #ifndef DISABLE_OPENCV
    bool useCamera1;
#endif

#ifndef DISABLE_SKELETON
    int processThisSkeleton(skeleton skeledata);
    int updateSkeletonPicture;
    skeleton skeleJoints;
#endif
    explicit MainWindow(QWidget *parent = 0);
    ~MainWindow();

    /// zobrazi okno pripojenia (vstupny bod aplikacie, vola sa z main.cpp)
    void showConnection();

   private slots:
    void onConnectRequested(const QString &ip);
    void onDisconnectClicked();
    void onEstopClicked();
    void engageSafetyStop();
    void onWatchdog();

    void onCameraClicked();
    void onLidarClicked();
    //void onLoggingClicked();

    void configureNavigation();

    int paintThisLidar(const LaserMeasurement &laserData);
    void paintDeskewedLidar(const LidarFrame& frame);
#ifndef DISABLE_OPENCV
    int paintThisCamera(const cv::Mat &cameraData);
#endif
#ifndef DISABLE_SKELETON
    int paintThisSkeleton(const skeleton &skeledata);
#endif

private:
    friend class FrontendIntegrationTestAccess;
    enum CommState { CommWaiting, CommOk, CommNoData, CommLost };


private:
    robot _robot;
    //--skuste tu nic nevymazat... pridavajte co chcete, ale pri odoberani by sa mohol stat nejaky drobny problem, co bude vyhadzovat chyby
    Ui::MainWindow *ui;
     NavigationSettings navigation_settings_;
     double lidar_view_range_ = 6.0;
     void paintEvent(QPaintEvent *event);
     void closeEvent(QCloseEvent *event);
     void resizeEvent(QResizeEvent *event);
     int updateLaserPicture;
     LaserMeasurement copyOfLaserData;
     LidarFrame m_lidarFrame;
     QImage m_costmapImage;
     navigation::Pose2D m_displayPose;
     bool m_hasDisplayPose = false;
     bool m_hasDeskewed = false;
     QElapsedTimer m_sinceDeskewed;
         int datacounter;
     std::string ipaddress;


     QTimer *timer;
#ifndef DISABLE_JOYSTICK
     QJoysticks *instance;
#endif

    bool canDrive() const;
    void drive(int forwardMmPerS, double rotRadPerS);
    void stopMotion();
    void releaseSafetyStop();
    void markData();
    int  evaluateObstacle();
    void updateControls();
    void setSteeringAssist(bool enabled);
    void updateConnLabel();

    ConnectionWindow *m_connWin;
    CameraWindow     *m_camWin;
    GestureState      m_gestureState;
    bool              m_skeletonSeen;
    QElapsedTimer     m_sinceSkeleton;

    bool       m_transportStarted = false;
    bool       m_steeringAssist = parameters::control::assisted_enabled;
    bool       m_connected;
    bool       m_estop;
    bool       m_signalsConnected;
    bool       m_joystickConnected;
    bool       m_hasLaser;
    CommState  m_commState;
    bool       m_gotData;
    int        m_obstacle;
    QElapsedTimer m_sinceConnect;
    QElapsedTimer m_sinceData;
    QTimer    *m_watchdog;

  public slots:
     void setUiValues(double robotX,double robotY,double robotFi);
#ifndef DISABLE_AMCL
     void setUiAMCLValues(double robotX,double robotY,double robotFi);
#endif
     void setGestureState(const GestureState &state);
     void loadRegulatorLimits();
     void loadGestureSettings();
};

#endif // MAINWINDOW_H
