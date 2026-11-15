#ifndef MAINWINDOW_H
#define MAINWINDOW_H

#include "geometry.h"
#include "mapgrid.h"
#include "mapview.h"
#include "mission.h"
#include "missioncontroller.h"
#include "recording.h"
#include "robot.h"
#include "scan.h"

#include <QElapsedTimer>
#include <QFile>
#include <QMainWindow>
#include <QTextStream>
#include <QTimer>

class BatteryWidget;
class OutcomeOverlay;
class ReplayPage;
class SensorView;
class QButtonGroup;
class QFrame;
class QGridLayout;
class QLabel;
class QLineEdit;
class QProgressBar;
class QPushButton;
class QStackedWidget;
class QVBoxLayout;

class MainWindow : public QMainWindow
{
    Q_OBJECT
public:
    explicit MainWindow(QWidget *parent = nullptr);
    ~MainWindow() override;

protected:
    void keyPressEvent(QKeyEvent *event) override;
    void keyReleaseEvent(QKeyEvent *event) override;
    void closeEvent(QCloseEvent *event) override;

private:
    // ---- pages and widgets
    QStackedWidget *m_pages = nullptr;
    QWidget *m_selectPage = nullptr;
    QWidget *m_operatorPage = nullptr;
    ReplayPage *m_replayPage = nullptr;
    QLabel *m_selectError = nullptr;

    MapView *m_mapView = nullptr;
    SensorView *m_sensorView = nullptr;
    BatteryWidget *m_battery = nullptr;
    QLabel *m_banner = nullptr;
    QLabel *m_toast = nullptr;
    QTimer m_toastTimer;

    OutcomeOverlay *m_outcome = nullptr;
    QGridLayout *m_mainArea = nullptr;   // large view (map or camera) with overlays
    QVBoxLayout *m_sideSlot = nullptr;   // small view in the right column
    bool m_cameraMain = false;

    QButtonGroup *m_tools = nullptr;
    QPushButton *m_viewButton = nullptr;
    QFrame *m_connectionBox = nullptr;
    QLineEdit *m_ipEdit = nullptr;
    QPushButton *m_connectButton = nullptr;
    QLabel *m_connectionLabel = nullptr;
    QTimer m_alarmBlink;
    bool m_alarmBlinkOn = false;
    QLabel *m_localizationLabel = nullptr;
    QLabel *m_poseLabel = nullptr;
    QLabel *m_mapLabel = nullptr;
    QPushButton *m_changeMapButton = nullptr;
    QPushButton *m_stopButton = nullptr;
    QPushButton *m_themeButton = nullptr;
    QPushButton *m_recordButton = nullptr;
    QPushButton *m_recordingsButton = nullptr;
    QLabel *m_missionLabel = nullptr;
    QProgressBar *m_progress = nullptr;
    QPushButton *m_startButton = nullptr;
    QPushButton *m_pauseButton = nullptr;
    QPushButton *m_abortButton = nullptr;
    QPushButton *m_dockButton = nullptr;
    QLabel *m_ballLabel = nullptr;
    QPushButton *m_saveButton = nullptr;
    QPushButton *m_loadButton = nullptr;
    QPushButton *m_clearButton = nullptr;
    QList<QPushButton *> m_padButtons;

    // ---- model
    MapGrid m_map;
    QVector<Waypoint> m_points;
    RouteCheck m_route;
    bool m_hasDock = false;
    bool m_dockRemoved = false; // the operator removed the dock: do not place it automatically
    Pose m_dock;

    robot m_robot;
    MissionController m_mission;
    bool m_missionIsDocking = false;
    bool m_atDock = false;   // the last finished run was a successful return to dock
    Recorder m_recorder;
    bool m_autoRecording = false;

    // ---- live data
    bool m_connected = false;
    QElapsedTimer m_connectClock;
    RobotSample m_sample;
    bool m_hasSample = false;
    QElapsedTimer m_lastSample;
    Pose m_amcl;
    Pose m_odomAtAmcl;
    bool m_hasAmcl = false;
    int m_amclRejected = 0;  // consecutive AMCL estimates rejected as jumps
    Pose m_pose;           // fused pose: last AMCL estimate + odometry since then
    bool m_hasPose = false;
    Scan m_scan;
    QElapsedTimer m_lastScan;
    QElapsedTimer m_lastFrameShown;
    double m_mapFit = 0.0; // share of lidar points explained by the map (smoothed)
    bool m_localized = false;
    QElapsedTimer m_fitChanged;
    QVector<QPointF> m_obstacles;
    QVector<QPointF> m_trail;
    QImage m_lastFrame;

    // ---- object (ball) search
    QImage m_operationImage;
    bool m_ballFound = false;       // found during the current / last mission
    QPointF m_ball;
    QVector<QPointF> m_ballCandidates; // consecutive sightings not confirmed yet
    QElapsedTimer m_lastSighting;
    QRectF m_detectionBox;
    QElapsedTimer m_detectionAge;

    // ---- control
    QTimer m_controlTimer;
    QElapsedTimer m_controlClock;
    bool m_safetyStop = false;
    QString m_safetyReason;
    double m_manualForward = 0.0;
    double m_manualRotation = 0.0;
    bool m_manualBlocked = false;
    bool m_scanFresh = false;
    MissionController::Command m_command;

    QFile m_diagFile;
    QTextStream m_diag;
    QElapsedTimer m_missionClock;

    // ---- construction
    void buildSelectPage();
    void buildOperatorPage();
    QWidget *buildLeftColumn();
    QWidget *buildRightColumn();
    QWidget *buildTopPanel();
    QWidget *buildConnectionBox();
    void swapViews();

    // ---- map and mission editing
    void clearTool();
    bool loadMap(const QString &path);
    void addPoint(const QPointF &world, bool operation);
    void removePoint(int index);
    void movePoint(int index, const QPointF &world);
    QString rejectionReason(const QPointF &world) const;
    void updateRoute();
    void saveMissionFile();
    void loadMissionFile();
    void clearMission();

    // ---- robot
    void toggleConnection();
    void onRobotData(const RobotSample &sample);
    void onAmclPose(const Pose &pose);
    void onLidar(const LaserMeasurement &measurement);
    void onCameraFrame(const QImage &frame);
    void setLocalization(const Pose &pose);
    void setDock(const Pose &pose);
    void removeDock();
    void onBallSighting(const BallSighting &sighting);
    void confirmBall(const QPointF &position);
    void showOutcome(bool success, const QString &reason);
    bool dataFresh() const;

    // ---- mission execution
    void startMission();
    void togglePause();
    void abortMission();
    void returnToDock();
    bool canMove(QString *reason) const;
    void onMissionState(MissionController::State state);
    void openDiagnostics();
    void writeDiagnostics(double frontClearance);

    // ---- safety, manual drive, recording
    void engageSafetyStop(const QString &reason);
    void releaseSafetyStop();
    void setManual(double forward, double rotation);
    void toggleRecording();
    void startRecording(bool automatic);
    void stopRecording();
    void logEvent(const QString &text);

    // ---- periodic
    void controlTick();
    void refreshUi();
    void showToast(const QString &text, bool danger = false);
};

#endif // MAINWINDOW_H
