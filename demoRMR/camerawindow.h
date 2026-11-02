#ifndef CAMERAWINDOW_H
#define CAMERAWINDOW_H

#include <QWidget>
#include <QImage>
#include <QVector>
#include <QPointF>
#include "gesturecontrolview.h"

class QLabel;
class QPushButton;
class ImageView;
class ParkingView;
class CameraLidarView;
struct PlanningResult;
struct LidarFrame;

struct ScanPoint
{
    double angleDeg;
    double distMm;
};

class CameraWindow : public QWidget
{
    Q_OBJECT
public:
    explicit CameraWindow(QWidget *parent = nullptr);

    void setImage(const QImage &image);
    void setScan(const QVector<ScanPoint> &scan);
    void setDeskewedLidar(const LidarFrame& frame);
    void clearLidar();
    void setPlan(const PlanningResult& plan);
    void setRobotPose(double x, double y, double heading);
    void clearPrediction();
    void setAppliedVelocity(double linear, double angular);
    void setGestureState(const GestureState &state);
    void setSkeleton(const QVector<QPointF> &points);
    void setStopped(bool stopped);
    void setSteeringAssist(bool enabled, bool available);

signals:
    void stopStartRequested();
    void steeringAssistRequested(bool enabled);
    void lidarRequested();
    void disconnectRequested();

protected:
    void closeEvent(QCloseEvent *event) override;
    void resizeEvent(QResizeEvent *event) override;

private:
    ImageView   *m_view;
    ParkingView *m_parking;
    CameraLidarView *m_lidarView;
    GestureControlView *m_gesture;
    QPushButton *m_stopStart;
    QPushButton *m_steeringAssist;
    QPushButton *m_lidar;
    QPushButton *m_mode;
    QPushButton *m_disconnect;
};

#endif // CAMERAWINDOW_H
