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
struct PlanningResult;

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
    void setPlan(const PlanningResult& plan);
    void setRobotPose(double x, double y, double heading);
    void clearPrediction();
    void setAppliedVelocity(double linear, double angular);
    void setGestureState(const GestureState &state);
    void setSkeleton(const QVector<QPointF> &points);
    void setStopped(bool stopped);

signals:
    void stopStartRequested();
    void lidarRequested();
    void disconnectRequested();

protected:
    void closeEvent(QCloseEvent *event) override;
    void resizeEvent(QResizeEvent *event) override;

private:
    ImageView   *m_view;
    ParkingView *m_parking;
    GestureControlView *m_gesture;
    QPushButton *m_stopStart;
    QPushButton *m_lidar;
    QPushButton *m_mode;
    QPushButton *m_disconnect;
};

#endif // CAMERAWINDOW_H
