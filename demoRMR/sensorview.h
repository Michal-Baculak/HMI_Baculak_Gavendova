#ifndef SENSORVIEW_H
#define SENSORVIEW_H

#include "scan.h"

#include <QImage>
#include <QWidget>

// Camera image or a robot-centred lidar view (forward = up), switchable.
class SensorView : public QWidget
{
    Q_OBJECT
public:
    enum class Mode { Camera, Lidar };

    explicit SensorView(QWidget *parent = nullptr);
    void setMode(Mode mode);
    Mode mode() const { return m_mode; }
    void setFrame(const QImage &frame);
    void setScan(const Scan &scan);
    void setNoSignalText(const QString &text);

    QSize sizeHint() const override { return QSize(320, 240); }

protected:
    void paintEvent(QPaintEvent *event) override;

private:
    Mode m_mode = Mode::Camera;
    QImage m_frame;
    Scan m_scan;
    QString m_noSignal = "No camera signal";
};

// Battery symbol with percentage; colour changes at the warning levels.
class BatteryWidget : public QWidget
{
    Q_OBJECT
public:
    explicit BatteryWidget(QWidget *parent = nullptr);
    void setLevel(int percent, bool known, bool charging);

    QSize sizeHint() const override { return QSize(120, 40); }

protected:
    void paintEvent(QPaintEvent *event) override;

private:
    int m_percent = 0;
    bool m_known = false;
    bool m_charging = false;
};

#endif // SENSORVIEW_H
