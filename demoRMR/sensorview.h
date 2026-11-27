#ifndef SENSORVIEW_H
#define SENSORVIEW_H

#include <QImage>
#include <QWidget>

// Camera image, fitted into the widget. A detected ball is outlined in red.
class SensorView : public QWidget
{
    Q_OBJECT
public:
    explicit SensorView(QWidget *parent = nullptr);
    void setFrame(const QImage &frame);
    void setNoSignalText(const QString &text);
    // Normalized (0..1) box of the detected ball; an empty box clears the mark.
    void setDetection(const QRectF &box);

    QSize sizeHint() const override { return QSize(320, 240); }

protected:
    void paintEvent(QPaintEvent *event) override;

private:
    QImage m_frame;
    QRectF m_detection;
    QString m_noSignal = "No camera signal";
};

// Battery symbol with percentage; colour changes at the warning levels.
class BatteryWidget : public QWidget
{
    Q_OBJECT
public:
    explicit BatteryWidget(QWidget *parent = nullptr);
    void setLevel(int percent, bool known, bool charging);
    // Draw the symbol and text against the right edge instead of the left one.
    void setAlignRight(bool right) { m_alignRight = right; update(); }

    QSize sizeHint() const override { return QSize(120, 40); }

protected:
    void paintEvent(QPaintEvent *event) override;

private:
    int m_percent = 0;
    bool m_known = false;
    bool m_charging = false;
    bool m_alignRight = false;
};

#endif // SENSORVIEW_H
