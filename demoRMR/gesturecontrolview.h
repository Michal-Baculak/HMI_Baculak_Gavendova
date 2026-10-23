#ifndef GESTURECONTROLVIEW_H
#define GESTURECONTROLVIEW_H

#include <QWidget>

class QPainter;
struct ThemeColors;

struct GestureState
{
    GestureState() : rightTracked(false), leftTracked(false), rightActive(false), leftActive(false),
                     linear(0.0), angular(0.0) {}

    bool   rightTracked;
    bool   leftTracked;
    bool   rightActive;
    bool   leftActive;
    double linear;
    double angular;
};

class GestureControlView : public QWidget
{
public:
    explicit GestureControlView(QWidget *parent = nullptr);

    void setState(const GestureState &state);
    QSize sizeHint() const override;
    QSize minimumSizeHint() const override;

protected:
    void paintEvent(QPaintEvent *event) override;

private:
    GestureState m_state;
};

void drawGestureAroundRobot(QPainter &p, const ThemeColors &c, const QPointF &robotCentre,
                            double scale, const GestureState &state);

#endif // GESTURECONTROLVIEW_H
