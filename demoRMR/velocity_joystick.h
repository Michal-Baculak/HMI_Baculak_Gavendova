#pragma once

#include <QPointF>
#include <QWidget>

// Normalized velocity input. Up/down controls translation; left/right controls yaw.
class VelocityJoystick : public QWidget {
    Q_OBJECT
public:
    explicit VelocityJoystick(QWidget* parent = nullptr);

public slots:
    void reset();

signals:
    void velocityChanged(double forward, double turn);

protected:
    void paintEvent(QPaintEvent* event) override;
    void mousePressEvent(QMouseEvent* event) override;
    void mouseMoveEvent(QMouseEvent* event) override;
    void mouseReleaseEvent(QMouseEvent* event) override;
    void keyPressEvent(QKeyEvent* event) override;
    bool event(QEvent* event) override;

private:
    void updateInput(const QPointF& position);
    double radius() const;
    bool active_ = false;
    QPointF deflection_;
};
