#include "velocity_joystick.h"

#include <QKeyEvent>
#include <QMouseEvent>
#include <QPainter>
#include <QTimer>
#include <algorithm>
#include <cmath>

VelocityJoystick::VelocityJoystick(QWidget* parent) : QWidget(parent)
{
    setMinimumSize(160, 160);
    setFocusPolicy(Qt::StrongFocus);
    setToolTip("Drag: up/down = forward/back, left/right = turn. Release or Escape = stop.");
    QTimer* heartbeat = new QTimer(this);
    connect(heartbeat, &QTimer::timeout, this, [this]() {
        if (active_) emit velocityChanged(-deflection_.y(), -deflection_.x());
    });
    heartbeat->start(50);
}

double VelocityJoystick::radius() const
{
    return std::max(1.0, std::min(width(), height()) / 2.0 - 24.0);
}

void VelocityJoystick::updateInput(const QPointF& position)
{
    QPointF value = (position - QPointF(width() / 2.0, height() / 2.0)) / radius();
    const double length = std::hypot(value.x(), value.y());
    if (length > 1.0) value /= length;
    const double magnitude = std::min(1.0, length);
    const double deadband = 0.06;
    if (magnitude <= deadband) value = QPointF();
    else value *= (magnitude - deadband) / ((1.0 - deadband) * magnitude);
    deflection_ = value;
    emit velocityChanged(-value.y(), -value.x());
    update();
}

void VelocityJoystick::reset()
{
    if (!active_ && deflection_.isNull()) return;
    active_ = false;
    deflection_ = QPointF();
    emit velocityChanged(0, 0);
    update();
}

void VelocityJoystick::mousePressEvent(QMouseEvent* event)
{
    if (event->button() != Qt::LeftButton) return;
    active_ = true;
    setFocus();
    updateInput(event->pos());
    event->accept();
}

void VelocityJoystick::mouseMoveEvent(QMouseEvent* event)
{
    if (!active_) return;
    updateInput(event->pos());
    event->accept();
}

void VelocityJoystick::mouseReleaseEvent(QMouseEvent* event)
{
    if (event->button() != Qt::LeftButton || !active_) return;
    reset();
    event->accept();
}

void VelocityJoystick::keyPressEvent(QKeyEvent* event)
{
    if (event->key() == Qt::Key_Escape) { reset(); event->accept(); }
    else QWidget::keyPressEvent(event);
}

bool VelocityJoystick::event(QEvent* event)
{
    if (event->type() == QEvent::UngrabMouse || event->type() == QEvent::WindowDeactivate ||
        event->type() == QEvent::Hide || event->type() == QEvent::FocusOut) reset();
    return QWidget::event(event);
}

void VelocityJoystick::paintEvent(QPaintEvent*)
{
    QPainter painter(this);
    painter.setRenderHint(QPainter::Antialiasing);
    const QPointF center(width() / 2.0, height() / 2.0);
    const double extent = radius();
    painter.setPen(QPen(QColor(90, 110, 125), 2));
    painter.setBrush(QColor(22, 34, 44));
    painter.drawEllipse(center, extent, extent);
    painter.setPen(QColor(65, 85, 100));
    painter.drawLine(center + QPointF(-extent, 0), center + QPointF(extent, 0));
    painter.drawLine(center + QPointF(0, -extent), center + QPointF(0, extent));
    painter.setPen(Qt::NoPen);
    painter.setBrush(active_ ? QColor(80, 220, 165) : QColor(125, 145, 160));
    painter.drawEllipse(center + deflection_ * extent, 13, 13);
    painter.setPen(palette().color(QPalette::WindowText));
    painter.drawText(QRect(0, 0, width(), 20), Qt::AlignCenter, "Manual velocity");
    painter.drawText(QRect(0, height() - 20, width(), 20), Qt::AlignCenter, "Release to stop");
}
