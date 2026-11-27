#include "sensorview.h"

#include "theme.h"

#include <QFontMetricsF>
#include <QPainter>
#include <algorithm>
#include <cmath>

SensorView::SensorView(QWidget *parent) : QWidget(parent)
{
    // Any size works: the image is fitted into the widget when painted.
    setMinimumSize(200, 150);
    setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Expanding);
}

void SensorView::setFrame(const QImage &frame)
{
    m_frame = frame;
    update();
}

void SensorView::setNoSignalText(const QString &text)
{
    m_noSignal = text;
    update();
}

void SensorView::setDetection(const QRectF &box)
{
    if (box == m_detection)
        return;
    m_detection = box;
    update();
}

void SensorView::paintEvent(QPaintEvent *)
{
    const ThemeColors &c = Theme::instance().colors();
    QPainter p(this);
    p.setRenderHint(QPainter::Antialiasing);
    const QRectF r = QRectF(rect()).adjusted(1, 1, -1, -1);
    p.setPen(QPen(c.muted, 1));
    p.setBrush(QColor("#11161D"));
    p.drawRoundedRect(r, 8, 8);

    if (m_frame.isNull()) {
        p.setPen(QColor("#C9D1DB"));
        p.drawText(r, Qt::AlignCenter, m_noSignal);
        return;
    }
    const QSizeF size = QSizeF(m_frame.size()).scaled(r.size() - QSizeF(4, 4), Qt::KeepAspectRatio);
    const QRectF target(r.center() - QPointF(size.width() / 2, size.height() / 2), size);
    p.drawImage(target, m_frame);
    if (!m_detection.isEmpty()) {
        const QRectF box(target.left() + m_detection.left() * target.width(),
                         target.top() + m_detection.top() * target.height(),
                         m_detection.width() * target.width(), m_detection.height() * target.height());
        p.setPen(QPen(c.ball, 3));
        p.setBrush(Qt::NoBrush);
        p.drawEllipse(box.adjusted(-4, -4, 4, 4));
        QFont f = font();
        f.setBold(true);
        f.setPixelSize(12);
        p.setFont(f);
        p.drawText(QRectF(box.left() - 30, box.top() - 22, box.width() + 60, 16), Qt::AlignCenter, "BALL");
    }
}

BatteryWidget::BatteryWidget(QWidget *parent) : QWidget(parent)
{
    setFixedSize(120, 40);
    setToolTip("Robot battery");
}

void BatteryWidget::setLevel(int percent, bool known, bool charging)
{
    if (percent == m_percent && known == m_known && charging == m_charging)
        return;
    m_percent = percent;
    m_known = known;
    m_charging = charging;
    update();
}

void BatteryWidget::paintEvent(QPaintEvent *)
{
    const ThemeColors &c = Theme::instance().colors();
    QPainter p(this);
    p.setRenderHint(QPainter::Antialiasing);
    // Drawn for a 40 px high widget and scaled, so a smaller fixed size gives a smaller symbol.
    const qreal scale = height() / 40.0;
    p.scale(scale, scale);
    const qreal w = width() / scale;
    QFont f = font();
    f.setBold(true);
    f.setPixelSize(15);
    QString text = "--";
    if (m_known)
        text = QString("%1 %").arg(m_percent) + (m_charging ? QString(" ⚡") : QString());
    // Symbol + text are 64 px + text wide; right-aligned they end at the right edge.
    if (m_alignRight)
        p.translate(std::max(0.0, w - 64 - QFontMetricsF(f).horizontalAdvance(text) - 2), 0);
    const QColor level = !m_known ? c.muted : m_percent <= 10 ? c.danger : m_percent <= 25 ? c.warning : c.ok;
    const QRectF body(2, 6, 54, 28);
    p.setPen(QPen(level, 2.5));
    p.setBrush(QColor(255, 255, 255, 220));
    p.drawRoundedRect(body, 4, 4);
    p.setBrush(level);
    p.drawRect(QRectF(body.right() + 1, 14, 4, 12));
    if (m_known) {
        p.setPen(Qt::NoPen);
        p.drawRoundedRect(QRectF(body.left() + 3, body.top() + 3, (body.width() - 6) * m_percent / 100.0,
                                 body.height() - 6), 2, 2);
    }
    p.setFont(f);
    p.setPen(c.text);
    p.drawText(QRectF(64, 0, w, 40), Qt::AlignVCenter | Qt::AlignLeft, text);
}
