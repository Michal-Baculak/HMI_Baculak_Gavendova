#include "sensorview.h"

#include "theme.h"

#include <QPainter>
#include <cmath>

SensorView::SensorView(QWidget *parent) : QWidget(parent)
{
    // Any size works: the image / scan is fitted into the widget when painted.
    setMinimumSize(200, 150);
    setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Expanding);
}

void SensorView::setMode(Mode mode)
{
    m_mode = mode;
    update();
}

void SensorView::setFrame(const QImage &frame)
{
    m_frame = frame;
    if (m_mode == Mode::Camera)
        update();
}

void SensorView::setScan(const Scan &scan)
{
    m_scan = scan;
    if (m_mode == Mode::Lidar)
        update();
}

void SensorView::setNoSignalText(const QString &text)
{
    m_noSignal = text;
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

    if (m_mode == Mode::Camera) {
        if (m_frame.isNull()) {
            p.setPen(QColor("#C9D1DB"));
            p.drawText(r, Qt::AlignCenter, m_noSignal);
            return;
        }
        QSizeF size = QSizeF(m_frame.size()).scaled(r.size() - QSizeF(4, 4), Qt::KeepAspectRatio);
        const QRectF target(r.center() - QPointF(size.width() / 2, size.height() / 2), size);
        p.drawImage(target, m_frame);
        return;
    }

    // Lidar: robot in the centre, 2.5 m range, rings every 0.5 m.
    const double rangeMm = 2500.0;
    const QPointF center = r.center();
    const double radiusPx = std::min(r.width(), r.height()) / 2.0 - 6.0;
    const double s = radiusPx / rangeMm;
    p.setBrush(Qt::NoBrush);
    p.setPen(QPen(QColor("#3A4656"), 1));
    for (double ring = 500.0; ring <= rangeMm; ring += 500.0)
        p.drawEllipse(center, ring * s, ring * s);
    p.setPen(QPen(QColor("#9FB3C8"), 2));
    p.drawEllipse(center, 177.0 * s, 177.0 * s);
    p.drawLine(center, center + QPointF(0, -177.0 * s));

    p.setPen(Qt::NoPen);
    for (const ScanPoint &sp : m_scan) {
        if (sp.distMm > rangeMm)
            continue;
        const QPointF local = scanPointLocal(sp); // x forward, y left
        const QPointF w = center + QPointF(-local.y() * s, -local.x() * s);
        p.setBrush(sp.distMm < 400 ? c.danger : sp.distMm < 800 ? QColor("#FFB000") : QColor("#5BD27A"));
        p.drawEllipse(w, 2.5, 2.5);
    }
    p.setPen(QColor("#C9D1DB"));
    QFont f = font();
    f.setPixelSize(11);
    p.setFont(f);
    p.drawText(r.adjusted(8, 4, -8, -4), Qt::AlignTop | Qt::AlignLeft, "LiDAR  (rings 0.5 m)");
    if (m_scan.isEmpty())
        p.drawText(r, Qt::AlignCenter, "No LiDAR data");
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
    QFont f = font();
    f.setBold(true);
    f.setPixelSize(15);
    p.setFont(f);
    p.setPen(c.text);
    QString text = "--";
    if (m_known)
        text = QString("%1 %").arg(m_percent) + (m_charging ? QString(" ⚡") : QString());
    p.drawText(QRectF(64, 0, width() - 64, height()), Qt::AlignVCenter | Qt::AlignLeft, text);
}
