#include "gesturecontrolview.h"
#include "theme.h"

#include <QPainter>
#include <algorithm>

static void drawAxis(QPainter &p, const ThemeColors &c, const QRectF &bar, bool vertical,
                     bool tracked, bool active, double value);

GestureControlView::GestureControlView(QWidget *parent) : QWidget(parent)
{
    setObjectName("gestureView");
    setAttribute(Qt::WA_NoSystemBackground, true);
    setSizePolicy(QSizePolicy::Fixed, QSizePolicy::Fixed);
    QObject::connect(&Theme::instance(), &Theme::changed, this, [this]() { update(); });
    QObject::connect(&Theme::instance(), &Theme::scaleChanged, this, [this]() { updateGeometry(); update(); });
}

void GestureControlView::setState(const GestureState &state)
{
    m_state = state;
    update();
}

QSize GestureControlView::sizeHint() const
{
    const double s = Theme::instance().scale();
    return QSize(qRound(210 * s), qRound(210 * s));
}

QSize GestureControlView::minimumSizeHint() const { return sizeHint(); }

void GestureControlView::paintEvent(QPaintEvent *)
{
    const ThemeColors &c = Theme::instance().colors();
    const double W = width(), H = height();
    const double s = Theme::instance().scale();

    QPainter p(this);
    p.setRenderHint(QPainter::Antialiasing, true);

    QFont f = font();
    f.setPixelSize(qMax(9, qRound(12 * s)));
    QFont fb = f;
    fb.setBold(true);
    auto text = [&](const QRectF &r, int flags, const QString &t, const QFont &fn) {
        p.setFont(fn);
        p.setPen(QColor(0, 0, 0, 190));
        p.drawText(r.translated(1, 1), flags, t);
        p.setPen(Qt::white);
        p.drawText(r, flags, t);
    };

    // ---------- kruh = pociatok (neutralna poloha / znak) ----------
    const bool anyActive = (m_state.rightTracked && m_state.rightActive) || (m_state.leftTracked && m_state.leftActive);
    const QPointF circC(W * 0.50, H * 0.60);
    const double  circR = W * 0.15;

    QColor circFill = c.robot;
    circFill.setAlpha(anyActive ? 70 : 0);
    p.setPen(QPen(anyActive ? c.robot : QColor(Qt::white), 3));
    p.setBrush(circFill);
    p.drawEllipse(circC, circR, circR);
    p.setPen(QPen(QColor(255, 255, 255, 200), 1));
    p.drawLine(QPointF(circC.x() - circR * 0.55, circC.y()), QPointF(circC.x() + circR * 0.55, circC.y()));
    p.drawLine(QPointF(circC.x(), circC.y() - circR * 0.55), QPointF(circC.x(), circC.y() + circR * 0.55));

    const double barW    = 14 * s;
    const double vOffset = 75 * s;
    const double hOffset = 75 * s;
    const double vHalf   = 50 * s;
    const double hHalf   = 50 * s;

    // ---------- zvisly pruh = linearna rychlost (prava ruka) ----------
    // Stred Y je v circC.y()
    const QRectF vBar(circC.x() + vOffset - barW / 2.0, circC.y() - vHalf, barW, 2 * vHalf);
    drawAxis(p, c, vBar, true, m_state.rightTracked, m_state.rightActive, m_state.linear);

    text(QRectF(vBar.center().x() - 14 * s, vBar.top() - 19 * s, 28 * s, 17 * s), Qt::AlignCenter, "+", fb);
    text(QRectF(vBar.center().x() - 14 * s, vBar.bottom() + 2 * s, 28 * s, 17 * s), Qt::AlignCenter, QString(QChar(0x2212)), fb);

    // ---------- vodorovny pruh = uhlova rychlost (lava ruka) ----------
    // Stred X je v circC.x()
    const QRectF hBar(circC.x() - hHalf, circC.y() + hOffset - barW / 2.0, 2 * hHalf, barW);
    drawAxis(p, c, hBar, false, m_state.leftTracked, m_state.leftActive, m_state.angular);

    text(QRectF(hBar.left() - 20 * s, hBar.center().y() - 9 * s, 18 * s, 18 * s), Qt::AlignCenter, QString(QChar(0x25C0)), fb);
    text(QRectF(hBar.right() + 2 * s, hBar.center().y() - 9 * s, 18 * s, 18 * s), Qt::AlignCenter, QString(QChar(0x25B6)), fb);
}

static void drawAxis(QPainter &p, const ThemeColors &c, const QRectF &bar, bool vertical,
                     bool tracked, bool active, double value)
{
    QPen outline(tracked ? c.border : c.muted, 2);
    if (!tracked) outline.setStyle(Qt::DashLine);
    p.setPen(outline);
    QColor track = c.grid;
    track.setAlpha(tracked ? 200 : 90);
    p.setBrush(track);
    const double rad = (vertical ? bar.width() : bar.height()) / 2;
    p.drawRoundedRect(bar, rad, rad);

    // stredova ciara (nulova rychlost)
    p.setPen(QPen(c.muted, 1));
    if (vertical)
        p.drawLine(QPointF(bar.left() - 3, bar.center().y()), QPointF(bar.right() + 3, bar.center().y()));
    else
        p.drawLine(QPointF(bar.center().x(), bar.top() - 3), QPointF(bar.center().x(), bar.bottom() + 3));

    if (!tracked)
        return;

    const double v = std::max(-1.0, std::min(1.0, active ? value : 0.0));
    const double dotR = (vertical ? bar.width() : bar.height()) * 0.8;
    QPointF centre;
    if (vertical)
        centre = QPointF(bar.center().x(), bar.center().y() - v * (bar.height() / 2 - dotR / 2));
    else
        centre = QPointF(bar.center().x() + v * (bar.width() / 2 - dotR / 2), bar.center().y());

    if (active) {
        p.setPen(QPen(Qt::white, 2));
        p.setBrush(c.robot);
    } else {
        p.setPen(QPen(c.robot, 2, Qt::DashLine));
        p.setBrush(Qt::NoBrush);
    }
    p.drawEllipse(centre, dotR / 2, dotR / 2);
}

void drawGestureAroundRobot(QPainter &p, const ThemeColors &c, const QPointF &ctr, double s, const GestureState &st)
{
    p.save();
    p.setRenderHint(QPainter::Antialiasing, true);
    QFont f = p.font();
    f.setPixelSize(qMax(9, qRound(12 * s)));
    p.setFont(f);
    QFont fb = f;
    fb.setBold(true);

    const double barW    = 14 * s;
    const double vOffset = 75 * s;
    const double hOffset = 75 * s;
    const double vHalf   = 50 * s;
    const double hHalf   = 50 * s;

    // zvisly pruh = linearna rychlost (prava ruka) - stred Y v ctr.y()
    const QRectF vBar(ctr.x() + vOffset - barW / 2.0, ctr.y() - vHalf, barW, 2 * vHalf);
    drawAxis(p, c, vBar, true, st.rightTracked, st.rightActive, st.linear);
    p.setFont(fb);
    p.setPen(c.text);
    p.drawText(QRectF(vBar.center().x() - 14 * s, vBar.top() - 19 * s, 28 * s, 17 * s), Qt::AlignCenter, "+");
    p.drawText(QRectF(vBar.center().x() - 14 * s, vBar.bottom() + 2 * s, 28 * s, 17 * s), Qt::AlignCenter, QString(QChar(0x2212)));

    // vodorovny pruh = uhlova rychlost (lava ruka) - stred X v ctr.x()
    const QRectF hBar(ctr.x() - hHalf, ctr.y() + hOffset - barW / 2.0, 2 * hHalf, barW);
    drawAxis(p, c, hBar, false, st.leftTracked, st.leftActive, st.angular);
    p.setFont(fb);
    p.setPen(c.text);
    p.drawText(QRectF(hBar.left() - 20 * s, hBar.center().y() - 9 * s, 18 * s, 18 * s), Qt::AlignCenter, QString(QChar(0x25C0)));
    p.drawText(QRectF(hBar.right() + 2 * s, hBar.center().y() - 9 * s, 18 * s, 18 * s), Qt::AlignCenter, QString(QChar(0x25B6)));

    p.restore();
}
