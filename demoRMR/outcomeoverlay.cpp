#include "outcomeoverlay.h"

#include <QFontMetrics>
#include <QLinearGradient>
#include <QPainter>
#include <QPainterPath>
#include <QRandomGenerator>
#include <algorithm>
#include <cmath>
#include <iterator>

namespace {
constexpr double kGravity = 260.0; // px/s^2
constexpr int kPieces = 180;
} // namespace

OutcomeOverlay::OutcomeOverlay(QWidget *parent) : QWidget(parent)
{
    hide();
    m_timer.setInterval(33);
    connect(&m_timer, &QTimer::timeout, this, &OutcomeOverlay::step);
}

void OutcomeOverlay::play(Kind kind, const QString &title, const QString &subtitle, int durationMs)
{
    m_kind = kind;
    m_title = title;
    m_subtitle = subtitle;
    m_durationMs = durationMs;
    m_pieces.clear();
    // The pieces are created in the first step(): a hidden overlay has not been
    // sized by the layout yet, so width() / height() are not valid here.
    m_needSpawn = kind == Kind::Success;
    m_clock.start();
    m_lastMs = 0;
    m_timer.start();
    show();
    raise();
}

void OutcomeOverlay::spawnConfetti()
{
    m_needSpawn = false;
    auto *rng = QRandomGenerator::global();
    const QColor colors[] = {QColor("#E53935"), QColor("#FDD835"), QColor("#43A047"), QColor("#1E88E5"),
                             QColor("#8E24AA"), QColor("#FB8C00"), QColor("#EC407A")};
    for (int i = 0; i < kPieces; ++i) {
        Piece piece;
        // Start above the top edge, spread over the whole width and a short delay.
        piece.pos = QPointF(rng->bounded(std::max(1, width())), -rng->bounded(std::max(1, height())));
        piece.velocity = QPointF(rng->bounded(160) - 80, 60 + rng->bounded(120));
        piece.angle = rng->bounded(360);
        piece.spin = rng->bounded(600) - 300;
        piece.size = QSizeF(6 + rng->bounded(6), 10 + rng->bounded(8));
        piece.color = colors[rng->bounded(int(std::size(colors)))];
        m_pieces << piece;
    }
}

void OutcomeOverlay::step()
{
    const qint64 now = m_clock.elapsed();
    if (now >= m_durationMs) {
        m_timer.stop();
        hide();
        return;
    }
    if (m_needSpawn)
        spawnConfetti();
    const double dt = (now - m_lastMs) / 1000.0;
    m_lastMs = now;
    for (Piece &piece : m_pieces) {
        piece.velocity.ry() += kGravity * dt * 0.35; // paper falls slowly
        piece.velocity.rx() *= 0.995;
        piece.pos += piece.velocity * dt;
        piece.angle += piece.spin * dt;
    }
    update();
}

void OutcomeOverlay::mousePressEvent(QMouseEvent *)
{
    m_timer.stop();
    hide();
}

void OutcomeOverlay::paintEvent(QPaintEvent *)
{
    QPainter p(this);
    p.setRenderHint(QPainter::Antialiasing);
    const double t = m_clock.elapsed() / 1000.0;
    if (m_kind == Kind::Success)
        paintSuccess(p, t);
    else
        paintFailure(p, t);
}

void OutcomeOverlay::paintSuccess(QPainter &p, double t)
{
    for (const Piece &piece : m_pieces) {
        p.save();
        p.translate(piece.pos);
        p.rotate(piece.angle);
        // Width oscillates to imitate a paper piece flipping in the air.
        const double flip = std::abs(std::cos(piece.angle * 3.14159 / 90.0));
        const QSizeF s(piece.size.width() * (0.3 + 0.7 * flip), piece.size.height());
        p.fillRect(QRectF(QPointF(-s.width() / 2, -s.height() / 2), s), piece.color);
        p.restore();
    }

    const double alpha = std::clamp(std::min(t / 0.4, (m_durationMs / 1000.0 - t) / 0.6), 0.0, 1.0);
    QFont f = font();
    f.setBold(true);
    f.setPixelSize(std::max(24, height() / 12));
    QFont small = font();
    small.setPixelSize(std::max(14, height() / 32));
    const QFontMetrics fm(f), sm(small);
    const int boxW = std::max(fm.horizontalAdvance(m_title), sm.horizontalAdvance(m_subtitle)) + 60;
    const int boxH = fm.height() + sm.height() + 40;
    const QRectF box(rect().center() - QPointF(boxW / 2.0, boxH / 2.0), QSizeF(boxW, boxH));
    p.setPen(Qt::NoPen);
    p.setBrush(QColor(30, 123, 52, int(225 * alpha)));
    p.drawRoundedRect(box, 16, 16);
    p.setPen(QColor(255, 255, 255, int(255 * alpha)));
    p.setFont(f);
    p.drawText(box.adjusted(0, 14, 0, -sm.height() - 14), Qt::AlignCenter, m_title);
    p.setFont(small);
    p.drawText(box.adjusted(0, fm.height() + 14, 0, -12), Qt::AlignCenter, m_subtitle);
}

void OutcomeOverlay::paintFailure(QPainter &p, double t)
{
    const double total = m_durationMs / 1000.0;
    const double fadeOut = std::clamp((total - t) / 0.8, 0.0, 1.0);
    const double dim = std::clamp(t / 1.0, 0.0, 1.0) * fadeOut;
    p.fillRect(rect(), QColor(0, 0, 0, int(110 * dim)));

    // Dark band across the middle, soft at the edges.
    const double bandH = height() * 0.24;
    const QRectF band(0, (height() - bandH) / 2.0, width(), bandH);
    QLinearGradient g(band.topLeft(), band.bottomLeft());
    g.setColorAt(0.0, QColor(0, 0, 0, 0));
    g.setColorAt(0.25, QColor(0, 0, 0, int(215 * dim)));
    g.setColorAt(0.75, QColor(0, 0, 0, int(215 * dim)));
    g.setColorAt(1.0, QColor(0, 0, 0, 0));
    p.fillRect(band, g);

    // Large red serif letters fading in and slowly growing.
    const double textAlpha = std::clamp((t - 0.4) / 1.6, 0.0, 1.0) * fadeOut;
    const double grow = 1.0 + 0.06 * std::min(t / total, 1.0);
    QFont f("Times New Roman");
    f.setStyleHint(QFont::Serif);
    f.setPixelSize(std::max(28, int(bandH * 0.55)));
    f.setLetterSpacing(QFont::PercentageSpacing, 108);
    p.save();
    p.translate(band.center());
    p.scale(grow, grow);
    p.translate(-band.center());
    p.setFont(f);
    p.setPen(QColor(168, 18, 18, int(255 * textAlpha)));
    p.drawText(band, Qt::AlignCenter, m_title);
    p.restore();

    QFont small = font();
    small.setPixelSize(std::max(14, height() / 34));
    p.setFont(small);
    p.setPen(QColor(220, 220, 220, int(230 * textAlpha)));
    p.drawText(QRectF(0, band.bottom(), width(), small.pixelSize() * 2.5), Qt::AlignCenter, m_subtitle);
}
