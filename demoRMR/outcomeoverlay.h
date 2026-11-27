#ifndef OUTCOMEOVERLAY_H
#define OUTCOMEOVERLAY_H

#include <QColor>
#include <QElapsedTimer>
#include <QTimer>
#include <QVector>
#include <QWidget>

class QPainter;

// Full-area animation shown when a mission ends: confetti for a successful mission
// (ball found), a dark "MISSION FAILED" screen otherwise. A tap closes it early.
class OutcomeOverlay : public QWidget
{
    Q_OBJECT
public:
    enum class Kind { Success, Failure };

    explicit OutcomeOverlay(QWidget *parent = nullptr);
    void play(Kind kind, const QString &title, const QString &subtitle, int durationMs = 6000);

protected:
    void paintEvent(QPaintEvent *event) override;
    void mousePressEvent(QMouseEvent *event) override;

private:
    struct Piece
    {
        QPointF pos;
        QPointF velocity; // px/s
        double angle = 0.0;
        double spin = 0.0; // deg/s
        QSizeF size;
        QColor color;
    };

    Kind m_kind = Kind::Success;
    QString m_title;
    QString m_subtitle;
    int m_durationMs = 6000;
    QVector<Piece> m_pieces;
    QTimer m_timer;
    QElapsedTimer m_clock;
    qint64 m_lastMs = 0;

    bool m_needSpawn = false;

    void spawnConfetti();
    void step();
    void paintSuccess(QPainter &p, double t);
    void paintFailure(QPainter &p, double t);
};

#endif // OUTCOMEOVERLAY_H
