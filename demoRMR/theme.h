#ifndef THEME_H
#define THEME_H

#include <QObject>
#include <QColor>
#include <QString>
#include <QSize>
#include <QChar>
#include <QVariant>

class QWidget;

namespace Icon {
inline QString ok()   { return QString(QChar(0x2714)); }
inline QString err()  { return QString(QChar(0x2716)); }
inline QString warn() { return QString(QChar(0x26A0)); }
inline QString dot()  { return QString(QChar(0x25CF)); }
inline QString ring() { return QString(QChar(0x25CB)); }
inline QString stop() { return QString(QChar(0x25A0)); }
}

struct ThemeColors
{
    QColor window;
    QColor canvasBg;
    QColor border;
    QColor grid;
    QColor text;
    QColor muted;
    QColor point;
    QColor pointWarn;
    QColor pointDanger;
    QColor ok;
    QColor robot;
};

class Theme : public QObject
{
    Q_OBJECT
public:
    static Theme& instance();

    bool isPink() const { return m_pink; }
    const ThemeColors& colors() const { return m_colors; }

    double scale() const { return m_scale; }
    void fitToWindow(const QSize &windowSize);

    void load();
    void setPink(bool pink);
    void toggle() { setPink(!m_pink); }

    static void setProp(QWidget *w, const char *name, const QVariant &value);

    /// Text pre tlacidlo prepinania farebnej schemy.
    static QString toggleText();

signals:
    void changed(bool pink);
    void scaleChanged(double scale);

private:
    explicit Theme(QObject *parent = nullptr);
    void apply();
    QString buildStyleSheet() const;

    bool m_pink;
    double m_scale;
    ThemeColors m_colors;
};

#endif // THEME_H
