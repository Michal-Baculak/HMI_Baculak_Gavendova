#ifndef THEME_H
#define THEME_H

#include <QColor>
#include <QObject>
#include <QVariant>

class QWidget;

// Colours shared by the stylesheet and the custom-painted views.
struct ThemeColors
{
    QColor background;
    QColor surface;
    QColor mapFree;
    QColor mapWall;
    QColor unsafeZone;
    QColor grid;
    QColor text;
    QColor muted;
    QColor primary;
    QColor route;
    QColor transitPoint;
    QColor operationPoint;
    QColor robot;
    QColor lidar;
    QColor ball;
    QColor ok;
    QColor warning;
    QColor danger;
};

// Two colour modes (Blue / Pink) as in the Task 1 design, switched at runtime.
class Theme : public QObject
{
    Q_OBJECT
public:
    static Theme &instance();

    bool isPink() const { return m_pink; }
    const ThemeColors &colors() const { return m_colors; }
    void setPink(bool pink);

    // Sets a dynamic property used by the stylesheet and re-polishes the widget.
    static void setProperty(QWidget *widget, const char *name, const QVariant &value);

signals:
    void changed();

private:
    Theme();
    void apply();

    bool m_pink = false;
    ThemeColors m_colors;
};

#endif // THEME_H
