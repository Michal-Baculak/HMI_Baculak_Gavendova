#include "theme.h"

#include <QApplication>
#include <QStyle>
#include <QWidget>

Theme::Theme()
{
    apply(); // the application always starts in the blue mode
}

Theme &Theme::instance()
{
    static Theme theme;
    return theme;
}

void Theme::setPink(bool pink)
{
    if (pink == m_pink)
        return;
    m_pink = pink;
    apply();
    emit changed();
}

void Theme::setProperty(QWidget *widget, const char *name, const QVariant &value)
{
    if (widget->property(name) == value)
        return;
    widget->setProperty(name, value);
    // Children are re-polished too: rules such as QFrame[state="..."] QLabel style the
    // children by the parent's property, and Qt does not update them on its own.
    QList<QWidget *> widgets{widget};
    widgets += widget->findChildren<QWidget *>();
    for (QWidget *w : widgets) {
        w->style()->unpolish(w);
        w->style()->polish(w);
        w->update();
    }
}

void Theme::apply()
{
    ThemeColors &c = m_colors;
    // Status colours stay identical in both modes so their meaning never changes.
    c.ok = QColor("#1E7B34");
    c.warning = QColor("#FFB000"); // the one orange used everywhere (connection box, banner, battery)
    c.danger = QColor("#C62828");
    c.mapWall = QColor("#1B1F27");
    c.lidar = QColor("#1FA34A");   // LiDAR points are green in both modes
    c.ball = QColor("#E01010");
    if (m_pink) {
        c.background = QColor("#FFF6F9");
        c.surface = QColor("#FBE4EC");
        c.mapFree = QColor("#FFFFFF");
        c.grid = QColor("#F6D3E1");
        c.text = QColor("#2A1520");
        c.muted = QColor("#6B4558");
        c.primary = QColor("#B3286F");
    } else {
        c.background = QColor("#F3F7FC");
        c.surface = QColor("#E3ECF7");
        c.mapFree = QColor("#FFFFFF");
        c.grid = QColor("#D8E6F8");
        c.text = QColor("#172230");
        c.muted = QColor("#4F5D70");
        c.primary = QColor("#1F5FA8");
    }
    // The inflated wall zone follows the colour mode.
    c.unsafeZone = QColor(c.primary.red(), c.primary.green(), c.primary.blue(), 48);
    c.route = c.primary;
    c.routePoint = c.primary; // transit = ring, operation = full circle, both in this colour
    c.robot = c.text;

    const QString border = m_pink ? "#B9778F" : "#7C93B3";
    const QString pressed = m_pink ? "#F2C4D5" : "#C7D6EA";
    const QString soft = m_pink ? "#F9D9E8" : "#D8E6F8";
    const QString progress = m_pink ? "#EBA3C6" : "#9DC0E8"; // light fill, the dark text stays readable
    QString css = R"(
QWidget { background: @bg@; color: @text@; font-size: 15px; }
QLabel { background: transparent; }
QToolTip { background: #FFFFFF; color: @text@; border: 1px solid @border@; padding: 4px; }
QFrame[role="card"] { background: @surface@; border: 1px solid @border@; border-radius: 10px; }
QFrame[role="card"] QLabel { background: transparent; color: #000000; }
QFrame[role="card"] QProgressBar { color: #000000; }
QLabel[role="title"] { font-size: 13px; font-weight: bold; color: @muted@; }
QLabel[role="hero"] { font-size: 44px; font-weight: bold; color: @muted@; }
QLabel[role="muted"] { color: @muted@; }
QLabel[state="ok"] { color: @ok@; font-weight: bold; }
QLabel[state="warn"] { color: #8A5F00; font-weight: bold; }
QLabel[state="err"] { color: @danger@; font-weight: bold; }
QLabel[state="off"] { color: @muted@; font-weight: bold; }
QLineEdit { background: #FFFFFF; border: 2px solid @border@; border-radius: 8px; padding: 4px 8px; min-height: 32px; }
QLineEdit:focus { border-color: @primary@; }
QLineEdit:disabled { background: @soft@; color: @muted@; border-style: dashed; }
QPushButton { background: @surface@; color: #000000; border: 2px solid @border@; border-radius: 9px; padding: 6px 10px;
              min-height: 28px; font-weight: bold; } /* 28 + padding + border = 44 px touch target */
QPushButton:hover { border-color: @primary@; }
QPushButton:pressed { background: @pressed@; }
QPushButton:checked { background: @primary@; color: #FFFFFF; border-color: @primary@; }
QPushButton:disabled { background: @soft@; color: #8A93A0; border-style: dashed; }
QPushButton[role="primary"] { background: @primary@; color: #FFFFFF; border-color: @primary@; }
QPushButton[role="primary"]:disabled { background: @soft@; color: #8A93A0; border-color: @border@; }
QPushButton[role="stop"] { background: @danger@; color: #FFFFFF; border: 3px solid #7F1414; font-size: 24px;
                           min-height: 46px; border-radius: 12px; }
QPushButton[role="stop"]:pressed { background: #9E1F1F; }
QPushButton[role="stop"][latched="true"] { background: #FFFFFF; color: @danger@; border: 4px solid @danger@; font-size: 17px; }
QPushButton[role="tool"] { background: #FFFFFF; color: #000000; text-align: left; padding: 3px 8px 3px 10px; min-width: 40px; min-height: 24px; }
QWidget[role="plain"] { background: transparent; }
QPushButton[role="small"] { padding: 3px 10px; min-height: 24px; }
QPushButton[role="tool"]:checked { background: @pressed@; color: #000000; border: 3px solid @primary@; }
QPushButton[role="tool"]:disabled { background: @soft@; color: #8A93A0; }
QLabel[role="section"] { font-size: 12px; font-weight: bold; color: #000000; }
QPushButton[role="pad"] { font-size: 20px; min-width: 52px; min-height: 32px; }
QFrame[role="toppanel"] { background: @surface@; border: 2px solid @border@; border-radius: 10px; }
QFrame[role="toppanel"] QLabel { background: transparent; }
QWidget[role="group"] { background: transparent; }
QLabel[role="headline"] { font-size: 15px; font-weight: bold; color: #000000; }
QFrame[role="vsep"] { background: @border@; min-width: 2px; max-width: 2px; border: none; }
QFrame[role="hsep"] { background: @border@; min-height: 2px; max-height: 2px; border: none; }
QFrame[role="conn"] { background: transparent; border: 1px solid @border@; border-radius: 8px; }
QFrame[role="conn"][state="warn"] { background: #FFB000; border: 2px solid #8A5F00; }
QFrame[role="conn"][state="offline"] { background: #FFB000; border: 3px solid #8A5F00; }
QFrame[role="conn"][state="offline"] QLabel { color: #000000; font-weight: bold; font-size: 17px; }
QFrame[role="conn"][state="warn"] QLabel { color: #000000; font-weight: bold; }
QLabel[role="ball"][found="true"] { background: @ok@; color: #FFFFFF; border-radius: 6px; padding: 4px 6px; font-weight: bold; }
QLabel[role="ball"][found="false"] { color: #000000; font-weight: bold; }
QLabel[role="banner"] { border-radius: 8px; padding: 8px 12px; font-weight: bold; font-size: 15px; }
QLabel[role="banner"][level="danger"] { background: @danger@; color: #FFFFFF; }
QLabel[role="banner"][level="warn"] { background: #FFB000; color: #000000; }
QLabel[role="banner"][level="info"] { background: @primary@; color: #FFFFFF; }
QLabel[role="toast"] { background: rgba(23,34,48,220); color: #FFFFFF; border-radius: 8px; padding: 8px 14px; }
QLabel[role="toast"][level="danger"] { background: @danger@; }
QProgressBar { border: 1px solid @border@; border-radius: 6px; background: #FFFFFF; text-align: center; min-height: 18px; font-weight: bold; }
QProgressBar::chunk { background: @progress@; border-radius: 5px; }
QListWidget { background: #FFFFFF; border: 1px solid @border@; border-radius: 8px; }
QListWidget::item { padding: 8px; }
QListWidget::item:selected { background: @primary@; color: #FFFFFF; }
QSlider:horizontal { min-height: 28px; }
QSlider::groove:horizontal { height: 8px; background: @soft@; border-radius: 4px; }
QSlider::sub-page:horizontal { background: @danger@; border-radius: 4px; }
QSlider::handle:horizontal { background: @danger@; width: 22px; height: 22px; margin: -7px 0; border-radius: 11px; }
QComboBox { background: #FFFFFF; border: 2px solid @border@; border-radius: 8px; padding: 4px 8px; min-height: 32px; }
QCheckBox { background: transparent; spacing: 8px; }
QCheckBox::indicator { width: 22px; height: 22px; }
)";
    css.replace("@bg@", c.background.name())
        .replace("@surface@", c.surface.name())
        .replace("@text@", c.text.name())
        .replace("@muted@", c.muted.name())
        .replace("@primary@", c.primary.name())
        .replace("@danger@", c.danger.name())
        .replace("@ok@", c.ok.name())
        .replace("@border@", border)
        .replace("@pressed@", pressed)
        .replace("@soft@", soft)
        .replace("@progress@", progress);
    qApp->setStyleSheet(css);
}
