#include "theme.h"

#include <QApplication>
#include <QSettings>
#include <QStyle>
#include <QWidget>

Theme::Theme()
{
    m_pink = QSettings().value("ui/pinkMode", false).toBool();
    apply();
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
    QSettings().setValue("ui/pinkMode", pink);
    apply();
    emit changed();
}

void Theme::setProperty(QWidget *widget, const char *name, const QVariant &value)
{
    if (widget->property(name) == value)
        return;
    widget->setProperty(name, value);
    widget->style()->unpolish(widget);
    widget->style()->polish(widget);
}

void Theme::apply()
{
    ThemeColors &c = m_colors;
    // Status colours stay identical in both modes so their meaning never changes.
    c.ok = QColor("#1E7B34");
    c.warning = QColor("#E09A00");
    c.danger = QColor("#C62828");
    c.mapWall = QColor("#1B1F27");
    c.operationPoint = QColor("#E07B00");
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
    c.transitPoint = c.primary;
    c.robot = c.text;

    const QString border = m_pink ? "#B9778F" : "#7C93B3";
    const QString pressed = m_pink ? "#F2C4D5" : "#C7D6EA";
    const QString soft = m_pink ? "#F9D9E8" : "#D8E6F8";
    QString css = R"(
QWidget { background: @bg@; color: @text@; font-size: 15px; }
QLabel { background: transparent; }
QToolTip { background: #FFFFFF; color: @text@; border: 1px solid @border@; padding: 4px; }
QFrame[role="card"] { background: @surface@; border: 1px solid @border@; border-radius: 10px; }
QFrame[role="card"] QLabel { background: transparent; }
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
QPushButton { background: @surface@; border: 2px solid @border@; border-radius: 9px; padding: 6px 10px;
              min-height: 28px; font-weight: bold; } /* 28 + padding + border = 44 px touch target */
QPushButton:hover { border-color: @primary@; }
QPushButton:pressed { background: @pressed@; }
QPushButton:checked { background: @primary@; color: #FFFFFF; border-color: @primary@; }
QPushButton:disabled { background: @soft@; color: #8A93A0; border-style: dashed; }
QPushButton[role="primary"] { background: @primary@; color: #FFFFFF; border-color: @primary@; }
QPushButton[role="primary"]:disabled { background: @soft@; color: #8A93A0; border-color: @border@; }
QPushButton[role="stop"] { background: @danger@; color: #FFFFFF; border: 3px solid #7F1414; font-size: 24px;
                           min-height: 64px; border-radius: 12px; }
QPushButton[role="stop"]:pressed { background: #9E1F1F; }
QPushButton[role="stop"][latched="true"] { background: #FFFFFF; color: @danger@; border: 4px solid @danger@; font-size: 17px; }
QPushButton[role="record"][recording="true"] { background: @danger@; color: #FFFFFF; border-color: #7F1414; }
QPushButton[role="tool"] { min-width: 40px; }
QPushButton[role="pad"] { font-size: 20px; min-width: 52px; min-height: 32px; }
QFrame[role="toppanel"] { background: @surface@; border: 2px solid @border@; border-radius: 10px; }
QFrame[role="toppanel"] QLabel { background: transparent; }
QFrame[role="vsep"] { background: @border@; min-width: 2px; max-width: 2px; border: none; }
QFrame[role="conn"] { background: @bg@; border: 1px solid @border@; border-radius: 8px; }
QFrame[role="conn"][state="alarm"] { background: @danger@; border: 3px solid #7F1414; }
QFrame[role="conn"][state="alarm"][blink="true"] { border-color: #FFFFFF; }
QFrame[role="conn"][state="warn"] { background: #FFB000; border: 2px solid #8A5F00; }
QFrame[role="conn"][state="alarm"] QLabel { color: #FFFFFF; font-weight: bold; font-size: 17px; }
QFrame[role="conn"][state="warn"] QLabel { color: #1A1300; font-weight: bold; }
QLabel[role="ball"][found="true"] { background: @ok@; color: #FFFFFF; border-radius: 6px; padding: 4px 6px; font-weight: bold; }
QLabel[role="ball"][found="false"] { color: @muted@; font-weight: bold; }
QLabel[role="banner"] { border-radius: 8px; padding: 8px 12px; font-weight: bold; font-size: 15px; }
QLabel[role="banner"][level="danger"] { background: @danger@; color: #FFFFFF; }
QLabel[role="banner"][level="warn"] { background: #FFB000; color: #1A1300; }
QLabel[role="banner"][level="info"] { background: @primary@; color: #FFFFFF; }
QLabel[role="toast"] { background: rgba(23,34,48,220); color: #FFFFFF; border-radius: 8px; padding: 8px 14px; }
QLabel[role="toast"][level="danger"] { background: @danger@; }
QProgressBar { border: 1px solid @border@; border-radius: 6px; background: #FFFFFF; text-align: center; min-height: 18px; }
QProgressBar::chunk { background: @primary@; border-radius: 5px; }
QListWidget { background: #FFFFFF; border: 1px solid @border@; border-radius: 8px; }
QListWidget::item { padding: 8px; }
QListWidget::item:selected { background: @primary@; color: #FFFFFF; }
QSlider::groove:horizontal { height: 8px; background: @soft@; border-radius: 4px; }
QSlider::sub-page:horizontal { background: @danger@; border-radius: 4px; }
QSlider::handle:horizontal { background: @danger@; width: 22px; margin: -8px 0; border-radius: 11px; }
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
        .replace("@soft@", soft);
    qApp->setStyleSheet(css);
}
