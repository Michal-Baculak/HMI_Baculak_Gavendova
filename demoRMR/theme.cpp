#include "theme.h"

#include <QApplication>
#include <QHash>
#include <QRegularExpression>
#include <QSettings>
#include <QStyle>
#include <QWidget>

Theme::Theme(QObject *parent) : QObject(parent), m_pink(false), m_scale(1.0)
{
}

Theme& Theme::instance()
{
    static Theme t;
    return t;
}

void Theme::load()
{
    QSettings s;
    m_pink = s.value("ui/pinkMode", false).toBool();
    apply();
}

void Theme::setPink(bool pink)
{
    if (pink == m_pink)
        return;
    m_pink = pink;
    QSettings s;
    s.setValue("ui/pinkMode", m_pink);
    apply();
    emit changed(m_pink);
}

void Theme::fitToWindow(const QSize &sz)
{
    double s = qMin(sz.width() / 1020.0, sz.height() / 700.0);
    s = qBound(0.5, qRound(s * 20.0) / 20.0, 1.0);
    if (qAbs(s - m_scale) < 0.01)
        return;
    m_scale = s;
    apply();
    emit scaleChanged(m_scale);
}

QString Theme::toggleText()
{
    return "Pink / Blue mode";
}

void Theme::setProp(QWidget *w, const char *name, const QVariant &value)
{
    if (!w || w->property(name) == value)
        return;
    w->setProperty(name, value);
    w->style()->unpolish(w);
    w->style()->polish(w);
    w->update();
}

static QHash<QString, QString> palette(bool pink)
{
    QHash<QString, QString> p;
    p["ok"] = "#1E7B34";          p["okPressed"] = "#165C27";     p["onOk"] = "#FFFFFF";      p["okText"] = "#1E7B34";
    p["warn"] = "#FFB000";   p["onWarn"] = "#1A1300";
    p["warnBorder"] = "#8A5F00";  p["warnText"] = "#8A5F00";
    p["danger"] = "#C62828";      p["dangerPressed"] = "#9E1F1F"; p["onDanger"] = "#FFFFFF";
    p["dangerBorder"] = "#7F1414";  p["dangerText"] = "#B71C1C";
    p["field"] = "#FFFFFF";       p["onPrimary"] = "#FFFFFF";

    if (pink) {
        p["bg"] = "#FFF6F9";
        p["btn"] = "#FBE4EC";         p["btnPressed"] = "#F2C4D5";
        p["border"] = "#B9778F";      p["text"] = "#2A1520";      p["muted"] = "#6B4558";
        p["disabledBg"] = "#F3E9ED";  p["disabledText"] = "#80687A";
        p["primary"] = "#B3286F";
        p["primarySoft"] = "#F9D9E8"; p["onPrimarySoft"] = "#5A0F37";
    } else {
        p["bg"] = "#F3F7FC";
        p["btn"] = "#E3ECF7";         p["btnPressed"] = "#C7D6EA";
        p["border"] = "#7C93B3";      p["text"] = "#172230";      p["muted"] = "#4F5D70";
        p["disabledBg"] = "#E6E9EE";  p["disabledText"] = "#6C7788";
        p["primary"] = "#1F5FA8";
        p["primarySoft"] = "#D8E6F8"; p["onPrimarySoft"] = "#10335C";
    }
    return p;
}

void Theme::apply()
{
    const QHash<QString, QString> p = palette(m_pink);

    m_colors.window      = QColor(p["bg"]);
    m_colors.canvasBg    = QColor(p["bg"]);
    m_colors.border      = QColor(p["border"]);
    m_colors.grid        = QColor(p["primarySoft"]);
    m_colors.text        = QColor(p["text"]);
    m_colors.muted       = QColor(p["muted"]);
    m_colors.point       = QColor(p["primary"]);
    m_colors.pointWarn   = QColor("#D98200");
    m_colors.pointDanger = QColor("#C62828");
    m_colors.ok          = QColor(p["ok"]);
    m_colors.robot       = QColor(p["primary"]);

    if (qApp)
        qApp->setStyleSheet(buildStyleSheet());
}

QString Theme::buildStyleSheet() const
{
    QString css = QString::fromLatin1(R"QSS(
/* ---------- zaklad ---------- */
QWidget            { background-color: @bg@; color: @text@; font-size: @f(16)@px; }
QMainWindow        { background-color: @bg@; }
/* centralWidget a plocha lidaru musia byt priehladne, lebo sa do nich kresli z MainWindow::paintEvent */
QWidget#centralWidget { background: transparent; }
QWidget#widget        { background: transparent; }
/* parkovaci asistent a ovladanie rychlosti v kamere: bez akehokolvek pozadia (kreslia sa priamo nad obrazom) */
QWidget#parkingView, QWidget#gestureView { background: transparent; border: none; }
QLabel             { background: transparent; }
QToolTip           { background-color: @field@; color: @text@; border: 1px solid @border@; padding: 4px; }


/* ---------- karta na obrazovke pripojenia ---------- */
QFrame#card { background-color: @field@; border: 3px solid @primary@; border-radius: 16px; }
QFrame#card QLabel { background: transparent; }

/* ---------- texty ---------- */
QLabel[role="title"] { font-size: @f(28)@px; font-weight: bold; }
QLabel[role="muted"] { color: @muted@; }
QLabel[state="ok"]   { color: @okText@;     font-weight: bold; }
QLabel[state="warn"] { color: @warnText@;   font-weight: bold; }
QLabel[state="err"]  { color: @dangerText@; font-weight: bold; }
QLabel[state="off"]  { color: @muted@;      font-weight: bold; }

/* ---------- pole pre text ---------- */
QLineEdit { background-color: @field@; color: @text@; border: 2px solid @border@; border-radius: 8px;
            padding: @s(6)@px @s(10)@px; min-height: @s(36)@px; selection-background-color: @primary@; selection-color: @onPrimary@; }
QLineEdit:focus       { border-color: @primary@; }
QLineEdit:disabled    { background-color: @disabledBg@; color: @disabledText@; border-style: dashed; }
QLineEdit[role="octet"] { font-size: @f(26)@px; font-family: Consolas, "DejaVu Sans Mono", monospace; min-height: @s(52)@px; padding: 4px; }

/* ---------- tlacidla: min. 44 px vysoke (dotyk), jasny stav hover/pressed/focus/disabled ---------- */
QPushButton { background-color: @btn@; color: @text@; border: 2px solid @border@; border-radius: 10px;
              padding: @s(8)@px @s(16)@px; min-height: @s(44)@px; min-width: @s(48)@px; font-weight: bold; }
QPushButton:hover   { border-color: @primary@; }
QPushButton:focus   { border-color: @primary@; }
QPushButton:pressed { background-color: @btnPressed@; }

QPushButton[role="ok"]              { background-color: @ok@; color: @onOk@; border-color: @ok@; }
QPushButton[role="ok"]:pressed      { background-color: @okPressed@; }


/* SAFETY STOP: najvacsie, cervene, hrube okrajovanie */
QPushButton[role="estop"]           { background-color: @danger@; color: @onDanger@; border: 4px solid @dangerBorder@; }
QPushButton[role="estop"]:pressed   { background-color: @dangerPressed@; }

/* STOP/START: v obidvoch stavoch a vo vsetkych oknach rovnako velke */
QPushButton[big="true"]             { font-size: @f(22)@px; min-height: @s(84)@px; border-width: 4px; }

/* stlpec tlacidiel vlavo dole (hlavna obrazovka aj kamera): rovnaka sirka, skaluje sa s oknom */
QPushButton[side="true"]            { min-width: @s(160)@px; max-width: @s(160)@px; padding-left: @s(6)@px; padding-right: @s(6)@px; }

QPushButton#btnConnect              { font-size: @f(22)@px; min-height: @s(72)@px; }

/* disabled musi byt posledne: bez ohladu na rolu je tlacidlo sive, s prerusovanym okrajom */
QPushButton:disabled,
QPushButton[role]:disabled          { background-color: @disabledBg@; color: @disabledText@; border: 2px dashed @disabledText@; }

/* ---------- panel upozorni (OK / info / varovanie / chyba) ---------- */
QLabel#alertBanner { border-radius: 8px; padding: @s(10)@px @s(14)@px; font-size: @f(18)@px; font-weight: bold; min-height: @s(28)@px; }
QLabel#alertBanner[level="info"]  { background-color: @primarySoft@; color: @onPrimarySoft@; border: 2px solid @primary@; }
QLabel#alertBanner[level="warn"]  { background-color: @warn@;        color: @onWarn@;        border: 2px solid @warnBorder@; }
QLabel#alertBanner[level="error"] { background-color: @danger@;      color: @onDanger@;      border: 2px solid @dangerBorder@; }

/* dialog: min-width sa nesmie dat na vsetky QLabel (aj na ikonu) - polovica okna bola prazdna */
QMessageBox QLabel#qt_msgbox_label, QMessageBox QLabel#qt_msgbox_informativelabel { min-width: 0px; }
QMessageBox QPushButton { min-width: 110px; }
)QSS");

    const QHash<QString, QString> p = palette(m_pink);
    for (auto it = p.constBegin(); it != p.constEnd(); ++it)
        css.replace("@" + it.key() + "@", it.value());

    static const QRegularExpression re(QStringLiteral(R"RX(@([sf])\((\d+)\)@)RX"));
    QString out;
    int last = 0;
    QRegularExpressionMatchIterator it2 = re.globalMatch(css);
    while (it2.hasNext()) {
        const QRegularExpressionMatch m = it2.next();
        out += css.mid(last, m.capturedStart() - last);
        const int n = m.captured(2).toInt();
        int v = qRound(n * m_scale);
        v = (m.captured(1) == "f") ? qMax(11, v) : qMax(1, v);
        out += QString::number(v);
        last = m.capturedEnd();
    }
    out += css.mid(last);
    return out;
}
