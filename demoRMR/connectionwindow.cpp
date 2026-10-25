#include "connectionwindow.h"
#include "theme.h"

#include <QEvent>
#include <QFrame>
#include <QHBoxLayout>
#include <QKeyEvent>
#include <QLabel>
#include <QLineEdit>
#include <QPushButton>
#include <QResizeEvent>
#include <QRegularExpression>
#include <QRegularExpressionValidator>
#include <QSettings>
#include <QVBoxLayout>

ConnectionWindow::ConnectionWindow(QWidget *parent)
    : QWidget(parent), m_locked(false)
{
    setAttribute(Qt::WA_StyledBackground, true);
    setWindowTitle("Robot HMI - Connection");
    setMinimumSize(360, 320);
    resize(1020, 700);

    auto *card = new QFrame;
    card->setObjectName("card");
    card->setMinimumWidth(260);
    card->setMaximumWidth(620);

    auto *title = new QLabel("Connect to robot");
    title->setProperty("role", "title");
    title->setAlignment(Qt::AlignCenter);

    const QRegularExpression octRx(QStringLiteral(R"RX(^(25[0-5]|2[0-4]\d|1\d\d|\d{0,2})$)RX"));
    auto *octRow = new QHBoxLayout;
    octRow->setSpacing(8);
    for (int i = 0; i < 4; ++i) {
        m_oct[i] = new QLineEdit;
        m_oct[i]->setProperty("role", "octet");
        m_oct[i]->setAlignment(Qt::AlignCenter);
        m_oct[i]->setMaxLength(3);
        m_oct[i]->setValidator(new QRegularExpressionValidator(octRx, m_oct[i]));
        m_oct[i]->setInputMethodHints(Qt::ImhDigitsOnly);
        m_oct[i]->setAccessibleName(QString("IP address part %1").arg(i + 1));
        m_oct[i]->installEventFilter(this);
        octRow->addWidget(m_oct[i], 1);
        if (i < 3) {
            auto *dot = new QLabel(".");
            dot->setProperty("role", "title");
            octRow->addWidget(dot);
        }
        connect(m_oct[i], &QLineEdit::textEdited, this, [this, i]() { onOctetEdited(i); });
        connect(m_oct[i], &QLineEdit::textChanged, this, &ConnectionWindow::updateState);
        connect(m_oct[i], &QLineEdit::returnPressed, this, &ConnectionWindow::onConnectClicked);
    }

    m_hint = new QLabel;
    m_hint->setProperty("role", "muted");
    m_hint->setAlignment(Qt::AlignCenter);
    m_hint->setWordWrap(true);
    m_hint->setMinimumHeight(44);

    m_status = new QLabel;
    m_status->setObjectName("alertBanner");
    m_status->setAlignment(Qt::AlignCenter);
    m_status->setWordWrap(true);

    m_connect = new QPushButton("Connect");
    m_connect->setObjectName("btnConnect");
    m_connect->setProperty("role", "ok");

    m_sim = new QPushButton("Use simulator (127.0.0.1)");

    auto *cl = new QVBoxLayout(card);
    cl->setContentsMargins(28, 24, 28, 24);
    cl->setSpacing(12);
    cl->addWidget(title);
    cl->addLayout(octRow);
    cl->addWidget(m_hint);
    cl->addWidget(m_status);
    cl->addWidget(m_connect);
    cl->addWidget(m_sim);

    m_mode = new QPushButton(Theme::toggleText());

    auto *bottom = new QHBoxLayout;
    bottom->addStretch(1);
    bottom->addWidget(m_mode);

    auto *centerRow = new QHBoxLayout;
    centerRow->addStretch(1);
    centerRow->addWidget(card, 4);
    centerRow->addStretch(1);

    auto *lay = new QVBoxLayout(this);
    lay->setContentsMargins(24, 24, 24, 24);
    lay->addStretch(1);
    lay->addLayout(centerRow);
    lay->addStretch(1);
    lay->addLayout(bottom);

    connect(m_sim, &QPushButton::clicked, this, [this]() {
        const char *parts[4] = {"127", "0", "0", "1"};
        for (int i = 0; i < 4; ++i) m_oct[i]->setText(parts[i]);
    });
    connect(m_connect, &QPushButton::clicked, this, &ConnectionWindow::onConnectClicked);
    connect(m_mode, &QPushButton::clicked, this, []() { Theme::instance().toggle(); });

    // posledna pouzita IP
    QSettings s;
    const QStringList last = s.value("robot/ip", "127.0.0.1").toString().split('.');
    for (int i = 0; i < 4 && i < last.size(); ++i)
        m_oct[i]->setText(last[i]);

    updateState();
    setStatus(Icon::dot() + " Not connected. Enter the robot IP address and press Connect.", "info");
}

QString ConnectionWindow::ip() const
{
    QStringList p;
    for (int i = 0; i < 4; ++i) p << m_oct[i]->text().trimmed();
    return p.join('.');
}

bool ConnectionWindow::isIpValid() const
{
    for (int i = 0; i < 4; ++i)
        if (m_oct[i]->text().isEmpty()) return false;
    return true;
}

void ConnectionWindow::setLocked(bool locked)
{
    m_locked = locked;
    updateState();
}

void ConnectionWindow::setStatus(const QString &text, const QString &level)
{
    m_status->setText(text);
    Theme::setProp(m_status, "level", level);
}

void ConnectionWindow::updateState()
{
    const bool ok = isIpValid();
    for (int i = 0; i < 4; ++i)
        m_oct[i]->setEnabled(!m_locked);
    m_sim->setEnabled(!m_locked);
    m_connect->setEnabled(ok && !m_locked);

    bool empty = true;
    for (int i = 0; i < 4; ++i) if (!m_oct[i]->text().isEmpty()) empty = false;

    if (ok)
        m_hint->setText(Icon::ok() + " Address format is valid.");
    else if (empty)
        m_hint->setText("Enter the IPv4 address of the robot, e.g. 192.168.1.11.");
    else
        m_hint->setText(Icon::warn() + " Incomplete address - fill in all four parts (0-255).");
}

void ConnectionWindow::onOctetEdited(int index)
{
    const QString t = m_oct[index]->text();
    if (index < 3 && (t.length() == 3 || (t.length() == 2 && t.toInt() > 25)))
        m_oct[index + 1]->setFocus(), m_oct[index + 1]->selectAll();
}

bool ConnectionWindow::eventFilter(QObject *obj, QEvent *event)
{
    if (event->type() == QEvent::KeyPress) {
        auto *ke = static_cast<QKeyEvent *>(event);
        for (int i = 0; i < 4; ++i) {
            if (obj != m_oct[i]) continue;
            if ((ke->key() == Qt::Key_Period || ke->key() == Qt::Key_Comma || ke->key() == Qt::Key_Space) && i < 3) {
                m_oct[i + 1]->setFocus();
                m_oct[i + 1]->selectAll();
                return true;
            }
            if (ke->key() == Qt::Key_Backspace && m_oct[i]->text().isEmpty() && i > 0) {
                m_oct[i - 1]->setFocus();
                m_oct[i - 1]->setCursorPosition(m_oct[i - 1]->text().length());
                return true;
            }
        }
    }
    return QWidget::eventFilter(obj, event);
}

void ConnectionWindow::onConnectClicked()
{
    if (m_locked)
        return;
    if (!isIpValid()) {
        setStatus(Icon::err() + " ERROR: incomplete IP address.", "error");
        return;
    }
    QSettings s;
    s.setValue("robot/ip", ip());
    setStatus(Icon::dot() + " Connecting to " + ip() + " ...", "info");
    emit connectRequested(ip());
}

void ConnectionWindow::resizeEvent(QResizeEvent *event)
{
    QWidget::resizeEvent(event);
    Theme::instance().fitToWindow(event->size());
}
