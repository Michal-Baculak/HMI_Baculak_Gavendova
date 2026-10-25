#ifndef CONNECTIONWINDOW_H
#define CONNECTIONWINDOW_H

#include <QWidget>

class QLineEdit;
class QLabel;
class QPushButton;

class ConnectionWindow : public QWidget
{
    Q_OBJECT
public:
    explicit ConnectionWindow(QWidget *parent = nullptr);

    QString ip() const;
    bool    isIpValid() const;
    void setLocked(bool locked);
    void setStatus(const QString &text, const QString &level);

signals:
    void connectRequested(const QString &ip);

protected:
    bool eventFilter(QObject *obj, QEvent *event) override;
    void resizeEvent(QResizeEvent *event) override;

private slots:
    void onOctetEdited(int index);
    void onConnectClicked();
    void updateState();

private:
    QLineEdit   *m_oct[4];
    QLabel      *m_hint;
    QLabel      *m_status;
    QPushButton *m_sim;
    QPushButton *m_connect;
    QPushButton *m_mode;
    bool         m_locked;
};

#endif // CONNECTIONWINDOW_H
