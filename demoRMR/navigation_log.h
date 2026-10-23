#pragma once

#include <QByteArray>
#include <QJsonObject>
#include <QString>
#include <condition_variable>
#include <deque>
#include <mutex>
#include <thread>

// Serialize at the call site; disk writes happen on a single background thread.
class NavigationLog {
public:
    NavigationLog();
    ~NavigationLog();
    void write(QJsonObject record);
    const QString& path() const { return path_; }
private:
    void run();
    QString path_;
    std::mutex mutex_;
    std::condition_variable ready_;
    std::deque<QByteArray> pending_;
    bool stopping_ = false;
    bool warned_ = false;
    std::thread writer_;
};
