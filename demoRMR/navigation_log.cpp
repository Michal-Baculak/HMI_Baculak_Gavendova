#include "navigation_log.h"
#include <QCoreApplication>
#include <QDateTime>
#include <QDir>
#include <QFile>
#include <QJsonDocument>
#include <QDebug>
#include <chrono>

NavigationLog::NavigationLog()
{
    const QString directory = QString::fromUtf8(NAVIGATION_LOG_ROOT);
    if (!QDir().mkpath(directory)) qWarning() << "Cannot create navigation log folder" << directory;
    path_ = directory + "/navigation_" + QDateTime::currentDateTimeUtc().toString("yyyyMMdd_HHmmss_zzz") +
        "_" + QString::number(QCoreApplication::applicationPid()) + ".jsonl";
    writer_ = std::thread(&NavigationLog::run, this);
    write({{"type", "session"}, {"schema", 1}, {"utc", QDateTime::currentDateTimeUtc().toString(Qt::ISODateWithMs)},
        {"units", "meters, seconds, radians; odom frame; positive yaw CCW"},
        {"command_semantics", "velocity_setpoint; predicted velocities are never sent as commands"}});
    qInfo() << "Navigation debug log:" << path_;
}

NavigationLog::~NavigationLog()
{
    {
        std::lock_guard<std::mutex> lock(mutex_);
        stopping_ = true;
    }
    ready_.notify_one();
    writer_.join();
}

void NavigationLog::write(QJsonObject record)
{
    record["host_time"] = std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
    QByteArray line = QJsonDocument(record).toJson(QJsonDocument::Compact) + '\n';
    {
        std::lock_guard<std::mutex> lock(mutex_);
        if (pending_.size() >= 512) {
            if (!warned_) qWarning() << "Navigation log queue full; dropping records";
            warned_ = true;
            return;
        }
        pending_.push_back(std::move(line));
    }
    ready_.notify_one();
}

void NavigationLog::run()
{
    QFile file(path_);
    if (!file.open(QIODevice::WriteOnly)) {
        qWarning() << "Cannot open navigation log:" << path_ << file.errorString();
        return;
    }
    auto flushed = std::chrono::steady_clock::now();
    for (;;) {
        std::deque<QByteArray> batch;
        {
            std::unique_lock<std::mutex> lock(mutex_);
            ready_.wait_for(lock, std::chrono::milliseconds(250), [this] { return stopping_ || !pending_.empty(); });
            batch.swap(pending_);
            if (batch.empty() && stopping_) break;
        }
        for (const QByteArray& line : batch) {
            if (file.write(line) != line.size()) qWarning() << "Navigation log write failed:" << file.errorString();
        }
        if (std::chrono::steady_clock::now() - flushed >= std::chrono::seconds(1)) {
            file.flush();
            flushed = std::chrono::steady_clock::now();
        }
    }
    file.flush();
}
