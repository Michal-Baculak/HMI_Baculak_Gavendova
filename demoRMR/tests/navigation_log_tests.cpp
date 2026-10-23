#include "navigation_log.h"
#include <QCoreApplication>
#include <QFile>
#include <QJsonDocument>
#include <QDebug>

int main(int argc, char** argv)
{
    QCoreApplication app(argc, argv);
    QString path;
    {
        NavigationLog log;
        path = log.path();
        for (int i = 0; i < 100; ++i) log.write({{"type", "test"}, {"index", i}});
    } // Destruction must drain the queue before the reader opens the file.
    QFile file(path);
    if (!file.open(QIODevice::ReadOnly)) return 1;
    int count = 0;
    while (!file.atEnd()) {
        const auto record = QJsonDocument::fromJson(file.readLine()).object();
        if (!record.contains("host_time")) return 2;
        if (count > 0 && record["index"].toInt() != count - 1) return 3;
        ++count;
    }
    if (count != 101) return 4;
    qInfo() << "Background logger drain/order and JSON checks passed";
    return 0;
}
