#include "robot.h"
#include <QCoreApplication>
#include <future>
#include <iostream>
#include <stdexcept>

struct RobotSnapshotTestAccess {
    static void verify(robot& instance)
    {
        // Model a controller computation holding its serialization lock.
        std::unique_lock<std::mutex> control_lock(instance.control_mutex_);
        NavigationSnapshot snapshot;
        snapshot.has_odometry = true;
        snapshot.state.timestamp = 42;
        snapshot.robot_received = std::chrono::steady_clock::now();
        auto publication = std::async(std::launch::async, [&]() {
            instance.acceptNavigationSnapshot(snapshot);
            return instance.navigationSnapshot();
        });
        const bool ready = publication.wait_for(std::chrono::seconds(1)) == std::future_status::ready;
        // Unlock before joining even on failure, so regressions cannot hang tests.
        control_lock.unlock();
        const auto latest = publication.get();
        if (!ready || !latest.has_odometry || latest.state.timestamp != 42) {
            throw std::runtime_error("Odometry publication must progress while control is busy");
        }
    }
};

int main(int argc, char** argv)
{
    QCoreApplication app(argc, argv);
    try {
        robot instance; // No transport is started.
        RobotSnapshotTestAccess::verify(instance);
        std::cout << "Fresh odometry is available during controller computation\n";
    } catch (const std::exception& error) {
        std::cerr << error.what() << '\n';
        return 1;
    }
    return 0;
}
