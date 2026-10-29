#include "robot.h"
#include <QCoreApplication>
#include <future>
#include <cmath>
#include <iostream>
#include <stdexcept>

struct RobotSnapshotTestAccess {
    static void verifyEscape(robot& instance)
    {
        navigation::OccupancyGrid grid;
        grid.width = grid.height = 200;
        grid.resolution = 0.05;
        grid.origin_x = grid.origin_y = -5;
        grid.cells.assign(40000, navigation::CellState::Free);
        for (int y = 60; y < 140; ++y) grid.cells[y * grid.width + 100] = navigation::CellState::Occupied;
        grid.timestamp = 1;
        navigation::CostmapConfig inflation;
        inflation.robot_radius = 0.12;
        inflation.hard_margin = inflation.soft_inflation = 0;
        NavigationSnapshot snapshot;
        snapshot.costmap = std::make_shared<const navigation::Costmap>(navigation::CostmapBuilder(inflation).build(grid));
        snapshot.has_odometry = true;
        snapshot.state.timestamp = 1;
        snapshot.state.pose.x = -0.1;
        snapshot.state.pose.y = 0.025;
        snapshot.robot_received = snapshot.lidar_received = std::chrono::steady_clock::now();
        instance.acceptNavigationSnapshot(snapshot);
        std::lock_guard<std::mutex> control_lock(instance.control_mutex_);
        navigation::VelocityCommand intent;
        intent.linear = -0.5;
        QString status;
        const auto command = instance.assistedCommand(intent, instance.motionLimits(), 0.03,
            std::chrono::steady_clock::now(), status);
        if (command.linear >= 0 || std::abs(command.linear) > parameters::escape::max_linear ||
            !status.contains("Restricted escape")) throw std::runtime_error("Live assisted execution must accept improving escape");
        const auto stopped = instance.assistedCommand(navigation::VelocityCommand(), instance.motionLimits(), 0.03,
            std::chrono::steady_clock::now(), status);
        if (stopped.linear != 0 || stopped.angular != 0) throw std::runtime_error("Live escape must stop on release");
        snapshot.robot_received -= std::chrono::seconds(1);
        instance.acceptNavigationSnapshot(snapshot);
        const auto stale = instance.assistedCommand(intent, instance.motionLimits(), 0.03,
            std::chrono::steady_clock::now(), status);
        if (stale.linear != 0 || stale.angular != 0 || !status.contains("stale")) {
            throw std::runtime_error("Live escape must reject stale sensors");
        }
    }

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
        RobotSnapshotTestAccess::verifyEscape(instance);
        std::cout << "Fresh odometry is available during controller computation\n";
    } catch (const std::exception& error) {
        std::cerr << error.what() << '\n';
        return 1;
    }
    return 0;
}
