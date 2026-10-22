#include "trajectory_planner.hpp"

#include <cmath>
#include <iostream>
#include <stdexcept>

using namespace navigation;

namespace {
void check(bool condition, const char* message)
{
    if (!condition) throw std::runtime_error(message);
}

Costmap mapWithWall(bool wall)
{
    OccupancyGrid map;
    map.width = 240;
    map.height = 240;
    map.resolution = 0.05;
    map.origin_x = -6;
    map.origin_y = -6;
    map.cells.assign(map.width * map.height, CellState::Free);
    if (wall) {
        for (int y = 76; y < 164; ++y) {
            for (int x = 170; x < 174; ++x) map.cells[y * map.width + x] = CellState::Occupied;
        }
    }
    return CostmapBuilder().build(map);
}

void testPlanning()
{
    PlannerConfig config;
    config.time_budget_ms = 2000; // Correctness tests are independent of host load.
    TrajectoryPlanner planner(config);
    MotionLimits limits;
    RobotState initial;
    initial.linear_velocity = 0.65;
    VelocityCommand intent;
    intent.linear = 0.65;
    const Costmap open = mapWithWall(false);
    const PlanResult straight = planner.plan(initial, intent, limits, open);
    check(straight.status == PlanStatus::Valid, "Open-space plan");
    check(straight.trajectory.states.back().pose.x > 3.2, "Preserve requested speed in open space");
    check(std::abs(straight.trajectory.states.back().pose.y) < 0.01, "Preserve straight reference");

    const Costmap wall = mapWithWall(true);
    const PlanResult avoided = planner.plan(initial, intent, limits, wall);
    check(avoided.status == PlanStatus::Valid, "Wall avoidance plan");
    double deviation = 0;
    bool requested_collision = false;
    for (const RobotState& state : avoided.reference.states) requested_collision |= wall.costAt(state.pose.x, state.pose.y) >= 1;
    check(requested_collision, "Requested path must actually hit the wall");
    for (const RobotState& state : avoided.trajectory.states) {
        check(admissible(state, wall, config), "Replanned state must meet speed-dependent cost limit");
        check(canBrake(state, wall, limits, config), "Replanned state must retain braking continuation");
        deviation = std::max(deviation, std::abs(state.pose.y));
        check(state.linear_velocity >= 0, "No autonomous reverse");
    }
    std::cout << "Wall plan: " << avoided.milliseconds << " ms, deviation " << deviation << " m, end v "
              << avoided.trajectory.states.back().linear_velocity << "\n";
    check(deviation > 0.5, "Steer alongside the wall");
    check(avoided.trajectory.states.back().linear_velocity > 0.3, "Preserve forward motion");

    RobotState collision = initial;
    collision.pose.x = 2.55;
    check(planner.plan(collision, intent, limits, wall).status == PlanStatus::Blocked, "Reject initial collision");
    config.time_budget_ms = 0.000001;
    const PlanResult timeout = TrajectoryPlanner(config).plan(initial, intent, limits, open);
    check(timeout.status == PlanStatus::TimeBudget && timeout.trajectory.states.empty(), "Timeout must not expose partial plan");

    config.time_budget_ms = 2000;
    initial = RobotState();
    intent.linear = 0;
    intent.angular = 0.5;
    const PlanResult rotation = TrajectoryPlanner(config).plan(initial, intent, limits, open);
    check(rotation.status == PlanStatus::Valid, "Plan in-place rotation");
    for (const RobotState& state : rotation.trajectory.states) check(state.pose.x == 0 && state.pose.y == 0, "Rotation must not translate");
    intent.angular = 0;
    const PlanResult stopped = TrajectoryPlanner(config).plan(initial, intent, limits, open);
    check(stopped.trajectory.states.back().angular_velocity == 0, "Released input must not introduce spinning");
}

void testTrackingAndCommandCheck()
{
    PlannerConfig config;
    config.time_budget_ms = 2000;
    MotionLimits limits;
    const Costmap map = mapWithWall(true);
    RobotState state;
    VelocityCommand intent;
    intent.linear = 0.65;
    double deviation = 0;
    for (int cycle = 0; cycle < 20; ++cycle) {
        const PlanResult plan = TrajectoryPlanner(config).plan(state, intent, limits, map);
        check(plan.status == PlanStatus::Valid, "Closed-loop planner");
        for (int step = 0; step < 10; ++step) {
            VelocityCommand target;
            check(trackTrajectory(state, plan.trajectory, intent, limits, 0.025, target), "Timed tracker coverage");
            RobotState next = advanceMotion(state, target, limits, 0.025);
            VelocityCommand command;
            command.linear = next.linear_velocity;
            command.angular = next.angular_velocity;
            if (!safeCommand(state, command, map, limits, config, 0.125)) {
                next = advanceMotion(state, VelocityCommand(), limits, 0.025);
            }
            state = next;
            check(admissible(state, map, config), "Closed-loop execution stays admissible");
            deviation = std::max(deviation, std::abs(state.pose.y));
        }
    }
    check(deviation > 0.3, "Closed-loop tracking must follow avoidance path");
    for (int i = 0; i < 80; ++i) state = advanceMotion(state, VelocityCommand(), limits, 0.025);
    check(std::abs(state.linear_velocity) < 1e-9 && std::abs(state.angular_velocity) < 1e-9, "Released command brakes to zero");
    RobotState blocked;
    blocked.pose.x = 2.55;
    check(!safeCommand(blocked, VelocityCommand(), map, limits, config, 0.1), "Final checker rejects hard collisions");
}
}

int main()
{
    try {
        testPlanning();
        testTrackingAndCommandCheck();
        std::cout << "Trajectory planning, tracking, timeout, release, and final-check tests passed.\n";
    } catch (const std::exception& error) {
        std::cerr << error.what() << '\n';
        return 1;
    }
    return 0;
}
