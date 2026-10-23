#include "dwa_controller.hpp"

#include <algorithm>
#include <cmath>
#include <iostream>
#include <limits>
#include <stdexcept>

using namespace navigation;
namespace {
#include "dwa_demo_fixtures.hpp"

void check(bool condition, const char* message)
{
    if (!condition) throw std::runtime_error(message);
}

void near(double actual, double expected, const char* message)
{
    check(std::abs(actual - expected) < 1e-9, message);
}

MotionLimits limits()
{
    MotionLimits result;
    result.max_forward = 1;
    result.max_angular = 1.5;
    return result;
}

Costmap makeMap(bool wall = false, bool unknown = false)
{
    OccupancyGrid map;
    map.width = 400;
    map.height = 400;
    map.resolution = 0.05;
    map.origin_x = -10;
    map.origin_y = -10;
    map.cells.assign(map.width * map.height, unknown ? CellState::Unknown : CellState::Free);
    if (wall) {
        for (int y = 156; y < 244; ++y) {
            for (int x = 250; x < 254; ++x) map.cells[y * map.width + x] = CellState::Occupied;
        }
    }
    return CostmapBuilder().build(map);
}

void testDemoParity()
{
    const Costmap open = makeMap();
    DwaController controller;
    for (const DwaFixture& fixture : demo_fixtures) {
        RobotState state;
        state.pose.heading = 0.2;
        state.linear_velocity = fixture.v;
        state.angular_velocity = fixture.w;
        VelocityCommand intent;
        intent.linear = fixture.intent_v;
        intent.angular = fixture.intent_w;
        const DwaResult result = controller.compute(state, intent, limits(), open);
        check(result.plan.status == PlanStatus::Valid, "Demo fixture valid");
        near(result.command.linear, fixture.target_v, "Browser/C++ linear command parity");
        near(result.command.angular, fixture.target_w, "Browser/C++ angular command parity");
        near(result.projected_pose.x, fixture.x, "Browser/C++ projected x parity");
        near(result.projected_pose.y, fixture.y, "Browser/C++ projected y parity");
        near(result.projected_pose.heading, fixture.heading, "Browser/C++ projected heading parity");
        near(result.score, fixture.score, "Browser/C++ score parity");
        check(result.plan.trajectory.states.size() == 21, "Two-second default rollout");
    }
}

void testInputsAndWeights()
{
    const Costmap open = makeMap();
    RobotState state;
    VelocityCommand ideal_intent;
    ideal_intent.linear = 1;
    const DwaResult ideal_straight = DwaController().compute(state, ideal_intent, limits(), open);
    near(ideal_straight.requested_pose.x, 2, "Requested motion has no acceleration ramp");
    near(ideal_straight.plan.reference.states.front().linear_velocity, 1, "Reference velocity changes immediately");
    ideal_intent.angular = 0.5;
    const DwaResult ideal_arc = DwaController().compute(state, ideal_intent, limits(), open);
    near(ideal_arc.requested_pose.x, 2 * std::sin(1.0), "Exact requested circular arc x");
    near(ideal_arc.requested_pose.y, 2 * (1 - std::cos(1.0)), "Exact requested circular arc y");
    state.linear_velocity = -0.8;
    state.angular_velocity = -1;
    const DwaResult different_motion = DwaController().compute(state, ideal_intent, limits(), open);
    near(different_motion.requested_pose.x, ideal_arc.requested_pose.x, "Measured velocity cannot alter requested arc x");
    near(different_motion.requested_pose.y, ideal_arc.requested_pose.y, "Measured velocity cannot alter requested arc y");
    near(different_motion.requested_pose.heading, ideal_arc.requested_pose.heading, "Measured yaw cannot alter requested heading");
    state = RobotState();
    state.linear_velocity = 0.5;
    VelocityCommand intent;
    intent.linear = 0.5;
    intent.angular = 0.6;
    DwaConfig smoothing;
    smoothing.position_weight = 0;
    smoothing.heading_weight = 0;
    smoothing.cost_weight = 0;
    smoothing.turn_weight = 0;
    smoothing.smooth_weight = 1;
    const DwaResult smooth = DwaController(smoothing).compute(state, intent, limits(), open);
    DwaConfig position = smoothing;
    position.position_weight = 1000;
    const DwaResult closer = DwaController(position).compute(state, intent, limits(), open);
    check(closer.position_error < smooth.position_error, "Position weight favors requested pose");
    DwaConfig heading = smoothing;
    heading.heading_weight = 100;
    check(DwaController(heading).compute(state, intent, limits(), open).heading_error < smooth.heading_error,
        "Heading weight favors requested orientation");
    DwaConfig fractional;
    fractional.pose_lookahead = 0.75;
    check(std::isfinite(DwaController(fractional).compute(state, intent, limits(), open).score), "Fractional lookahead");

    const double dt = 0.03;
    const DwaResult small_step = DwaController().compute(state, intent, limits(), open, dt);
    check(std::abs(small_step.command.angular - state.angular_velocity) <= limits().angular_acceleration * dt + 1e-12,
        "Dynamic window uses actual callback interval");
    check(std::abs(small_step.command.linear - state.linear_velocity) <= limits().acceleration * dt + 1e-12,
        "Linear command reachable in callback interval");
    state = RobotState();
    intent.linear = 0;
    intent.angular = 0.5;
    const DwaResult rotation = DwaController().compute(state, intent, limits(), open);
    check(rotation.plan.status == PlanStatus::Valid, "Pure rotation");
    for (const RobotState& sample : rotation.plan.trajectory.states) {
        check(sample.pose.x == 0 && sample.pose.y == 0, "Rotation must not translate");
    }
    intent.angular = 0;
    const DwaResult release = DwaController().compute(state, intent, limits(), open);
    near(release.command.linear, 0, "Released translation");
    near(release.command.angular, 0, "Released yaw");
    check(DwaController().compute(state, intent, limits(), makeMap(false, true)).plan.status == PlanStatus::Blocked,
        "Unknown map never allows motion");
    state.pose.x = std::numeric_limits<double>::quiet_NaN();
    check(DwaController().compute(state, intent, limits(), open).plan.status == PlanStatus::InvalidInput,
        "Reject nonfinite state");
    DwaConfig invalid;
    invalid.pose_lookahead = 3;
    bool threw = false;
    try { DwaController controller(invalid); } catch (const std::invalid_argument&) { threw = true; }
    check(threw, "Reject lookahead beyond horizon");
}

void testSoftCostRecovery()
{
    const Costmap map = makeMap(true);
    const PlannerConfig policy;
    DwaController controller;
    RobotState state;
    state.pose.x = 2.125; // Outside hard inflation, inside the zero-speed soft limit.
    check(map.costAt(state.pose.x, state.pose.y) < 1 && !admissible(state, map, policy), "Recovery test starts soft-blocked");
    VelocityCommand away;
    away.linear = -1;
    const DwaResult retreat = controller.compute(state, away, limits(), map, 0.03);
    check(retreat.recovering && retreat.plan.status == PlanStatus::Valid && retreat.command.linear < 0,
        "Soft-blocked robot can retreat");
    check(std::abs(retreat.command.linear) <= dwa_recovery_speed, "Recovery speed capped");
    check(safeRecoveryCommand(state, retreat.command, map, limits(), policy, 0.16),
        "Final execution guard permits retreat");
    VelocityCommand toward;
    toward.linear = 1;
    const DwaResult approach = controller.compute(state, toward, limits(), map, 0.03);
    check(approach.command.linear == 0, "Recovery must not move toward wall");
    toward.linear = 0.01;
    check(!safeRecoveryCommand(state, toward, map, limits(), policy, 0.03),
        "Tiny approach hidden within one cell is rejected");
    VelocityCommand rotate;
    rotate.angular = 0.6;
    check(controller.compute(state, rotate, limits(), map).plan.status == PlanStatus::Valid,
        "Circular footprint may turn in place to face away");
    const DwaResult released = controller.compute(state, VelocityCommand(), limits(), map);
    check(released.command.linear == 0 && released.command.angular == 0, "Recovery cannot override released intent");
    bool normal_again = false;
    for (int i = 0; i < 100; ++i) {
        const DwaResult result = controller.compute(state, away, limits(), map, 0.03);
        check(result.plan.status == PlanStatus::Valid, "Repeated recovery remains executable");
        const bool safe = result.recovering ? safeRecoveryCommand(state, result.command, map, limits(), policy, 0.16) :
            safeCommand(state, result.command, map, limits(), policy, 0.16);
        check(safe, "Recovery and normal final guards agree with controller");
        const RobotState next = advanceMotion(state, result.command, limits(), 0.03);
        check(map.costAt(next.pose.x, next.pose.y) <= map.costAt(state.pose.x, state.pose.y) + 1e-6,
            "Retreat never increases soft cost");
        normal_again = normal_again || !result.recovering;
        state = next;
    }
    check(normal_again && state.pose.x < 1.8, "Recovery returns to normal control after escape");
    state = RobotState();
    state.pose.x = 2.4;
    const DwaResult hard = controller.compute(state, away, limits(), map);
    check(hard.plan.status == PlanStatus::Blocked && hard.plan.trajectory.states.empty(),
        "Hard footprint violation never permits recovery");
}

void testClosedLoop(double dt)
{
    const Costmap map = makeMap(true);
    const PlannerConfig policy;
    DwaController controller;
    MotionLimits actual_limits = limits();
    actual_limits.acceleration *= 0.85;
    actual_limits.angular_acceleration *= 0.85;
    RobotState state;
    VelocityCommand intent;
    intent.linear = 1;
    double deviation = 0;
    double progress = 0;
    double max_ms = 0;
    int guard_brakes = 0;
    for (int i = 0; i < static_cast<int>(15 / dt); ++i) {
        const DwaResult selected = controller.compute(state, intent, limits(), map, dt);
        max_ms = std::max(max_ms, selected.plan.milliseconds);
        for (const RobotState& sample : selected.plan.trajectory.states) {
            check(admissible(sample, map, policy), "DWA obeys cost limit even at zero cost weight");
            check(canBrake(sample, map, limits(), policy), "Selected rollout can brake");
        }
        const RobotState outgoing = advanceMotion(state, selected.command, limits(), dt);
        VelocityCommand command;
        command.linear = outgoing.linear_velocity;
        command.angular = outgoing.angular_velocity;
        if (!safeCommand(state, command, map, limits(), policy, policy.command_latency + dt)) {
            const RobotState brake = advanceMotion(state, VelocityCommand(), limits(), dt);
            command.linear = brake.linear_velocity;
            command.angular = brake.angular_velocity;
            if (!safeCommand(state, command, map, limits(), policy, policy.command_latency + dt, true)) {
                std::cerr << "Braking failure dt=" << dt << " step=" << i << " pose=" << state.pose.x << ","
                          << state.pose.y << " heading=" << state.pose.heading << " v/w=" << state.linear_velocity
                          << "/" << state.angular_velocity << "\n";
                check(false, "Guard has hard-safe braking continuation");
            }
            ++guard_brakes;
        }
        state = advanceMotion(state, command, actual_limits, dt);
        check(admissible(state, map, policy, 0, -1, true), "Actual robot remains collision free");
        deviation = std::max(deviation, std::abs(state.pose.y));
        progress = std::max(progress, state.pose.x);
    }
    std::cout << "DWA dt=" << dt << ": max " << max_ms << " ms, deviation " << deviation
              << " m, progress " << progress << " m, guard brakes " << guard_brakes << "\n";
    check(progress > 1, "Closed-loop forward progress");
    check(deviation > 0.4, "Steer away from wall rather than only stop");
}
}

int main()
{
    try {
        testDemoParity();
        testInputsAndWeights();
        testSoftCostRecovery();
        testClosedLoop(0.1);
        testClosedLoop(0.03);
        std::cout << "DWA parity, inputs, scoring, collision and callback-rate checks passed\n";
    } catch (const std::exception& error) {
        std::cerr << error.what() << "\n";
        return 1;
    }
    return 0;
}
