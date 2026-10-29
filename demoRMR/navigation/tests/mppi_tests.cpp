#include "controller_selection.hpp"

#include <cmath>
#include <iostream>
#include <stdexcept>

using namespace navigation;
namespace {
#include "mppi_demo_fixtures.hpp"
void check(bool condition, const char* text) { if (!condition) throw std::runtime_error(text); }
void near(double a, double b, const char* text) { check(std::abs(a - b) < 1e-8, text); }
MotionLimits limits()
{
    MotionLimits result;
    result.max_forward = result.max_reverse = 1;
    result.max_angular = 1.5;
    result.angular_acceleration = 2; // Fixed browser fixture dynamics.
    return result;
}
Costmap makeMap(bool wall = false)
{
    OccupancyGrid grid;
    grid.width = 400;
    grid.height = 400;
    grid.resolution = 0.05;
    grid.origin_x = -10;
    grid.origin_y = -10;
    grid.cells.assign(160000, CellState::Free);
    if (wall) {
        for (int y = 156; y < 244; ++y) {
            for (int x = 250; x < 254; ++x) grid.cells[y * grid.width + x] = CellState::Occupied;
        }
    }
    return CostmapBuilder().build(grid);
}

void testParity()
{
    const Costmap map = makeMap();
    MppiConfig config;
    config.samples = 32;
    config.time_budget_ms = 0;
    for (const MppiFixture& fixture : mppi_fixtures) {
        MppiController controller(config);
        RobotState state;
        state.pose.heading = 0.2;
        state.linear_velocity = fixture.v;
        state.angular_velocity = fixture.w;
        VelocityCommand intent;
        intent.linear = fixture.iv;
        intent.angular = fixture.iw;
        const ControllerResult result = controller.compute(state, intent, limits(), map);
        check(result.plan.status == PlanStatus::Valid, "MPPI fixture valid");
        near(result.command.linear, fixture.cv, "MPPI browser command v parity");
        near(result.command.angular, fixture.cw, "MPPI browser command w parity");
        near(result.projected_pose.x, fixture.x, "MPPI browser projected x parity");
        near(result.projected_pose.y, fixture.y, "MPPI browser projected y parity");
        near(result.projected_pose.heading, fixture.heading, "MPPI browser heading parity");
        near(result.score, fixture.score, "MPPI browser score parity");
        controller.reset();
        const ControllerResult repeated = controller.compute(state, intent, limits(), map);
        near(result.command.angular, repeated.command.angular, "Reset restores seed and nominal sequence");
    }
}

void testCommonContract()
{
    const Costmap open = makeMap();
    const Costmap wall = makeMap(true);
    MppiConfig mppi;
    mppi.samples = 32;
    mppi.time_budget_ms = 0;
    for (ControllerKind kind : {ControllerKind::Dwa, ControllerKind::Mppi}) {
        auto controller = createController(kind, DwaConfig(), mppi, PlannerConfig());
        RobotState state;
        VelocityCommand intent;
        intent.linear = 0.65;
        const ControllerResult result = controller->compute(state, intent, limits(), open, 0.03);
        check(result.plan.status == PlanStatus::Valid && result.command.linear > 0, "Interchangeable controller input/output");
        if (kind == ControllerKind::Dwa) {
            check(result.command.linear <= 0.6 * 0.03 + 1e-9, "DWA retains its reachable velocity window");
        } else {
            check(result.human_candidate.evaluated && result.human_candidate.valid && result.best_candidate.valid &&
                result.mean_candidate.valid, "Open-space selection diagnostics cover human, best and mean");
            const auto& mean = result.mean_candidate;
            near(mean.position_cost + mean.heading_cost + mean.speed_cost + mean.map_cost + mean.smooth_cost,
                mean.score, "Diagnostic cost terms reproduce the total score");
            near(result.score, mean.score, "Diagnostics preserve weighted-mean selection");
            near(result.command.linear, result.controls.front().linear, "MPPI sends the selected target, not predicted velocity");
            near(result.command.angular, result.controls.front().angular, "MPPI target yaw contract");
        }
        check(result.controls.size() + 1 == result.plan.trajectory.states.size(), "Logged controls cover the final prediction");
        for (size_t i = 0; i < result.controls.size(); ++i) {
            const RobotState& before = result.plan.trajectory.states[i];
            const RobotState& after = result.plan.trajectory.states[i + 1];
            const RobotState replayed = advanceMotion(before, result.controls[i], limits(), after.timestamp - before.timestamp);
            near(replayed.pose.x, after.pose.x, "Logged controls reproduce predicted x");
            near(replayed.pose.y, after.pose.y, "Logged controls reproduce predicted y");
            near(replayed.angular_velocity, after.angular_velocity, "Logged controls reproduce predicted yaw rate");
        }
        near(result.requested_pose.x, 0.65 * 2, "Common ideal reference without acceleration");
        Costmap unknown = open;
        unknown.costs.assign(unknown.costs.size(), -1);
        check(controller->compute(state, intent, limits(), unknown).plan.status == PlanStatus::Blocked,
            "Common unknown-space rejection");
        controller->reset();
        const ControllerResult released = controller->compute(state, VelocityCommand(), limits(), open, 0.03);
        check(released.command.linear == 0 && released.command.angular == 0, "Common release contract");
        state.pose.x = 2.4;
        intent.linear = -0.65;
        check(controller->compute(state, intent, limits(), wall).plan.status == PlanStatus::Blocked, "Common hard rejection");
        state.pose.x = 2.125;
        const ControllerResult recovery = controller->compute(state, intent, limits(), wall, 0.03);
        check(recovery.recovering && recovery.plan.status == PlanStatus::Valid && recovery.command.linear < 0, "Common soft recovery");
        check(safeRecoveryCommand(state, recovery.command, wall, limits(), PlannerConfig(), 0.16), "Common final recovery guard");
    }
}

void testInPlaceAuthority()
{
    const Costmap open = makeMap();
    MppiConfig mppi;
    mppi.samples = 32;
    mppi.time_budget_ms = 0;
    for (ControllerKind kind : {ControllerKind::Dwa, ControllerKind::Mppi}) {
        auto controller = createController(kind, DwaConfig(), mppi, PlannerConfig());
        RobotState state;
        state.angular_velocity = -1;
        VelocityCommand intent;
        intent.linear = 0.01;
        intent.angular = 0.5;
        // Even with an old opposite spin, crawl commands must brake that spin
        // and then follow the human's yaw rather than sustain their own turn.
        for (int step = 0; step < 30; ++step) {
            const ControllerResult result = controller->compute(state, intent, limits(), open, 0.03);
            check(result.plan.status == PlanStatus::Valid, "Crawl steering remains feasible");
            check(result.command.angular >= state.angular_velocity - 1e-9, "Opposite spin cannot be sustained at crawl");
            state = advanceMotion(state, result.command, limits(), 0.03);
            state.timestamp += 0.03;
        }
        check(state.angular_velocity > 0, "Crawl eventually follows requested turn direction");
        const ControllerResult stopped = controller->compute(state, VelocityCommand(), limits(), open, 0.03);
        check(stopped.command.linear == 0 && stopped.command.angular == 0, "Release while spinning requests zero");
    }
}

void testWarmStartAndBudget()
{
    const Costmap open = makeMap();
    MppiConfig config;
    config.samples = 32;
    config.time_budget_ms = 0;
    MppiController controller(config);
    RobotState state;
    VelocityCommand intent;
    intent.linear = 0.1;
    controller.compute(state, intent, limits(), open, 0.03);
    state.timestamp += 0.03;
    intent.linear = 0;
    intent.angular = 0.4;
    const ControllerResult rotate = controller.compute(state, intent, limits(), open, 0.03);
    for (const RobotState& point : rotate.plan.trajectory.states) check(point.pose.x == 0 && point.pose.y == 0, "Warm start cannot retain released translation");
    state.timestamp += 0.03;
    intent.linear = -0.65;
    const ControllerResult reverse = controller.compute(state, intent, limits(), open, 0.03);
    check(reverse.command.linear < 0, "Sign reversal discards forward nominal sequence");
    config.time_budget_ms = 0.000001;
    const ControllerResult limited = MppiController(config).compute(state, intent, limits(), open);
    check(limited.budget_hit && limited.evaluated_samples == 3 && limited.plan.status == PlanStatus::Valid,
        "Soft budget preserves mandatory seeds and validates output");
}

void testWall()
{
    const Costmap map = makeMap(true);
    const PlannerConfig policy;
    MppiConfig config;
    config.samples = 64;
    config.time_budget_ms = 0;
    MppiController controller(config);
    RobotState state;
    VelocityCommand intent;
    intent.linear = 0.65;
    double deviation = 0;
    double progress = 0;
    int mean_fallbacks = 0;
    for (int i = 0; i < 120; ++i) {
        const ControllerResult result = controller.compute(state, intent, limits(), map, 0.1);
        mean_fallbacks += result.used_safe_sample;
        for (const RobotState& point : result.plan.trajectory.states) {
            check(admissible(point, map, policy) && canBrake(point, map, limits(), policy), "Selected mean or sample remains safe");
        }
        VelocityCommand command = controllerSetpoint(state, intent, result, limits());
        if (!safeCommand(state, command, map, limits(), policy, 0.2)) {
            command = VelocityCommand();
            controller.reset();
        }
        state = advanceMotion(state, command, limits(), 0.1);
        check(admissible(state, map, policy, 0, -1, true), "Closed-loop robot remains hard safe");
        deviation = std::max(deviation, std::abs(state.pose.y));
        progress = std::max(progress, state.pose.x);
    }
    std::cout << "MPPI wall: progress " << progress << " m, deviation " << deviation << " m, mean fallbacks " << mean_fallbacks << '\n';
    check(progress > 1 && deviation > 0.4, "MPPI steers away from wall");
    check(mean_fallbacks > 0, "Wall test exercises rejection of unsafe weighted means");
}
}

int main()
{
    try {
        testParity();
        testCommonContract();
        testInPlaceAuthority();
        testWarmStartAndBudget();
        testWall();
        std::cout << "MPPI browser parity, shared interface, reset, recovery, budget and wall checks passed\n";
    } catch (const std::exception& error) { std::cerr << error.what() << '\n'; return 1; }
    return 0;
}
