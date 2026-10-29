#include "controller_selection.hpp"
#include "hard_escape.hpp"
#include <cmath>
#include <deque>
#include <iostream>
#include <limits>
#include <stdexcept>

using namespace navigation;

MotionLimits testLimits()
{
    MotionLimits limits;
    limits.max_reverse = 1;
    limits.angular_acceleration = 2; // Fixed regression dynamics, independent of tuning defaults.
    return limits;
}

void check(bool condition, const char* message)
{
    if (!condition) throw std::runtime_error(message);
}

Costmap openMap()
{
    OccupancyGrid grid;
    grid.width = grid.height = 400;
    grid.resolution = 0.05;
    grid.origin_x = grid.origin_y = -10;
    grid.cells.assign(160000, CellState::Free);
    return CostmapBuilder().build(grid);
}

// An independent test plant: delayed measurements, first-order wheel response
// and gain error. It deliberately does not use advanceMotion for its dynamics.
RobotState plantStep(RobotState state, const VelocityCommand& command, double dt)
{
    const double response = 1 - std::exp(-dt / 0.09);
    state.linear_velocity += response * (1.15 * command.linear - state.linear_velocity);
    state.angular_velocity += response * (1.05 * command.angular - state.angular_velocity);
    const double midpoint = state.pose.heading + state.angular_velocity * dt / 2;
    state.pose.x += state.linear_velocity * dt * std::cos(midpoint);
    state.pose.y += state.linear_velocity * dt * std::sin(midpoint);
    state.pose.heading += state.angular_velocity * dt;
    state.timestamp += dt;
    return state;
}

void testCapturedSpin(ControllerKind kind)
{
    MotionLimits limits = testLimits();
    limits.max_forward = 1;
    limits.max_angular = 1.5;
    MppiConfig config;
    config.samples = 32;
    config.time_budget_ms = 0;
    auto controller = createController(kind, DwaConfig(), config, PlannerConfig());
    const Costmap map = openMap();
    RobotState actual;
    actual.linear_velocity = 0.39250911965044744;
    actual.angular_velocity = -3.7088446088458538;
    VelocityCommand intent;
    intent.linear = 0.3;
    intent.angular = 0.5;
    const ControllerResult initial = controller->compute(actual, intent, limits, map, 0.03);
    const VelocityCommand initial_command = controllerSetpoint(actual, intent, initial, limits);
    check(std::abs(initial_command.linear) <= limits.max_forward &&
        std::abs(initial_command.angular) <= limits.max_angular, "Captured spin produces bounded targets");
    if (!initial.plan.trajectory.states.empty()) {
        check(initial.plan.trajectory.states.front().angular_velocity == actual.angular_velocity,
            "Prediction must retain the true overspeed measurement");
    }
    std::deque<RobotState> measurements(3, actual);
    for (int i = 0; i < 100; ++i) {
        const RobotState measured = measurements.front();
        const auto result = controller->compute(measured, intent, limits, map, 0.03);
        auto command = controllerSetpoint(measured, intent, result, limits);
        if (!safeCommand(measured, command, map, limits, PlannerConfig(), 0.2)) command = VelocityCommand();
        check(std::abs(command.linear) <= 1 && std::abs(command.angular) <= 1.5, "Every outgoing setpoint obeys limits");
        actual = plantStep(actual, command, 0.03);
        measurements.pop_front();
        measurements.push_back(actual);
        if (i == 59) check(actual.angular_velocity > 0, "Opposite spin clears within 1.8 seconds despite response mismatch");
    }
    check(actual.linear_velocity > 0.05 && actual.angular_velocity > 0, "Requested forward turn resumes");
    const auto result = controller->compute(measurements.front(), VelocityCommand(), limits, map, 0.03);
    const auto released = controllerSetpoint(measurements.front(), VelocityCommand(), result, limits);
    check(released.linear == 0 && released.angular == 0, "Release bypasses measured-velocity ramps");
}

void testCommandRamp()
{
    MotionLimits limits = testLimits();
    VelocityCommand previous;
    VelocityCommand target;
    target.linear = 0.8;
    target.angular = -1.0;
    for (double dt : {0.015, 0.03, 0.06, 0.02}) {
        const auto next = rampCommand(previous, target, limits, dt);
        check(std::abs(next.linear - previous.linear - limits.acceleration * dt) < 1e-9,
            "Linear ramp uses elapsed command time");
        check(std::abs(next.angular - previous.angular + limits.angular_acceleration * dt) < 1e-9,
            "Yaw ramp uses elapsed command time");
        previous = next;
    }
    target.linear = -0.8;
    const auto reversing = rampCommand(previous, target, limits, 0.03);
    check(std::abs(previous.linear - reversing.linear - limits.braking * 0.03) < 1e-9,
        "Direction reversal first uses braking rate");

    MppiConfig config;
    config.samples = 32;
    config.time_budget_ms = 0;
    MppiController controller(config);
    RobotState stale; // Deliberately frozen odometry: output must still progress.
    const auto map = openMap();
    previous = VelocityCommand();
    target.linear = 0.8;
    target.angular = 0.5;
    for (int i = 0; i < 12; ++i) {
        controller.setAppliedCommand(previous);
        const auto result = controller.compute(stale, target, limits, map, 0.03);
        check(result.plan.status == PlanStatus::Valid, "Ramped MPPI has a valid open-space prediction");
        check(std::abs(result.command.linear - previous.linear) <= limits.braking * 0.03 + 1e-9,
            "MPPI first target respects the command ramp");
        check(std::abs(result.command.angular - previous.angular) <= limits.angular_acceleration * 0.03 + 1e-9,
            "MPPI first yaw target respects the command ramp");
        for (std::size_t k = 0; k < result.controls.size(); ++k) {
            const auto before = k == 0 ? previous : result.controls[k - 1];
            const auto expected = rampCommand(before, result.controls[k], limits, k == 0 ? 0.03 : 0.1);
            check(std::abs(expected.linear - result.controls[k].linear) < 1e-9 &&
                std::abs(expected.angular - result.controls[k].angular) < 1e-9,
                "Entire predicted control sequence respects the execution ramp");
        }
        previous = result.command;
    }
    check(previous.linear > limits.acceleration * 0.03 * 2,
        "Frozen odometry cannot repeatedly restart the command ramp");
    controller.setAppliedCommand(previous);
    const auto released = controller.compute(stale, VelocityCommand(), limits, map, 0.03);
    check(released.command.linear == 0 && released.command.angular == 0, "Release bypasses the output ramp");
    controller.reset();
    controller.setAppliedCommand(VelocityCommand());
    const auto restarted = controller.compute(stale, target, limits, map, 0.03);
    check(restarted.command.linear <= limits.acceleration * 0.03 + 1e-9,
        "A sent stop resets the ramp anchor on restart");
}

void checkWheels(const VelocityCommand& command, const MotionLimits& limits)
{
    const double half_track = limits.wheel_separation / 2;
    check(std::abs(command.linear - command.angular * half_track) <= limits.max_wheel_speed + 1e-9 &&
        std::abs(command.linear + command.angular * half_track) <= limits.max_wheel_speed + 1e-9,
        "Both wheel commands remain within physical limits");
}

void testWheelLimits()
{
    MotionLimits limits = testLimits();
    limits.max_forward = limits.max_reverse = 1;
    limits.max_angular = 1.5;
    limits.max_wheel_speed = 0.7;
    for (double v : {-1.0, -0.4, 0.0, 0.4, 1.0}) {
        for (double w : {-1.0, 0.0, 1.0}) {
            VelocityCommand target;
            target.linear = v;
            target.angular = w;
            const auto bounded = boundedCommand(target, limits);
            checkWheels(bounded, limits);
            check(std::abs(bounded.linear * w - bounded.angular * v) < 1e-9,
                "Wheel saturation preserves curvature in both directions");
        }
    }
    VelocityCommand previous;
    previous.linear = 0.7;
    VelocityCommand target;
    target.linear = 0.5;
    target.angular = 1.5;
    for (int i = 0; i < 100; ++i) {
        const auto next = rampCommand(previous, target, limits, 0.02);
        checkWheels(next, limits);
        check(std::abs(next.linear - previous.linear) <= limits.braking * 0.02 + 1e-9 &&
            std::abs(next.angular - previous.angular) <= limits.angular_acceleration * 0.02 + 1e-9,
            "Transition from full straight speed preserves ramp and wheel limits");
        previous = next;
    }
    MppiConfig config;
    RobotState turning;
    turning.linear_velocity = 0.5;
    turning.angular_velocity = 1.5;
    VelocityCommand straight;
    straight.linear = 0.7;
    const auto next = advanceMotion(turning, straight, limits, 0.1);
    VelocityCommand predicted;
    predicted.linear = next.linear_velocity;
    predicted.angular = next.angular_velocity;
    checkWheels(predicted, limits);
    turning.linear_velocity = 1.2;
    const auto overspeed = advanceMotion(turning, VelocityCommand(), limits, 0.02);
    check(overspeed.linear_velocity > limits.max_wheel_speed,
        "Prediction retains momentum when initial odometry exceeds the wheel limit");
    config.samples = 32;
    config.time_budget_ms = 0;
    const auto map = openMap();
    for (auto kind : {ControllerKind::Dwa, ControllerKind::Mppi}) {
        auto controller = createController(kind, DwaConfig(), config, PlannerConfig());
        controller->setAppliedCommand(VelocityCommand());
        RobotState state;
        target.linear = 1;
        target.angular = 1;
        const auto result = controller->compute(state, target, limits, map, 0.03);
        check(result.plan.status == PlanStatus::Valid, "Wheel-constrained controller finds a valid path");
        checkWheels(result.command, limits);
        for (const auto& control : result.controls) checkWheels(control, limits);
        for (std::size_t i = 0; i < result.controls.size(); ++i) {
            const auto& before = result.plan.trajectory.states[i];
            const auto& after = result.plan.trajectory.states[i + 1];
            const auto replay = advanceMotion(before, result.controls[i], limits, after.timestamp - before.timestamp);
            check(std::abs(replay.pose.x - after.pose.x) < 1e-9 && std::abs(replay.pose.y - after.pose.y) < 1e-9,
                "Wheel-constrained logged controls reproduce the selected prediction");
        }
    }
}

Costmap escapeMap(bool unknown = false, bool rear_obstacle = false)
{
    OccupancyGrid grid;
    grid.width = grid.height = 400;
    grid.resolution = 0.025;
    grid.origin_x = grid.origin_y = -5;
    grid.cells.assign(160000, CellState::Free);
    for (int y = 120; y < 280; ++y) grid.cells[y * grid.width + 200] = CellState::Occupied;
    if (unknown) grid.cells[200 * grid.width + 195] = CellState::Unknown;
    if (rear_obstacle) grid.cells[200 * grid.width + 189] = CellState::Occupied;
    CostmapConfig config;
    config.robot_radius = 0.12;
    config.hard_margin = config.soft_inflation = 0;
    return CostmapBuilder(config).build(grid);
}

void testHardEscape()
{
    auto map = escapeMap();
    MotionLimits limits = testLimits();
    RobotState state;
    state.pose.x = -0.1;
    state.pose.y = 0.0125;
    check(map.costAt(state.pose.x, state.pose.y) >= 1, "Escape fixture starts in hard inflation");
    VelocityCommand away;
    away.linear = -0.5;
    const auto escape = hardEscapePlan(state, away, VelocityCommand(), limits, map, 0.03);
    check(escape.hard_escape && escape.plan.status == PlanStatus::Valid && escape.command.linear < 0 &&
        std::abs(escape.command.linear) <= parameters::escape::max_linear, "Hard overlap permits a bounded retreat");
    check(safeHardEscapeCommand(state, escape.command, map, limits, 0.2), "Final escape guard accepts the retreat");
    VelocityCommand toward;
    toward.linear = 0.5;
    check(hardEscapePlan(state, toward, VelocityCommand(), limits, map, 0.03).plan.status == PlanStatus::Blocked,
        "Hard escape cannot deepen existing overlap");
    check(hardEscapePlan(state, away, VelocityCommand(), limits, escapeMap(false, true), 0.03).plan.status == PlanStatus::Blocked,
        "Escape cannot introduce overlap with a new obstacle behind the robot");
    check(hardEscapePlan(state, away, VelocityCommand(), limits, escapeMap(true), 0.03).plan.status == PlanStatus::Blocked,
        "Unknown footprint cells cannot receive an escape allowance");
    VelocityCommand turn;
    turn.angular = 1;
    const auto rotation = hardEscapePlan(state, turn, VelocityCommand(), limits, map, 0.03);
    check(rotation.plan.status == PlanStatus::Valid && rotation.command.linear == 0 &&
        rotation.command.angular > 0 && rotation.command.angular <= parameters::escape::max_angular,
        "Circular footprint can rotate slowly without changing overlap");
    const auto released = hardEscapePlan(state, VelocityCommand(), escape.command, limits, map, 0.03);
    check(released.command.linear == 0 && released.command.angular == 0, "Release stops hard escape immediately");
    RobotState fast = state;
    fast.linear_velocity = -0.3;
    check(hardEscapePlan(fast, away, VelocityCommand(), limits, map, 0.03).plan.status == PlanStatus::Blocked,
        "Escape waits for excessive measured motion to stop");
    auto changed_map = escapeMap(true);
    check(!safeHardEscapeCommand(state, escape.command, changed_map, limits, 0.2),
        "Final guard rejects newly observed unknown space");
    VelocityCommand previous;
    bool cleared = false;
    for (int i = 0; i < 100; ++i) {
        if (map.costAt(state.pose.x, state.pose.y) < 1) { cleared = true; break; }
        const auto next = hardEscapePlan(state, away, previous, limits, map, 0.03);
        check(next.plan.status == PlanStatus::Valid, "Repeated hard escape remains improving");
        state = advanceMotion(state, next.command, limits, 0.03);
        previous = next.command;
    }
    check(cleared, "Improving escape eventually reaches normal free cost");
    MppiConfig config;
    config.samples = 32;
    config.time_budget_ms = 0;
    check(MppiController(config).compute(state, away, limits, map, 0.03).plan.status == PlanStatus::Valid,
        "Normal MPPI control can resume after escape");
}

int main()
{
    try {
        testHardEscape();
        testWheelLimits();
        testCommandRamp();
        MotionLimits limits = testLimits();
        VelocityCommand excessive;
        excessive.linear = 12;
        excessive.angular = -4;
        const auto bounded = boundedCommand(excessive, limits);
        check(bounded.linear == limits.max_forward && bounded.angular == -limits.max_angular, "Independent output clamp");
        excessive.angular = std::numeric_limits<double>::quiet_NaN();
        const auto invalid = boundedCommand(excessive, limits);
        check(invalid.linear == 0 && invalid.angular == 0, "Nonfinite outputs stop both axes");
        ControllerResult selected;
        selected.plan.status = PlanStatus::Valid;
        selected.command.linear = 12;
        selected.command.angular = -4;
        VelocityCommand intent;
        intent.linear = 0.8;
        intent.angular = -0.5;
        for (double measured_speed : {1.008, 1.2, -1.2, 0.3}) {
            RobotState measured;
            measured.linear_velocity = measured_speed;
            measured.angular_velocity = 1.6;
            const auto command = controllerSetpoint(measured, intent, selected, limits);
            check(command.linear == limits.max_forward && command.angular == -limits.max_angular,
                "Overspeed measurements clamp targets without a stop latch");
        }
        RobotState measured;
        measured.linear_velocity = 1.008;
        const auto released = controllerSetpoint(measured, VelocityCommand(), selected, limits);
        check(released.linear == 0 && released.angular == 0, "Release still stops during overspeed");
        selected.plan.status = PlanStatus::Blocked;
        const auto blocked = controllerSetpoint(measured, intent, selected, limits);
        check(blocked.linear == 0 && blocked.angular == 0, "Blocked plans still stop during overspeed");
        selected.plan.status = PlanStatus::Valid;
        measured.linear_velocity = std::numeric_limits<double>::quiet_NaN();
        const auto invalid_state = controllerSetpoint(measured, intent, selected, limits);
        check(invalid_state.linear == 0 && invalid_state.angular == 0, "Nonfinite odometry still stops");
        testCapturedSpin(ControllerKind::Dwa);
        testCapturedSpin(ControllerKind::Mppi);
        std::cout << "Captured overspeed, delayed odometry, independent plant, bounds and release checks passed\n";
    } catch (const std::exception& error) {
        std::cerr << error.what() << '\n';
        return 1;
    }
}
