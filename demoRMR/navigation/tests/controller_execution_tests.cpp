#include "controller_selection.hpp"
#include <cmath>
#include <deque>
#include <iostream>
#include <limits>
#include <stdexcept>

using namespace navigation;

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
    MotionLimits limits;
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
    bool stopping_for_overspeed = false;
    const ControllerResult initial = controller->compute(actual, intent, limits, map, 0.03);
    const VelocityCommand stopped = controllerSetpoint(actual, intent, initial, limits, stopping_for_overspeed);
    check(stopped.linear == 0 && stopped.angular == 0, "Captured overspeed must request zero, not repeat the spin");
    if (!initial.plan.trajectory.states.empty()) {
        check(initial.plan.trajectory.states.front().angular_velocity == actual.angular_velocity,
            "Prediction must retain the true overspeed measurement");
    }
    // Repeated stale overspeed readings must never recreate a nonzero brake ramp.
    for (int i = 0; i < 10; ++i) {
        const auto command = controllerSetpoint(actual, intent, initial, limits, stopping_for_overspeed);
        check(command.linear == 0 && command.angular == 0, "Frozen measurements cannot sustain commands");
    }
    RobotState still_moving = actual;
    still_moving.linear_velocity = 0.1;
    still_moving.angular_velocity = -1;
    const auto latched = controllerSetpoint(still_moving, intent, initial, limits, stopping_for_overspeed);
    check(stopping_for_overspeed && latched.linear == 0 && latched.angular == 0,
        "Dropping below the limit must not clear the stop before near-zero motion");
    std::deque<RobotState> measurements(3, actual);
    for (int i = 0; i < 100; ++i) {
        const RobotState measured = measurements.front();
        const auto result = controller->compute(measured, intent, limits, map, 0.03);
        auto command = controllerSetpoint(measured, intent, result, limits, stopping_for_overspeed);
        if (!safeCommand(measured, command, map, limits, PlannerConfig(), 0.2)) command = VelocityCommand();
        check(std::abs(command.linear) <= 1 && std::abs(command.angular) <= 1.5, "Every outgoing setpoint obeys limits");
        if (stopping_for_overspeed) {
            check(command.linear == 0 && command.angular == 0, "Overspeed always requests stop");
            controller->reset();
        }
        actual = plantStep(actual, command, 0.03);
        measurements.pop_front();
        measurements.push_back(actual);
        if (i == 59) check(actual.angular_velocity > 0, "Opposite spin clears within 1.8 seconds despite response mismatch");
    }
    check(actual.linear_velocity > 0.05 && actual.angular_velocity > 0, "Requested forward turn resumes");
    const auto result = controller->compute(measurements.front(), VelocityCommand(), limits, map, 0.03);
    const auto released = controllerSetpoint(measurements.front(), VelocityCommand(), result, limits, stopping_for_overspeed);
    check(released.linear == 0 && released.angular == 0, "Release bypasses measured-velocity ramps");
}

int main()
{
    try {
        MotionLimits limits;
        VelocityCommand excessive;
        excessive.linear = 12;
        excessive.angular = -4;
        const auto bounded = boundedCommand(excessive, limits);
        check(bounded.linear == limits.max_forward && bounded.angular == -limits.max_angular, "Independent output clamp");
        excessive.angular = std::numeric_limits<double>::quiet_NaN();
        const auto invalid = boundedCommand(excessive, limits);
        check(invalid.linear == 0 && invalid.angular == 0, "Nonfinite outputs stop both axes");
        RobotState overspeed;
        overspeed.linear_velocity = 1.2;
        check(motionOverspeed(overspeed, limits), "Linear overspeed detection");
        overspeed.linear_velocity = -1.2;
        check(motionOverspeed(overspeed, limits), "Reverse overspeed detection");
        testCapturedSpin(ControllerKind::Dwa);
        testCapturedSpin(ControllerKind::Mppi);
        std::cout << "Captured overspeed, delayed odometry, independent plant, bounds and release checks passed\n";
    } catch (const std::exception& error) {
        std::cerr << error.what() << '\n';
        return 1;
    }
}
