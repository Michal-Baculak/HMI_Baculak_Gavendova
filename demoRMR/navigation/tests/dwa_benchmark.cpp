// Standalone timing and simulated step response. Never connects to robot hardware.
#include "dwa_controller.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <iomanip>
#include <iostream>
#include <stdexcept>

using namespace navigation;
namespace {
using Clock = std::chrono::steady_clock;

double milliseconds(Clock::time_point start, Clock::time_point end)
{
    return std::chrono::duration<double, std::milli>(end - start).count();
}

MotionLimits motionLimits()
{
    MotionLimits limits;
    limits.max_forward = 1;
    limits.max_angular = 1.5;
    return limits;
}

Costmap makeMap(bool wall)
{
    OccupancyGrid map;
    map.width = 200;
    map.height = 200;
    map.resolution = 0.05;
    map.origin_x = -5;
    map.origin_y = -5;
    map.cells.assign(map.width * map.height, CellState::Free);
    if (wall) {
        for (int y = 56; y < 144; ++y) {
            for (int x = 150; x < 154; ++x) map.cells[y * map.width + x] = CellState::Occupied;
        }
    }
    return CostmapBuilder().build(map);
}

struct Scenario {
    const char* name;
    RobotState state;
    VelocityCommand intent;
};

double percentile(const std::vector<double>& sorted, double fraction)
{
    return sorted[static_cast<std::size_t>(std::ceil(fraction * sorted.size())) - 1];
}

void benchmark(const Scenario& scenario, const Costmap& map, int iterations)
{
    const MotionLimits limits = motionLimits();
    const PlannerConfig policy;
    const DwaConfig config;
    const double dt = 0.03;
    std::vector<double> compute_times;
    std::vector<double> full_times;
    int valid = 0;
    int recovery = 0;
    int guard_brakes = 0;
    int over_period = 0;
    int stale = 0;
    double checksum = 0;
    for (int i = -10; i < iterations; ++i) {
        const auto start = Clock::now();
        const DwaResult selected = DwaController(config, policy).compute(scenario.state, scenario.intent, limits, map, dt);
        const auto computed = Clock::now();
        const double compute_ms = milliseconds(start, computed);
        const bool too_old = 0.03 + compute_ms / 1000 > 0.15;
        bool rejected = false;
        VelocityCommand command;
        if (!too_old) {
            const RobotState next = advanceMotion(scenario.state, selected.command, limits, dt);
            command.linear = next.linear_velocity;
            command.angular = next.angular_velocity;
            const double reaction = policy.command_latency + 0.03 + dt + compute_ms / 1000;
            const bool allowed = selected.recovering && selected.plan.status == PlanStatus::Valid ?
                safeRecoveryCommand(scenario.state, command, map, limits, policy, reaction) :
                safeCommand(scenario.state, command, map, limits, policy, reaction);
            if (!allowed) {
                rejected = true;
                const RobotState brake = advanceMotion(scenario.state, VelocityCommand(), limits, dt);
                command.linear = brake.linear_velocity;
                command.angular = brake.angular_velocity;
                if (!safeCommand(scenario.state, command, map, limits, policy, reaction, true)) command = VelocityCommand();
            }
        }
        const double full_ms = milliseconds(start, Clock::now());
        checksum += command.linear + command.angular;
        if (i < 0) continue;
        compute_times.push_back(compute_ms);
        full_times.push_back(full_ms);
        valid += selected.plan.status == PlanStatus::Valid;
        recovery += selected.recovering;
        guard_brakes += rejected;
        over_period += full_ms > dt * 1000;
        stale += too_old;
    }
    std::sort(compute_times.begin(), compute_times.end());
    std::sort(full_times.begin(), full_times.end());
    std::cout << scenario.name << ',' << iterations << ','
        << percentile(compute_times, 0.5) << ',' << percentile(compute_times, 0.95) << ',' << compute_times.back() << ','
        << percentile(full_times, 0.5) << ',' << percentile(full_times, 0.95) << ',' << full_times.back() << ','
        << over_period << ',' << stale << ',' << valid << ',' << recovery << ',' << guard_brakes << ',' << checksum << '\n';
}

void stepResponse(const Costmap& map, bool turning)
{
    const double dt = 0.03;
    const MotionLimits limits = motionLimits();
    MotionLimits plant_limits = limits;
    plant_limits.acceleration *= 0.85;
    plant_limits.angular_acceleration *= 0.85;
    RobotState state;
    VelocityCommand intent;
    intent.linear = turning ? 0 : 1;
    intent.angular = turning ? 1 : 0;
    double first = 0;
    double t50 = -1;
    double t90 = -1;
    for (int i = 0; i < 100; ++i) {
        const DwaResult selected = DwaController().compute(state, intent, limits, map, dt);
        if (selected.plan.status != PlanStatus::Valid) throw std::runtime_error("Step response unexpectedly blocked");
        const RobotState next = advanceMotion(state, selected.command, limits, dt);
        VelocityCommand outgoing;
        outgoing.linear = next.linear_velocity;
        outgoing.angular = next.angular_velocity;
        if (i == 0) first = turning ? outgoing.angular : outgoing.linear;
        state = advanceMotion(state, outgoing, plant_limits, dt);
        const double value = turning ? state.angular_velocity : state.linear_velocity;
        if (t50 < 0 && value >= 0.5) t50 = (i + 1) * dt;
        if (t90 < 0 && value >= 0.9) t90 = (i + 1) * dt;
        if (t90 > 0) break;
    }
    std::cout << "STEP," << (turning ? "yaw_0_to_1_rad_s" : "linear_0_to_1_m_s")
        << ",first_outgoing=" << first << ",t50_sim_s=" << t50 << ",t90_sim_s=" << t90 << '\n';
}
}

int main(int argc, char** argv)
{
    try {
        const int iterations = argc > 1 ? std::atoi(argv[1]) : 150;
        if (iterations < 30 || iterations > 10000) throw std::invalid_argument("Iterations must be 30..10000");
        std::cout << std::fixed << std::setprecision(4);
#ifdef _MSC_VER
        std::cout << "# MSVC " << _MSC_VER;
#elif defined(__GNUC__)
        std::cout << "# GCC " << __VERSION__;
#endif
#ifdef NDEBUG
        std::cout << " Release";
#else
        std::cout << " Debug";
#endif
        std::cout << "; dt=0.03 s; rollout/lookahead=2 s; samples=5x13 plus current/requested; 10 warmups\n";
        std::cout << "scenario,n,compute_p50_ms,compute_p95_ms,compute_max_ms,full_p50_ms,full_p95_ms,full_max_ms,over_30ms,stale_over_150ms,valid,recovery,guard_brakes,checksum\n";
        const Costmap open = makeMap(false);
        const Costmap wall = makeMap(true);
        Scenario scenario;
        scenario.name = "open_rest";
        scenario.intent.linear = 1;
        scenario.intent.angular = 1;
        benchmark(scenario, open, iterations);
        scenario.name = "open_fast";
        scenario.state.linear_velocity = 1;
        scenario.intent.angular = 0;
        benchmark(scenario, open, iterations);
        scenario.name = "open_turn";
        scenario.state.linear_velocity = 0.7;
        scenario.state.angular_velocity = 0.5;
        scenario.intent.angular = 1;
        benchmark(scenario, open, iterations);
        scenario.name = "wall_approach";
        scenario.state = RobotState();
        scenario.state.pose.x = 1;
        scenario.state.linear_velocity = 0.65;
        scenario.intent.angular = 0;
        benchmark(scenario, wall, iterations);
        scenario.name = "wall_parallel";
        scenario.state.pose.x = 1.6;
        scenario.state.pose.heading = 1.5707963267948966;
        benchmark(scenario, wall, iterations);
        scenario.name = "soft_recovery";
        scenario.state = RobotState();
        scenario.state.pose.x = 2.125;
        scenario.intent.linear = -1;
        benchmark(scenario, wall, iterations);
        scenario.name = "hard_blocked";
        scenario.state.pose.x = 2.4;
        benchmark(scenario, wall, iterations);
        std::cout << "# Full = DWA + acceleration limiting + final guard/fallback, assumed odometry age 30 ms; excludes Qt, mapping, network and hardware.\n";
        stepResponse(open, false);
        stepResponse(open, true);
    } catch (const std::exception& error) {
        std::cerr << error.what() << '\n';
        return 1;
    }
    return 0;
}
