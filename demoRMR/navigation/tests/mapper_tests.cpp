#include "local_mapper.hpp"

#include <cmath>
#include <iostream>
#include <limits>
#include <stdexcept>

using namespace navigation;

namespace {
void check(bool condition, const char* message)
{
    if (!condition) throw std::runtime_error(message);
}

DeskewedRay ray(double time, double x0, double y0, double x1, double y1, bool hit = true)
{
    DeskewedRay result;
    result.timestamp = time;
    result.origin.x = x0;
    result.origin.y = y0;
    result.endpoint.x = x1;
    result.endpoint.y = y1;
    result.hit = hit;
    return result;
}

CellState cell(const OccupancyGrid& grid, double x, double y)
{
    int column = 0;
    int row = 0;
    check(grid.worldToCell(x, y, column, row), "Test coordinate must lie inside the map");
    return grid.cells[row * grid.width + column];
}

MapperConfig testConfig()
{
    MapperConfig config;
    config.size_meters = 10;
    config.resolution = 0.5;
    config.observation_lifetime = 5;
    return config;
}

void testRayEvidence()
{
    LocalMapper mapper(testConfig());
    DeskewedScan scan;
    scan.rays.push_back(ray(1, 0.1, 0.1, 2.1, 0.1));
    check(mapper.integrate(scan, Pose2D()), "Integrate scan");
    OccupancyGrid map = mapper.snapshot();
    check(cell(map, 1.1, 0.1) == CellState::Free, "Clear observed ray path");
    check(cell(map, 2.1, 0.1) == CellState::Occupied, "Mark hit endpoint");
    check(cell(map, 2.6, 0.1) == CellState::Unknown, "Do not clear behind obstacles");
    check(cell(map, 1.1, 1.1) == CellState::Unknown, "Unobserved area stays unknown");
    check(!mapper.integrate(scan, Pose2D()), "Duplicate scan must not add evidence");

    // Crossing free rays must not erase a hit from this same scan.
    scan.rays[0].timestamp = 2;
    for (int i = 0; i < 100; ++i) scan.rays.push_back(ray(2, 0.1, 0.1, 3.1, 0.1, false));
    mapper.integrate(scan, Pose2D());
    check(cell(mapper.snapshot(), 2.1, 0.1) == CellState::Occupied, "Hit wins per-scan conflicts");

    // A return must not gain confidence simply because a scan contains duplicates.
    LocalMapper duplicates(testConfig());
    DeskewedScan repeated;
    for (int i = 0; i < 100; ++i) repeated.rays.push_back(ray(1, 0.1, 0.1, 2.1, 0.1));
    duplicates.integrate(repeated, Pose2D());
    repeated.rays.clear();
    for (int t = 2; t <= 4; ++t) {
        repeated.rays.assign(1, ray(t, 0.1, 0.1, 3.1, 0.1, false));
        duplicates.integrate(repeated, Pose2D());
    }
    check(cell(duplicates.snapshot(), 2.1, 0.1) == CellState::Free,
          "New free observations can clear an old obstacle; duplicate beams must not overcount");
}

void testClippingAndDirections()
{
    LocalMapper mapper(testConfig());
    DeskewedScan scan;
    scan.rays.push_back(ray(1, 0.1, 0.1, 20.1, 0.1));
    scan.rays.push_back(ray(1, 0.1, 0.1, -20.1, 0.1));
    scan.rays.push_back(ray(1, 0.1, 0.1, 0.1, 20.1));
    scan.rays.push_back(ray(1, 0.1, 0.1, 0.1, -20.1));
    mapper.integrate(scan, Pose2D());
    OccupancyGrid map = mapper.snapshot();
    check(cell(map, 4.9, 0.1) == CellState::Free, "Clip positive x without an edge obstacle");
    check(cell(map, -4.9, 0.1) == CellState::Free, "Clip negative x");
    check(cell(map, 0.1, 4.9) == CellState::Free, "Clip positive y");
    check(cell(map, 0.1, -4.9) == CellState::Free, "Clip negative y");

    mapper.clear();
    scan.rays.assign(1, ray(2, -20, -20, 20, 20));
    mapper.integrate(scan, Pose2D());
    map = mapper.snapshot();
    check(cell(map, -4.9, -4.9) == CellState::Free, "Clip origin outside map");
    check(cell(map, 4.9, 4.9) == CellState::Free, "Diagonal traversal and clipping");
    for (int i = 0; i < 8; ++i) {
        mapper.clear();
        const double angle = i * 3.14159265358979323846 / 4;
        const double x = 2 * std::cos(angle) + 0.1;
        const double y = 2 * std::sin(angle) + 0.1;
        scan.rays.assign(1, ray(3, 0.1, 0.1, x, y));
        mapper.integrate(scan, Pose2D());
        check(cell(mapper.snapshot(), x, y) == CellState::Occupied, "Rasterize all ray octants");
    }
}

void testRollingAndAge()
{
    LocalMapper mapper(testConfig());
    DeskewedScan scan;
    scan.rays.push_back(ray(1, 0.1, 0.1, 2.1, 0.1));
    mapper.integrate(scan, Pose2D());
    Pose2D center;
    center.x = 2;
    center.y = 1;
    scan.rays.assign(1, ray(2, 2.1, 1.1, 3.1, 1.1));
    mapper.integrate(scan, center);
    OccupancyGrid map = mapper.snapshot();
    check(std::abs(map.origin_x + 3) < 1e-9, "Rolling origin follows robot on grid boundaries");
    check(cell(map, 2.1, 0.1) == CellState::Occupied, "Preserve overlapping world cells");
    check(cell(map, 6.1, 0.1) == CellState::Unknown, "New window cells start unknown");
    mapper.expire(6.1);
    check(cell(mapper.snapshot(), 2.1, 0.1) == CellState::Unknown, "Old obstacle becomes unknown, not free");
    check(cell(mapper.snapshot(), 3.1, 1.1) == CellState::Occupied, "Keep recent observation");
    mapper.expire(8);
    check(cell(mapper.snapshot(), 3.1, 1.1) == CellState::Unknown, "Age recent obstacle too");
    scan.rays.assign(1, ray(2.5, 0, 0, 3.1, 1.1));
    mapper.integrate(scan, center);
    check(cell(mapper.snapshot(), 3.1, 1.1) == CellState::Unknown, "Late old scan cannot resurrect expired evidence");

    center.x = 100;
    center.y = -100;
    scan.rays.assign(1, ray(9, 100, -100, 101, -100));
    mapper.integrate(scan, center);
    check(cell(mapper.snapshot(), 101, -100) == CellState::Occupied, "Large window shift resets safely");
    mapper.clear();
    for (CellState state : mapper.snapshot().cells) check(state == CellState::Unknown, "Clear all map evidence");
}

void testInvalidInput()
{
    LocalMapper mapper;
    DeskewedScan scan;
    check(!mapper.integrate(scan, Pose2D()), "Empty scan is ignored");
    scan.rays.push_back(ray(1, 0, 0, std::numeric_limits<double>::quiet_NaN(), 1));
    check(!mapper.integrate(scan, Pose2D()), "Invalid endpoint is ignored");
    MapperConfig config;
    config.resolution = 0;
    bool rejected = false;
    try { LocalMapper invalid(config); }
    catch (const std::invalid_argument&) { rejected = true; }
    check(rejected, "Reject invalid configuration");
}
}

int main()
{
    try {
        testRayEvidence();
        testClippingAndDirections();
        testRollingAndAge();
        testInvalidInput();
        std::cout << "Rolling map ray tracing, evidence, clipping, shifting, and aging checks passed.\n";
    } catch (const std::exception& error) {
        std::cerr << error.what() << '\n';
        return 1;
    }
    return 0;
}
