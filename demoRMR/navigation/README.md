# Odometry and lidar deskewing

Small C++11 layers with no Qt, OpenCV, communication, or mapping dependencies.
The application feeds live robot/lidar callbacks into these layers through a dedicated
`NavigationWorker`. Odometry updates X/Y/Rot; the lidar widget overlays independent
raw points (blue) and deskewed points (green).

## Rolling occupancy map

`LocalMapper` integrates accepted deskewed rays on the same navigation worker.
Defaults: 10 m square, 0.05 m cells, five-second observation lifetime. It uses a
flat row-major grid in `odom`; the window shifts on cell boundaries after roughly
one meter of robot travel, preserving overlap and initializing new cells as unknown.

Clipped Bresenham rays mark free cells and valid in-map hit endpoints mark occupied
cells. Hits outside the window never create obstacles on its edge. Log-odds changes
are -0.4 for free and +0.85 for hits, clamped to ±3. Evidence is applied once per
cell per scan, and hits win same-scan conflicts. Classification thresholds are ±0.2;
uncertain or expired evidence is unknown. Invalid beams do not clear cells.

Observations age using acquisition time, including robot telemetry between scans.
The UI receives map snapshots with accepted corrected scans and fades stale frames;
stale data never becomes evidence of free space. This is local odometry mapping,
without scan matching or persistent SLAM. The costmap below derives traversability
from this occupancy grid; motion planning is not connected to robot output yet.

Enable **Occupancy map** to see amber occupied cells, blue-gray observed free cells,
and dark unknown space. Raw and deskewed overlays can be disabled independently.
**Clear map** clears evidence without resetting odometry. **Lidar settings** exposes
map size, resolution, and lifetime; applying settings resets all navigation state.

Visual test after rebuilding: observe a wall, drive/rotate slowly, check alignment
of occupied cells with green points, move an obstacle and observe ray clearing, then
test map visibility and clearing. Unobserved old obstacles should become unknown,
not free, after their lifetime. Some map drift is expected from odometry error.

## Fixed inflation costmap

`CostmapBuilder` runs after each accepted map update. It uses a separable exact
Euclidean squared-distance transform in O(width × height), implemented without a
new dependency. The 1D transform maintains a lower envelope of distance parabolas;
this avoids a full obstacle search for each cell at larger map resolutions.

Defaults match the demo: robot radius 0.22 m, hard margin 0.08 m, soft extent 1 m
beyond the hard radius, and exponential decay 3 per meter. Hard cells have cost 1;
soft costs decrease from just below 1 toward 0 and are truncated at the soft extent.
Unknown cells retain a separate -1 marker; `costAt()` treats unknown/outside as 1.
`isTraversable(x, y, max_cost)` never permits hard cells even at a threshold of 1.

The distance transform is exact for cell centers. Derived clearance subtracts one
cell diagonal to conservatively cover both obstacle cell area and any query point
within its lookup cell. Hard inflation also covers unknown space and map boundaries,
so robot footprints cannot overlap either. Soft inflation is derived from occupied
cells only. Sparse observed regions may therefore be hard-forbidden until enough
free space is seen. The footprint radius is applied once.

Enable **Costmap inflation** for red hard regions and amber soft cost. Radius,
margin, soft extent, and decay are editable in the scrollable **Lidar settings**
dialog. This costmap has no velocity input; the future planner applies the
speed-dependent maximum admissible cost during trajectory simulation.

Visual test: disable point overlays, observe hard/soft buffers around walls, then
vary margin and soft extent independently. Hard buffers should also protect unknown
boundaries. Changing commanded speed must not resize the costmap.

## UI manual joystick

Drag the **Manual velocity** joystick: up/down requests forward/backward velocity,
left/right requests angular velocity, and diagonal deflection combines them. Input
is limited to a unit circle with a 6% deadband. It selects manual mode, shares the
existing speed/acceleration limits, and requests zero on release, Escape, lost
focus, hidden widget, window deactivation, or lost mouse grab. The controller applies
its normal deceleration; this is not an instantaneous emergency stop. Re-enable
**Gesture control** to hand control back to gestures.

Test forward, reverse, turns, diagonal input, release outside the circle, Escape,
and switching window focus. Collision-aware command filtering remains unimplemented.

## Input contract

- Robot and individual lidar timestamps are acquisition times from one shared
  32-bit counter; each lidar packet is one full revolution.
- The live setup uses **microseconds**: `seconds_per_tick = 0.000001` by default.
  A 30000-tick robot interval is 0.03 seconds. The former millisecond assumption
  produced apparent 30-second intervals and scans older than retained pose history.
  Other units remain selectable under **Lidar settings**. One `TimestampConverter`
  instance serves both streams, including wraparound and delayed beams. Its output
  is seconds relative to the first converted timestamp, so earlier beams may be
  negative. Differences from the newest timestamp must be less than half a period.
- Reset the converter, odometry, and history together after a source clock restart.
  A restart cannot be distinguished automatically from delayed data or wraparound.
- Convert units at the boundary: meters, radians, counterclockwise-positive angles,
  x forward and y left. `WheelSample` uses cumulative unsigned 16-bit encoder counts.
- Optional gyro input is an angle in radians with `has_gyro_heading=true` on every
  accepted sample. Odometry uses wrapped angle increments, not an absolute world yaw.
  Gyro changes must be less than pi per sample. No fusion or bias estimation is added.

The live packet adapter uses `TKobukiData::synctimestamp`, `EncoderLeft`,
`EncoderRight`, and optionally `GyroAngle`; lidar input comes from `LaserData`.
Timestamp tick duration, angle sign, gyro scaling, and laser mounting are explicit
deployment settings. Do not infer a free-space ray from a failed/zero-range return.

## Layers and ownership

```text
Shared timestamp conversion
    robot sample -> Odometry -> RobotState -> PoseHistory
    lidar scan ------------------------------> ScanDeskewer -> odom-frame rays
```

`Odometry` integrates exact constant-curvature wheel motion, including counter
wraparound, and derives velocities from measured acquisition intervals. The first
sample establishes baselines. Duplicate/older samples are rejected without changing
state. Fewer than 32768 ticks per wheel per accepted interval are required; exactly
half a counter period is rejected as ambiguous. Default wheel scales and separation
come from the repository and require calibration before deployment.

`PoseHistory` retains three seconds by default, interpolates linear position and
shortest-angle heading, and never extrapolates. Its default maximum interpolation
gap is 0.1 seconds; tune this to expected telemetry rate and acceptable dropped data.
Linear position interpolation is an approximation between poses during curved motion.

`ScanDeskewer` transforms each valid beam origin and endpoint into `odom` using
the pose at that beam's acquisition time and the fixed `laser_in_base` mounting
pose. It preserves order, time, and hit/free-space flags. Default accepted ranges
are 0.05–12 m. Invalid ranges/angles are skipped rather than turned into clearing rays.

Results are `Success`, `EmptyScan`, `InvalidScan`, or `MissingPose`. Failure clears
the output, so callers cannot accidentally integrate a partial or old scan. The
worker holds a `MissingPose` scan until newer odometry brackets the last beam,
with at most five queued scans and a 250 ms host-time wait. Expired scans are dropped.
The visible diagnostic label reports scan/odometry time ranges and robot intervals.
Raw rendering does not depend on timestamp or pose coverage; stale data is marked.

All layers are single-owner and have no internal locking. Serialize robot and lidar
processing is serialized in the navigation worker; do not access shared instances concurrently
from the existing communication callbacks.

## Example flow (normalized inputs)

```cpp
navigation::TimestampConverter clock(seconds_per_tick); // deployment setting
navigation::Odometry odometry;
navigation::PoseHistory history;
navigation::DeskewConfig config;
config.laser_in_base.x = lidar_offset_x_m;
config.laser_in_base.y = lidar_offset_y_m;
config.laser_in_base.heading = lidar_yaw_rad;
navigation::ScanDeskewer deskewer(config);

// Serialized robot input:
navigation::WheelSample wheel;
wheel.timestamp = clock.toSeconds(robot_timestamp);
wheel.left_encoder = left_encoder;
wheel.right_encoder = right_encoder;
if (odometry.update(wheel)) history.add(odometry.state());

// Serialized scan input: convert each beam's timestamp, range, and angle first.
navigation::DeskewedScan corrected;
const auto status = deskewer.deskew(normalized_scan, history, corrected);
// Integrate corrected.rays only when status == DeskewStatus::Success.
```

## Standalone build and checks

With a configured C++ compiler:

```text
cmake -S demoRMR/navigation -B build/navigation-layers -DNAVIGATION_BUILD_TESTS=ON
cmake --build build/navigation-layers
ctest --test-dir build/navigation-layers --output-on-failure
```

For the installed MinGW toolchain on this workspace:

```text
cmake -S demoRMR/navigation -B build/navigation-layers-gcc -G "MinGW Makefiles" -DCMAKE_CXX_COMPILER=E:/Programs/Qt/Tools/mingw1310_64/bin/g++.exe -DCMAKE_BUILD_TYPE=Debug
cmake --build build/navigation-layers-gcc
ctest --test-dir build/navigation-layers-gcc --output-on-failure
```

Tests cover clock and encoder wraparound, delayed timestamps, straight/reverse/arc/
rotation motion, gyro wraparound, missing history, interpolation gaps, mounting
translation/yaw, invalid returns, and a synthetic moving full-revolution scan whose
deskewed wall is straight. The user verified live deskewing visually after selecting
microseconds. Wheel scales, mounting, and optional gyro still require calibration.

`mapper_tests` additionally checks free/occupied evidence, duplicate beams and scans,
ray clipping and traversal directions, overlapping rolling windows, map clearing,
observation aging, and rejection of old evidence after expiry. Optional Qt integration
and rendering checks are enabled with `-DDEMORMR_BUILD_TESTS=ON` on the main project
and built as `live_lidar_tests`; run with Qt's offscreen platform for headless checks.
`costmap_tests` compares distance fields against exhaustive nearest-cell distances
and checks inflation, unknown/boundary handling, and multiple tolerance queries on
one fixed map. Optional Qt tests also cover joystick events.
