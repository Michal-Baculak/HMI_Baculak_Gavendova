# Navigation layers

DWA and simplified MPPI now share a swappable `LocalController` interface. DWA is
the default; the navigation dialog selects either algorithm. See
[controller interfaces, defaults and reset contract](CONTROLLERS.md).

Small C++11 algorithm layers with no Qt, OpenCV, or communication dependencies.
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

The live RPLIDAR preset treats explicit zero or positive-infinity ranges as
no-return rays, clearing up to 2 m without marking an occupied endpoint. Configure
`NavigationSettings::deskew.clear_no_return` and `deskew.no_return_range` in
`../parameters.h`. Negative/NaN readings and missing beam angles do not imply
free space. Clearing rays are deskewed normally and their synthetic endpoints
are hidden from point displays. Real hits retain priority in same-scan conflicts.

Observations age using acquisition time, including robot telemetry between scans.
The UI receives map snapshots with accepted corrected scans and fades stale frames;
stale data never becomes evidence of free space. This is local odometry mapping,
without scan matching or persistent SLAM. The costmap below derives traversability
from this occupancy grid; optional assisted control uses the resulting costmap.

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
dialog. This costmap has no velocity input; the trajectory planner applies the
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
and switching window focus. A 50 ms heartbeat maintains held joystick input; a
250 ms missing-heartbeat timeout cancels the request without falling back to gestures.

## Live DWA assisted control

The default remains manual/gesture control with **Trajectory paths** preview.
**Assisted control** enables direct DWA velocity control and final cost/braking checks.
Disabling assistance requests a stop and returns to manual input. Releasing input
cancels continued progress; zero translation does not introduce translation or
autonomous spinning. Reverse is considered only when the user requests it.

`DwaController` replaces the beam planner and timed tracker in the live control
path. Every robot callback samples reachable velocity pairs, validates their 2 s
rollouts, and outputs the best linear/angular velocity directly. The green rollout
is a prediction, never a trajectory the robot is subsequently asked to track.
The older beam/tracker implementation remains only as reference code and tests.
The optional MPPI implementation uses the same inputs, result and execution checks.

Defaults match the accepted joystick demo: horizon and pose lookahead 2 s,
position/heading/speed/cost/turn/smoothing weights 4/0.35/8/0/0.05/0.2, grid 5 by 13
plus clipped human/current velocities where missing, and maximum assisted yaw
1.5 rad/s. Human input is capped at 1 m/s and 1 rad/s, then scaled by the existing
sliders. Assisted yaw uses the 1.5 rad/s limit with the same angular slider scale.
The dialog exposes DWA horizon, lookahead, weights, sample counts and yaw limit.

```text
score = 4 * position_error(T)^2 + 0.35 * heading_error(T)^2
      + 8 * abs(v - requestedV) + 0 * meanCost
      + 0.05 * abs(w - requestedW) + 0.2 * abs(w - measuredW)
```

Both poses at T use the same initial measured pose. The requested reference is an
exact constant-velocity arc with immediate commanded velocities, independent of
measured velocity or acceleration. Only candidate rollouts use the nominal dynamic
model; fractional times use position/shortest-angle interpolation. Requested future poses
may be inside obstacles, but unsafe candidate rollouts are rejected before scoring.
Zero cost weight disables only a preference, never the speed-dependent cost limit.

If the current state already violates the soft policy (or its soft-constrained
stopping continuation), DWA enters slow recovery instead of rejecting every
candidate. Commanded translation is capped at 0.15 m/s in the human-requested
direction. Raw soft cost must never increase along the rollout or its braking
continuations; safe rotation is allowed for the circular footprint. The final
command guard applies the same recovery policy, including latency. On the grid,
bilinear cost is also checked for direction so a small approach cannot hide within
a constant-valued lookup cell. Hard geometry still uses conservative cell queries
and swept padding; interpolation never makes hard/unknown cells traversable.
Normal speed-dependent admissibility resumes automatically when the current
state and stopping continuation satisfy it. No autonomous reverse is introduced.
If the footprint is already in hard inflation/unknown space, motion remains blocked
with an explicit diagnostic; check footprint/margins, scan alignment and mapping.

Apply `cost <= slowCost + (fastCost - slowCost) * clamp(abs(v) / 1 m/s, 0, 1)` at
predicted actual speed, including each braking continuation. Defaults are 0.8 and
0.15. Swept-translation padding covers travel between samples, and tolerance uses
the greater of pre/post-step speed to avoid premature relaxation during deceleration.
The field and footprint inflation stay fixed.

The robot callback computes DWA from the newest immutable navigation snapshot,
approximately 33 Hz with observed 30 ms packets. The actual callback dt (clamped
5–100 ms) defines the reachable window; rollout integration stays at 0.1 s as in
the browser. The separate `PlanningWorker` now computes DWA previews at up to 5 Hz
only while assistance is off; preview results are never executable control input.
Default acceleration/braking/angular acceleration remain 0.6 m/s², 0.8 m/s²,
and 2 rad/s², capped by the existing sliders and requiring calibration.

The selected target is a hardware velocity setpoint. It is bounded and checked
over latency allowance (0.1 s), state age, computation time and control interval,
followed by modeled braking. The executor does not convert predicted measured
velocity back into a command. Rejected commands request zero directly. Measured
overspeed holds a zero request until near-zero odometry, then allows fresh planning.
The transport independently bounds outgoing setpoints. Measured state is never
clipped to hide overspeed. See CONTROLLERS.md for the shared execution contract.

No executable plans are cached or reused. Preview results must match reset/control
generations. Odometry must be newer than 150 ms; lidar host and
acquisition age must be within 500 ms. Capture host receive time before enqueuing,
so a sensor-worker backlog cannot appear fresh. Settings/map resets invalidate
snapshots immediately. Missing/stale inputs request zero. Sensor age is rechecked
after DWA computation. A host timer requests zero after 250 ms without robot callbacks;
it depends on the GUI event loop. A robot-side command watchdog is still required
for whole-process or connection failure.

Standalone debug closed-loop wall tests with the accepted settings measured maximum
DWA times around 15 ms on this machine. This is not a real-time bound; inspect the
displayed duration with actual sensor maps and use a release build for deployment.
Demo-only settings (motor response 0.85, VFH range/histogram, timed tracker gains,
replanning interval/delay and beam horizon) do not configure this live DWA controller.
Real motor response is measured by odometry, not simulated. Grid clearance remains
more conservative than the browser's continuous rectangle map.
No claim of unconditional collision freedom is made for unmodeled sensing/actuation.

Visual test after rebuilding:

1. With assistance **off**, inspect dashed cyan requested and solid mint replanned
   paths while commanding a wall approach. Confirm the status says preview only.
2. Enable **Assisted control**, use low-speed joystick input, and check steering
   alongside an obstacle. Unknown space may correctly block the available path.
3. Release the joystick, press Stop, change focus, clear the map, and test missing
   lidar/robot data. Confirm stop/braking status and no old-plan continuation.
4. Compare narrow-gap behavior at different requested speeds. Higher speed must
   tolerate less soft cost while the inflation image stays unchanged.

`dwa_tests` checks browser-generated open-space reference commands, projected poses
and scores, weight sensitivity, rotation/release/reverse, invalid and unknown inputs,
and closed-loop wall avoidance at 100 ms and 30 ms intervals with slower motors.
Recovery regressions cover retreat, rotation, release, return to normal control,
hard/unknown rejection, and a tiny toward-wall command inside one lookup cell.
Fixtures regenerate with `node demoRMR/navigation/tests/generate_dwa_fixtures.js`;
save its output to `dwa_demo_fixtures.hpp`. Live behavior requires a visual test.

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

Algorithm instances are single-owner and have no internal locking. Robot/lidar
integration is serialized in the navigation worker. Robot command callbacks compute
DWA from immutable snapshots under one control mutex; manual previews use a worker.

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

An optional `NAVIGATION_BUILD_BENCHMARKS=ON` target, `dwa_benchmark`, measures
controller and final-guard latency plus simulated step response. See
[measured MSVC Debug/Release results](../../doc/dwa-benchmark.md) for timings,
scope, raw logs and reproduction commands. It never connects to hardware.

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
