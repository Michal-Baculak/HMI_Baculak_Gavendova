# Gesture navigation specification and implementation plan

## Goal and scope

Translate continuous hand gestures into locally collision-checked robot motion.
The human commands linear and angular velocity, defining a predictable reference
path. Search for a feasible trajectory close to that reference using hard and soft
costmap inflation and a speed-dependent admissibility threshold. Reduce speed or stop
when no admissible motion exists. Releasing control cancels continued progress.

Accepted behavior: when the user commands a collision course, steer before impact
and continue forward alongside the obstacle when feasible. Allow substantial heading
correction for this maneuver; do not restrict assistance to a narrow corridor around
the original arc. Favor preserving requested speed, while allowing slowing or stopping.

First version: local navigation around static obstacles using a rolling map.
Persistent mapping, global navigation, and moving-obstacle prediction are deferred.
Collision avoidance assumes calibrated sensing, bounded latency, measured braking,
and obstacles observable by the lidar; it is not an unconditional safety guarantee.

## Architecture

Live DWA and simplified MPPI implement the same `LocalController` interface
(`compute`, `reset`, `maxAngular`) and return `ControllerResult`. DWA remains the
default; the navigation settings select either algorithm without changing the
common input, sensing, final safety check or output pipeline. MPPI's nominal
control sequence is persistent and reset on discontinuities. Construction is
centralized in one explicit switch. See
[controller design](../demoRMR/navigation/CONTROLLERS.md).

```text
Encoders + gyro -> Odometry / pose history ---------+
                                                   v
Lidar -> Timestamp conversion -> Deskewing -> Rolling occupancy map
                                                   |
                                                   v
Gestures -> Velocity intent -> Reference path -> Dynamic Window controller
                                                   ^          |
                                                   |          v
                                   Distance field / costmap   Velocity setpoint
                                                              |
                                                              v
                                     Final command + braking collision check
                                                              |
                                                              v
                                                         Robot output
```

- Keep navigation as ordinary C++ under `demoRMR/navigation/`.
- Use concrete classes and plain structs; no plugin framework or generic layer API.
- One navigation worker owns mutable navigation state. Callbacks enqueue bounded,
  timestamped inputs; UI reads display snapshots and submits settings or intent.
- All command sources pass through the same pipeline. UI painting never runs control.
- Use meters, radians, seconds, and explicit `odom`, `base`, and `laser` frames.
- Live DWA and final checking run at measured telemetry rate (about 33 Hz).
  There is no live path tracker or executable plan cache. A worker generates
  display-only DWA previews at up to 5 Hz in manual mode. Mapping follows lidar scans.

## Algorithm baseline

| Component | Initial choice | Reason / constraint |
| --- | --- | --- |
| Odometry | Differential-drive encoder integration; calibrated gyro increments afterward | Simple continuous local pose; handle counter and angle wraparound |
| Pose history | Timestamped buffer, position and shortest-angle interpolation | Supports per-beam motion compensation |
| Deskewing | Transform each beam at acquisition time into `odom` | Transform both ray origin and endpoint; reject missing pose coverage |
| Mapping | Rolling log-odds grid with Bresenham ray clearing | Explicit, inspectable updates; start around 10 m square at 5 cm resolution |
| Costmap | Fixed hard inflation plus exponential soft inflation from obstacle distances | Inflation does not change with vehicle speed |
| Local controller | DWA over reachable linear/angular velocity pairs | Reject inadmissible rollouts; preserve forward motion and user intent |
| Speed selection | Search feasible speeds subject to acceleration and braking | Apply the cost threshold at each predicted speed, including deceleration |
| Future-pose score | Compare requested and candidate poses at configurable common lookahead | Position and wrapped heading errors favor human motion |
| Final check | Simulate outgoing command and braking against newest map | Accounts for latency, state age and command limiting |

Distance fields use a dependency-free, separable exact Euclidean grid transform.
Subtract one cell diagonal from center-to-center distance to obtain conservative
clearance covering both cell area and queries anywhere within a lookup cell.

Odometry, shared timestamp conversion, pose history, and per-beam deskewing are
implemented as independent C++11 layers in
[demoRMR/navigation](../demoRMR/navigation/README.md), with standalone synthetic tests.
For this implementation, assume acquisition timestamps from one shared clock,
individually meaningful beam times, and one full revolution per lidar packet.
Live callback adapters, bounded scan waiting, and raw/deskewed visualization are
implemented in the Qt application. The shared acquisition clock was verified as
microseconds; the default is `1e-6 seconds/tick` (30000 ticks = 30 ms). Other units
remain selectable. The user reported successful live deskewing. Sensor mounting
and wheel calibration remain explicit settings. A rolling occupancy mapper is now
implemented and connected to corrected scans on the navigation worker; the user
verified its live behavior. Fixed costmap inflation is now implemented and connected
to map updates and visually verified by the user. C++ DWA now replaces trajectory
planning/tracking behind **Assisted control**, using the accepted joystick-demo
configuration. Live DWA validation is pending. Default mode remains manual/gesture
with display-only DWA preview.

Mapping defaults: 10 m square, 5 cm cells, five-second observation lifetime.
Use clipped Bresenham rays and bounded log-odds evidence (-0.4 free, +0.85 hit,
clamped to ±3; classification at ±0.2). Apply evidence once per cell per scan with
hits taking precedence. Shift the odom-aligned window on cell boundaries while
preserving overlap. Expired cells become unknown, and out-of-map returns do not
mark map-edge obstacles. The Qt view exposes occupancy visibility, map clearing,
and map size/resolution/lifetime settings.

Costmap defaults are radius 0.22 m, hard margin 0.08 m, soft extent 1 m beyond the
hard radius, and decay 3 per meter. Unknown space and map edges receive footprint
protection; soft costs come from occupied cells. Geometry is independent of speed.
The Qt view exposes inflation visibility and settings. A manual UI joystick provides
normalized translation/yaw input through existing motion limits and requests zero
on release or focus loss. The user verified joystick and costmap visualization.
When assistance is enabled, costmap constraints filter planned and outgoing motion.

Live DWA defaults: two-second rollout and future-pose lookahead, 5 linear by 13
angular samples plus clipped current/requested velocities. Weights are position 4,
heading 0.35, speed 8, cost 0, turn-command 0.05 and smoothing 0.2. Maximum human
speed/yaw are 1 m/s and 1 rad/s; maximum assisted yaw is 1.5 rad/s, scaled by UI limits.
The reachable window uses callback dt; prediction uses 0.1 s steps with nominal
acceleration 0.6 m/s², braking 0.8 m/s² and angular acceleration 2 rad/s².
Collision rejection remains mandatory even at zero cost score weight. The final
command check retains a 0.1 s latency allowance. Use immutable snapshots and reject
old generations, stale odometry (>150 ms), and stale lidar (>500 ms), including
computation time. Joystick/gesture freshness is 250 ms. Braking fallback can relax soft cost
but not hard geometry; failure to verify braking requests zero with an explicit status.
A GUI-loop host watchdog requests zero on missing telemetry; device watchdog and
braking calibration remain hardware requirements. See the navigation README for
the visual test procedure and debug performance limits.

## Collision and intent policy

- Represent the footprint initially by a measured enclosing circle plus uncertainty
  and grid-discretization margins. Unknown space and map boundaries are forbidden.
- Keep hard footprint clearance independent of soft cost weights.
- Apply `cost(p) <= maxCost(abs(v))` during planning, where `maxCost` decreases
  monotonically with speed. Hard-inflated cells are forbidden at every speed,
  independently of this threshold. Use predicted actual speed, not requested speed.
- Keep costmap inflation fixed. Initially define `maxCost` by a clamped linear
  interpolation between low-speed and high-speed tolerances; calibrate both later.
- Define costs for robot-center positions using the enclosing footprint inflation;
  avoid applying the robot radius twice. Retain swept collision checks between samples.
- Require a collision-free stopping trajectory. Reference stopping distance:
  `abs(v) * latency + v*v / (2 * braking_deceleration)`.
- Simulate acceleration, latency, and braking conservatively; collision sampling must
  bound swept-footprint motion between samples, including rotation if using a polygon.
- Integrate requested velocities immediately from the current robot pose over a
  short horizon as an ideal constant-velocity arc, without acceleration limits.
  Apply dynamic limits only to DWA candidates and execution. Regenerate the reference from current intent;
  do not accumulate drift toward a previous assisted trajectory.
- Sample velocity pairs in the acceleration-limited dynamic window; roll each pair
  forward and reject any transition exceeding the speed-dependent cost threshold.
- Rank valid trajectories by reference deviation, speed deviation, clearance,
  and command changes. Bound search time, trajectory deviation, and plan switching.
- Include requested motion, slower alternatives, and braking. Validate braking
  continuations too. If new observations invalidate the current tolerance, prioritize
  physically collision-free braking; do not assume instantaneous speed reduction.
- If the current state already violates only the soft policy, allow requested
  recovery up to 0.15 m/s with non-increasing soft cost and hard-safe rollout/braking.
  Apply the same rule in final execution checking; resume normal thresholds once
  admissible. Hard inflation, unknown space and map boundaries are never relaxed.
- Do not request reverse unless the user requests it. Local obstacle avoidance may
  change heading substantially; global destination seeking is outside scope. No valid path means
  braking / stopped status, not reuse of an expired plan.
- Invalid or stale gesture, odometry, lidar, or plan prevents continued motion.
  Define the stopping response for each fault; verify a robot-side command timeout
  handles worker or communication failure independently.

## Earlier beam-search demo baseline (retained for comparison)

Entry point: [Demo/index.html](../Demo/index.html). Both demos use the same planner
in [Demo/shared/planner.js](../Demo/shared/planner.js) and renderer in
[Demo/shared/view.js](../Demo/shared/view.js).

- [Trajectory preview](../Demo/trajectory-preview/index.html): the original static
  comparison of requested and replanned paths.
- [Trajectory simulation](../Demo/trajectory-simulation/index.html): actual robot
  state, feedback tracking, repeated replanning, and executed-motion trail.
- Three analytic maps: wall approach, obstacle course, and narrow doorway. The demo
  uses distance to rectangles and map boundaries, not lidar or an occupancy grid.
- Controls: pose, requested and initial velocities, robot radius, hard margin, soft
  inflation extent/decay, speed-cost tolerances, and prediction horizon.
- Simulation adds start/pause, 0.1-second stepping, reset, command release, and motor
  response. Pose/scene edits reset and pause; command edits replan from actual state.
- Blue denotes requested motion, green selected future motion, purple executed
  motion, and amber the admissible-cost contour at current speed (initial speed in
  the preview). Green labels show predicted speed at one-second intervals.

### Cost and motion model

For obstacle distance `d`, footprint radius `r`, hard margin `m`, soft extent `s`,
and decay `k`, define `gap = d - r - m`:

```text
C = 1                  if gap <= 0       (always forbidden)
C = exp(-k * gap)      if 0 < gap < s
C = 0                 if gap >= s
maxCost(v) = slowCost + (fastCost - slowCost) * clamp(abs(v) / vRef, 0, 1)
```

Require `fastCost <= slowCost`. Demo defaults: `r=0.22 m`, `m=0.08 m`, `s=1 m`,
`k=3 /m`, `slowCost=0.8`, `fastCost=0.15`, and `vRef=1 m/s`. The soft field is
truncated at its extent; it is not continuous at that boundary.

The state is `(x, y, heading, v, omega)`. Integrate differential-drive motion with
midpoint velocities at `dt=0.1 s`. Default acceleration is `0.6 m/s²`, braking
`0.8 m/s²`, and angular acceleration/deceleration `2 rad/s²`.

### Beam search

1. Generate a fresh acceleration-limited reference from current pose, actual
   velocities, and requested `(v, omega)` over a default seven-second horizon.
2. Expand 0.5-second primitives. Linear targets are requested speed times
   `{1, 0.65, 0.3, 0}`. Angular targets are the requested rate plus the distinct
   values `{-1.2, -0.7, -0.3, 0, 0.3, 0.7, 1.2} rad/s`.
3. At every integration step, reject hard collisions, excessive cost at predicted
   speed, or absence of an admissible braking continuation. Add translation padding
   covering one integration step to conservatively check between-sample travel.
4. Accumulate the experimental score below. Retain at most 50 distinct states per
   depth, grouped into `0.2 m` position, `0.3 rad` heading, and `0.2 m/s` speed bins.
5. Return the lowest-score full-horizon trajectory. Invalid initial state or exhausted
   search returns no trajectory; the executor attempts braking rather than old-plan reuse.

```text
J += dt * (0.15 * position_error² + 0.08 * wrapped_heading_error²
         + 10 * requested_speed_error² + 0.1 * cost + 0.05 * delta_omega²)
```

The speed penalty encourages continued forward motion alongside obstacles.
These weights mix physical units and are demo tuning values, not normalized or
hardware-calibrated parameters. Search is deterministic, bounded in width/depth,
and neither complete nor optimal. The demo has no explicit wall-clock search budget.

### Closed-loop tracking and execution

- Replan every `0.5 simulated seconds` from actual state; execute at `0.1 s` steps.
  Use the current-time trajectory pose and next-step planned velocities as feedforward.
- In robot coordinates, apply `vCmd = vFF + 0.8 * alongError` and
  `omegaCmd = omegaFF + 1.5 * headingError + 1.2 * direction * lateralError`,
  with wrapped heading error and direction determined by requested translation.
  Clamp translation between zero and requested speed, and yaw rate to `±1.5 rad/s`.
- Motor response defaults to `0.85`, scaling plant acceleration and angular response;
  translation braking keeps the planner's braking capability. This creates tracking
  error without requiring artificial pose disturbances.
- Validate the predicted executed step and its braking continuation. If inadmissible,
  use the planner's exact braking model as an emergency override, including angular
  response. If even braking is inadmissible, pause and report failure; this pause is
  a simulation diagnostic, not a physically achievable instantaneous stop.
- Run planning in a browser worker where allowed, with a local-file main-thread
  fallback. Freeze simulation time during planning and ignore superseded results.
  Thus playback does not demonstrate real-time performance or latency robustness.

### Validation and limits

Automated checks cover static wall avoidance with forward motion, cost-threshold
behavior, rotation without translation, invalid states, repeated closed-loop wall
avoidance, bounded tracking error, command-release braking, UI startup, playback,
pause, stepping, reset, and superseded planning requests. Commands are listed in
[Demo/README.md](../Demo/README.md).

The accepted demo establishes the planning approach. Hardware timing, sensor
uncertainty, localization, wheel slip, moving obstacles, and explicit avoidance-side
memory remain unimplemented. Replanning continuity is encouraged by actual state and
score terms, but side commitment and previous-plan hysteresis are not yet enforced.

## Interfaces

Plain data: `Pose2D`, `RobotState`, `RawScan`, `DeskewedScan`,
`OccupancyGrid`, `Costmap`, `Trajectory`, and `VelocityCommand`.

```cpp
bool PoseHistory::poseAt(double time, Pose2D& pose) const;
DeskewStatus ScanDeskewer::deskew(const RawScan&, const PoseHistory&, DeskewedScan&) const;
bool LocalMapper::integrate(const DeskewedScan&, const Pose2D& center);
Costmap CostmapBuilder::build(const OccupancyGrid&) const;
DwaResult DwaController::compute(const RobotState&, const VelocityCommand& intent,
    const MotionLimits&, const Costmap&, double control_dt) const;
bool safeCommand(const RobotState&, const VelocityCommand&, const Costmap&,
    const MotionLimits&, const PlannerConfig&, double reaction_time, bool hard_only);
```

Rollouts carry acquisition times and previews carry map/control generations.
Results distinguish valid, blocked, and invalid input. DWA and the safety checker
share motion limits and rollout geometry, including one speed-to-cost policy. Recheck the final
command after acceleration limiting against both admissibility and physical collision.

## Implementation stages and acceptance checks

1. **Input foundations:** move gesture processing out of `paintEvent`; establish one
   output owner; verify timestamp units, clocks, scan fragments, lidar transform,
   encoder scale, and signs. Record timestamped data for deterministic replay.
2. **Odometry and mapping:** implement pose history, deskewing, and rolling mapping.
   Check synthetic moving scans, ray clearing, wraparound, and missing pose history.
3. **Costmap and stopping:** implement distances, footprint checks, freshness limits,
   and command timeout. Measure braking and validate blocked / unknown-space cases.
4. **Reactive control:** port the accepted demo's DWA reference integration, dynamic
   window sampling and common-lookahead pose score, with cost and braking checks.
   Verify the same soft-cost region is allowed at low speed and rejected at high
   speed, and that deceleration does not prematurely relax the threshold.
   Replay walls, corners, corridors, blocked paths, and rapidly changing gestures.
5. **Command integration:** apply DWA velocities directly, replacing beam planning
   and timed tracking. Validate acceleration limits, gesture release, stale sensors,
   no-candidate braking, and final command checking.
6. **Tuning:** visualize raw / deskewed scans, occupancy, clearance, reference motion,
   selected trajectory, rejected candidates, and stop reasons before raising speed.

## Remaining calibration and validation

1. **Assistance continuity:** define side commitment, hysteresis, and when explicit
   human steering should override the chosen avoidance side.
2. **Production controller limits:** profile release builds and tune horizon/sample
   counts and pose-error weights. Debug DWA wall tests currently peak around 15 ms.
3. **Actuator calibration:** verify reversal and in-place rotation,
   actuator response, and conservative braking capability on the actual robot.
4. **Footprint:** enclosing circle (proposed) versus polygon if corridor access demands it.
5. **Map lifetime:** short local obstacle memory (proposed) versus persistent mapping.
6. **Hardware contract:** confirm timing quality, lidar coverage, footprint, braking,
   command watchdog, and whether reverse driving has adequate observation coverage.
