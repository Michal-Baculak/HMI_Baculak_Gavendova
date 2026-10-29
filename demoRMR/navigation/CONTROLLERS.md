# Swappable local velocity controllers

Simplified MPPI is the live application default. DWA remains available.
Choose **DWA** or **MPPI (simplified)** under **Lidar settings / Assisted controller**.
Applying settings resets navigation and the selected controller. Both controllers
use the same joystick/gesture input, odometry, costmap, output owner and final guard.
Neither uses a path tracker. The mint trajectory is only a predicted rollout.

## Interface and initialization

`local_controller.hpp` contains the small shared interface and `ControllerResult`:

```cpp
class LocalController {
public:
    virtual ~LocalController() = default;
    virtual ControllerResult compute(const RobotState&, const VelocityCommand&,
        const MotionLimits&, const Costmap&, double control_dt) = 0;
    virtual void reset() = 0;
    virtual double maxAngular() const = 0;
};
```

Inputs use odom coordinates, acquisition seconds, metres, radians, m/s and rad/s.
`compute` proposes a velocity command and supplies requested/selected trajectories,
pose errors, status and optional sampling diagnostics. A failed result has a zero
command and no selected trajectory. A command is a hardware velocity setpoint,
not the next predicted measured velocity. MPPI returns its first sequence target;
DWA returns its selected dynamic-window target. Acceleration remains in rollout
prediction, not in another executor ramp anchored to measured velocity.
The caller applies output bounds, sensor/intent freshness checks, a latency-aware final collision check, stopping
fallback and transport. No controller may bypass those common execution checks.

For direct use, only construction changes:

```cpp
std::unique_ptr<LocalController> controller(new DwaController(dwa_config, policy));
// Alternatively:
// std::unique_ptr<LocalController> controller(new MppiController(mppi_config, policy));

const ControllerResult result = controller->compute(state, intent, limits, costmap, dt);
controller->reset(); // Explicit stop/reset/discontinuity, not every normal update.
```

The app centralizes those two constructors in `createController()` in
`controller_selection.cpp`. There is one explicit switch, with no registry,
plugin framework or templated control loop. The common interface is justified by
the two interchangeable implementations; algorithm internals stay concrete.

The robot owns one persistent controller under its existing control mutex. The
display-only preview worker constructs an independent instance for each request;
its result is never used as live command input. The navigation worker validates
selected configuration but does not compute live control.

## Shared geometry and execution

Restricted hard-cost escape is handled by `hard_escape.cpp` before either live
controller. It follows the human request at up to 0.05 m/s and 0.3 rad/s while
the starting pose is hard-blocked. Original occupied cells may only get farther
away; swept motion cannot introduce a new occupied overlap. Unknown cells, map
boundaries and an occupied robot centre receive no exception. The circular
footprint may rotate without increasing overlap. A predicted braking continuation
must obey the same checks, and the executor rechecks against the newest map.
Release and stale data still stop immediately. Once normal hard clearance is
restored, regular MPPI/DWA resumes. Recovery never edits occupancy evidence.
`parameters::escape` in `parameters.h` holds the limits and enable switch.
Plans/decisions identify `controller: escape` and `hard_escape: true` for logging.
This is a restricted recovery from existing overlap, not a claim that a starting
physical collision is safe. If no improving direction exists, control stays stopped.

Live Kobuki settings enable a 0.7 m/s wheel-speed limit using the configured
encoder wheel separation (default 0.23 m). Commands use v_left = v - w*b/2 and
v_right = v + w*b/2; if either exceeds the limit, both v and w are scaled by
the same factor to preserve curvature. Manual intent, MPPI/DWA targets, motion
predictions and final transport output share this constraint. Coordinated ramps
interpolate between feasible commands to avoid transient wheel saturation. The
standalone motion model leaves the wheel constraint disabled unless configured.
Initially overspeed odometry remains unmodified and decelerates in predictions.
Plan logs include max_wheel_speed and wheel_separation.


`local_controller.cpp` holds the ideal requested arc, future-pose interpolation,
input checks and soft-cost recovery helpers extracted from DWA. The existing shared
motion/braking primitives remain in `trajectory_planner.cpp`; its older beam search
and tracker are not used by either live controller.

The requested reference applies the human velocity immediately, without dynamic
limits. Both controllers predict achievable motions with nominal acceleration and
braking, speed-dependent cost tolerance, swept padding and a stopping continuation
at every prediction step. Unknown, outside-map and hard-inflated space stay forbidden.
Soft recovery permits only non-increasing cost at up to 0.15 m/s in the requested
translation direction; the common final guard applies the same recovery rule.

Live assisted output ramps from the last command actually sent, using the control
timestep and configured acceleration, braking and angular acceleration. It never
restarts the ramp from delayed odometry. MPPI receives that command through
`setAppliedCommand` and applies the same ramp to candidate controls (the first
interval uses the control timestep). Logged controls therefore include the ramp.
The final collision guard checks the ramped output. Release, invalid plans,
and guard rejection still send immediate zero and update the ramp anchor.
Standalone MPPI callers should supply applied-command feedback to model this ramp.

Snapshot publication uses its own short-held mutex and does not wait for live
controller computation. After planning, execution reloads the newest snapshot
and checks freshness and collision safety against that state and map. Controller
ownership and transport output remain serialized by the control mutex. Timing
records distinguish odometry queue delay from map-build and controller time.

Controller classes are single-owner and not internally thread safe. `reset()` drops
MPPI's nominal sequence and resets its random seed; it is a no-op for DWA. The app
resets on mode/source changes, release/reversal, settings/map changes, limit changes,
stale sensors, telemetry timeout and final-command rejection. Thus old optimization
state cannot revive a released or rejected command.

When both measured and selected translation are at most 0.02 m/s, yaw belongs
to the human command. Both controllers apply this rule before collision checking
their rollouts, preventing autonomous in-place spinning when forward progress is
blocked. The executor repeats the rule before its final safety check.
Releasing both axes sends a zero velocity request directly, rather than deriving
another nonzero ramp step from delayed measured velocity. Physical stopping still
depends on the robot's braking response.

Measured overspeed does not latch a stop. Outgoing velocity targets are clamped
and ramped to configured limits while prediction retains actual measured velocity.
Nonfinite measured velocities still request zero.
Rejected or unavailable plans and failed final guards also request zero, rather
than sending a nonzero braking step rebuilt from odometry. The final transport
entry independently clamps finite setpoints to current limits; nonfinite values
stop both axes. Prediction retains actual measured velocity, even above limits,
so braking geometry is not hidden by clipping the state. Physical response and
odometry scale still need verification against new live recordings.

The shared robot output encodes velocity through `CKobuki::setVelocity`, handling
reserved rotation radii and signed 16-bit radius limits explicitly. Packet tests
cover low-speed yaw direction, reverse arcs, large radii and zero commands.

## Simplified MPPI

The C++ port follows `Demo/mppi/mppi.js`: sample Gaussian perturbations held for
0.4 s blocks; evaluate time-varying velocity sequences; score integrated pose,
heading, speed, clearance and smoothness plus configurable future-pose error;
weight feasible sequences by `exp(-(score-minimum)/temperature)`; validate the
weighted mean and use the best safe sample if the mean is unsafe. Nominal, human
and brake sequences are mandatory samples. Only the first output is executed.
It retains the demo's simplifications rather than claiming exact MPPI theory.

The previous sequence is shifted by elapsed **acquisition time**. At 30 ms control
updates it is shifted by 0.3 of a 0.1 s prediction sample, not by one full sample.
Controls are interpolated, clamped to current intent bounds and re-evaluated against
the newest state/map. Large intent changes, reversal, duplicate/old timestamps or
gaps over 0.5 s discard the warm start. No old state trajectory is tracked.

The live preset is defined in `NavigationSettings` in [parameters.h](../parameters.h)
(accepted 2026-10-24): horizon
2 s, pose lookahead 1 s, 1024 samples, 2 iterations, temperature 0.10,
linear/angular noise 0.20/0.90, maximum yaw 1.5 rad/s, seed 7, position/heading/speed
weights 1/1/1, cost weight 0 and smoothing weight 6. Its sampling budget is 15 ms.
It uses a 0.12 m footprint, zero hard margin and zero soft inflation, cost
tolerances 0.99/0.35, acceleration 1 m/s² and map observation lifetime 4.9 s.
Other sensor, braking and latency defaults retain the accepted values.

The standalone algorithm/browser reference defaults are independent of this live
preset. The original reference has linear/angular noise
0.25 / 0.9, yaw limit 1.5 rad/s, seed 7, weights 4 / 0.35 / 8 / 0 / 0.2. The live
budget is **15 ms** (browser 40 ms) to leave room in the nominal 30 ms callback.
It is a soft budget: seed rollouts and final mean validation can exceed it. Zero
disables the budget in standalone tests; the UI requires a positive budget.
Sensor age is rechecked after computation. Inspect the status's compute duration,
feasible-sample count and budget indication; use a Release build for live evaluation.

All MPPI settings are editable in the existing navigation dialog. DWA configuration
and accepted defaults remain independent. The browser's motor-response factor is
not part of live prediction; real response comes from measured odometry.

## Validation

`dwa_tests` remains unchanged in behavior and passes after extracting common code.
`mppi_tests` checks browser-generated open-space commands, future poses and scores,
seed/reset repeatability, both implementations through `LocalController`, 30 ms
velocity-target output, release/reversal/rotation, hard/soft recovery, budget handling
and closed-loop wall avoidance including safe fallback from an infeasible mean.
`controller_execution_tests` replays the captured opposite-spin initial state with
delayed measurements and an independent first-order plant with gain error. It
checks bounded outputs, overspeed stops, forward/turn recovery and release for
both controllers, rather than using the prediction model as the only test plant.

Regenerate browser fixtures with:

```text
node demoRMR/navigation/tests/generate_mppi_fixtures.js
```

Save the output as `mppi_demo_fixtures.hpp`. Tests disable the budget for repeatable
sampling and are not runtime deadline guarantees. The optional Qt integration test
also exercises both algorithms through the same preview worker. Live robot behavior
still needs a visual test: start with DWA, select MPPI, compare wall approach and
steering, then verify release, Stop, stale inputs and switching back to DWA.
