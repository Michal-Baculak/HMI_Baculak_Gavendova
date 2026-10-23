# Joystick steering assist

Open `index.html`. Hold the joystick up to approach the wall. Left/right commands
angular velocity, up/down commands linear velocity. Release, Escape, blur and hidden
tabs release the command. Click the map to place; shift-click to aim. Both reset
velocity and invalidate the plan. Stop releases the command and brakes.

The default method is now simplified **VFH+**. Use the Method selector, or open
`index.html?method=vfh`, `?method=gap`, `?method=dwa`, or `?method=beam`.
`?method=mppi` opens the [MPPI sequence-sampling demo](../mppi/README.md), with
separate MPPI parameters and sampled-path visualization. DWA settings do not tune MPPI.
Every method shares the joystick, map, footprint, motor model and execution guard.
The reactive methods bypass the worker and tracker, updating velocities every
100 ms. The compute readout measures controller work only, excluding rendering.

## Reactive methods

- **VFH+ (simplified):** sample occupied map cells at 10 cm, project distance-weighted
  obstacle evidence into 72 world-aligned angular sectors, enlarge obstacles by
  footprint plus the speed-dependent forbidden soft band, and apply low/high
  hysteresis thresholds. Extract free valleys, generate middle/edge/target/previous
  direction candidates, and rank target alignment, current heading and previous
  selection with weights 5/2/2. Slow down for large heading corrections. Instead
  of the paper's turning-circle mask, validate acceleration-limited candidate
  rollouts and braking continuations. This is a readable adaptation, not an exact
  reproduction of [Ulrich and Borenstein's VFH+](https://www.cs.cmu.edu/~motionplanning/papers/sbp_papers/integrated1/borenstein_VFHplus.pdf).
- **Follow the Gap:** cast 72 rays into the already-inflated costmap, identify
  openings clear to the selected range, and favor broad openings with a joystick
  direction bias. Steer toward their midpoint and validate short rollouts. This is
  a simple gap-following baseline, not a reproduction of a particular FGM paper.
- **Dynamic Window Approach:** sample velocities reachable in the next 0.1 s
  under nominal acceleration limits. The default grid is 5 linear by 13 angular
  samples, plus the clipped joystick and current velocities where missing.
  Roll each pair forward, reject cost violations or invalid braking continuations,
  and score projected pose error, speed preservation, cost and yaw changes. This is a small adaptation
  of the [dynamic-window approach](https://publications.ri.cmu.edu/the-dynamic-window-approach-to-collision-avoidance).

### DWA tuning and future-pose error

The DWA panel exposes the lookahead time, six scoring weights, linear/angular
sample counts and yaw limit. Export tuning includes all these values. Physical
acceleration and braking limits remain the shared model's fixed values.

At the chosen lookahead `T`, compare the candidate pose with the joystick-requested
pose at the **same time**, starting from the same measured pose. The blue requested
motion is an exact constant-velocity arc: requested linear/angular velocities apply
immediately, independent of measured velocity or acceleration. Only candidate
rollouts include the nominal acceleration model. Fractional sample times are interpolated,
using the shortest heading arc. `T` must be within the reactive rollout horizon;
invalid edits retain the previous valid configuration and display an error.
The previous fixed 0.75 s heading projection is replaced for DWA.

```text
score = positionWeight * distance(candidate(T), requested(T))^2
      + headingWeight  * wrappedHeadingError(T)^2
      + speedWeight    * abs(candidateV - requestedV)
      + costWeight     * averageCost
      + turnWeight     * abs(candidateW - requestedW)
      + smoothWeight   * abs(candidateW - currentW)
```

Position error is in metres and heading error in radians; weights scale the
different terms. Defaults are lookahead 1 s, position 4, heading 0.35, speed 8,
cost 0.5, turn 0.05, smoothing 0.2. A zero weight disables that term. Higher position
and heading weights favor candidates nearer your projected pose; a higher turn
weight favors your immediate steering command. Larger smoothing resists changes.
More samples improve resolution at a computation cost. Safety rejection happens
before scoring, regardless of weights; a closer pose can never excuse an unsafe
rollout. This metric evaluates one future pose, not accumulated whole-path error.

When already beyond the soft-cost policy, DWA permits slow recovery (maximum
0.15 m/s requested translation) whose soft cost never increases. Rollouts, stopping
continuations and the execution guard all use this rule, while retaining hard
clearance and swept padding. The circular robot can rotate in place before moving
away. Normal cost thresholds resume after recovery. Hard inflation and map bounds
remain forbidden even during recovery. The status explicitly identifies recovery.

Blue/green circles and heading ticks show the two compared future poses. The white
connector shows position error. The readout reports nominal errors and each weighted
score contribution; the execution guard may still override the selected command.
The prediction uses the nominal motor model, so reduced motor response can cause
actual tracking to differ. Reactive green and blue rollouts share the decision's
initial state so their markers remain comparable after the next physics step.

Local range, rollout horizon, steering gain and VFH thresholds are editable.
Range and histogram thresholds apply to VFH/gap; steering gain applies to VFH/gap;
the rollout horizon applies to all reactive methods. The low threshold must be
below the high threshold. A red/green ring shows blocked/open angular sectors for
VFH/gap; a yellow line shows the chosen travel direction. Green shows a validated
nominal rollout, not a path that the reactive controller commits to tracking.
VFH/gap validate several slower candidates; DWA limits its sampled velocities.
None invents reverse translation or translation for a pure rotation command.

Reactive modes ignore trajectory tracker gains, replan interval, added plan delay,
maximum plan age and beam horizon. Motor response and costmap settings still apply.
The original worker behavior below applies only to **Trajectory search**.

These are local methods: they can stop or oscillate at dead ends and cannot promise
to escape a U-shaped obstacle. Follow-the-Gap is particularly conservative near
boundaries because a direction must remain clear for the configured range. All
methods brake if no candidate is admissible; they do not guarantee forward progress.

`node Demo/joystick-assist/reactive.test.js` runs 150 closed-loop wall-approach
updates per method, verifies nominal rollout validity, reverse/release behavior,
valley wraparound and histogram hysteresis, and prints median/p95 controller times.
Timings are local Node measurements, not robot or browser performance guarantees.

## Trajectory-search comparison

Blue is the human-requested rollout; green is the selected trajectory; purple is
actual motion. The white circle is the current time-indexed tracking target. The
readout shows human, tracker and actual velocities plus along-track, lateral and
heading errors. Units are metres, seconds and radians unless labelled otherwise.

Suggested tuning experiment:

1. Hold forward toward the wall with assistance on, then compare assistance off.
2. Lower motor response to reproduce steering lag. Watch heading and lateral error.
3. Change heading gain first, then lateral gain. Excessive gains can cause weaving.
4. Vary replan interval and added plan delay. Watch plan age and braking events.
5. Change inflation and speed cost limits to tune how early avoidance begins.

The initial tracker gains match the live controller: along 0.8, heading 1.5,
lateral 1.2. Feedback corrects a time-interpolated target with next-sample velocity
feedforward, clamps translation to human intent, and limits yaw to 1.5 rad/s.
Export tuning displays JSON for recording experiments; it does not update Qt.

The existing browser beam-search planner and plant are reused. Horizon defaults
to 5 s; physics and trajectory samples are 0.1 s. Planning runs in a worker and the
simulation continues during search. Plans retain the snapshot simulation time,
include added delay, expire by age, and are rejected after reset or incompatible
intent changes. Old valid plans can be followed while a replacement is computed.
Without a usable plan, assisted mode brakes. An execution guard checks the next
step and nominal stopping continuation; emergency braking can relax soft cost.
Hard collision checks reject movement and explicitly report a blocked step.

Some browsers reject workers for `file://`. The automatic main-thread fallback
pauses playback during search and reports that limitation. For concurrent planning,
serve the repository with `python -m http.server 8000` and visit
`http://localhost:8000/Demo/joystick-assist/`. Added delay is simulation time; measured
search time is wall time. Background tabs and browser stalls are not a hardware
timing model.

This uses a continuous known rectangle map, a circular footprint and a simplified
motor response. It is not the live C++ occupancy grid or a sensor/communications
simulation. The brake guard assumes nominal braking and is not a hardware safety
guarantee. The live controller has different yaw limits and a finer control period.
Use this to identify behavior and tune candidates before a visual robot test.

Checks: `node Demo/joystick-assist/control.test.js` and
`node Demo/joystick-assist/ui.test.js`, plus the reactive test above.
