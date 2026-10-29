# Navigation debug logs

Rebuild the app, enable assisted control, and select MPPI (or DWA). Logging starts
automatically when the app starts. Each run creates `navigation_<UTC>_<PID>.jsonl`
in this folder, independently of Qt Creator's working directory. Close the app
normally after a run to drain the background writer. Files flush every second;
disk failures or queue overflow produce warnings in the application output.

From the workspace root:

```powershell
python -m pip install matplotlib
python log/visualize_navigation.py
```

The newest log opens by default. Drag the slider or use left/right arrow keys to
inspect successive live planning calls. Each view includes:

- Blue: ideal human-requested arc.
- Green: the selected final MPPI/DWA prediction, including modeled acceleration.
- Purple: the actual target sequence used to generate that prediction.
- Orange: outgoing velocity setpoints after executor limits and safety checks.
- Black: odometry after that planning instant.
- Dotted orange: ideal kinematic replay of outgoing setpoints, without motor dynamics.
- Red: time-aligned selected-prediction versus actual position error.

Only the first command of a plan is executed. Later replans change the command,
so divergence from an older full horizon does not by itself indicate a tracking
fault. Compare outgoing setpoints with odometry to identify response delay, and
inspect the decision reason to identify safety overrides. The current architecture
has a direct local velocity controller, not a separate path tracker.

```powershell
python log/visualize_navigation.py log/navigation_20261023_120000_000_1234.jsonl --plan 100
python log/visualize_navigation.py --plan 100 --save log/plan100.png
```

Records use meters/radians/seconds in the continuous odom frame. State arrays are
`[acquisition_time,x,y,heading,v,w]`; controls are `[v,w]`, one per path interval.
`host_time` is monotonic host time. Odometry `received_time` and each plan's
`state_received_time` bridge command-send times to pose acquisition deltas without
assuming the robot and host clocks have equal origins. `generation` separates map
resets/configuration changes. Commands carry their originating `plan_id`; zero
means manual, watchdog, shutdown, or another command without a computed plan.
These are outgoing API setpoints, not acknowledgements that the robot applied them
or packet-quantized wheel velocities. Odometry supplies the measured response.
New sessions mark `command_semantics` as `velocity_setpoint`: MPPI's command is
the first selected sequence target, rather than an acceleration-limited predicted
velocity. Safety rejection and stale-sensor stops still override it; inspect decisions.

Logs omit lidar/costmaps and sampled MPPI candidate clouds to keep the recording
small. Recording is bounded to 512 queued records; overflow warns and drops data.
No automatic file deletion is performed. Logs are ignored by Git.
# Control timing diagnostics

`control_timing` records link to `plan_id` and report the odometry age before
planning and at execution, lidar age, total planning/log preparation time,
odometry queue delay, and the last map build duration (all in milliseconds).
Odometry records also include `queue_ms` and `map_build_ms`. Queue delay starts
at the host telemetry callback; it does not measure network transit time.

Snapshots are published under a separate short lock, without waiting for MPPI's
control lock. Execution reloads fresh odometry and the costmap after planning;
the original plan state remains in the log for prediction comparisons. The 150 ms
odometry freshness limit is unchanged.

Clock validation compares acquisition-time progress with monotonic host receive
time, allowing up to one second of skew for delayed scans and jitter. Implausible
forward/backward jumps are rejected before clock, encoder, pose or map updates.
`timestamp_rejected` records contain the stream and raw timestamp. A rejected
LiDAR packet cannot partially advance the shared clock. The next valid packet
resumes processing. After a clock discontinuity, a replacement epoch is confirmed
by five consecutive robot-counter samples whose progress matches host receive
time. Confirmation does not depend on the sign of the unwrapped jump or on how
close the first received counter value is to zero. Ordinary uint32 rollover stays
continuous and does not reset navigation. Recovery sends zero, invalidates plans and the old map,
clears pose history, and re-seeds encoders while preserving the last known pose.
Fresh scans rebuild deskewing coverage automatically. `clock_reset` records mark
the new navigation generation. Isolated outliers and LiDAR packets cannot trigger
this recovery.

Communication loss now latches the visible STOP state. After data returns, the
connection label says "Stopped - press START"; one Start re-enables gestures.
Skeleton updates while waiting for telemetry no longer switch to manual input.

MPPI plans now include `selection.human`, `selection.best`, and `selection.mean`.
Each evaluated candidate has validity, first command, and either a full score and
weighted cost breakdown or rejection details. Invalid scores are null; partial
scores must not be compared with valid trajectories. `human` means the bounded,
recovery-adjusted request after actuator ramping, not the ideal reference arc.
`best` is the best safe sample seen across iterations; `mean` is the last weighted
average tested. Selection behavior is unchanged. Extra instrumentation can affect
the number of samples evaluated within the existing soft sampling budget.

Rejections distinguish hard/unknown space at a step, extra swept-clearance padding,
speed-dependent cost tolerance, recovery rules, and braking continuation failure.
For a braking rejection, `check_time` identifies the start of the braking check,
not the eventual collision time. The actual sent command and final execution
reason remain in the linked `decision` record.

After a parking experiment, close the app and run:

```powershell
python log/analyze_selection.py --csv log/selection.csv
python log/visualize_navigation.py
```

The summary prints candidate rejection counts and plans where the safe mean costs
more than the best safe sample. The viewer shows selection scores and rejection
reasons for the selected plan. Both commands accept an explicit capture filename.
Existing captures cannot supply these new diagnostics retrospectively.
