# Closed-loop trajectory simulation

Open `index.html`, then select **Start**. Use **Pause**, **Step 0.1 s**, or **Reset run**
to inspect behavior. Change velocity commands while running. **Release command**
sets both requested velocities to zero and replans to stop. Pose and scene changes
reset and pause the run. Other parameter edits trigger replanning from actual state.

Blue: requested trajectory. Green: selected future trajectory. Purple: actual robot
trail. Amber: cost boundary at current speed. Labels show speeds in m/s.

The robot executes 0.1-second steps with acceleration limits. Every five steps the
shared planner generates a new trajectory from the actual robot state. A tracker
adds along-track, lateral, and heading corrections to planned velocity feedforward.
Motor response below 1 reduces plant acceleration and steering response, creating
tracking error; translation braking retains the certified 0.8 m/s² limit.

Before executing each step, the simulation checks its swept clearance and braking
continuation. If tracking is inadmissible, it uses the planner's exact braking model
as an emergency override, including angular response. If even that step fails, the
simulation pauses and reports the invalid state; it does not claim a physical stop.

Planning runs in a worker where supported. Local-file restrictions trigger a
main-thread fallback. Simulated time is frozen while waiting for a plan, so planning
latency is not represented in the robot dynamics. Stale planning results are ignored.
This demo excludes localization error, sensing, slip, moving obstacles, and explicit
avoidance-side memory. Observe side switching before selecting a persistence policy.

`simulation.js` contains the tracker, plant, and execution checks. `demo.js` owns
simulation time and controls. `planner-worker.js` wraps the shared planner.
