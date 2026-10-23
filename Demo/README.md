# Navigation demos

Open `index.html` to choose a demo. No packages or build required.

- **trajectory-preview/**: the original static requested/replanned path comparison.
- **trajectory-simulation/**: moving robot, trajectory feedback, repeated replanning,
  adjustable motor response, actual trail, start/pause, single step, and reset.
- **shared/**: planner and canvas rendering reused by the demos.
- **mppi/**: CPU MPPI-style sequence sampling, weighted updates, warm starts,
  sampled-path visualization and budget/scoring settings in the shared joystick UI.
- **joystick-assist/**: live joystick, tunable tracker gains, planning latency,
  assistance comparison, error readouts and tuning export. Worker planning keeps
  motion running; see its README for local-file fallback limitations.
  Also includes selectable VFH+, Follow-the-Gap and DWA demos that compute direct
  velocity commands every 100 ms without waiting for the search worker.

Each subfolder has its own `index.html`. The trajectory simulation uses a worker where browser
permissions allow it, and falls back to main-thread planning for local files.
Simulation time pauses during planning; wall-clock playback may run slower than real
time. The joystick demo continues motion during worker planning. These are algorithm
experiments, not measured real-time implementations.

Checks from the repository root:

```text
node Demo/trajectory-preview/planner.test.js
node Demo/trajectory-preview/ui.test.js
node Demo/trajectory-simulation/simulation.test.js
node Demo/trajectory-simulation/ui.test.js
node Demo/joystick-assist/control.test.js
node Demo/joystick-assist/ui.test.js
node Demo/mppi/mppi.test.js
node Demo/joystick-assist/reactive.test.js
```
