# Navigation demos

Open `index.html` to choose a demo. No packages or build required.

- **trajectory-preview/**: the original static requested/replanned path comparison.
- **trajectory-simulation/**: moving robot, trajectory feedback, repeated replanning,
  adjustable motor response, actual trail, start/pause, single step, and reset.
- **shared/**: the same planner and canvas rendering used by both demos.

Each subfolder has its own `index.html`. The simulation uses a worker where browser
permissions allow it, and falls back to main-thread planning for local files.
Simulation time pauses during planning; wall-clock playback may run slower than real
time. This is an algorithm experiment, not a measured real-time implementation.

Checks from the repository root:

```text
node Demo/trajectory-preview/planner.test.js
node Demo/trajectory-preview/ui.test.js
node Demo/trajectory-simulation/simulation.test.js
node Demo/trajectory-simulation/ui.test.js
```
