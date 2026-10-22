# Navigation algorithm demos

Open `index.html` in a modern browser. No server, packages, or build required.

- Click to place the robot; shift-click to aim it, or enter pose numerically.
- Set requested linear/angular velocity and the initial actual velocities separately.
- Adjust hard margin, soft inflation extent/decay, and low/high-speed cost tolerances.
- Compare the blue requested trajectory with the green feasible trajectory.
- Green labels show predicted speed at one-second intervals. Amber contour shows
  the cost limit for the initial speed, not every future trajectory point.

## Implementation

`../shared/planner.js` is pure JavaScript; `demo.js` handles inputs and
`../shared/view.js` handles canvas drawing. The simulation uses the same shared code.
The map uses analytic distance to rectangular obstacles and map boundaries rather
than an occupancy grid, so mapping artifacts do not obscure planner behavior.

Costs are 1 inside the robot radius plus hard margin, then `exp(-decay * gap)`
through soft inflation, and 0 beyond it. Robot radius is included once.
Planning accepts only costs below 1 and at most the speed-dependent threshold.
The threshold interpolates linearly from the zero-speed tolerance to the 1 m/s
tolerance using predicted actual speed. Costmap colors never depend on speed.

The proposed planner is a bounded beam search (50 distinct states) over 0.5-second
velocity primitives, integrated in 0.1-second steps. It checks acceleration limits,
cost admissibility, and braking continuations, and scores reference error, requested
speed error, clearance, and angular-command changes. Translation padding covers
between-sample travel for the circular robot. It never requests reverse unless the
human requests reverse. Search can stop or fail; it is not complete or optimal.

This is a static trajectory preview, not a simulated tracker or hardware safety
system. It does not model communication latency, sensing uncertainty, wheel slip,
moving obstacles, or avoidance-side memory across successive replans. Stopped
initial states inside inadmissible regions are reported instead of silently moved.
The bounded search and weights are experimental; use this to select behavior
before porting the settled algorithm to C++.

Run deterministic planner checks with `node Demo/trajectory-preview/planner.test.js`
from the repo root.
