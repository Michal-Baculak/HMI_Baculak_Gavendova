# demoRMR – supervisory control HMI (assignment 2)

## Workflow

1. **Select map** – the start screen shows *NO MAP LOADED*. Use *SELECT MAP…* or a bundled map
   (`maps/simulator.txt` = Kobuki simulator world, `maps/mapa.txt` = lab map).
2. **Connect** – enter the robot IP (only editable while disconnected) and press *Connect*.
   AMCL localizes in the selected map. If the status does not reach *Localized*, use
   **⌖ Set pose**: press on the robot's position and drag towards its heading.
   The first confirmed pose also places the dock (it can be moved with **⌂ Set dock**).
3. **Plan** – top tool bar:
   * **+ Transit / + Operation** – tap the map to append a point; tapping on a route leg inserts the
     point into that leg. Operation points: the robot turns a full circle and beeps there.
   * **− Remove** – tap a point. **✥ Move** – drag a point.
   * The green/red circle under the cursor shows whether the robot fits there. Points in a wall or
     closer than 23 cm to a wall (tinted zone) are rejected with a message and a red ✕.
   * A leg crossing a wall is drawn red with a ! marker; *Start* and adding further points are
     blocked until the point is moved or removed.
   * *Save* / *Load* store the route as JSON (millimetres in the map frame) in `missions/`.
4. **Execute** – *▶ Start*, *❚❚ Pause* / *▶ Resume*, *■ Abort*. *then dock* returns to the dock after
   the mission, *⌂ Return to dock* does it on demand. The mission card shows the current point,
   remaining distance and speed. Every mission is recorded automatically.
5. **Safety** – the red **STOP** button (or Space / Esc) stops the robot at once and latches until
   *RELEASE STOP*. A pressed bumper triggers it too. The robot stops in front of obstacles on the
   route and continues 1.5 s after the way is free; it also stops when LiDAR or robot data is
   missing (robot side: a command not refreshed for 0.5 s is replaced by stop).
6. **Manual drive** – hold the arrow buttons or the arrow keys / WASD. Driving towards an obstacle
   closer than 38 cm is blocked.
7. **Recordings** – *● RECORD* records manually; *RECORDINGS* opens playback (−5 s, play/pause, +5 s,
   timeline, speed 0.25–4×) showing the robot, AMCL pose, LiDAR, camera frame and events.

Alarms are shown in the banner above the map (red = danger, yellow = warning): safety stop,
connection lost, obstacle on route, missing LiDAR data, low battery, blocked route, robot out of the
mission map (LiDAR does not match the map), robot off the planned route.

## Files next to the executable

| Folder | Content |
| --- | --- |
| `maps/` | occupancy grids in the AMCL format (`offsetX offsetY res res`, res = cells per mm) |
| `missions/` | saved routes |
| `recordings/<date_time>/` | `meta.json`, `data.csv` (ODOM, AMCL, POSE, LIDAR, CAM, EVENT lines on one clock), `frames/*.jpg` |
| `logs/mission_*.csv` | controller diagnostics at 20 Hz (pose, target, heading error, command, front clearance, map fit) |

`maps/priestor_to_map.py` regenerates `simulator.txt` from the simulator's `priestor.txt`.

## Code overview

| File | Responsibility |
| --- | --- |
| `mapgrid` | map loading, world (mm) ↔ cell conversion, wall clearance |
| `mission` | waypoints, route collision check, JSON files |
| `missioncontroller` | waypoint following, operation task, obstacle wait, dock alignment |
| `robot` | Qt wrapper of libRobot: odometry, velocity command watchdog, camera frames |
| `mapview`, `sensorview` | map drawing and editing, camera / LiDAR panel, battery |
| `recording`, `replaypage` | recorder and playback window |
| `mainwindow`, `theme` | pages, control loop (20 Hz), alarms, colour modes |
