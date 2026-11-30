# demoRMR – supervisory control HMI (assignment 2)

## Workflow

1. **Select map** – the start screen shows *NO MAP LOADED*. Use *SELECT MAP…* or a bundled map
   (`maps/simulator.txt` = Kobuki simulator world, `maps/mapa.txt` = lab map).
2. **Connect** – the connection box at the right of the top bar (next to the battery) is amber
   while the robot is not connected. Enter the robot IP and press *Connect*; the box then shrinks to a
   short status line. The route tools and the mission card appear only after connecting; before that,
   *Change map* is shown in the left column. AMCL localizes in the selected map. If the status does not reach
   *Localized*, use **⌖ Set pose**: press on the robot's position and drag towards its heading.
   The first confirmed pose also places the dock unless the operator removed it.
3. **Plan** – top bar, groups POINTS | ROBOT & DOCK | ROUTE FILE:
   * **Transit / Operation 1 / Operation 2** – tap the map to append a point; tapping on a route leg inserts the
     point into that leg. At an operation point the robot turns a full circle, beeps and a picture
     pops up in the middle of the map while it turns.
   * **− Remove** – tap a point, or the dock to remove it. **✥ Move** – drag a point.
     **⌂ Set dock** places the docking station.
   * The green/red circle under the cursor shows whether the robot fits there. Points in a wall or
     closer than 23 cm to a wall (zone tinted in the colour of the current mode) are rejected with a
     message and a red ✕.
   * A leg crossing a wall is drawn red with a ! marker; *Start* and adding further points are
     blocked until the point is moved or removed.
   * *Save* / *Load* / *Clear* (ROUTE FILE) store the route as JSON (millimetres in the map frame) in
     `missions/`.
4. **Execute** – *▶ Start mission*, *❚❚ Pause* / *▶ Resume*, *■ Abort*, *⌂ Return to dock* in the
   mission card in the left column. The card also shows the current point, remaining distance, speed and the ball search
   state. Every mission is recorded automatically.
5. **Object search** – during a mission the camera is searched for the ball (see below). When it is
   found, a beep sounds, the ball is drawn on the map as a full red circle, a photo is saved to
   `photos/` and the mission card shows *BALL FOUND*. A mission is **successful** when the ball was
   found: at its end confetti is shown, otherwise a *MISSION FAILED* screen (tap to close either).
6. **Views** – *Camera view* / *Map view* swaps the large view and the small view at the top of the left column.
7. **Safety** – the red **STOP** button (or Space / Esc) stops the robot at once and latches until
   *RELEASE STOP*. A pressed bumper triggers it too. The robot stops in front of obstacles on the
   route and continues 1.5 s after the way is free; it also stops when LiDAR or robot data is
   missing (robot side: a command not refreshed for 0.5 s is replaced by stop).
8. **Manual drive** (development mode only) – hold the arrow buttons or the arrow keys / WASD.
   Driving towards an obstacle closer than 38 cm is blocked.
9. **Recordings** – *● RECORD* records manually; *RECORDINGS* opens playback (−5 s, play/pause, +5 s
   and speed 0.25–4× centred under the map, timeline above them) showing the robot, AMCL estimate
   (dashed), LiDAR, camera frame and the found ball; the panel on the right lists time, AMCL estimate,
   fused pose, odometry, battery, LiDAR points and ball position one per row.

Alarms are shown in the banner above the large view (red = danger, yellow = warning): safety stop,
connection lost, obstacle on route, missing LiDAR data, low battery, blocked route, robot out of the
mission map (LiDAR does not match the map), robot off the planned route.

### Development / production mode

`HMI_DEV_MODE` (CMake cache, `AUTO` by default) controls the manual drive pad and arrow-key driving:
`AUTO` = shown in Debug builds only, `ON` / `OFF` force it for every build. Development builds have
*[development mode]* in the window title.

### Ball detection

`balldetector.h` defines a `BallDetector` interface; `createBallDetector()` returns the current
implementation, so a YOLO detector (e.g. an ONNX model through `cv::dnn`) can replace it without
touching the rest of the HMI. The current `ColourBallDetector` runs in the camera thread about 6×
per second. It looks for the ball by colour: red (the lab ball, HSV hue 165–180 / 0–8, S ≥ 110,
V ≥ 50) or green (the simulator's ball, hue 45–80); the ranges are in `kBallColours`. The frame is
downscaled to 320 px, the colour mask is cleaned (the dark pattern on the ball is closed), and a
circle is fitted to the outline of every region, leaving out the parts on the image border. A
region counts as the ball when the outline fits the circle well (RMS error ≤ 8 % of the radius),
fills the part of the circle inside the image (≥ 60 %) and shows at least 35 % of the ball. So a
ball cut by the image edge is still found, with its full size, while the red fire extinguisher,
labels, other robots and floor marks are rejected. Checked offline on all recorded frames (lab
30 Nov, simulator 25–28 Nov): the ball was found whenever more than a sliver of it was visible, with
no detection anywhere else. Sightings that would place the ball outside the map are ignored.
Bearing comes from the image column and a 60°
horizontal field of view (`kCameraFovDeg`). Depth is the LiDAR return in that direction; if that is
more than twice the distance the ball's size in the image allows (ball below the scan plane), the
size estimate is used (ball radius 11 cm, `kBallRadiusMm` in `mainwindow.cpp`). Three consistent sightings in a row are needed; later sightings refine
the position. The ball is searched for only during a mission (not on the way to the dock) and only
while the robot is localized.

### Docking

*Return to dock* drives back along the mission points to the stored dock pose. Final docking on the
real robot will use the Kobuki's 3 IR dock sensors; this is tested on the real robot only.

## Files next to the executable

| Folder | Content |
| --- | --- |
| `maps/` | occupancy grids in the AMCL format (`offsetX offsetY res res`, res = cells per mm) |
| `missions/` | saved routes |
| `recordings/<date_time>/` | `meta.json`, `data.csv` (ODOM, AMCL, POSE, LIDAR, CAM, EVENT, BALL lines on one clock), `frames/*.jpg` |
| `photos/ball_*.jpg` | camera photo at the moment the ball was found, ball marked |
| `logs/mission_*.csv` | controller diagnostics at 20 Hz (pose, target, heading error, command, front clearance, map fit) |

`maps/priestor_to_map.py` regenerates `simulator.txt` from the simulator's `priestor.txt`.

## Code overview

| File | Responsibility |
| --- | --- |
| `mapgrid` | map loading, world (mm) ↔ cell conversion, wall clearance |
| `mission` | waypoints, route collision check, JSON files |
| `missioncontroller` | waypoint following, operation task, obstacle wait, dock alignment |
| `robot` | Qt wrapper of libRobot: odometry, velocity command watchdog, camera frames, detector |
| `mapview`, `sensorview` | map drawing and editing, camera panel with detection mark, battery |
| `balldetector` | ball detection in the camera image (OpenCV) |
| `outcomeoverlay` | mission outcome animation (confetti / MISSION FAILED) |
| `recording`, `replaypage` | recorder and playback window |
| `mainwindow`, `theme` | pages, control loop (20 Hz), alarms, colour modes |
