# Complete frontend merge into main

Merge `origin/feature/frontend` into the MPPI/semi-autonomous main branch.

The layout, connection screen, camera/proximity view,
gesture indicators, themes and application entry point come from the frontend
branch. No navigation panel, MPPI checkboxes, old movement buttons or UI joystick
are added to that interface. The frontend layout and themes are retained, with
live processed lidar and trajectory overlays supplied by the navigation backend.

MPPI/DWA, accepted tuning defaults, odometry, deskewing, mapping, gesture
recognition, robot communication, command guards and logging remain from main.
Startup control defaults now come from `parameters.h`; gesture control and
steering assistance currently start enabled. The main canvas displays deskewed lidar and the costmap in the current
robot frame, with stale frames faded and missing pose coverage indicated. Raw
packets remain available to the camera/proximity indicators. There is no settings
dialog added to this UI.

A checkable Steering assist button sits immediately above STOP in both main
and camera views. ON uses the existing green button style; OFF uses the theme's
normal button style. Both buttons synchronize with the same backend flag and
start from `parameters::control::assisted_enabled`. Changing modes preserves the
gesture input source and cannot release an existing safety stop.

The camera track follows published trajectory samples in the current robot frame:
the selected path during assistance, or the requested arc during manual control.
It uses a schematic ground-plane perspective, without calibrated camera intrinsics
or mounting extrinsics. Gesture bars do not alter the track. Stop/zero output,
invalid assisted plans and stale plan/odometry hide it. Reverse and in-place turns
are indicated explicitly rather than drawing a forward road for them.

Only backend wiring is adapted: commands and Stop use the existing command
pipeline, Stop persists until released, gestures cannot override Stop/disconnect,
and receiver threads are reused for the same IP. Changing IP requires an app
restart because the backend has no transport shutdown/rebind interface.

Build the application and optional tests with `DEMORMR_BUILD_TESTS=ON`.
Headless checks cover the complete frontend screens, absence of added navigation
controls, retained MPPI defaults, both themes, and camera-to-lidar return. Existing
live lidar and logging tests verify the retained backend display utilities.

Before committing, visually test connection, camera/lidar switching, themes,
gesture control, Stop/Start, telemetry loss and same-IP return.

The merge is staged for review without creating a commit or pushing.
