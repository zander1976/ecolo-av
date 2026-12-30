# aav_dev_window

## Overview

The developer window, in Bevy and egui: one screen for laptops, and the **world view** of
the four screens (wrap-up step 4, [the plan](../../../docs/wrap-up.md#4-the-screens-eight-become-four)):
since 25 Nov it also has the debug screen's pages. Pretend data and live ROS
are drop-ins for each other, behind one `Feed`. Every algorithm is chosen at launch (SWAP,
which swapped `aav_track`'s follower live, went with it on 3 Dec). The plan:
[our own simulator](../../../docs/designs/2026-11-05_own-simulator.md).

```text
┌─ GO / STOP and why · DRIVING: who · e-stop · source ┐
├────────────────────────────┬──────────────────────┤
│ the scene: the car driving │ debug: what the      │
│                            │ lidar sees, and NDT  │
│                            ├──────────────────────┤
├────────────────────────────┤ the map: click to go │
│ console                    ├──────────────────────┤
│                            │ the pages | plots... │
│                            │ algorithms           │
└────────────────────────────┴──────────────────────┘
```

The pages: SENSORS, WHERE AM I, WHAT IT SEES, PLAN ([below](#the-world-view-the-debug-screens-pages)).
Then PLOTS, EVENTS, DIAGNOSTICS and CAR, what Foxglove and RViz showed
([below](#plots-events-diagnostics-car-and-the-radar-28-nov)); then KEYS and ALGORITHMS.

## Subdirectories & Boundaries

| File | What it is |
|---|---|
| `src/main.rs` | the app: options, the speed test, `--click-goal`; the scene and panels come from `world-view` |
| [`crates/world-view`](./crates/world-view/README.md) | the scene (`scene3d`: the cubes, the 3D camera), the panels, the feed, the chunks, pretend data and every tab's logic, as a library: shared with the world sim (`aav_world`, the digital twin's step 4). Its logic modules have no Bevy and are tested: `feed.rs` (what the window is told, the gates on commands), `pages.rs` (the four pages), `pretend.rs`, `plots.rs`, `events.rs`, `diagnostics.rs`, `car_frames.rs`, `scene.rs` (the scene's title), `radar.rs`, `map_nav.rs`, `chunks.rs`, `lanes.rs` |
| `src/ros.rs` | the node `dev_window`, as a `Feed` (the `ros` feature): its writers (goal, e-stop, cancel, heartbeat, only with `--developer`); its subscriptions are feed-ros's |
| [`crates/feed-ros`](./crates/feed-ros/README.md) | ROS messages to the feed's `Update`, subscriptions only (5 Dec; was `src/ros.rs`): shared with `aav_web`'s `update` frame (the screens in the browser, step 4). Its docstring lists every topic |
| `config/dev_window.yaml` | every topic's name |
| `src/map_edit/main.rs` | the map editor (`pixi run map-edit`, TODO 251): its own binary, `map_edit`; no ROS. On a tiles folder with a lane layer, the Lanes tool (L) drags a line or one point, and saves `chunks-<n+1>/`. The edits are the `map-edit` crate's ([docs/map-editor.md](../../../docs/map-editor.md)) |
| `src/map_edit/tool.rs` | its tools: a drag into a box, an align drag or key, the Lanes tool's nearest lane point (`nearest_point`): no Bevy, no egui, tested |
| `src/map_edit/streets.rs` | its street map: the tiles round the map, read once (`map-core`) |
| `src/ladder_window/main.rs` | the tests screen (`pixi run ladder-window`, TODO 271, 277): its own binary, `ladder_window`; no ROS ([Proving it](../../../docs/proving-it.md#the-tests-screen-pixi-run-ladder-window)) |
| `src/ladder_window/draw.rs` | its drawing, in egui, Ben's layout of 29 Nov: at the top **Run all** (or **Stop**) and one status line (the rung running, which of how many, its step, the time, the load); on the left the rungs, 1 at the top, a drawn mark each (tick, cross, amber triangle for a fail on a busy computer, play arrow for running), the not-built ones folded; in the middle the picked rung's steps, numbered 1, 2, 3; on the right the one picked (its graph, 2-3 marked lines, its Run), and small tabs for the rest: BEFORE YOU START (the checks, the simulated car's stands), ON THE CAR, BY HAND, RESEARCH; at the bottom the messages. The one running is ringed and says NOW; the selection follows it until a click |
| [`crates/nav-core`](./crates/nav-core/README.md) | the navigation view's logic: the trail, a marker's outline, the stop zone, the body, the scale: no Bevy, no egui, no ROS, tested by `tools/test.sh` |
| [`crates/ladder-core`](./crates/ladder-core/README.md) | its logic: the tool's JSON as types (the rungs, the checks, a rung's answer), each cell and button, a run's steps, graph and fits, the tool's commands, the run as a child: no Bevy, no egui, tested by `tools/test.sh`. Also the hardware panel's LADDER tab's logic (`aav_hud`'s panel-app, by path, 25 Nov) |

Also: `--map-span M` (metres across at the start), `--title`, `--position X,Y`,
`--screenshot-every S` (the newest picture of a long run). What the map took over from
RViz: [RViz and ours](../../../docs/hud.md#rviz-and-ours).

It shares logic with the raylib screens: `debug-core` (the cubes' bands, the camera; since
25 Nov its whole `DebugState` and the sensor rows' `words`), `map-core` (map to screen and
back), `hud-core` (a picture message into RGBA; the localizers' colours).

## Interface

```sh
pixi run dev-window                                # the window, pretend data
pixi run demo screen_cubes:=true                   # then, beside it:
pixi run dev-window --live                         # live: may send goals and the e-stop, SIM only
pixi run dev-window --watch                        # listens to the network it's on; no publishers
pixi run dev-window --all-layers --seconds 12      # the speed test: prints the frame rate
pixi run dev-window --live --map-whole             # the map panel starts on the whole map
pixi run dev-window --cubes 60000 --seconds 8 --screenshot /tmp/window.png
pixi run dev-window --live --lanes maps/campus/lanemap.yaml # the lane layer's lines (pixi run campus)
pixi run dev-window --live --chunks maps/campus/chunks     # the chunks loaded, their saved map
pixi run dev-window --live --chunks maps/campus/chunks --map 2.5d   # the map tilted, the buildings as blocks (--map-up car: the car's way up)
pixi run dev-window --page where                   # starts on a page: sensors, where, sees or plan
pixi run dev-window --page plots                   # or a tab: plots, events, diagnostics, car, hear
pixi run nav-view --live                           # the map panel alone, in its own window (--map-only): what RViz was for
pixi run map-edit bags/<drive>/map                         # the map editor: no ROS (docs/map-editor.md)
pixi run ladder-window                                     # the tests screen: no ROS (docs/proving-it.md)
pixi run ladder-window --pretend --rung stands --step steer-rate --seconds 5 --screenshot /tmp/ladder.png   # sample data, seen without a person
pixi run dry-run                                           # the ladder window beside a Ravensim to watch
```

The status strip says who is driving (19 Nov, TODO 247): **DRIVING: keyboard (90)**, from
`/control/command_mux/state` (`aav_mux_state`), grey `DRIVING: ?` when it is quiet. The
map window's debug page (key D) shows the whole command path.

| Key | Does | Key | Does |
|---|---|---|---|
| G | the ground: road, and the lidar's rings on raised grass (off) | M | NDT's map |
| I | the 3D view's words: its title, NDT's line, the legend, the distance rings (off; Ben, 5 Dec: "No need for lidar rings") | Y | with `--chunks`: the map's static cubes (blue, lighter higher) and the stop signs (on) |
| V | outline every live cube | S | live scan |
| N | NDT's cells, dark to light purple (off, the default: cubes by height) | P | plan |
| O | costmap | C, R | from behind it (the default) or the car; reset |
| T | the trajectory line (on) | K | the things, with their names (on) |
| H | the chunks loaded, their saved map, and the route (on) | L | the lane map's lines (on) |
| F | the map: follow the car, or the whole map (also its buttons) | B | the car's trail on the map (on) |
| J | the local costmap on the map, amber (on) | Z | the ghost, the keep-out circle, the stop zone's box (on) |
| Q | the map's grid of round metres (on) | W | where each localizer puts the car, 3D and map (on) |
| E | what the camera sees: corner (the default), big, off | | |
| A | AMCL's particles, 3D (off) | X | the radar's points and clusters on the map (on) |

### What the camera sees (28 Dec)

Ben: "we need some way to see what the camera sees". The car's camera sits over THE SCENE's
corner, with the detector's boxes and their names ("person 96 %").

| | |
|---|---|
| Red, or grey with a `?` | sure (50 % or more, where the car's own rules start), or a guess |
| Key E | corner, big, off |
| A click on it | small to big, and back |
| Its title | how many pictures a second, or `NO NEW PICTURE for 6 s` in red |
| It needs | the detector (`perception:=true`, the default where its model is) |
| Which camera | the detector's: the virtual car's, or a real one with `cameras:=real` ([real sensors](../../../docs/real-sensors.md)) |
| Beside the real car (`--watch`) | never read: 7 MB a second would fill the car's network |

Its logic is `world-view`'s `lens.rs`.

### Everything it picks up, in THE SCENE (28 Dec)

Ben: "real or virtual doesn't matter. If it's picked up or injected it should show us". A
wireframe over the 3D picture for each (key K, the Lidar row's SEE):

| Picked up by | Drawn |
|---|---|
| the lidar (`/world/things`), the shared world (`/world/virtual/things`) | a person: a yellow capsule. The rest: a box, orange with no name |
| the ghost, put there by a person | a purple box |
| the camera alone, with no such thing near | a capsule or box, `person, camera only, ~2 m` |

- Distances are from the car's body: the front bumper, for what is ahead.
- **Camera only is a guess**: it can't see feet cut off by the picture's edge.
- The car slows, then stops, for a camera-only **person** (30 Dec, `camera_people:=true`,
  [how](../../perception/aav_things/README.md#people-only-the-camera-sees)). The other
  camera-only boxes are drawings.
- With a real camera and a virtual lidar the camera no longer names the lidar's things: they
  look at two different worlds.

Its logic is `world-view`'s `spot.rs`.

### SEE & HEAR (28 Dec)

Ben: "the ability to say what sensors we want to see or hear from". A tab in the corner, one
row for each part of the car: camera, lidar, radar, lanes, where am I, driving, safety, the rest.

| Switch | Does |
|---|---|
| SEE | draws it, or not (the same switches as the keys) |
| HEAR | its words in the console, or not. The lanes start off |
| only | hear this one alone; again: everyone |

- **Warnings and errors always show**, whoever is switched off.
- **Routine**, beside Errors: the "still working" lines (pictures in 10 s, the real-time
  factor). Off to begin with.
- It changes this window only. The car keeps every sensor: which are real, virtual or off
  is the car file's slots ([real sensors](../../../docs/real-sensors.md)).
- The console says when the camera's detector names something and when it goes: `[camera]
  person seen`, `[camera] person gone`.

Its logic is `world-view`'s `hear.rs`.

### The world view: the debug screen's pages

Wrap-up step 4 (Ben, 25 Nov): the world view takes over the debug screen (`debug_hud`).
The corner's tabs gained four pages, named for the layer each comes from. Their rows are
`world-view`'s `pages.rs`, built from `debug-core`'s own `DebugState`: the same logic, the same words.

![WHERE AM I: each localizer's car, map > odom, NDT, the health checks (pretend data)](../../../docs/img/world-view-where.png)

| Page | Rows | Light |
|---|---|---|
| SENSORS | IMU, GPS, lidar, wheels, wheel odom, vehicle | OK, STALE, NEVER; lidar OFF (below) |
| WHERE AM I | EKF local, EKF global, truth, AMCL, NDT (each: x, y, heading, metres from EKF local); map > odom; NDT match; loc. health | WARN when NDT is LOST or poor, or a health check isn't OK |
| WHAT IT SEES | costmap cubes; the road's fit; the share of cubes on NDT's map; the things | WARN when the road is taken as flat, or under half the cubes land on NDT's map |
| PLAN | who drives; the plan (points, length, its end); the tracker (cross track, loop time, metres left) | WARN when the tracker misses ticks |

| SENSORS | WHAT IT SEES | PLAN |
|---|---|---|
| ![SENSORS](../../../docs/img/world-view-sensors.png) | ![WHAT IT SEES](../../../docs/img/world-view-sees.png) | ![PLAN](../../../docs/img/world-view-plan.png) |

Pictures: pretend data, `dev_window --page <page> --seconds 8 --screenshot FILE` (25 Nov,
Ben's MacBook); the pages cut out of the window. The plan says "no plan" because the
pretend car gets one only from a click. `pixi run dev-window --page where` starts on a page.

**Every debug screen feature, and where it is now:**

| The debug screen (`debug_hud`) | In the world view |
|---|---|
| the costmap's cubes, red wireframes (V) | already: V |
| the ground hidden (G); the car's box; the plan; the trail | already: G; the box; P; B |
| NDT's map as wireframes (M) | already: N (NDT's cells in 3D), M (on the map) |
| NDT's score: TRACKING, LOST, score, ms | already over the cubes; now a WHERE AM I row too |
| EKF global, AMCL, NDT, truth: an outline, an arrow, a pole each, in 3D | **added**: W |
| AMCL's particles (A) | **added**: A (they need map > odom from `/tf`) |
| the legend: each localizer's distance from EKF local | **added**: WHERE AM I |
| the lidar map from above, every localizer's car | already the map panel (M); the cars **added** (W) |
| the costmap cubes' status: road fit, count, ms | **added**: WHAT IT SEES |
| localization health: OK, or WARN and each check | **added**: WHERE AM I |
| the sensor panel (key L): IMU, GPS, wheels, wheel odom, vehicle, each estimate, map > odom, tracker | **added**: SENSORS, WHERE AM I, PLAN |
| a pose in the wrong frame | **added**: a WHERE AM I "frames" row |
| key 1: swap the sim's tracker | gone (3 Dec): nothing swaps live, `aav_track` went; ALGORITHMS lists the launch's choices |
| the camera: chase, follow, free; drag, wheel | already: C, R, drag, wheel |
| the key legend (H) | already: the KEYS tab |
| the lidar's own cubes, kept and fading (K) | **not ported**: the window draws the cubes the car makes, never the raw cloud (Ben, 5 Nov; about 9 MB/s over WiFi). The lidar row says OFF and why. The browser's views (the screens in the browser, step 4) show the lidar thinned instead: one point per 0.2 m cell, at most 20,000, 5 a second, only while attached |
| NDT's match as ellipses, the scan green or red over them | **not ported yet**: the share on the map is a row; the ellipses are left |
| themes (latte), the little robot | not ported: the world view is dark only; the robot is the car screens' |

**What it reads, new** (`config/dev_window.yaml`, the debug screen's names): `/tf` (map >
odom only), `/sensors/imu/data`, `/sensors/gps/fix`, `/vehicle/wheels`, `/vehicle/odom`,
`/vehicle/sim/truth`, `/localization/amcl/pose`, `/localization/amcl/particles`,
`/localization/health`, `/perception/voxels/status`, `/drivers/nav/track/status`. Only
subscriptions: no new publisher, no new call. The IMU, wheels, truth and `/tf` reach the
window at most 10 times a second: a row needs only its freshness.

`debug-hud` stays for now (RViz went 28 Nov): step 5 turns the old names into aliases
once this has been used.

### PLOTS, EVENTS, DIAGNOSTICS, CAR and the radar (28 Nov)

Ben, 28 Nov, as Foxglove, Lichtblick and RViz's views go: "Can we add in the extra
features?" Four more tabs in the corner, and a layer on the map. They only listen: no
new publisher, so `--watch` stays watch-only. Pretend data fills them all.

| Tab | Shows | From |
|---|---|---|
| PLOTS | speed: wheels, local EKF, command; steering: command, measured. The last 20 s, now on the right | `/vehicle/odom`, `/localization/odom/local`, `/control/cmd_vel`; `/vehicle/steering` |
| EVENTS | each change, newest first: its time, what changed, what it says now; green, amber, red | the watchdog lock, the output mux, the sensor mux, the e-stop (`/vehicle/status`), behaviour, the command mux |
| DIAGNOSTICS | every status by name: OK, WARN, ERROR or STALE (quiet 3 s), its message, its values (the watchdog's `rate_hz` and `longest_gap_s` first; 8 at most) | `/diagnostics` |
| CAR | the car from above and from the side, each sensor frame a numbered dot with its heading; a row each: x, y, z, roll, pitch, yaw, and whether `vehicle.yaml` agrees | the body from `vehicle.yaml`; the frames from `/tf_static` |

| Map layer | Shows | From |
|---|---|---|
| Radar (key X, on) | the radar's points, small orange dots; each cluster's points in its colour, with a box round them. Quiet 2 s: not drawn | `/sensors/radar/points`, `/perception/radar/clusters` (radar_link, moved by `vehicle.yaml`'s mount) |

| PLOTS | EVENTS |
|---|---|
| ![PLOTS, pretend data](../../../docs/img/dev-window-plots.png) | ![EVENTS, pretend data](../../../docs/img/dev-window-events.png) |
| **DIAGNOSTICS** | **CAR** |
| ![DIAGNOSTICS, pretend data](../../../docs/img/dev-window-diagnostics.png) | ![CAR, pretend data](../../../docs/img/dev-window-car.png) |

On the virtual car (`pixi run virtualcar`, 28 Nov, ROS domain 117, this computer only),
`--live`, with the keyboard slot asking 1 m/s:

| Seen | Picture |
|---|---|
| PLOTS: the command at 1.0 m/s, the wheels and the EKF at 0: the car didn't follow | [live PLOTS](../../../docs/img/dev-window-plots-live.png) |
| DIAGNOSTICS: 33 OK, both EKFs' `odometry/filtered topic status` ERROR, "No events recorded" | [live DIAGNOSTICS](../../../docs/img/dev-window-diagnostics-live.png) |
| the Radar layer: a wall's points as one cluster, boxed | [live radar](../../../docs/img/dev-window-radar-live.png) |
| EVENTS (behaviour APPROACH (obstacle), keyboard (90), OPEN - sim) and CAR (seven frames, as `vehicle.yaml`) | |

The logic has no Bevy and no ROS, with its tests: `plots.rs` (each line's samples, 20 s),
`events.rs` (a line only on a change, 300 kept), `diagnostics.rs` (the newest of each,
STALE, the values cut short), `radar.rs` (radar_link to base_link, the clusters' boxes),
`car_frames.rs` (the static tree to base_link, roll, pitch, yaw, against `vehicle.yaml`).

### The trajectory line (Ben, 7 Nov)

Like a Tesla's line in front of the car, in the 3D scene and on the map (`docs/hud.md`):

| Part | Looks | From |
|---|---|---|
| what the car WILL do, 2 s | bold line: green on the plan, amber off it, red far off; white with no plan | `/ego/trace` |
| what the planner WANTS | thin grey line | `/ego/plan_ahead` |
| where a full brake now stops | white bar across the way (two posts in 3D) | `/ego/stop_point` |
| the words | STOPS IN, ON / OFF PLAN, GOAL or OBSTACLE room: bottom left of the scene | `/ego/ahead` |
| a close-up from above | the same, 8 m ahead, a line every 2 m: right of the scene | all four |

All four are base_link, placed with the car's newest pose (odom in 3D, map on the map).

**The road ahead** (`/world/road_ahead`, map; with the plan, key P): the strip the car
drives by, coloured by its speed limit, green at the strip's top speed to red at a stop; a
red bar across its end, which the car may not pass; on the map, a white ring and the reason
at each stop ([the whole car](../../../docs/designs/2026-11-14_the-whole-car.md#the-road-ahead)).
Silent for 2 s: not drawn. The maths is `hud_core::ahead` and `aav_ego look_ahead`.
Pretend data plays `hud_core::ahead::pretend`'s 12 s loop.

![The trajectory line, pretend data](../../../docs/img/dev-window-trajectory-line.png)

Live (8 Nov, `--live` beside our own simulator, after its Nav2 goal had finished): parked,
so the stop bar sits at the car and the words say NO PLAN, STOPS IN 0.00 m.
[The picture](../../../docs/img/dev-window-trajectory-line-live.png). The drive itself was caught
by the HUD (`docs/hud.md`).

**The things** (`/world/things`, odom; key K, TODO 192): each thing near the car as a box
in its kind's colour, in the 3D scene and on the map, with its name over it.

| Kind | Colour |
|---|---|
| person | yellow |
| car, truck, bus, motorcycle | blue |
| stop sign | red |
| any other name | green |
| unknown (no camera named it) | orange, no name |

The colours are `hud_core::things`' (the HUD's and the RViz markers' too). Silent for 2 s:
not drawn. Pretend data: a person crossing ahead, a stop sign, a car, an unnamed box.

**The three levels** (TODO 175, step 7; [the design](../../../docs/designs/2026-11-15_three-levels.md)):
on the map, with `--chunks` and `--lanes`; key H.

| Level | Drawn as | From |
|---|---|---|
| zoomed out: the route | thick violet line | `/drivers/nav/route/path` (street_router), latched |
| middle: the chunks loaded | each chunk's square, labelled `(i, j) fine` (blue; the car's own light blue) or `(i, j) coarse` (amber) | `chunks::loaded`: `map_chunks::wanted` on the car and the route (the plan with no route), 100 m ahead |
| middle: the saved static map | each loaded chunk's `.pgm`, at its detail (0.25 m or 1 m) | `--chunks` folder (`chunk-map`), read once per chunk |
| the lanes | white lines, grey dashes, amber kerbs, red stop lines | `--lanes` (the lane layer: a tiles folder, or `lanemap.yaml`) |

With `--chunks`, the map fits the chunks loaded until you move it. Pretend data has a
route out of its lot (`pretend::route`). Seen 16 Nov only off screen (the screen was
locked): the same `chunks.rs` and the campus files drawn into a picture.

**A goal sent elsewhere** (sim-check, the tools, RViz, the map window): while plans keep
coming on `/plan` (within 5 s), the map marks the plan's end in gold and says "driving
to a goal sent elsewhere". Our navigator replans while it drives (as Nav2's did).

Mouse on the cubes: drag turns the head and the wheel zooms. From behind, right-drag also moves.

On the map (Ben, 17 Nov: "The map can't be scrolled"; `src/map_nav.rs`, map-core's view):

| Do | To |
|---|---|
| click (no drag) | pick a goal |
| drag, either button | move the map: it stops following the car |
| wheel, or pinch | zoom at the pointer |
| F, or **Follow car** | back to the car (F again: the whole map) |
| **Whole map** | the whole campus; `--map-whole` starts so |
| **2D** / **2.5D** | flat, or tilted 50 degrees with the chunks' buildings as blocks half their height, painted back to front by each one's nearest corner (Ben's painter's order); a block in front of the car that covers the circle round it is drawn faint. `--map 2.5d` starts so |
| **North up** / **Car up** | north at the top, or the car's way; `--map-up car` |

A north arrow sits top right (red half north); it turns with the map in car up. The
map frame is ENU at the campus's datum, so north is the map's +y
(`world_view::map_look`). Drag, wheel and click work tilted too: each is taken back onto
the ground first. Checked 5 Dec only by its tests and the speed test (`--chunks
maps/campus/chunks --map 2.5d --seconds 10`: 55 fps); its screenshot came out black, the
Mac's screen locked, so the window itself is not yet seen tilted.

It starts on the car, sized to the chunks loaded (the three levels), or 160 m on a big map
with no chunks; a small map is shown whole. Untested on screen yet (the screen was locked
on 17 Nov): its tests drive it.

### The ground, hidden (17 Nov)

Ben, 17 Nov: "lets get rid of the waves the lidar made ... those circles don't help
anymore". Each lidar ring that hits flat ground makes a circle of cubes. Two causes:

| Rings | Why they showed | Now |
|---|---|---|
| on the road (`/perception/voxels/ground`) | banded from 0 m above base_link: road a centimetre up was "< 0.75 m" | always ground |
| on the campus's grass and pavements, a 0.30 m kerb up (`tools/campus_world.py`) | the voxels node rightly calls them obstacles (`/perception/voxels/cubes`, 0.28-0.33 m) | flat raised ground: ground |

`debug_core::flat` decides: a cube under 0.45 m is ground unless the road or a taller
cube is within 0.5 m of it (seen from above), so the kerb's edge and a person's feet stay.
Key G shows the ground again, grey. The cubes on the map (key S) are as they were. The debug HUD does the same.

![Before and after, a campus scan](../../../docs/img/dev-window-ground-hidden.png)

Drawn off screen from a real campus scan (Ravensim, 17 Nov), through `debug_core::flat`,
from behind the car. The live window [before](../../../docs/img/dev-window-rings-before.png).

## Invariants

- **Its own Cargo workspace, and no `package.xml`**: colcon and the car's builds never compile
  Bevy. The in-car screens stay raylib, on the Pi (Ben, 5 Nov).
- It runs on laptops and desktops, never the Orin, which runs no graphics (Ben, 5 Nov).
- The world keeps ROS's axes (z up), so nothing is converted between frames.
- Logic goes in crates with no engine, so the raylib screens can share it.

## Side Effects

- `--live` also publishes `/hud/dev_window/heartbeat`: frames drawn, 10 Hz. Only sim's
  `watch_screens:=` reads it.
- `ladder_window` starts `python3 tools/ladder.py` (`--json` every 2 s; `session <rung>
  --json` when a rung is chosen or a run ends; `run <rung>`, `run <rung> --only <test>` and
  `run <check>`, the simulator only; `record` on a press; `report <rung> --open` for
  **Open the report**: the tool writes the page if the run has none, and opens the browser). A run uses the simulator that is open on
  this computer (`pixi run dry-run`), or starts its own. It never writes the progress file, and
  it has no control that starts a car test. For the simulated car's jacks it starts
  `tools/ros.sh --local python3 tools/jacks.py status --sim --json` (5 s after each answer),
  and `up` or `down` on a press: the simulator only, this computer only. **Run all**
  starts `python3 tools/ladder.py all --sim` (every built rung in one simulator on
  screen: the open one, or the dry run's, which the tool opens with its picture); the
  session's progress comes back in `--json`'s `live`, so one typed in a terminal shows too.
- Opens a window. `--live` publishes `/goal_pose` and `/safety/estop` (only ever true), after
  every gate: developer mode, ROS kept on this computer, every sensor SIM. Behind the same
  gates it calls `/navigate_to_pose/_action/cancel_goal` (CANCEL THE GOAL: every goal, the navigator's or
  our navigator's); the answer goes to the console. `--watch` and pretend data have no
  publishers and call nothing.

## Verification

```sh
cd ros/view/aav_dev_window && pixi run cargo test --release -p world-view   # the pretend data's tests
pixi run dev-window --all-layers --seconds 12                # needs a screen
pixi run dev-window --live --click-goal 14,0 --seconds 60    # a click and two presses, scripted
```

`tools/test.sh` tests only `ladder-core` here (`cargo test -p ladder-core`), so Bevy
doesn't slow every test run.

With ROS (`ros` feature), after `pixi run build`, as `aav_hud`'s README does it:

```sh
pixi run bash -c 'source install/setup.bash && cd ros/view/aav_dev_window \
  && export LIBRARY_PATH=$(ls -d $PWD/../../../install/*/lib | tr "\n" ":")$CONDA_PREFIX/lib \
  && cargo clippy --release --features ros --all-targets -- -D warnings'
```

Tested 28 Nov (PLOTS, EVENTS, DIAGNOSTICS, CAR, the radar): `cargo test --release` (92
tests), `cargo clippy --all-targets -D warnings` with and without `ros`, pretend data's
pictures above, and live on the virtual car (above).

Tested 25 Nov (the pages): `cargo test --release` (58 tests), `cargo clippy --all-targets`
with and without `ros`; the four pages' pictures above; and live, on ROS domain 147 kept on
the Mac: `ros2 topic pub` of the IMU, the GPS, the health checks and the tracker, the
window `--live` without `--developer`: the IMU and GPS rows OK with their words.
