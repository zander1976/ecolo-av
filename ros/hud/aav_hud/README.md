# aav_hud

## Overview

The car's screens, in Rust with raylib. Each is one program that is also its ROS
node (rclrs):

- `hud`, the in-car screen: speed, mode, the e-stop button, GO / STOP, steering,
  throttle and brake, the GPS fix, topic health, the stop-sign alert, the camera and
  AHEAD, the trajectory line (ego's trace, the plan, the stop bar; docs/hud.md), and the
  things near the car with their names (person, car, stop sign; TODO 192);
- `map`, the big screen's map window: the campus as a bright illustrated map in 2.5D or 2D
  (key V; `theme: campus`, docs/hud.md), from an offline street map, the car, the plan, the goal, the distance left, and a place search. Key D swaps the map for the
  **debug page** (TODO 247): who is driving, what it asks, what ego sends, the gate, what
  the car did, the locks, the sensors, real or simulated. F2 (or the HARDWARE PAGE
  button) flips to the **HARDWARE page**: `hw_panel` itself, with its own node `hw_panel`
  in the map's process (25 Nov; `--no-hardware`, `hardware:=false`: without it). On the
  real car (or nothing announced) that page is **watch-only** (Ben, 26 Nov): numbers,
  graphs and the E-STOP; no drive, calibration or ladder buttons;
- `debug_hud`, the debug screen, which opens as the **seeing screen**: the lidar's cubes
  in 3D (kept and fading), where each localizer puts the car (NDT too), AMCL's particles,
  NDT's map, the plan, the costmap's cubes (the voxels trial's, red wireframes, key V);
  on the right, NDT's map from above with every car, NDT's match (its cells, the scan,
  the score), the costmap's cubes' status and the localization health checks. Key L swaps
  the right side for every sensor from its own topic. It only listens;
- `hw_panel`, the **hardware screen**: every sensor's number from its own node, and very
  simple buttons for the actuators (Speed +/-, steering, CENTRE, STOP, GO held, E-STOP),
  through twist_mux's `buttons` slot (45). Speed only on SIM and BENCH. Its second page
  (Tab), **STEERING CAL**, finds the steering actuator's ends and centre (limp or jog,
  mark, equal limits, save) and checks them lock to lock, stopping on resistance. Its
  third, **GRAPHS**, shows whether the Pi passes ego's commands on to the ESP32: a chain
  of hops (ego, mux, Pi wrote, ESP32 got), each OK, DIFFERENT, STALE, NO DATA or NOT
  TESTED; 60 s graphs of steering, brake and throttle (what the Pi wrote, what the ESP32
  got), FREEZE, and the counts that prove the wire. `--esp32 ws://...` reads the ESP32's
  own status lines, read only. Its fourth, **MEASURE** (TODO 71), counts speed and
  distance since RESET; type a tape run's metres and it checks `wheel_diameter`
  (know-the-car test 3: within 1 %, or the diameter to copy). SAVE writes a file. Its
  fifth, **LADDER** (25 Nov, the test bench), is the test ladder beside the hardware: the
  ten rungs (simulator and car), a rung's question, RUN in the simulator and STOP, the last
  run's verdict, its graphs with their numbers and the faults, the simulated car's jacks.
  Its logic is `ladder-core` (in `../../view/aav_dev_window/crates/`, a path dependency: no Bevy,
  no ROS), the same as `ladder_window`'s; `tools/ladder.py` stays the only writer, and
  the car's command is only shown. `--demo`: pretend data; no `tools/ladder.py` above the
  folder or the program: the tab says so.

It was called `aav_hud_raylib` until 25 Oct, when the 2025-26 Flutter app and its Flask
back end (then `aav_hud`) went to `archive/2026-27-flutter-hud/` and this package took
the name.

A Cargo workspace that colcon builds through `CMakeLists.txt`. More in docs/hud.md and
docs/car-screens.md.

**Colours (1 Nov; Initial D 2 Nov):** all four screens share one theme
(`hud_core::theme`), each chosen by `theme:` in its own yaml: `initial_d` (black, white
and Carleton's red, sharp: **the default on every screen but the map**, Ben, 2 Nov), `campus` (bright, white
panels, the 2.5D campus map: **the map window's default**, 9 Dec), `campus_dark` (the same at night, only when asked for), `mocha` (dark),
`latte` (light, daytime). `calm` still loads, as a copy of Mocha: no Calm theme is
coming (Ben, 3 Nov). Mocha and Latte are [Catppuccin](https://catppuccin.com)'s palettes, MIT
licence. In the glass themes panels are frosted glass (`hud_app::paint`); the map blurs
what's behind its boxes (`map-app/src/frost.rs`, `blur`); the debug screen's legends
are glass too. Initial D draws the same boxes black with thin white edges and sharp
corners (`Style::corner`). The localizers keep their colours in every theme (local
blue, global green, AMCL orange, NDT purple). docs/hud.md, "Themes".

## Interface

### Crates

| Crate | Holds |
|---|---|
| [`hud-core`](./crates/hud-core/README.md) | the HUD's logic: no ROS, no raylib |
| [`map-core`](./crates/map-core/README.md) | the map window's logic: no ROS, no raylib |
| `crates/hud-app` | binary `hud`: the window (`ui.rs`) and the node (`ros.rs`, feature `ros`); its library: the window's monitor (`window`), drawing with a theme (`paint`: glass, the background) and the campus map's ground (`ground`: the street map's loader `streets.rs`, the illustrated map's shader `card.rs`, the car's arrow), shared with `map`; the little robot's drawing (`robot`), shared by every screen. The campus face: `face.rs`, its pretend news `face_demo.rs` |
| `crates/map-app` | binary `map`: the same shape, plus place search and the blur behind the glass (`frost.rs`); the map itself is hud-app's `ground` |
| [`debug-core`](./crates/debug-core/README.md) | the debug HUD's logic: cubes (kept, fading), frames, poses at a stamp, NDT's status and map, the keys, the camera; no ROS, no raylib |
| `crates/debug-app` | binary `debug_hud`: the window (`ui.rs`, instanced cubes, the seeing screen's top-downs), the node (`ros.rs`), `--demo` |
| [`panel-core`](./crates/panel-core/README.md) | the hardware panel's logic: the buttons, where they may drive (`gate`), every sensor's number, `safety.py`'s rules ported, the steering calibration page (`calibration`, `steering_limits`, `sweep`), the graphs page (`graphs`, `esp32`, `ws`); no ROS, no raylib |
| `crates/panel-feed` | the panel's news, with no window (27 Nov): the `DataSource` trait (`source`), the ROS node (`ros`: `hw_panel`'s, which sends the buttons, or a **listener** with no publisher, which also reads the graph and its nodes once a second, and times the topics it is asked to watch; or a **watcher**, `RosSource::watch_only`: the listener in a context it is given, rosout and parameter services off, best-effort, for `aav_web --domains`) and the ESP32's WebSocket (`esp32`, its own thread, read only). Shared by `hw_panel`, `map` and `aav_web` |
| `crates/panel-app` | the library `panel_app` (`HardwarePage`: the whole panel for any window, used by `hw_panel` and by `map`'s HARDWARE page; `open_source`; `ros_args`: the node's arguments inside `map`; `ladder`: the LADDER tab's session, drawn by `ui/ladder.rs`) and the binary `hw_panel`: the window (`ui.rs`, the calibration page in `ui/calibration.rs`, the graphs in `ui/graphs.rs`), `--demo`, `--self-test`, `--cal-self-test` (`cal_script.rs`); its node and ESP32 reader are panel-feed's |
| `crates/web-app` | binary `aav_web`, the Orin's web page (27 Nov, [design](../../../docs/designs/2026-11-27_web-screens.md)): `contract` (the ROS tab: the graph against `docs/interfaces.yaml`, check_graph.py's rule), `nodes` (the NODES tab: the expected nodes from the contract, judged), `why` (its rule table: each trouble's likely cause, next check and guide section), `snapshot` (the page's JSON from panel-core's state), the axum server, `web/index.html` (plain HTML and JS). No raylib: built before CMake's X11 check, so a headless Orin has it; `views` (the Views tab's frames on `/ws/car/<id>`, a hub a car: attach counting, the rates, the lidar's grid, the cameras' previews; no ROS) and `views_ros` (its node `web_views`; the attached subscriptions by `When`), with `--views`; `cars` (the car picker: car ids, who is listed and in which order, `/api/cars`; no ROS) and `cars_ros` (`--domains`: a watch-only context per other domain, its node `web_cars`, and while a browser has that car picked its views and the tabs' listener `web_watch`); `maps` (`--maps DIR`: each map's `rev`, `/api/maps`, the caching rule; no ROS); `streets` (`--maps DIR`: the street map and the lots for the MAP view, `/api/streets`; no ROS); `monitor` (the Car tab's Monitor: the lines, the actuators' verdicts, the sections; no ROS) and `monitor_ros` (its subscriptions, only while open) |
| [`views-wire`](./crates/views-wire/README.md) | the frames on `/ws/car/<id>` (pose, plan, things, parts, updates as text; voxels, lidar, camera as binary) and the browser's `attach`, `detach`, `cameras`, shared with the views in a browser (`../../view/aav_web_views`, wasm32); no ROS |
| `crates/results-core` | the one store of every test run's results (`tools/results.py`, `~/aav-tests/results/*.jsonl`), read for the Tests tab ([design](../../../docs/designs/2026-12-21_results-website.md)): the last runs, a number's history and its flags (a worse number is a question, never a failure), CPU stacked by program, the package ▸ file ▸ function tree, what changed between two runs, re-read only when a file changed; no ROS, only reads |
| [`rl-state`](./crates/rl-state/README.md) | safe calls for the rlgl settings raylib-rs leaves `unsafe` (viewport, projection, matrices, depth, culling, framebuffer copy, the default shader's id): the screens' one place for them; each takes the drawing handle |

### Node `hud` (topic names from `config/hud.yaml`)

| Direction | Parameter: default topic | Type |
|---|---|---|
| sub | `vehicle_status_topic`: `/vehicle/status` | aav_interfaces/VehicleStatus |
| sub | `gps_topic`: `/sensors/gps/fix`; `gps_filtered_topic`: `/localization/gps/fix` | sensor_msgs/NavSatFix |
| sub | `stop_sign_topic`: `/perception/stop_sign` | std_msgs/Bool |
| sub | `battery_topic`: `/vehicle/battery` | sensor_msgs/BatteryState |
| sub | `camera_topic`: `/sensors/camera/front_left/image_raw` | sensor_msgs/Image |
| sub | `source_topic`: `/system/source` (latched) | aav_interfaces/DataSource |
| sub | `virtual_things_topic`: `/system/virtual_things` (latched): a purple VIRTUAL bar along the top on both faces while virtual things are on (amber: link lost) | diagnostic_msgs/DiagnosticStatus |
| sub | `watchdog_topic`: `/safety/sensor_watchdog/state` | std_msgs/String |
| sub | `output_mux_topic`: `/safety/output_mux/state` | std_msgs/String |
| sub | `self_test_topic`: `/safety/self_test/status` (the boot self-test: a small green READY, or a NOT READY banner; reliable, depth 1) | diagnostic_msgs/DiagnosticStatus |
| sub | `camera_status_topic`: `/perception/camera/status` (latched, depth 10, one per machine: NO CAMERA in red, with why, when a camera part couldn't start; none heard: nothing) | diagnostic_msgs/DiagnosticStatus |
| sub | `trace_topic`: `/ego/trace`; `plan_ahead_topic`: `/ego/plan_ahead` (base_link) | nav_msgs/Path |
| sub | `stop_point_topic`: `/ego/stop_point` (base_link) | geometry_msgs/PoseStamped |
| sub | `ahead_topic`: `/ego/ahead` (the gap, the room, the body) | diagnostic_msgs/DiagnosticStatus |
| sub | `things_topic`: `/world/things` (odom; AHEAD draws each box in its kind's colour with its name, and lists named things past the drawing: STOP SIGN 12 m) | aav_interfaces/Things |
| sub | `virtual_thing_list_topic`: `/world/virtual/things` (odom; the crowd's virtual walkers, drawn with the real things while fresh, a walker's capsule too) | aav_interfaces/Things |
| sub | `odom_topic`: `/localization/odom/local` (the car's pose, to place the things) | nav_msgs/Odometry |
| sub, only with `face: campus` | `mux_state_topic`: `/control/command_mux/state` (who drives, the locks); `behaviour_topic`: `/drivers/nav/behaviour/state` (slowing, and why) | diagnostic_msgs/DiagnosticStatus |
| sub, only with `face: campus` | `map_pose_topic`: `/localization/odom/global`; `plan_topic`: `/plan`; `goal_topic`: `/goal_pose` | nav_msgs/Odometry, Path; geometry_msgs/PoseStamped |
| pub | `estop_topic`: `/safety/estop` (only `true`) | std_msgs/Bool |
| pub | `heartbeat_topic`: `/hud/heartbeat` (10 Hz while it draws) | std_msgs/UInt64 |

Parameters `stale_after` (1.0 s): a quieter topic shows STALE; `theme` (`initial_d`, `mocha`, `latte`, `calm`; the campus face: `campus`, `campus_dark`); `face` (`campus`, the default; `classic`, the gauge: docs/hud.md, "The campus face"); `easter_egg` (true: the little robot drives across at start-up and peeks when all is quiet) and `easter_egg_after` (60 s).

### Node `map` (topic names from `config/map.yaml`)

| Direction | Parameter: default topic | Type |
|---|---|---|
| sub | `map_topic`: `/map` (latched) | nav_msgs/OccupancyGrid |
| sub | `odom_topic`: `/localization/odom/global` | nav_msgs/Odometry |
| sub | `plan_topic`: `/plan`; `street_route_topic`: `/drivers/nav/route/path` | nav_msgs/Path |
| sub, pub | `goal_topic`: `/goal_pose` (published after DRIVE HERE, then CONFIRM; or GO on a tap's card) | geometry_msgs/PoseStamped |
| sub | `source_topic`: `/system/source` | aav_interfaces/DataSource |
| sub | `watchdog_topic`: `/safety/sensor_watchdog/state` | std_msgs/String |
| sub | `mux_state_topic`: `/control/command_mux/state` (the debug page: who is driving) | diagnostic_msgs/DiagnosticStatus |
| sub | `command_topic`: `/control/cmd_vel` (the debug page: what it asks) | geometry_msgs/TwistStamped |
| sub | `actuator_topic`: `/ego/actuator_cmd` (the debug page: what ego sends) | ackermann_msgs/AckermannDriveStamped |
| sub | `output_mux_topic`: `/safety/output_mux/state` (the debug page: the gate) | std_msgs/String |
| sub | `vehicle_status_topic`: `/vehicle/status` (the debug page: what the car did) | aav_interfaces/VehicleStatus |
| sub | `algorithms_topic`: `/system/algorithms` (latched; the debug page: the navigator's path follower) | diagnostic_msgs/DiagnosticStatus |

Other parameters: `stale_after` (1.0 s), `plan_stale_after` (3.0 s; `plan_kept_for`, 25 s, within
`final_approach`, 8 m, of the plan's end: the navigator keeps its path there), `arrive_within`
(1.0 m), `street_map` (`maps/streets/ottawa.pmtiles`), `places` (`maps/places/ottawa.db`),
`campus_lanes` (`maps/campus/lanes.yaml`, with `place.yaml` beside it), `campus_osm`
(`maps/osm/carleton.osm`), `theme` (`campus`), `blur` (true: the map blurred behind the glass), `car_marker`
(`robot`, the default since 26 Dec: the car as the little robot, on its true outline; `outline`: the plain car).

### Node `debug_hud` (topic names from `config/debug_hud.yaml`)

| Direction | Parameter: default topic | Type |
|---|---|---|
| sub | `lidar_topic`: `/sensors/lidar/points` (reliable, keep last 1) | sensor_msgs/PointCloud2 |
| sub | `voxels_cubes_topic`: `/perception/voxels/cubes` (reliable, keep last 1, base_link; red wireframes, key V) | sensor_msgs/PointCloud2 |
| sub | `voxels_status_topic`: `/perception/voxels/status` (the costmap's cubes section: road fit, count, ms) | diagnostic_msgs/DiagnosticStatus |
| sub | `health_topic`: `/localization/health` (OK, or WARN and each check) | std_msgs/String |
| sub | `local_odom_topic`: `/localization/odom/local`; `global_odom_topic`: `/localization/odom/global`; `truth_topic`: `/vehicle/sim/truth`; `wheel_odom_topic`: `/vehicle/odom` | nav_msgs/Odometry |
| sub | `amcl_topic`: `/localization/amcl/pose`; `ndt_pose_topic`: `/localization/ndt/pose` (purple) | geometry_msgs/PoseWithCovarianceStamped |
| sub | `amcl_particles_topic`: `/localization/amcl/particles` (best effort; small orange arrows) | nav2_msgs/ParticleCloud |
| sub | `ndt_status_topic`: `/localization/ndt/status` (the panel's NDT section) | diagnostic_msgs/DiagnosticStatus |
| sub | `plan_topic`: `/plan` | nav_msgs/Path |
| sub | `tf_topic`: `/tf`; `tf_static_topic`: `/tf_static` (latched) | tf2_msgs/TFMessage |
| sub | `imu_topic`: `/sensors/imu/data`; `gps_topic`: `/sensors/gps/fix` | sensor_msgs/Imu, NavSatFix |
| sub | `wheels_topic`: `/vehicle/wheels`; `vehicle_status_topic`: `/vehicle/status` | aav_interfaces/WheelSpeeds, VehicleStatus |
| sub | `track_status_topic`: `/drivers/nav/track/status` | diagnostic_msgs/DiagnosticStatus |
| sub | `source_topic`: `/system/source` (latched) | aav_interfaces/DataSource |

Other parameters: `odom_frame`, `base_frame`, `map_frame`; `stale_after` (1.0 s),
`cube_size` (0.2 m), `max_cubes` (20,000), `pose_window` (1.0 s), `ground_height` (0.25 m),
`keep_cubes_for` (2.0 s: key K's cubes fade over it), `ndt_map` (`maps/ndt/test_lot.pcd`,
relative to where it starts; key M), `ndt_map_cell` (1.0 m), `voxels_cube_size` (0.25 m),
`health_stale_after` (3.0 s: the health checks come once a second), `theme` (`initial_d`),
`easter_egg` (true: the little robot's eyes peek when all is quiet) and `easter_egg_after` (60 s).

### Node `hw_panel` (topic names from `config/hw_panel.yaml`)

| Direction | Parameter: default topic | Type |
|---|---|---|
| pub | `buttons_topic`: `/drivers/buttons/cmd_vel` (only while GO is held, then 0.5 s of zeros; 10 Hz, only while the window draws) | geometry_msgs/TwistStamped |
| pub, sub | `estop_topic`: `/safety/estop` (sends only `true`, 5 times; a true heard zeroes the buttons) | std_msgs/Bool |
| sub | `control_topic`: `/control/cmd_vel` (someone else's command for 0.3 s: a takeover) | geometry_msgs/TwistStamped |
| sub | `geofence_lock_topic`: `/safety/geofence/lock`; `no_timeout_lock_topic`: `/safety/legacy_uart_bridge/lock` (latched) | std_msgs/Bool |
| sub | `source_topic`: `/system/source` (latched) | aav_interfaces/DataSource |
| sub | `camera_status_topic`: `/perception/camera/status` (latched; the web page's Nodes tab: a red NO CAMERA row) | diagnostic_msgs/DiagnosticStatus |
| sub | `vehicle_status_topic`: `/vehicle/status`; `steering_topic`, `throttle_topic`, `brake_topic`: `/vehicle/steering`, `/vehicle/throttle`, `/vehicle/brake`; `wheels_topic`: `/vehicle/wheels` | aav_interfaces/VehicleStatus, ActuatorState, WheelSpeeds |
| sub | `imu_topic`: `/sensors/imu/data`; `gps_topic`: `/sensors/gps/fix`; `battery_topic`: `/vehicle/battery` | sensor_msgs/Imu, NavSatFix, BatteryState |
| sub | `lidar_topic`, `radar_topic`: `/sensors/lidar/points`, `/sensors/radar/points`; `camera_topic`: `/sensors/camera/front_left/image_raw` (counted only: Hz; best effort, keep last 1) | sensor_msgs/PointCloud2, Image |
| sub | `steering_raw_topic`: `/vehicle/steering_actuator/raw` (the calibration page: counts, the firmware's state) | aav_interfaces/ActuatorRaw |
| sub | `calibration_line_topic`: `/vehicle/steering_actuator/calibration` (the bridge's line) | std_msgs/String |
| pub | `steering_calibration_topic`: `/drivers/buttons/steering_calibration` (the calibration page's limp or jog, 10 Hz while it asks and the window draws; END: MODE_OFF 0.5 s) | aav_interfaces/SteeringCalibration |
| sub | `ego_command_topic`: `/ego/actuator_cmd`; `car_command_topic`: `/control/car/actuator_cmd`, or in a simulator `sim_command_topic`: `/control/sim/actuator_cmd` (the output mux sends one or the other; the GRAPHS page's first hops, paired by stamp) | ackermann_msgs/AckermannDriveStamped |
| sub | `link_frame_topic`: `/control/car/link_frame` (what the Pi wrote); `uplink_health_topic`: `/vehicle/esp32/uplink_health` | aav_interfaces/LinkFrame, UplinkHealth |
| reads | `esp32_url` (empty: off), or `--esp32 ws://HOST:PORT/`: the ESP32's JSON status lines (`firmware/status/`) over its WebSocket; sends only the opening, a pong or a close | WebSocket text |

Other parameters: `frame_steering_sign` (-1.0: the UART bridge's `steering_sign`, undone before the GRAPHS page compares; a test keeps it equal to `legacy.yaml`), `stale_after` (1.0 s), `speed_step` (0.1 m/s), `steer_step` (0.05 rad),
`creep` (0.1 m/s, CENTRE), `sim_cap` (1.0 m/s), `stands_cap` (0.3 m/s), `theme` (`initial_d`);
the calibration page's `jog_step` (25 counts), `jog_min`, `jog_max` (400, 3500),
`sweep_rate` (100 counts/s), `sweep_max_error` (150 counts), `sweep_stall` (0.6 s);
`easter_egg` (true: the little robot peeks when all is quiet, and drives across at
start-up and after a check passes) and `easter_egg_after` (60 s).
SAVE writes `~/.local/share/aav/steering-calibration/steering-<time>.txt` (a person copies
it; never vehicle.yaml); the MEASURE page's SAVE, `~/.local/share/aav/measurements/measure-<time>.txt`.

### Node `web` (`aav_web`, the Orin's web page; read only, unless `--drive`)

| Direction | What | |
|---|---|---|
| sub | `hw_panel`'s subscriptions above, the same topic names | |
| reads | the graph once a second: each topic, its types, its publishers (by name), and the nodes | |
| sub | for the NODES tab, only timed (no message kept): the profile's needed `nav_msgs/Odometry` topics (`/localization/odom/local`, `/global`, `/localization/gps/odom`...; best effort) and `/map` (latched: reliable, transient local, depth 1) | Odometry, OccupancyGrid |
| reads | `--esp32 ws://HOST:PORT/ws` (launch `esp32:=`): the ESP32's status lines, straight from the board (the virtual car's: `ws://127.0.0.1:8766/ws`) | WebSocket text |
| pub | without `--drive`: **nothing**, only rclrs's own `/rosout` and `/parameter_events` (a test checks) | |
| pub | with `--drive` (`drive:=true`): `buttons_topic` `/drivers/buttons/cmd_vel` (twist_mux 45; only while GO is held in the browser, then 0.5 s of zeros; 10 a second) and `estop_topic` `/safety/estop` (only `true`, five times) | TwistStamped, Bool |
| sub | a second node, `web_parts` (its own thread): `/system/parts` and `/system/car` (latched), for the PARTS tab | Parts, CarInfo |
| calls | with `--parts` (`parts:=true`): `/system/swap_part`, who `web`, only for a swap the tab allows | SwapPart |
| serves | HTTP on `--bind`:`--port` (`127.0.0.1:8780`; `bind:=0.0.0.0` for the car's network): `/` the page, `/api/snapshot` its JSON, 5 a second; `POST /api/drive?do=` the Drive tab (403 without `--drive`, or from another site's page); `POST /api/parts?slot=&part=` the Parts tab (403 without `--parts`, or from another site's page) | |
| sub | the Monitor (the Car tab; **only while a browser has it open**, dropped 10 s after the last ask), a node of its own, `web_monitor`: `/vehicle/steering`, `/vehicle/throttle`, `/vehicle/brake`, `/ego/actuator_cmd`, `/localization/odom/local`, `/sensors/imu/data`, `/vehicle/wheels`, `/sensors/gps/fix`, `/vehicle/battery`, `/localization/level_body/status`, `/sensors/lidar/points`, `/sensors/radar/points` (keep last 1), `/sensors/camera/<c>/camera_info`; with its pictures on, a virtual car's `/sensors/camera/<c>/image_raw` (reliable, keep last 1), the real car's `/perception/camera/<c>/preview/compressed`; best-effort; publishes nothing (a test reads the file) | ActuatorState, AckermannDriveStamped, Odometry, Imu, WheelSpeeds, NavSatFix, BatteryState, DiagnosticStatus, PointCloud2, CameraInfo, Image, CompressedImage |
| serves | `GET /api/monitor` (`?car=&window=&since=&pictures=`) and `GET /api/monitor/picture?car=&name=` (the Monitor's JSON and a camera's JPEG; another car's on its node `web_cars`) | |
| sub | with `--views DIR` (`views:=`), a third node, `web_views` (its own thread): `/localization/odom/global`, `/localization/odom/local`, `/plan`, `/world/things`; **while a browser is attached** (the screens in the browser, step 4; and 5 s after the last lets go) `/perception/voxels/cubes` (reliable, depth 1), `/perception/voxel_map/lod` (reliable, depth 1: the `voxel_map` frame, at most 5,000 cubes, each with its size and level; CUBES draws them, the ATTACH panel's SHOW VOXEL MAP hides them), `/perception/voxel_map/new` (reliable, depth 1, with a baked background: the voxel map's cubes holding one go out `new`, drawn orange), `/sensors/lidar/points` (best-effort, keep last 1), the cameras asked for (a virtual car's `/sensors/camera/<c>/image_raw`, made 320 px JPEGs here; the real car's `/perception/camera/<c>/preview/compressed`, passed through) and the info pages' topics (feed-ros, the developer window's names, best-effort but a virtual car's latched ones); on a virtual car `/vehicle/sim/entities` and `/vehicle/sim/entity_poses` (reliable, transient local: the other virtual cars, the `others` frame); publishes nothing | Odometry, Path, Things, PointCloud2 |
| serves | with `--views DIR`: `/views/` (`DIR`, the built views: the loader and `manifest.json` `no-cache`, each build's hashed folder `immutable`; the `.br` or `.gz` made on the laptop, never compressed here), `/views/assets/` (`--views-assets DIR`, the campus model; a day's cache; a file's `.gz` sent as it is when `tools/views_assets.py` made one, else gzipped as it goes), `/views/assets/sizes.json` (each campus file's size on the wire, for the views' loading screen; read each time); with `--maps DIR` (`maps:=`; the car: `~/aav/maps` when there), `GET /api/maps` (each map's name, `rev` and layers, `no-cache`) and `/maps/<map>/...` (the RavenTiles chunks, streamed by the views round their camera: the `.br` or `.gz` beside a file sent as it is; `immutable` with `?rev=`, else `no-cache`; `rev` = the newest change time and the total size of the map's files, looked at every 10 s), and a `maps` frame on `/ws/car/<id>`; for the MAP view (10 Dec) `GET /api/streets` (the addresses of `DIR/streets/ottawa.pmtiles`, read in parts through `/maps/`, and of the lots; `null` without a street map) and `GET /api/streets/lots.osm` (`DIR/osm/carleton.osm`, only its lots, fields and storeys) | |
| serves | with `--tls-cert FILE --tls-key FILE` (`tls_cert:=`, `tls_key:=`): all of it over HTTPS too, on `--tls-port` (8781; HTTP/2), beside the plain HTTP; browsers give the Views tab WebGPU only there or on localhost. The team certificate: `pixi run tls` (`~/.config/aav/tls/`, never in git) | |
| serves | `GET /api/results/tests`, `runs`, `series`, `stacked`, `tree`, `changed` (`web-app/src/results.rs`, 21 Dec; [design](../../../docs/designs/2026-12-21_results-website.md)): the one store of every test run (`AAV_RESULTS_DIR`, or `~/aav-tests/results`) through `results-core`, read again only when a file changed; the commits between two runs from `git log` in the `--ladder` repository. The Tests tab's Scores, Perception, Safety, Car fits and Performance (`web/results.js`) ask only when opened or REFRESH is pressed | |
| serves | `GET /api/about` (`web-app/src/about.rs`; 20 Dec): this computer's name and system, whether the Views tab has its windows (`--views`), and the showcase's caption (the file `AAV_SHOWCASE` names, set by `tools/showcase.py`; null elsewhere). The top bar says where the page runs ("Ravensim on this Mac", "the Orin"); the Views tab without `--views` says so, with the command, instead of black windows; aav_web gone is the red NO NEWS alarm, but a calm "between scenes" note while the showcase restarts its simulator | |
| checks | every request's `Host`: `localhost`, this computer's name or `<name>.local`, an IP address, or a `--host NAME` (`host:=`; the car: `aav-orin`); else 421 (no DNS rebinding). An `Origin`, when sent, is `http://` or `https://` and that host | |
| serves | the car picker (the screens in the browser, step 2): `GET /api/cars` (every car listed: id, own, name, domain, kind, colour, car_file, fake_parts, heard_s, relayed_from, default; the real car first, then this page's own car), `GET /api/snapshot?car=<id>` (that car's tabs; without `car=` this page's own), with `--views` `GET /ws/car/<id>` (that car's frames, views-wire's: a `car` frame first and on change, the map, its `parts`, the latest of each; refused from another site's page. It takes `attach`, `detach`, `cameras` and `console` (only the console's lines: the info pages' topics stay subscribed, never the lidar's), at most 10 a second: attached, the voxels, the lidar (one point per 0.2 m, 20,000 nearest, 5 Hz), the cameras asked for (5 Hz each) and the info pages' `update` rows (10 Hz a kind, logs at 2 Hz); what it takes changes only what is subscribed. `/ws/views` went in step 4). `POST /api/drive` and `/api/parts` naming another car: 403 | |
| sub | with `--domains 42,61-80` (`domains:=`; the car: `42`, its own), on each **other** domain, a watch-only context (world-core's `Plan::watch_only`, opened before anything else starts ROS): node `web_cars` (`/system/car`, `/system/parts`, `/localization/odom/global`; with `--views` and while the car is picked, the views' topics; while a browser is attached, the same attached topics as `web_views`); while the car is picked, node `web_watch` (the listener's subscriptions above). Every one best-effort on 42 (the latched ones reliable on 61-80). **No publisher, no client, no rosout, no parameter services** there, with or without `--drive` (a ROS test, `test/test_web_guard.py`) | |

**The Monitor** (20 Dec; TODO 0.8 5j; the **Car** tab; `web-app/src/monitor.rs`, no ROS, and
`monitor_ros.rs`; [run note](../../../docs/car-day.md#the-monitor-on-stands)): one live page of
everything the car senses and does, for the car picked at the top.

| Section | Shows |
|---|---|
| chips | each sensor's health (the table's rules: OK green, STALE amber, NEVER red, IDLE and NONE grey), a lagging or stuck actuator, the level body on or off; a click jumps to the graphs |
| Actuators | steering, throttle, brake (`/vehicle/*`'s command and measured), speed (ego's asked, the local EKF's): **OK**, **LAGGING** (off by more than 0.05 rad, 0.1, 0.3 m/s for 0.6 s; the speed 5 s), **STUCK** (and not moving), **NO FEEDBACK**, **ACTUAL ONLY** |
| Motion | the IMU's accel and gyro, the four wheels, the EKF's turn rate, pitch and roll from the level body (the springs' line dotted), or "the level body is off" |
| Sensors | GPS (fix, accuracy, position; satellites "not sent": NavSatFix has none), lidar (Hz, points), radar (Hz, targets), cameras (Hz from `camera_info`, a 320 px picture once a second; "off" when started without cameras), battery (V, A, %; "none in the simulator") |

`GET /api/monitor?car=&window=10|30|120&since=<id>:<s>&pictures=0|1`: the first ask gets the
window thinned to 300 points a line (each bucket's lowest and highest), then only what is new;
`GET /api/monitor/picture?car=&name=`: a camera's JPEG. Its subscriptions (node `web_monitor`,
or `web_cars` on another car's domain, best-effort but a virtual car's raw pictures) are made
on the first ask and dropped 10 s after the last; the pictures only while asked (COMPACT drops
them). 10 s, 30 s, 2 min; PAUSE freezes the drawing, not the listening. It never sends anything.
Seen 20 Dec in Ravensim on this Mac (cameras on, a drive, `fault.steer stuck`: STUCK in 3 s):
the page 1.3 % of a core in headless Chromium, `/api/monitor` 6 kB/s, the pictures 17-23 kB/s,
`aav_web` 11-12 % of a core without the Monitor, 12-14 % with it.

**The Places tab's Lab page** (14 Dec; `web-app/src/lab.rs`, its node `lab_ros.rs`;
[run note](../../../docs/car-day.md#lab-the-lab-page-on-stands)): with `--lab DIR`
(`web.launch.py lab:= stands:=`, `car.launch.py lab:=`), the car on stands, one card a
step. The steering calibration is panel-core's `CalPage` (the panel's STEERING CAL page's
twin: the web node then also publishes `/drivers/buttons/steering_calibration`); the
pedals are held buttons on the buttons slot (ACCELERATE 0.3 m/s for at most 2 s, BRAKE and
HOLD BRAKE 0; SIM, BENCH, STANDS, or REAL with `--stands`; stopped on an e-stop, a takeover
or the throttle over 15 %), each press traced (`/vehicle/throttle`, `/vehicle/brake`); the
room is recorded in 30 s passes of `/perception/voxels/cubes` and baked (`scene-core`) to
`DIR/scene.yaml`, and as 0.25 m voxels to `DIR/voxels/` (`voxel-place` `bake_room`), which
the things node reads (`background_scene`: the voxels when there); the Monitor draws each
thing as the MPC's pill over the baked room. A fourth node, `web_lab`, only listens:
`/perception/voxels/cubes`, `/perception/voxel_map/lod`, `/world/things`,
`/localization/odom/local`, `/world/road_ahead`. The Monitors (the Lab's, the Hall's and the
Campus's live view) also draw **the voxel map** from above: each column's top voxel as a
square of its own size (0.25, 0.5, 1, 2 m), coloured by level or by height. Switches under
each Monitor: SHOW VOXEL MAP (on), COLOUR (level, height), RANGE (auto: 64 m with the voxel
map, else 16 m; 16 m puts the car at the bottom, wider in the middle). At most 4,000
squares, nearest first. `POST /api/lab?do=` (403 without `--lab`, or from another site's
page), `GET /api/lab/scene`. Every press and result goes to `DIR/session.log`.

**The Places tab's car's maps** (29 Dec; `web-app/src/maps_pick.rs`, heard by the node
`web_place`): with `--places REPO --place JSON` (`car.launch.py` writes it): whose maps this
start gave the nodes, against what each says it loaded (`/system/maps_loaded`). USE THIS
PLACE'S MAPS writes the pick and runs `systemctl --user restart aav-car`; on a virtual car it
asks the Garage for that world. Refused while moving, driven, armed, with a goal or a job.

**The Places tab's Hall, Lot and Campus** (14 Dec; `web-app/src/places.rs`;
[run notes](../../../docs/car-day.md#hall-the-hall-page-on-the-ground)): with `--places REPO`
(`web.launch.py places:= hall:= hall_scene:=`, `car.launch.py places:=true hall:=`,
`sim.launch.py places:=true`). **Hall**: LEARN records a pass (`tools/record.sh --mapping`),
BAKE runs `tools/map_area.py` (slam environment) and bakes the 2D map's walls with scene-core
into `REPO/maps/scenes/<hall_scene>/scene.yaml` (the Lab's file), NDT's map into its
`voxels/` (`voxel-place` `bake_ndt`); NDT's speed over 1 s on
the baked hall, AMCL's beside it, the EKF's; AMCL FROM NDT publishes
`/localization/amcl/initial_pose` (node `web_lab`, which now also hears
`/localization/ndt/status` and `/localization/amcl/pose`); held STRAIGHT (0.3 m/s) and SPEED
UP, HOLD, SLOW DOWN (to 0.5 m/s) on the buttons slot: SIM, BENCH, or REAL with `--hall`;
only with NDT tracking well and AMCL within 0.5 m; stopped mid-run on a poor fit, a
disagreement, a runaway (0.25 m/s over), 8 m, an e-stop or another driver; PASS within
0.1 m/s in the hold. **Lot**: `GET /api/places/courses` (`tools/courses.py --page`: the 12
lots, the courses, their cones, gates and `people:`); Virtual RUN starts
`tools/course_run.py` (refused on the real car's page), Real RECORD starts
`tools/record.sh lot-<course>`. **Campus**: RECORD THE DRIVE (`tools/record.sh --mapping
--name campus`); each area ✗ (no drive), ◐ n (n drives), ⏳ (baked, waiting for Approve in the map editor) or ✓ (joined), and BAKE per area (`do=campus_bake&area=`: `tools/campus_areas.py --bake`, the map joiner), on a laptop's page only: on the real car's (`real_car`) it is refused and the page says "bake on a laptop"; a lot's Real test waits for ✓. One tool at a time, each in its own process group, stopped by it;
`POST /api/places?do=` (403 without `--places`, or from another site's page), `GET
/api/places/scene`. Presses and results go to the hall's `session.log`. **The layout (Ben, 14 Dec):** the Places tab maps a place (Lab, Hall, Campus: the campus's areas from `GET /api/places/campus`, `tools/campus_areas.py --page`, and a live view of the lidar's cubes, `web_lab`'s, one per 0.25 m cell within 16 m); the Tests tab runs a test there (Bench: the Lab's steering, pedals and Monitor; Hall; Lot, with the ladder), each greyed out with why until its place is mapped. In the simulator (`sim.launch.py places:=true`) the Lab is on too (`maps/scenes/lab`), AMCL starts from NDT by itself while it is silent, and each page shows only its own tool's box.

**The record strip** (18 Dec; Places as the home, step 2; `web-app/src/record.rs`): with
`--places`, at the top of the Places tab, on every step (① Map, ② Watch, ③ Test, ⑤ Process):
REC (`do=rec&place=&step=`: `tools/record.sh --lidar <place>-<step>`, or `--mapping` on ① Map;
refused under 20 GB free, stopped by itself under 5 GB or after 2 h, a red mark on every tab), MARK (`do=mark&text=`: the words on `/system/record/mark`, node
`web_lab`), STOP (`do=rec_stop`: Ctrl-C to the recorder's group); the time, the size, the disk
left. With `--preroll` (`web.launch.py preroll:=true`; on with `car.launch.py places:=true`)
two snapshot recorders (`tools/record.sh --preroll small|big`, 64 MB and 256 MB) keep the
last minute: REC asks each for its snapshot and moves the closed files into the bag's
`before/`. `recording.yaml` beside the bag: the place, the step, the marks, the files from
before. Recording only listens. Tried 18 Dec on this Mac (domain 188, a 200 Hz IMU talker):
REC 25 s after the start, MARK, STOP; the bag held the IMU and the MARK, `before/small` the
25 s before REC (1.8 MB), `recording.yaml` its tags.

**① Map, live** (18 Dec; Places as the home, step 3; `web-app/src/map_live.rs`, `scene-core`
`coverage`): the map filling in as you go. START PASS, END PASS, START AGAIN
(`do=map_start&place=`, `map_end`, `map_again`); the Hall's LEARN and the Campus's RECORD THE
DRIVE are passes too. Each cloud of cubes is counted (the bake's 0.2 m cells) and its rays
mark what was seen (0.5 m cells). The page draws, from above: seen once (light), static
(dark: in every pass), moved (orange: gone in a pass that looked through it, so left out of
the bake), the gaps (red edges: not seen yet), the static share and how many things moved.
The Lab in `base_link` (still passes), the other places in `odom`.

**② Watch** (18 Dec; Places as the home, step 4; `web-app/src/watch.rs`): each place in Ben's
layout (PH1): the **Lab** A (top down with the things' pills, the names, the IMU's noise, the
body), the **Hall** C (speed, braking, steering asked against actual, turning, pitch and roll
with the springs' line dotted; a small top down and the sensors), the **Test track** C with
the model's line, the **Campus** B (a big top down, a strip of pitch, roll, speed and noise,
the controls). `web_lab` also hears, with `--places`: `/localization/level_body/status`
(the Body panel), `/control/cmd_vel`, `/ego/actuator_cmd`, `/vehicle/steering`. Watch never
drives. Seen 18 Dec in Ravensim, `pixi run course s-course-walker --cameras --launch
places:=true level_body:=true things:=true things_names:=true` (PASSED, 5 of 5 gates):
up to 19 pills (the walker one at about 1 m/s), a stop sign named, every line and the Body
panel filled; ① Map's two passes along the S: 982 cells, 14 % static (each pass saw
different ground), 6 moved.

**⑤ Process** (18 Dec; Places as the home, step 5; `web-app/src/process.rs`): the last 12
tagged recordings (`recording.yaml`), WHAT CAN IT DO? (`do=proc_jobs&bag=`: `car-fit jobs`),
then a button per job its data allows (`do=proc_run&bag=&job=allan|springs|steer_lag`: `nice
-n 19 cargo run --release` of `car-fit`, its lines into `<bag>/fit/<job>.yaml`), STOP
(`do=proc_stop`). On the real car (REAL or STANDS) only while parked: standing under
0.05 m/s for 10 s with nobody driving (the Drive tab, the pedals, a held move, the mux
passing anything); the moment that breaks the job gets Ctrl-C through its group, and while
it runs GO's heartbeat, the Lab's pedals and the held moves are dropped.

**The Lab's checklist** (20 Dec; `web-app/src/lab_list.rs`, `lab_runs.rs`;
[run note](../../../docs/car-day.md#lab-the-lab-page-on-stands)): at the top of Places → Lab,
eleven steps in a session's order, each with its button, what it records and what good looks
like; the page ticks wheels up, the room, accelerate, the brake, the steering and the IMU from
what it saw, a person the rest (`do=tick&step=<name>&done=1|0`, `do=new_session` on
`/api/lab`); saved per session in `DIR/checklists/<session>.json`. **IMU STANDING STILL**
(`do=imu_still&minutes=N` on `/api/places`, 10 by default; `lab_run_stop`) records the small
topics (`tools/record.sh lab-imu-still`), then ⑤ Process runs `car-fit allan --against
imu_yahboom.yaml` into the bag's `fit/allan/` (the picture: `GET /api/places/fit?bag=`);
anyone driving spoils it. **STEERING STEPS** (held, `do=steer_steps` on `/api/lab`: 0.1 m/s,
the steering 0, ±0.2, ±0.3 rad, 2.5 s each, then 0; the pedals' rules) is recorded by itself
(`lab-steer`) and fitted once parked (`car-fit lag --what steer`): the verdict and the
`check ... --take` line. Needs `--places` too. Tried 20 Dec in Ravensim (`pixi run lab-sim`).

**The side bar** (19 Dec; Places as the home, step 6; Ben, 20 Dec): just the links, no
headings: **Places** (where the page opens), **Drive**, **Car**, **Tests**, **System** (was
Inside). The open one shows its sub-pages under it, indented: Places' Lab, Hall, Test track,
Campus; Tests' Bench, Hall, Lot; System's Nodes, ROS, Hops, Parts, Views (also a bar at the
top of the page; the last one picked remembered). One side item, one sub-item and one bar
button show as picked, always the one open (`tools/tests/test_web_page_tabs.py` clicks
them all in headless Chromium). Every tab keeps its address (`/#nodes`...); `/#system`, and
the old `/#inside`, open System.

**The Test track** (19 Dec; Places as the home, step 7): the fourth place (Lab, Hall, Test
track, Campus). Its panel is the Tests tab's Lot, moved to where it shows: the lot and the
course (cones, gates, the start from the course file), Real / Virtual, Virtual RUN
(`do=lot_run`, `tools/course_run.py`), Real RECORD greyed until the Campus page shows the lot
✓ (its area is the geofence). The strip records it as `test_track`; ② Watch is layout C with
the model's line. Tried 19 Dec: `aav_web --places` alone (domain 177), Virtual RUN of the
s-course from the page: PASSED, 5 of 5 gates, no cone, 109 s, 142 m.

**The Lab's direct route** (14 Dec, TODO 12): with `--esp32 ws://HOST:PORT/ws`,
`GET /api/lab/esp32` names the Rust ESP32's `/direct` socket (`ws://HOST:PORT/direct`,
the board's `wifi-control` or the virtual ESP32). When it answers, the pedal cards
(ACCELERATE as the firmware's throttle pulse, BRAKE and HOLD BRAKE as `brake_on`) and the
steering steps (held) go **straight to the ESP32** from the browser (Ben, 13 Dec), shared
with every other page, inside the firmware's rules; the card says the route and who is
connected. Every echo the ESP32 sends goes into `DIR/session.log` (`POST /api/lab/esp32`,
this page's own origin only). Otherwise, and on today's 2025-26 C++, the ROS route above.

**One hold at a time** (26 Dec, `web-app/src/holds.rs`; GO, the Lab's pedals, the Hall's
moves): each press has its own number (`hold=`) and each beat counts up (`n=`).

| | |
|---|---|
| 0.2 s without a beat, a let-go, an E-STOP | that press is over for good: beats a stalled WiFi delivers late are refused (409), never driven |
| A second phone pressing while one holds | refused; its button lets go |
| A let-go from any page | ends the hold: stopping needs no owner |

**The Drive tab** (29 Nov, D1): the hardware panel's buttons, with panel-core's own
`Buttons` and `gate` (`web-app/src/drive.rs`): SPEED + / −, ◀ ▶, CENTRE, STOP, GO held
(the browser's heartbeat every 50 ms; none for 0.2 s: let go), E-STOP. Speed only on SIM
and BENCH; an e-stop, a takeover or a source change zeroes it. Every E-STOP button on the page
(Drive, the Lab, the Places) is sent again every 0.2 s until the page sees E-STOP ON (5 s
at most; then the top bar says E-STOP NOT SENT), and `aav_web` presses it straight from the
request, not behind its feed loop (24 Dec, the audit's 9 web 3). **Off by default**:
`web.launch.py drive:=false` (the car); `sim.launch.py web_drive:=true` (the simulator's
default). The look: the AAV pages' shared stylesheet and raven
(`firmware/spine/boards/esp32-umod/web/`), a side bar, cards, SUN for sunlight.

**The Views tab's components** (6 Dec, the screens in the browser, step 5; Ben: "3 web
assembly components then a console ... they are just components so I can swap them in"):
three iframes of the one views app, `/views/?panel=world`, `debug` and `map`, each loading
only what it draws; the **console** (what is going on: its own `/ws/car/<id>` socket with
`{"t":"console"}` while it shows, so the logs, states, gate, watchdog, who drives and the
stop zone, plus goals and stops from the plan and the pose, plus the snapshot's changes:
the e-stop, the source, a sensor going quiet, nodes in trouble); and the **inputs graph**
(steering, throttle, brake over 60 s: ego and the mux, the snapshot's own lines). A
**Layout** picker (`?layout=components`, `world`, `debug`, `map`, `console`, `graph`, or `all`:
the one canvas of before) swaps them; ⤢ puts one full screen, ↗ opens a window alone in a
tab. A window not shown is unloaded. The car picker's car goes to every frame. The **Car**
tab keeps the same inputs graph beside its table, folded under the Monitor.

**The Views tab** (3 Dec, the digital twin's step 8; `/#views`): an iframe of `/views/`,
the views in a browser ([aav_web_views](../../view/aav_web_views/README.md)): the 3D world, the lidar's
cubes and the map, in one Bevy app built twice on a laptop with `pixi run web-views`:
WebGPU (Bevy's Atmosphere) where the browser offers it, else WebGL2 (5 Dec). Loaded only when the tab opens. Off without `--views` (`web.launch.py views:=DIR
views_assets:=maps/campus`). On the virtual car, 3 Dec: aav_web about 12 % of one core with
or without a browser on the views (its other tabs' feed costs that; the views add under 1 %).

**The Parts tab** (3 Dec, the digital twin's step 3; `/#parts`, `web-app/src/parts.rs`):
each slot of this car (gps, follower...), its part, where its data comes from (SIM, REAL),
LIVE, SWAPPING or FAILED with why, and the last swap (who, when). With `--parts`
(`web.launch.py parts:=true`; `sim.launch.py web_parts:=`, on with `keeper:=true`) and
on a virtual car (`/system/car` says so; with no `/system/car`, every source SIM), a
button per allowed part asks the parts keeper to swap; its answer shows under the title.
The real car shows its parts with **no buttons**: it changes parts only by restarting.

Four read-only tabs: **CAR** (the Monitor, below; folded under it, each sensor and actuator: OK, STALE or NEVER, its rate, its numbers; twist_mux quiet is IDLE, as it passes a command only while someone drives, and the simulator's battery unheard is NONE, as only `esp32:=true` starts its stand-in: 20 Dec),
**HOPS** (what ROS asked, what CORTEX wrote, what the ESP32 got: 60 s graphs, each hop's
verdict, the counts that prove the wire), **NODES** and **ROS** (`--profile`'s topics against the
contract: LIVE, MISSING, WRONG TYPE, QUIET, NOT IN CONTRACT; the problems first).

**The NODES tab** (3 Dec; `/#nodes` opens it): every node `--profile` expects, with no
second list: the topics the profile needs live (check_graph.py's rule) and each one's
`pub:` in `docs/interfaces.yaml`. A topic with several `pub:` names (drop-ins) goes to the
one that is expected here anyway, or makes a row "one of: ...". Each row: RUNNING (its name
is on the graph), OTHER NODE (not by that name, but its topics have a publisher) or
MISSING; its topics with the ROS tab's verdict, heard OK / STALE / NEVER and the rate; and
for each trouble a **"why" dropdown** (`<details>`): what was seen, the likely cause, the
next command and the testing guide's section. Troubles: not running, no publisher, wrong
type, nothing heard, stopped, too slow (amber: a warning, under 90 % of the contract's
`min_hz`), no fix (GPS status -1), poor fix (spread over 10 m), link errors (the ESP32
uplink's lost and bad frames over 1 %), NO CAMERA (`/perception/camera/status`: a camera
part didn't start; a red row of its own, as the camera is optional). The causes are one table, `web-app/src/why.rs`:
specific rules for the GPS, navsat_transform, the lidar, the IMU, the wheels, the bridge,
the EKFs and `/map`, a fall-back for every trouble; tests check each rule names a topic or
node of the contract and a guide section that exists. Seen on the virtual car, 3 Dec: 32
nodes expected, 32 running; `sim-fault gps stop` showed the GPS and navsat_transform
STOPPED with their checks.

`aav_web --expected virtual` prints the topics a profile needs live. Seen on the virtual
car, 27 Nov: CAR all OK, ROS 65 of 65 live, 0 problems; HOPS: ego OK while driving, the
the ESP32 NOT TESTED (version 1 frames have no counter); the mux hop reads the simulator's command too since 28 Nov (TODO 286a).

### Launch and commands

| Command | Starts |
|---|---|
| `pixi run hud [fullscreen:=true] [monitor:=HDMI-1]` | `hud.launch.py` |
| `pixi run map [fullscreen:=true] [monitor:=HDMI-1] [streets:=] [places:=] [hardware:=false]` | `map.launch.py`, with `vehicle.yaml`, `navsat.yaml` and `hw_panel.yaml` (the HARDWARE page's node) |
| `map --demo --hardware-page` | the map window on its HARDWARE page (F2 flips), the panel's pretend car |
| `map --demo --demo-real --hardware-page` | the same, the pretend car saying REAL: the page watch-only, as on the car's dash screen |
| `cargo run -p hud-app --no-default-features -- --demo` | the HUD with pretend data, no ROS; `--face classic`: the gauge |
| `cargo run --release -p hud-app --no-default-features -- --demo [--scene person] [--theme campus_dark] [--bench 6]` | the HUD's campus face with pretend data: the scenes `drive`, `person`, `estop`, `silent` |
| `cargo run -p map-app --no-default-features -- --demo [--bench 6]` | the map with pretend data; `--bench` prints the frame rate (the blur's test); `--demo-campus ring` or `tower`: the car on campus roads; `--flat`: 2D |
| `map --demo --debug-page` | the map window's debug page (key D) with pretend drivers: the navigator, a person on the keyboard, the sensors lock, on a 30 s loop |
| `pixi run debug-hud`; `pixi run demo --debug` | `debug_hud.launch.py` (passes `--vehicle` and `--own-box`, the car's own box from `vehicle.self_box`); `demo` plus the debug HUD |
| `cargo run --release -p debug-app --no-default-features -- --demo [--bench-cubes 20000]` | the debug HUD with pretend data; the drawing test |
| `ros2 launch aav_hud web.launch.py [bind:=0.0.0.0] [port:=8780] [profile:=car] [esp32:=ws://...]`; `pixi run virtualcar` starts it (`web:=false`: without) | the Orin's web page, `aav_web`: open `http://127.0.0.1:8780/` |
| `pixi run hw-panel [stands:=true] [fullscreen:=true]`; `pixi run hw-panel --demo` | `hw_panel.launch.py` (localhost-only); the panel with a pretend car |
| `hw_panel --self-test 0.3:8` | for checks: Speed + to 0.3 m/s, GO held 8 s, through the same buttons and rules; prints asked and seen |
| `hud`, `map`, `hw_panel`, `debug_hud` `--demo --robot-now` | the little robot (the easter egg) at once, for screenshots (docs/hud.md, "The little robot") |
| `hw_panel --demo --page graphs [--esp32 ws://HOST:81/]` | the GRAPHS page with a pretend path (every hop OK); with `--esp32`, the real board's lines instead of the pretend ones |
| `hw_panel --demo --page measure` | the MEASURE page (speed and distance, the tape, the wheel diameter's check) |
| `hw_panel --demo --page ladder`; `map --demo --hardware-page --hardware-tab ladder` | the LADDER page with ladder-core's pretend data (nothing runs); without `--demo` it reads `tools/ladder.py` in this repository |
| `hw_panel --demo --page calibration [--demo-bind 2800] [--cal-self-test]` | the steering calibration page with a pretend steering actuator; the self-test limps, marks, holds and runs the lock-to-lock check (with a stiff spot it must stop) |

`sim.launch.py hud:=true` and `map:=true` start them too. On the car,
`tools/car_screen.sh` starts them at boot; `car.launch.py` does not.

## Invariants

- Colours live only in `hud_core::theme`, never in the drawing code. Its test checks
  every text and status pair for contrast (WCAG: 4.5 : 1 words, 3 : 1 shapes).
- Topic names live only in `config/*.yaml`, never in Rust. They are built in as the
  defaults, so `--demo` shows the same names.
- raylib owns the main thread (macOS needs it); rclrs spins on a thread called `ros`
  and sends news over a channel.
- The e-stop button only ever publishes `true`: five, 0.1 s apart, reliable, from the
  ROS thread's 10 ms timer, so a slow frame can't delay it.
- A heartbeat goes out only while the drawn-frame count rises: it proves the screen
  and the e-stop timer both run. The sensor watchdog stops navigation without it.
- `/system/source` and `/map` are read transient local, so a late window still gets them.
- `map` publishes a goal only after DRIVE HERE then CONFIRM, or a tap then GO (off while the
  window hears the e-stop, a lock, the watchdog's STOP, a shut gate or an old position; a drag
  never taps), and refuses one off the navigation
  map or with no car position.
- The logic lives in `hud-core`, `map-core`, `debug-core` and `panel-core`, tested without ROS or a screen.
- `debug_hud` publishes nothing, calls nothing and never touches an actuator (key 1's
  tracker swap went with `aav_track`, 3 Dec).
- The node `hw_panel` drives only from the hardware panel: its own window, or the map
  window's HARDWARE page (the same code). On the real car, or with nothing announced,
  the map's page is watch-only (panel-core's `controls`: no drive, calibration, RUN or
  jacks; E-STOP and STOP of its own run stay); `hw_panel` keeps its own rules.
  Hidden, that page gets no keys, clicks or GO,
  and hiding it ends the calibration page's mode. Run one or the other on a network.
- `hw_panel` is the only screen that drives, and only through twist_mux (slot 45), ego
  and the spine. The car moves only while GO is held; a frozen window stops it (the
  command goes out only while the frame count rises). An e-stop, a takeover or a source
  change zeroes the buttons; GO and Speed + must be pressed again. Speed buttons: SIM and
  BENCH only (1.0 m/s); off on the real car, on stands too until TODO 49b (the reason is
  on screen).
- `hw_panel`'s calibration page never drives (GO is off there) and asks nothing while it
  isn't allowed (an e-stop, the car moving, the speed unknown, the position unseen). A
  NaN speed is unknown, never stopped: then a person's ON STANDS, STILL is needed, and the
  page says SOFTWARE ALLOWS, ON A PERSON'S WORD; leaving
  the page ends its mode. Jog targets stay in `jog_min`..`jog_max`, the check's inside
  the measured limits; the check stops and holds on resistance. It never writes
  vehicle.yaml or the firmware: SAVE writes a file for a person to copy.
- `hw_panel`'s LADDER page starts simulator runs only, and only when ladder-core's
  button is on (the same rules as `ladder_window`); it has no control that starts a car
  test. It asks `tools/ladder.py` only while it shows or its own run goes on, and closing
  the window stops that run.
- `hw_panel`'s GRAPHS page and its ESP32 reader only read. The ESP32's lines feed the
  graphs and the status strip, never the buttons, the gate or the calibration page's
  rules. A value that never changed is NOT TESTED: a parked car never shows OK.
- `aav_web` only reads, unless `--drive`: then its node publishes only the buttons slot and
  the e-stop (true), through panel-core's rules; with `--lab` also the steering
  calibration request and the Lab's pedal pulses (held, capped, the gate unchanged); with
  `--places` also the Hall's held moves (held, capped, NDT and AMCL's go) and AMCL's start; with `--parts` it also calls
  `/system/swap_part`, only on a virtual car, never on the real one; its write routes
  refuse without their switch (`--drive`, `--parts`) and from another site's page; its page loads nothing from the internet
  (tests check each). On the other cars' domains (`--domains`) it only ever subscribes:
  no publisher, client, rosout or parameter service, best-effort on 42, with or without
  `--drive`; Drive and the Parts swaps only on the page's own car (a ROS test).
- `debug_hud`'s clouds never go through the shared queue: a newest-only slot to the
  `cubes` thread, then a newest-only slot to the screen. Each is placed with the local
  EKF's pose at its own stamp. the costmap's cubes go the same way, through their own slots
  and their own thread (`nav2_cubes`).
- Kept cubes age by the clouds' stamps, never the window's clock: when the lidar stops,
  they stop fading (and the lidar row says STALE).
- The little robot (the easter egg, a tribute to WALL-E; on the web page too, `web/robot.js`) never covers a button, the
  e-stop or a line of words, never shows while the car moves or anything warns, and
  hides on any input or change. On the map it sits on the car's true outline and heading.

## Side Effects

- Opens a window: it needs a screen, and fails without one.
- `hw_panel` publishes `/hud/hw_panel/heartbeat`; only sim's `watch_screens:=` reads it.
- Publishes `/safety/estop`, `/hud/heartbeat` and `/goal_pose` (a goal drives the car);
  `hw_panel` publishes `/drivers/buttons/cmd_vel` (the buttons drive the car).
- The LADDER page starts `python3 tools/ladder.py` (and `tools/ros.sh --local python3
  tools/jacks.py`) in the repository's root, as `ladder_window` does.
- `map` reads the PMTiles and SQLite files from disk; `debug_hud` reads `ndt_map` (a PCD)
  once at start-up, if it is there.
- On Linux the build needs X11 and OpenGL headers; without them CMake skips this
  package with a warning.

## Verification

```sh
cd ros/hud/aav_hud && cargo test --locked -p hud-core -p map-core -p debug-core -p panel-core
cd ros/hud/aav_hud && cargo test --locked -p web-app --no-default-features
cd ros/hud/aav_hud && cargo test --locked -p views-wire
cd ros/hud/aav_hud && cargo test --locked -p results-core
```

`aav_web`'s watch-only domains in ROS (the screens in the browser, step 2; colcon runs it
through `test/test_web_guard.py`, on that run's own domain):

```sh
ROS_DOMAIN_ID=151 tools/ros.sh --local python3 -m pytest ros/hud/aav_hud/test/test_web_guard.py
```

The nodes themselves, with ROS (after `pixi run build`; each on its own domain and topics;
`LIBRARY_PATH` because ros-env links every message package in the workspace):

```sh
pixi run bash -c 'source install/setup.bash && export ROS_DOMAIN_ID=94 \
  LIBRARY_PATH=$(ls -d $PWD/install/*/lib | tr "\n" ":")$CONDA_PREFIX/lib \
  && cd ros/hud/aav_hud && cargo test --release -p hud-app -p debug-app -p panel-app'
```

The drawing test (the design's pass mark: 20,000 cubes at 30 fps or more, release build,
a team Mac): `pixi run debug-hud --demo --bench-cubes 20000` prints the frame rate over 10 s.
Measured 29 Oct on Ben's Mac: **358 fps** (kept cubes, NDT's map and AMCL's particles on).

`tools/test.sh` runs the logic's tests; `pixi run test` runs everything else.
`colcon build` needs Rust 1.88 or newer (`pixi run build`).
