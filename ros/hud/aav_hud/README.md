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
  Its logic is `ladder-core` (in `../aav_dev_window/crates/`, a path dependency: no Bevy,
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
| `crates/hud-app` | binary `hud`: the window (`ui.rs`) and the node (`ros.rs`, feature `ros`); its library: the window's monitor (`window`), drawing with a theme (`paint`: glass, the background) and the campus map's ground (`ground`: the street map's loader `streets.rs`, the illustrated map's shader `card.rs`, the car's arrow), shared with `map`. The campus face: `face.rs`, its pretend news `face_demo.rs` |
| `crates/map-app` | binary `map`: the same shape, plus place search and the blur behind the glass (`frost.rs`); the map itself is hud-app's `ground` |
| [`debug-core`](./crates/debug-core/README.md) | the debug HUD's logic: cubes (kept, fading), frames, poses at a stamp, NDT's status and map, the keys, the camera; no ROS, no raylib |
| `crates/debug-app` | binary `debug_hud`: the window (`ui.rs`, instanced cubes, the seeing screen's top-downs), the node (`ros.rs`), `--demo` |
| [`panel-core`](./crates/panel-core/README.md) | the hardware panel's logic: the buttons, where they may drive (`gate`), every sensor's number, `safety.py`'s rules ported, the steering calibration page (`calibration`, `steering_limits`, `sweep`), the graphs page (`graphs`, `esp32`, `ws`); no ROS, no raylib |
| `crates/panel-feed` | the panel's news, with no window (27 Nov): the `DataSource` trait (`source`), the ROS node (`ros`: `hw_panel`'s, which sends the buttons, or a **listener** with no publisher, which also reads the graph and its nodes once a second, and times the topics it is asked to watch; or a **watcher**, `RosSource::watch_only`: the listener in a context it is given, rosout and parameter services off, best-effort, for `aav_web --domains`) and the ESP32's WebSocket (`esp32`, its own thread, read only). Shared by `hw_panel`, `map` and `aav_web` |
| `crates/panel-app` | the library `panel_app` (`HardwarePage`: the whole panel for any window, used by `hw_panel` and by `map`'s HARDWARE page; `open_source`; `ros_args`: the node's arguments inside `map`; `ladder`: the LADDER tab's session, drawn by `ui/ladder.rs`) and the binary `hw_panel`: the window (`ui.rs`, the calibration page in `ui/calibration.rs`, the graphs in `ui/graphs.rs`), `--demo`, `--self-test`, `--cal-self-test` (`cal_script.rs`); its node and ESP32 reader are panel-feed's |
| `crates/web-app` | binary `aav_web`, the Orin's web page (27 Nov, [design](../../../docs/designs/2026-11-27_web-screens.md)): `contract` (the ROS tab: the graph against `docs/interfaces.yaml`, check_graph.py's rule), `nodes` (the NODES tab: the expected nodes from the contract, judged), `why` (its rule table: each trouble's likely cause, next check and guide section), `snapshot` (the page's JSON from panel-core's state), the axum server, `web/index.html` (plain HTML and JS). No raylib: built before CMake's X11 check, so a headless Orin has it; `views` (the Views tab's frames on `/ws/car/<id>`, a hub a car: attach counting, the rates, the lidar's grid, the cameras' previews; no ROS) and `views_ros` (its node `web_views`; the attached subscriptions by `When`), with `--views`; `cars` (the car picker: car ids, who is listed and in which order, `/api/cars`; no ROS) and `cars_ros` (`--domains`: a watch-only context per other domain, its node `web_cars`, and while a browser has that car picked its views and the tabs' listener `web_watch`); `maps` (`--maps DIR`: each map's `rev`, `/api/maps`, the caching rule; no ROS); `streets` (`--maps DIR`: the street map and the lots for the MAP view, `/api/streets`; no ROS) |
| [`views-wire`](./crates/views-wire/README.md) | the frames on `/ws/car/<id>` (pose, plan, things, parts, updates as text; voxels, lidar, camera as binary) and the browser's `attach`, `detach`, `cameras`, shared with the views in a browser (`../aav_web_views`, wasm32); no ROS |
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
| sub | `watchdog_topic`: `/safety/sensor_watchdog/state` | std_msgs/String |
| sub | `output_mux_topic`: `/safety/output_mux/state` | std_msgs/String |
| sub | `self_test_topic`: `/safety/self_test/status` (the boot self-test: a small green READY, or a NOT READY banner; reliable, depth 1) | diagnostic_msgs/DiagnosticStatus |
| sub | `camera_status_topic`: `/perception/camera/status` (latched, depth 10, one per machine: NO CAMERA in red, with why, when a camera part couldn't start; none heard: nothing) | diagnostic_msgs/DiagnosticStatus |
| sub | `trace_topic`: `/ego/trace`; `plan_ahead_topic`: `/ego/plan_ahead` (base_link) | nav_msgs/Path |
| sub | `stop_point_topic`: `/ego/stop_point` (base_link) | geometry_msgs/PoseStamped |
| sub | `ahead_topic`: `/ego/ahead` (the gap, the room, the body) | diagnostic_msgs/DiagnosticStatus |
| sub | `things_topic`: `/world/things` (odom; AHEAD draws each box in its kind's colour with its name, and lists named things past the drawing: STOP SIGN 12 m) | aav_interfaces/Things |
| sub | `odom_topic`: `/localization/odom/local` (the car's pose, to place the things) | nav_msgs/Odometry |
| sub, only with `face: campus` | `mux_state_topic`: `/control/command_mux/state` (who drives, the locks); `behaviour_topic`: `/drivers/nav/behaviour/state` (slowing, and why) | diagnostic_msgs/DiagnosticStatus |
| sub, only with `face: campus` | `map_pose_topic`: `/localization/odom/global`; `plan_topic`: `/plan`; `goal_topic`: `/goal_pose` | nav_msgs/Odometry, Path; geometry_msgs/PoseStamped |
| pub | `estop_topic`: `/safety/estop` (only `true`) | std_msgs/Bool |
| pub | `heartbeat_topic`: `/hud/heartbeat` (10 Hz while it draws) | std_msgs/UInt64 |

Parameters `stale_after` (1.0 s): a quieter topic shows STALE; `theme` (`initial_d`, `mocha`, `latte`, `calm`; the campus face: `campus`, `campus_dark`); `face` (`campus`, the default; `classic`, the gauge: docs/hud.md, "The campus face").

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
(`maps/carla/carleton.osm`), `theme` (`campus`), `blur` (true: the map blurred behind the glass), `car_marker`
(`outline`; `robot`: the car as the little robot, the easter egg).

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
| sub | with `--views DIR` (`views:=`), a third node, `web_views` (its own thread): `/localization/odom/global`, `/localization/odom/local`, `/plan`, `/world/things`; **while a browser is attached** (the screens in the browser, step 4; and 5 s after the last lets go) `/perception/voxels/cubes` (reliable, depth 1), `/sensors/lidar/points` (best-effort, keep last 1), the cameras asked for (a virtual car's `/sensors/camera/<c>/image_raw`, made 320 px JPEGs here; the real car's `/perception/camera/<c>/preview/compressed`, passed through) and the info pages' topics (feed-ros, the developer window's names, best-effort but a virtual car's latched ones); on a virtual car `/vehicle/sim/entities` and `/vehicle/sim/entity_poses` (reliable, transient local: the other virtual cars, the `others` frame); publishes nothing | Odometry, Path, Things, PointCloud2 |
| serves | with `--views DIR`: `/views/` (`DIR`, the built views: the loader and `manifest.json` `no-cache`, each build's hashed folder `immutable`; the `.br` or `.gz` made on the laptop, never compressed here), `/views/assets/` (`--views-assets DIR`, the campus model; a day's cache; a file's `.gz` sent as it is when `tools/views_assets.py` made one, else gzipped as it goes), `/views/assets/sizes.json` (each campus file's size on the wire, for the views' loading screen; read each time); with `--maps DIR` (`maps:=`; the car: `~/aav/maps` when there), `GET /api/maps` (each map's name, `rev` and layers, `no-cache`) and `/maps/<map>/...` (the RavenTiles chunks, streamed by the views round their camera: the `.br` or `.gz` beside a file sent as it is; `immutable` with `?rev=`, else `no-cache`; `rev` = the newest change time and the total size of the map's files, looked at every 10 s), and a `maps` frame on `/ws/car/<id>`; for the MAP view (10 Dec) `GET /api/streets` (the addresses of `DIR/streets/ottawa.pmtiles`, read in parts through `/maps/`, and of the lots; `null` without a street map) and `GET /api/streets/lots.osm` (`DIR/carla/carleton.osm`, only its lots, fields and storeys) | |
| serves | with `--tls-cert FILE --tls-key FILE` (`tls_cert:=`, `tls_key:=`): all of it over HTTPS too, on `--tls-port` (8781; HTTP/2), beside the plain HTTP; browsers give the Views tab WebGPU only there or on localhost. The team certificate: `pixi run tls` (`~/.config/aav/tls/`, never in git) | |
| checks | every request's `Host`: `localhost`, this computer's name or `<name>.local`, an IP address, or a `--host NAME` (`host:=`; the car: `aav-orin`); else 421 (no DNS rebinding). An `Origin`, when sent, is `http://` or `https://` and that host | |
| serves | the car picker (the screens in the browser, step 2): `GET /api/cars` (every car listed: id, own, name, domain, kind, colour, car_file, fake_parts, heard_s, relayed_from, default; the real car first, then this page's own car), `GET /api/snapshot?car=<id>` (that car's tabs; without `car=` this page's own), with `--views` `GET /ws/car/<id>` (that car's frames, views-wire's: a `car` frame first and on change, the map, its `parts`, the latest of each; refused from another site's page. It takes `attach`, `detach`, `cameras` and `console` (only the console's lines: the info pages' topics stay subscribed, never the lidar's), at most 10 a second: attached, the voxels, the lidar (one point per 0.2 m, 20,000 nearest, 5 Hz), the cameras asked for (5 Hz each) and the info pages' `update` rows (10 Hz a kind, logs at 2 Hz); what it takes changes only what is subscribed. `/ws/views` went in step 4). `POST /api/drive` and `/api/parts` naming another car: 403 | |
| sub | with `--domains 42,61-80` (`domains:=`; the car: `42`, its own), on each **other** domain, a watch-only context (world-core's `Plan::watch_only`, opened before anything else starts ROS): node `web_cars` (`/system/car`, `/system/parts`, `/localization/odom/global`; with `--views` and while the car is picked, the views' topics; while a browser is attached, the same attached topics as `web_views`); while the car is picked, node `web_watch` (the listener's subscriptions above). Every one best-effort on 42 (the latched ones reliable on 61-80). **No publisher, no client, no rosout, no parameter services** there, with or without `--drive` (a ROS test, `test/test_web_guard.py`) | |

**The Drive tab** (29 Nov, D1): the hardware panel's buttons, with panel-core's own
`Buttons` and `gate` (`web-app/src/drive.rs`): SPEED + / −, ◀ ▶, CENTRE, STOP, GO held
(the browser's heartbeat every 50 ms; none for 0.2 s: let go), E-STOP. Speed only on SIM
and BENCH; an e-stop, a takeover or a source change zeroes it. **Off by default**:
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
tab shows the same inputs graph beside its table.

**The Views tab** (3 Dec, the digital twin's step 8; `/#views`): an iframe of `/views/`,
the views in a browser ([aav_web_views](../aav_web_views/README.md)): the 3D world, the lidar's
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

Four read-only tabs: **CAR** (each sensor and actuator: OK, STALE or NEVER, its rate, its numbers),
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
| `map`, `hw_panel`, `debug_hud` `--demo --robot-now` | the little robot (the easter egg) at once, for screenshots (docs/hud.md, "The little robot") |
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
  the e-stop (true), through panel-core's rules; with `--parts` it also calls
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
- The little robot (the easter egg, a tribute to WALL-E) never covers a button, the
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
