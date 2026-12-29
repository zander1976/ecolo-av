# aav_description

## Overview

The car's body: its measurements, its URDF and its frames. `config/vehicle.yaml` is
**the only place car measurements live**. Every other package reads them from here,
through the Python helper `aav_description.vehicle`.

## Interface

### Launch files

| File | Starts |
|---|---|
| `description.launch.py [use_sim_time:=] [joint_state_publisher:=true]` | `robot_state_publisher` from the URDF; `joint_state_publisher`, which merges `/vehicle/joint_states` |

### Topics

| Topic | Type | Who |
|---|---|---|
| `/robot_description` | std_msgs/String | `robot_state_publisher` publishes |
| `/tf_static`, `/tf` | tf2_msgs/TFMessage | `robot_state_publisher` publishes |
| `/vehicle/joint_states` | sensor_msgs/JointState | `joint_state_publisher` subscribes (from `spine_bridge`) |
| `/joint_states` | sensor_msgs/JointState | `joint_state_publisher` publishes (off in Ravensim, which publishes its own) |

### `config/vehicle.yaml`

| Section | Holds |
|---|---|
| `vehicle` | wheelbase, track, wheel size (m), `max_steering_angle` (rad), `max_reverse_speed` (m/s), body outline, mass (kg), centre of mass, tyre grip, encoder counts, `speed_wheels` (which wheels `/vehicle/odom` measures: front today, TODO 49b) |
| `actuators` | the actuator model for Ravensim's `sim_adapter`: accel, brake, lags, steering rate. Also read by ego (`max_accel`, `max_brake`, via `ego_params`), and `aav_drive_to_point`'s launch (`max_brake`). **Every value is a guess** |
| `brake` | the brake actuator's travel and limits, like the steering's ends: `released`, `touch`, `full`, `safe_max` (targets) and `max_hold_time` (s). **Placeholders** until car day A7 rows 6-8; `released` and `full` match the firmware's `calibration.rs` (`test_vehicle.py` checks). Read by the adaptive brake |
| `body_springs` | the body on springs: pitch, roll and heave (`frequency` Hz, `damping`, `gyration` m) and each mast (`mounts:`, by link: `frequency`, `damping`, `length`); read by `car-model`'s `springs.rs`, used by Ravensim only with `body_springs:=true`. **Every value is a guess**: `car-fit` fits them from a drive (`check --what pitch`, `roll`) |
| `sensors` | each sensor's mount (`xyz` m, `rpy` rad) from `base_link`: IMU, GPS, radar, three cameras, lidar |

Many values are still `TODO measure` (docs/car_measurements.md).

### `aav_description.vehicle` (no ROS)

| Function | Returns |
|---|---|
| `config_path()` | where the installed `vehicle.yaml` is (ament_index) |
| `load(path=None)` | the YAML file as a dict |
| `measurement_tags(path=None)`, `measurement_tag(comment)` | each value's T5.5 tag, from its comments: `measured` (`MEASURED <date>`), `unmeasured`, `old` or None (`LEFT_TAGS`, `MEASURED_TAG`). `test_vehicle.py` warns about the untagged and the left ones until T5.5 v2 is done (`T5_5_V2_DONE`), then fails |
| `min_turning_radius(v)` | `base_link`'s radius at full lock (m) |
| `wheel_angles(v, centre)`, `centre_angle(v, inner, outer)` | Ackermann: each front wheel from the bicycle angle, and back |
| `footprint(v)`, `stop_zone_points(v)`, `rear_stop_zone_points(v)` | the costmaps' footprint and the stop zone's boxes |
| `self_box(cfg, margin=SELF_MARGIN)` | the car and every sensor on it from above, 15 cm wider: lidar points inside are the car itself (NDT's map and scan, the debug HUD's cubes) |
| `footprint_points(v)`, `polygon(points)` | the body outline as corners; corners as Nav2's polygon string |
| `blind_behind(reversing, **sensors)`, `reverse_limit(v, reversing)` | may navigation back up, and how fast |
| `nav2_rewrites(v, reversing)`, `nav2_tuned(...)` | navigation's settings (`nav2.yaml`, in Nav2's layout) from the car |
| `plan_turning_radius(v)`, `s_bend_length(radius, offset)`, `final_approach(v)` | the planner's radius; the room ahead an S-bend needs; how near the goal the navigator keeps its path (TODO 17) |
| `navigator_params(v, reversing, waypoints, replan_hz, replan_from, lidar_xyz, stops_short)`, `check_replan_from(name)`, `backup_distance(v, lidar_xyz, stops_short)`, `follower_stops_short(nav2)` | the navigator's settings; its back up far enough for the lidar to see what held the car (TODO 319: 4.94 m on today's car); `replan_from:=` checked (`REPLAN_FROM`: `car`, the default, or `path`: keep the line, `REJOIN_AHEAD` 2 m, `REJOIN_MAX_GAP` 1.5 m, `REJOIN_MAX_DETOUR` 2 m) |
| `ego_params(cfg)`, `spine_params(v)` | ego's and `spine_bridge`'s parameters |
| `check_planner(name, real)`, `lattice_problems(meta, v, resolution)` | a planner's name, checked (only `CAR_PLANNERS` with `real`); what's wrong with a lattice primitives file for this car and map |
| `lattice_file_name(headings)` | the primitives file for 16 headings (the default) or 32 (`LATTICE_HEADINGS`, `lattice_headings:=`) |
| `costmap_chunks_block(folder, ahead, margin)` | our global costmap's `chunks` block (`costmap_chunks:=`, TODO 175): the folder (checked for `chunks.yaml`; the link resolved, an unapproved folder refused: `tiles_link`), `CHUNKS_AHEAD` (100 m of route) and `CHUNKS_MARGIN` (1 chunk more round them) |
| `check_plan_smoothing(s)`, `with_plan_smoothing(cfg, s)` | `plan_smoothing:=` (`PLAN_SMOOTHINGS`: `nav2`, or `strong`'s smoother weights into GridBased's `smoother`) |
| `check_planner_search(search, planner)`, `planner_params(tuned, v, costmap, search, nav2, goal_snap)`, `check_goal_snap(name)` | our planner's search (`PLANNER_SEARCHES`, `planner_search:=`: `lattice` or `hybrid`, with `planner:=own` only); its settings: the tuned Lattice block, or with `hybrid` nav2.yaml's own Hybrid-A* block, the planning radius, the motion model and the global costmap's cells; `goal_snap:=` (`GOAL_SNAPS`: `off`, the default, or `line`: a goal less than one cell beside the car's line planned to the line) |
| `check_ndt_ekf(value, ndt_map, present, where, blocked)` | `ndt_ekf:=` (`NDT_EKF_CHOICES`: `auto`, the default `DEFAULT_NDT_EKF` since 3 Dec, `true`, `false`): whether `ekf_global` takes NDT's pose, and the launch's one log line (`NDT on: <map>` / `NDT off: no NDT map for <world>`); `auto` is on only with the map there and nothing blocking NDT (no lidar) |
| `CAR_LANE_MAP`, `car_lane_map(given)`, `car_lane_parts(picks, lane_map, why)`, `car_costmap_chunks(given, map_yaml)` | the car's lane map (`car.launch.py lane_map:=`, 13 Dec; empty: `~/aav/maps/campus/lanes.yaml`, from `pixi run campus --to-orin`; `none`: none), found as NDT's map is; the lane parts' files with it, each one's fall-back without it, and the launch's one log line; `costmap_chunks:=auto` on the car: the chunks beside `map:=`, else the whole map |
| `LANE_POSE_IMPLS`, `DEFAULT_LANE_POSE_IMPL`, `check_lane_pose_impl(name)` | `lane_pose_impl:=`: `rust` (`aav_lane_pose`, the default since 13 Dec) or `python` (`aav_lane_pose_py`) |
| `check_tracker(name, reversing)`, `track_params(nav2, cfg, ego, max_speed, reversing=)` | a trial tracker's name, checked (`FORWARD_ONLY_TRACKERS`, refused with `reversing`: empty since 20 Nov, when `mpc` learnt to reverse, TODO 213); `max_reverse_speed` with `reversing` (TODO 174); `aav_track`'s parameters from nav2.yaml, vehicle.yaml and ego.yaml |
| `mpc_params(nav2, cfg, ego, max_speed, reversing=)` | `aav_mpc`'s (`tracker:=mpc`): `track_params` (`max_reverse_speed` with `reversing`, TODO 213), and vehicle.yaml's actuators as `actuators.<key>` (`ACTUATOR_KEYS`) |
| `check_speed_loop(name, tracker)`, `DEFAULT_SPEED_LOOP` | `speed_loop:=`, checked against `car_model.SPEED_LOOP_PROFILES` (spine-core's names); `PI_ONLY_TRACKERS` (`mpc`) refuse `lqi`. `track_params`, `mpc_params` and `behaviour_params` take `speed_loop=` (default `default`), so every model of the car assumes the loop the sim runs (TODO 163) |
| `check_speed_loop_model(name, car_loop, tracker)` | `speed_loop_model:=` (sim, bench): the loop the models assume when it is not the car's; empty gives `car_loop` (TODO 163) |
| `obstacle_heights(v)`, `centre_of_mass(...)` | the lidar's height band; centre of mass from the scales |

Constants: `SELF_MARGIN`, `SENSOR_HALF_SIZE` (m), `STOP_ZONE_AHEAD`, `STOP_ZONE_BEHIND`, `STOP_ZONE_MARGIN` (m),
`SEES_BEHIND`, `PLAN_TURN_MARGIN`, `GROUND_CLEARANCE`, `OVERHEAD_MARGIN` (m), and
`VOXELS_IMPLS` (`python`: `aav_voxels_py`, `rust`: `aav_voxels`) with `DEFAULT_VOXELS_IMPL = 'python'` and `check_voxels_impl(name)` (`voxels_impl:=`); the same for `EGO_IMPLS`, `BEHAVIOUR_IMPLS`, `WATCHDOG_IMPLS` and `LOCALIZATION_HEALTH_IMPLS` (`ego_impl:=`, `behaviour_impl:=`, `watchdog_impl:=`, `localization_health_impl:=`; their `DEFAULT_*_IMPL` is `rust`, on the car and in the simulator, since Ben, 16 Nov, and `rust` is the only value since the Python nodes went on 20 and 22 Nov, as for `LIDAR_IMPLS`, `THINGS_IMPLS`, `IO_MUX_IMPLS`, `STOP_SIGN_IMPLS`, `DRIVE_TO_POINT_IMPLS`, `ARM_WHEN_OPEN_IMPLS`; `LANE_FINDER_IMPLS` is `rust` or `learned`; `SIM_DEFAULT_EGO_IMPL`, `SIM_DEFAULT_BEHAVIOUR_IMPL`, `SIM_DEFAULT_LOCALIZATION_HEALTH_IMPL` equal them); `LIDAR_IMPLS` and `THINGS_IMPLS` (`lidar_impl:=`, `things_impl:=`; `rust`: `aav_lidar`, `aav_things`, the default on the car and in the simulator since 17 Nov); `LIDAR_GROUP` (`lidar_group:=true`, the default since 13 Dec: the nodes `aav_lidar_group` runs in one program, each with the package whose node it is); `IO_MUX_IMPLS` (`io_mux_impl:=`, both muxes together; `rust`: `aav_io_mux`, the default on the car and in the simulator since Ben, 17 Nov) with `check_io_mux_impl(name)`; `CAMERA_STREAM_IMPLS` (`camera_stream_impl:=`; `rust`: `aav_camera_stream`, the only one since 17 Dec) with `check_camera_stream_impl(name)`, and `decoder_program(decoder, transport, program)` (what each decoder runs, for car.launch.py's check); `DETECTOR_IMPLS` (`detector_impl:=`; `rust`: `aav_detector`, the only one since 17 Dec; `auto` means it) with `check_detector_impl(name)`, `detector_models(model, platform)` (the `.mlpackage` then the `.onnx` on a Mac, the `.onnx` elsewhere), `onnxruntime_library(environ, home, root)` (the `libonnxruntime.so` the detector opens on Linux: `ORT_DYLIB_PATH`, else the car kit's `~/aav-jazzy/onnxruntime`) and `detector_problem(...)` (why it can't run here);
`TRACKERS = ('mpc',)` with `DEFAULT_TRACKER = 'mpc'` (`tracker:=`, the one follower: pure
pursuit, Stanley and LQR went on 26 Nov; the Python MPCs on 3 Dec; MPPI and `CONTROLLERS` on
15 Dec, git tag `save/mppi-2026-12-15`); `PLANNERS = ('own',)` with `DEFAULT_PLANNER = 'own'` and
`FORWARD_ONLY_PLANNER = 'own'` (`default_planner(reversing)` picks), `CAR_PLANNERS = ('own',)`
(ours keeps to the turning radius) and `PLANNER_BLOCKS` (each search's block in `nav2.yaml`).

### `aav_description.car_model` (no ROS): one car model

How the car answers a command, for ego (its lead and its trace), Ravensim's `sim_adapter` and the
drivers' tests (moved here from `aav_sim_models`'s `actuator_model.py`, 7 Nov; that module
still re-exports every name). Its Rust twin is [`car-model/`](./car-model/README.md);
`car-model/vectors.json` checks both. The page: `docs/vehicle-model.md`, "One car model".

| Item | What |
|---|---|
| `ActuatorConfig` (`from_vehicle(cfg)`, `from_vehicle_yaml(path)`) | the `actuators:` numbers, the dead times (0 until measured), `max_steering`, `wheelbase`, `mass`, `payload` (kg aboard, 0; `share` = mass / (mass + payload) scales the throttle's push and the brake) |
| `Command(steer, throttle, brake, reverse, speed=None)` | one step's command: pedals, or a set speed for a speed loop |
| `CarState` | `x, y, yaw, v, steer, throttle_level, brake_level`, the steering motor's insides, the delay lines |
| `step(cfg, state, command, dt, loop=None)` | the next `CarState`: dead times, lags, speed, steering, the bicycle |
| `predict(cfg, state, commands, dt, horizon, loop=None)` | the trace: a state every `dt` for `horizon` s (the loop copied) |
| `Actuators`, `SpeedLoop`, `speed_loop_profile`, `Ideal`, `LQI_MODEL` | the simulated stateful car, the spine's speed loop (ported), the old instant car |

### `aav_description.stop_law` (no ROS): how the car stops

One stopping law for every planned stop (`docs/stopping.md`), from this car model's numbers.

| Item | What |
|---|---|
| `StopCurve(a, j, rho)` | `distance(v)` = S(v), `cap(d)` = the speed that stops in d m, `demand(v)`, `h(room, v, margin)`, `tau` |
| `from_car_model(cfg, ego_max_deceleration, max_jerk, input_delay, loop)`, `from_numbers(max_brake, ...)` | the curve for this car: a from the brake and ego, ρ from the brake's lag and dead time and the speed loop's lag (`loop_lag`) |
| `nav2_cap(left, curve, base, floor)` | a speed limit for navigation: 0.0 (none) or between the floor (0.3 m/s) and `base` |
| `stop_point(cfg, speed, ramp, loop)` | where the car model stops when its set speed falls at `ramp`: (metres, seconds) |
| `stop_following(cfg, speed, commands, loop)` | the same for recorded set speeds `(t, v)` (`sim-check --loaded-stop`) |

### `aav_description.road_ahead` (no ROS): the road ahead

The strip every level shares (`/world/road_ahead`; [the whole car](../../../docs/designs/2026-11-14_the-whole-car.md#the-road-ahead)): here beside the stopping law, so its writer and every reader use one copy.

| Item | What |
|---|---|
| `build(plan, car, stops, curve, base)` | the writer's (`aav_behaviour`): the plan's next 40 m from the car, a point every 0.5 m; its stops; its end (the nearest stop); the speed limit by the stopping law, 0 at the end |
| `limit_at(strip, x, y, curve, base)`, `room_at`, `along_of` | the readers' (ego): the speed allowed here, the metres left to the end; no strip allows 0 |
| `capped(strip, cap)` | the writer's: no limit above the behaviour planner's cap (TODO 233); 0.0 is no cap |
| `Strip`, `StopOnLine`, `resample`; `WAIT`, `FINAL` | the strip; a stop on it; the plan cut into points |
| `road_ahead_ros.py`: `to_msg`, `from_msg` | `Strip` and `aav_interfaces/RoadAhead` (this one imports ROS messages) |

### `aav_description.lane_map` (no ROS): the lane map

Which lane the car drives in, so the road ahead's line is the lane's centre (W3, W5).

```text
   ══════════════ left kerb ══════════════   ┐ left_hard
   ── ── ── ──    centre line   ── ── ──     ┤ left_soft
   ● ─────── the car's lane centre ──────►
   ────────────── edge line ──────────────   ┤ right_soft
   ══════════════ right kerb ═════════════   ┘ right_hard
```

| Item | What |
|---|---|
| `load(path)`, `from_dict(data)` | a `lanes.yaml`: each road's centre line, `width` (kerb to kerb), `lanes` (all, both ways; default width / 3.5), `oneway`, `edge_inset` (0.5 m) |
| `LaneMap.lane_at(x, y, heading)` | the car's lane there: the rightmost for the way it drives, its centre and edges; None off every road |
| `LaneMap.roads_at(x, y)` | every road whose tarmac holds the point, either way: two or more is a junction (the lane pose trial's gate) |
| `lane_line(lanes, route, car)` | the route ahead moved onto its lane's centre; off every road it stays; eased over 3 m where roads change |
| `LANE_GRAPHS`, `DEFAULT_LANE_GRAPH`, `check_lane_graph(name)` | the route level's map for `lane_graph:=`: `lanemap` (the lane layer, the default since 22 Dec) or `lanes_yaml` (the default before; `lanelet2`, Lanelet2's `.osm`, went on 18 Dec) |
| `lanemap_files(folder)`, `lanemap_folder(given, lanes_yaml)` | a tiles folder's lane layer: how many files `chunks.yaml` lists; the folder `lanemap:=` names (empty: `<the lane map's folder>/chunks`), refused without a lane layer |
| `planner_block(lanes_yaml, graph, lanemap)` | our planner's `lanes` block: the roads, or `{"lanemap": folder}` |
| `with_edges(strip, lanes)` | a `Strip` with its four edges from the map (NaN off every road) |
| `lane_layer(given, graph, lanes_yaml)` | (the map, the tiles folder every lane part reads, why none): `lanemap:=` (refused without a lane layer), or with `lane_graph:=lanemap` the tiles beside the lane map; none there: `lanes.yaml` and the reason, never refused |
| `lanemap_for(given, graph, lanes_yaml)` | `lane_layer`'s folder, or '' for `lanes.yaml` |
| `LaneLayerLanes(folder)`, `read_lanemap(folder)`, `lanemap_json_command(folder, ...)` | the lane layer for Python, through lanelet-map's `lanemap-json` (cargo): `lane_at(x, y, heading)` as a `LaneMap`'s, each `Lane` with `two_way`; the whole layer as JSON |

| Lane map | Where | Covers |
|---|---|---|
| the road world | `aav_sim_models` `worlds/road.lanes.yaml` (in git) | one lane, 3.5 m between the lines, either way |
| the campus | `maps/campus/lanes.yaml` (made by `pixi run campus`, not in git) | 129 painted roads; a right lane each way on two-way roads; `stops`: OpenStreetMap's 85 stop lines (x, y, heading), for the behaviour planner's `map_stops` |

Lanelet2 was tried first (14 Nov): its Python modules don't import on a Mac, so this format
for now (`docs/decisions.md`).

### `aav_description.place` (no ROS): which place the car is in

One folder of maps, one place a folder. `arguments(name, maps)`: the launch arguments that give
the car that place's maps and no other's; `apply`: the same, a map typed by hand winning;
`chosen('page', ...)`: the pick the web page wrote (`pick_file()`, gone after a power cycle);
`listing(maps)`: every place, what it has, and the job that makes what it lacks. See them:
`python3 ros/bringup/aav_description/aav_description/place.py --maps maps`.

### `aav_description.tiles_link` (no ROS): the campus tiles' link

`maps/campus/chunks` is a link to the approved `chunks-<n>/` (the map joiner, §6; Rust's
twin: `map-tiles` `link.rs`). `tools/map_current.py` and the launch files use it.

| Item | What |
|---|---|
| `adopt(parent)` | the first move: a real `chunks/` to `chunks-0/` (approved: it was in use), the link made |
| `point(parent, name)` | the link at an approved `chunks-<n>`, swapped in one step |
| `linked(parent)`, `is_link`, `folders`, `listing` | what the link names; the numbered folders and what each holds |
| `approval(folder)`, `write_approval`, `is_approved`, `made_from(folder)` | `approval.yaml`; what a folder was made from (`edits.yaml`, else its newest `joined:`) |
| `prune(parent, keep)`, `remove(parent, name)` | never the linked folder |
| `resolve_for_readers(path)`, `resolve_tiles_path(path, strict)` | the link resolved once for a launch (a tiles folder or a layer in it: `.../chunks/ndt`); an unapproved `chunks-<n>` refused (`LinkError`; not `strict`: only the link) |
| `next_folder(parent)`, `write_made_from(folder, source, what)` | a writer's new `chunks-<n+1>` and its `edits.yaml` (`pixi run campus` once the link is there) |
| `vehicle.car_ndt_chunks(given, ndt_map)`, `CAR_TILES` | the car's `ndt_chunks:=`: empty and no `ndt_map:=`, the campus tiles' `ndt/` (`~/aav/maps/campus/chunks`), resolved; `off`: none |

### `aav_description.stacks` (no ROS): the league

`config/stacks.yaml`: each level's champion and challengers, and the stacks `best`, `ours`
and `car` (`docs/league.md`). `sim.launch.py stack:=` reads it; `DEFAULT = 'ours'` is
the simulator's stack since 14 Nov. `car.launch.py stack:=` reads it too: `CAR = 'car'`,
which copies ours' picks (`<<: *ours`; Ben, 13 Dec: "Car = ours").

| Item | What |
|---|---|
| `load(path=None)`, `check(league)` | the file, checked: every champion and every stack's pick is a level's option |
| `choices(league, stack)`, `switches(league, stack)` | each level's option; the launch switches they set |
| `resolve(league, stack, given, fallback, levels, car)` | the switches to use: each one given by hand, else the car file's (`car=`; a level typed by hand counts as typed), else the stack's, else its fallback. A switch not given is `CHOSEN` (empty): `sim.launch.py` declares them so |
| `describe(league, stack, levels)` | one line for the log (and the levels picked by hand) |
| `LEVEL_SWITCHES`, `picked(league, stack, levels)` | `pose`, `path`, `steer`, `lanes`: a level's own switch (`path:=hybrid`), over the stack's pick; `resolve` and `switches` take the same `levels` |

### `aav_description.car_file` (no ROS): the car file

`config/cars/real.yaml` and `virtual.yaml` (the digital twin, step 2;
`docs/designs/2026-12-03_digital-twin.md`, section 4): a car's name, colour, kind and
slots. `car.launch.py car_file:=` and `sim.launch.py car_file:=` read it.

| Item | What |
|---|---|
| `load(path)`, `parse(text)`, `default_path(kind)` | the file, checked: each slot's `part` in its `allowed`, a `switch`, `topics`; `launch:` (`<package>/<file>.launch.py`) on a virtual car; `stands: true` on a real car only; no safety lock (`LOCKS`) as a slot, no lock's switch (`LOCK_SWITCHES`) |
| `arguments(car)`, `value(slot, part)` | the switches the slots set (`values:` maps a part to its switch value: localization's `gps_ekf` is `ndt_ekf:=false`) |
| `resolve(typed, car, fallback)`, `layered(name, *layers)` | which wins, highest first: typed > car file > `setup:=` > `stack:=` (`stacks.resolve(car=)`, `setups.resolve(car=)` take the car file's layer) |
| `check_switches(args, settable, launch_file)` | a car file sets only a switch the launch declares empty |
| `stands_topics(car)` | the `stands: true` slots' topics (for the output mux, step 6) |
| `check_body(spec, physics)`, `check_physics(name)`, `body_path(car, car_path)`, `PHYSICS` | a virtual vehicle's `body:` and `physics:` (RavenBody step 5): ours `{vehicle: vehicle.yaml}` with `car_model` (the defaults); a robot `{urdf: <file>}` (from the car file's folder) with `diff_drive` or `drone`; refused on a real car |
| `check_component(slot, spec)`, `component_summary(component)` | a virtual sensor slot's `component:` (physics and sensor parts, step 1): `model` (`config/sensors/<model>.yaml`), `mount` (vehicle.yaml's link, always), `mount_error` (`xyz`, `rpy`, at most 0.5 m or rad each), `rate` (1-1000 Hz), `seed`, `noise` (the model's keys); refused on a real car |
| `sensor_params(car, profile, typed, typed_gps)`, `imu_relay_params(...)`, `check_profile(name)`, `typed_imu_model(configurations)`, `typed_gps_model(configurations)`, `gps_component(car)`, `gps_numbers(car, typed)` | `sensor_noise:=plain` (today's: `{'sensor_noise': 'plain'}` alone) or `measured`: `simulator`'s `imu_model.*`, `imu_rate`, `imu_seed`, `imu_mount_error_*`, and `sim_imu`'s `model_file`; the GPS's `gps_model.*`, `gps_rate`, `gps_seed`, `gps_mount_error_xyz` (step 2; none for `gps_part` world or off); which wins, highest first: `imu_model.<key>:=` / `gps_model.<key>:=` typed, the component's `noise:`, the model file |

| Slot | Switch | Part launch file |
|---|---|---|
| follower | `tracker` | `aav_navigation` `part_follower.launch.py` |
| gps (virtual) | `gps_part` (real, world, off) | `aav_sim_models` `part_gps.launch.py` |
| localization | `ndt_ekf` (auto, gps_ekf = false) | `aav_localization` `part_localization.launch.py` |
| imu (virtual) | `imu_part` (sim, off), with a `component:` | `aav_sim_models` `part_imu.launch.py` |
| lidar, radar (virtual) | `lidar`, `radar` (sim = true, off = false), with a `component:` | none: inside Ravensim (`INSIDE_RAVENSIM`) |
| wheels (virtual) | `wheels_part` (sim, ideal), with a `component:` | none: inside Ravensim |
| cameras (virtual) | `cameras` (sim = true, off = false), with a `component:` of `rate` (Hz, every camera) and `mount_error` by camera (RavenBody step 9; `check_camera_component`, `camera_args`: `sim_cameras`' `--camera-rate`, `--camera-mount-error`, under `sensor_noise:=measured`) | none: inside Ravensim |
| imu, gps, lidar (real) | `imu`, `gps`, `lidar` (real = true), `stands: true` | the car's drivers |

### `aav_description.sensor_models` (no ROS): sensor model files

`config/sensors/<name>.yaml`: one sensor type's noise, as densities (physics and sensor
parts, step 1). Since 17 Dec (RavenBody step 4) also `vlp16.yaml` (the lidar: range noise and
lost rays), `ti_iwr6843.yaml` (the radar: today's noise) and `wheel_encoder.yaml` (the counting
window and slip; the count is `vehicle.yaml`'s): `ray_numbers`, `wheels_numbers`, every number GUESS. `imu_yahboom.yaml` (densities: **measured** on the parked car, T6.5, 17 Dec, its `measured:` block every axis's Allan numbers; its start biases still GUESSES; [IMU noise](../../../docs/imu-noise.md)), `zed_f9r.yaml` (step 2: per fix, m; drift, sky rays, multipath, dropout) and `neo_m9n.yaml` (the car's receiver since 3 Dec; the virtual car's, at 10 Hz: its white noise and drift from the 4 Dec drive, its dropout off); **every other number in them is a GUESS**
until the stand recording (step 0) and an RTK drive, tagged so in the files.

| Item | What |
|---|---|
| `load(name_or_path)`, `config_path(name)`, `check_name(name)` | a model file, by its name or path |
| `imu_numbers(model, overrides)` | an IMU model's numbers, flat (`IMU_KEYS`: `gyro_white`, `gyro_bias_walk`, `gyro_bias_start`, `gyro_bias_gm_sigma`, `gyro_bias_gm_tau`, the same for `accel_`), each 0 to `MOST_IMU_NOISE` |
| `gps_numbers(model, overrides)` | a GPS model's numbers, flat (`GPS_KEYS`, and `sky_elevations` in rad from the file's degrees); not given: a perfect GPS |
| `imu_variances(numbers, rate)`, `per_reading(density, rate)` | a reading's variance at `rate` Hz (white² × rate + the start bias² + the Gauss-Markov sigma²): `sim_imu`'s covariances |

### `aav_description.setups` (no ROS): the simulator's named set-ups

A few of `sim.launch.py`'s switches under one name (wrap-up step 5), as `stacks` names
the algorithms. `pixi run virtualcar` passes `setup:=car`.

| Item | What |
|---|---|
| `SETUPS`, `names()`, `switches(setup)` | `car`: `world:=campus esp32:=true perception:=true detector_impl:=rust`, the virtual car (`world:=road` until 26 Nov); an unknown name is a ValueError |
| `resolve(setup, given)` | each switch given by hand, else the set-up's, else `FALLBACK` (`world:=empty esp32:=false perception:=false detector_impl:=rust`, the launch file's old defaults). Not given is `CHOSEN` (empty): `sim.launch.py` declares `world` and `esp32` so |
| `describe(setup, values)` | one line for the launch's log |

### `aav_description.adaptive_brake` (no ROS): a heavier car

After the speed loop, before the brake: more brake when the car slows less than the empty
car model says (`docs/stopping.md`, "A heavier car").

| Item | What |
|---|---|
| `BrakeLimits` (`from_vehicle(cfg)`) | `vehicle.yaml`'s `brake:`; `fraction(target)`, `touch_fraction`, `safe_max_fraction` |
| `AdaptiveBrakeConfig` | how fast it learns, the most it multiplies (3), the rise rate, what counts as high force |
| `AdaptiveBrake(car, limits, tuning)` | `update(throttle, brake, speed, dt)` → `BrakeOut` (brake, gain, effectiveness, capped, spent); `reset()` |

### URDF (`urdf/`)

`aav.urdf.xacro` builds `base_link`, `chassis`, four wheels with two steering joints,
and one link per sensor in `vehicle.yaml`. Gazebo's `aav.gazebo.xacro` and
`aav.sensors.gazebo.xacro` were removed with Gazebo (16 Nov); its `sim`, `lidar` and
`chase_camera` arguments on 20 Nov (TODO 241).

### Rust crates beside the package (no ROS, their own workspaces)

| Crate | What |
|---|---|
| [`car-model/`](./car-model/README.md) | the car model's Rust twin |
| [`car-fit/`](./car-fit/README.md) | fit the car from its data: Betsi's Allan maths and report (`car-fit allan`, `pixi run allan`; her Python until 19 Dec) and the springs, ported to Rust and matched to the Python's answers |
| [`map-chunks/`](./map-chunks/README.md) | the map in fixed 64 m chunks |
| [`lanelet-map/`](./lanelet-map/README.md) | Lanelet2 maps in Rust |
| [`map-tiles/`](./map-tiles/README.md) | RavenTiles with every layer: costmap, NDT, lanes, stop lines, objects per chunk; one reader (`docs/map-tiles.md`) |
| [`map-edit/`](./map-edit/README.md) | the map editor's edits, saves and layers (TODO 251) |
| [`map-edit-web/`](./map-edit-web/README.md) | the map editor's page in the browser, on `map-edit` |
| [`cloud-view/`](./cloud-view/README.md) | a `PointCloud2`'s bytes read by field name: one reader for every Rust crate (TODO 176) |

## Invariants

- One file holds every measurement. Never copy a number into another package.
- REP-103 and REP-105: metres, radians; x forward, y left, z up; positive steering = left.
- `base_link` is on the ground under the centre of the rear axle. Measure from there.
- `max_steering_angle` is the virtual centre wheel (bicycle model), as ego and the planner use.
- `firmware/spine`'s `spine-core` keeps copies of the steering limit and reverse speed.
  `test_vehicle.py` checks they match: change both together.
- `vehicle.py` has no ROS imports, except `config_path()` (ament_index); `car_model.py` has none.
- `car_model.py` and `car-model/` (Rust) give the same states: after changing either, run
  `python3 car-model/gen_vectors.py`, then both test suites.

## Side Effects

- `vehicle.py` reads `config/vehicle.yaml` from disk.
- The launch files start `robot_state_publisher` and `joint_state_publisher`.

## Verification

```sh
pixi run build && colcon test --packages-select aav_description && colcon test-result --verbose
```

`pixi run test` runs every package's tests. To see a change: the developer window's CAR tab (`pixi run dev-window --live` beside a sim).
