# The code map

Where the code is: **read this to find code; don't search the tree.** One line
per package, by area. Written by `tools/codemap.py` (`tools/test.sh` checks it is
current): after adding, moving or removing a package, run
`python3 tools/codemap.py > docs/codemap.md`.

| Column | Means |
|---|---|
| Logic | the maths, no ROS: a Rust crate, or the Python modules |
| Node | the ROS process: a `*-node` crate, or a Python file with `main()` |
| Tests, Config | the folders, in the package |

## ros/sensors

| Package | Language | What | Logic | Node | Tests | Config |
|---|---|---|---|---|---|---|
| [aav_battery_victron](../ros/sensors/aav_battery_victron/README.md) | Rust | battery_monitor in Rust (rclrs) | `crates/vedirect` | `crates/battery-node` | `test/` | - |
| [aav_camera_stream](../ros/sensors/aav_camera_stream/README.md) | Rust | camera_stream in Rust (rclrs), the only one since 17 Dec 2026 (the Python, aav_camera_stream_py, removed) | `crates/stream-core`, `aav_camera_stream/(6 modules)` | `crates/stream-node` | `test/` | `config/`, `launch/` |
| [aav_imu_yahboom](../ros/sensors/aav_imu_yahboom/README.md) | Rust | imu_node in Rust (rclrs) | `crates/yahboom-protocol` | `crates/imu-node` | - | - |
| [aav_ntrip](../ros/sensors/aav_ntrip/README.md) | Rust | ntrip_client in Rust (rclrs) | `crates/ntrip-core` | `crates/ntrip-node` | `test/` | `config/` |
| [aav_radar_ti](../ros/sensors/aav_radar_ti/README.md) | Rust | pcl_pub in Rust (rclrs) | `crates/ti-mmwave` | `crates/radar-node` | `test/` | - |
| [aav_sensors](../ros/sensors/aav_sensors/README.md) | launch, config | Sensor configuration and launch | - | - | - | `config/`, `launch/` |

## ros/perception

| Package | Language | What | Logic | Node | Tests | Config |
|---|---|---|---|---|---|---|
| [aav_camera_obstacles](../ros/perception/aav_camera_obstacles/README.md) | Rust | camera_obstacles in Rust (rclrs) | `crates/ground-core` | `crates/camera-obstacles-node` | `test/` | `config/` |
| [aav_detector](../ros/perception/aav_detector/README.md) | Rust | The object detector in Rust (rclrs), the only one since 17 Dec 2026 (the Python, aav_detector_py, removed) | `crates/detector-core`, `crates/onnx-session` | `crates/detector-node` | `test/` | `launch/` |
| [aav_lane_finder](../ros/perception/aav_lane_finder/README.md) | Rust | lane_finder in Rust (rclrs) | `crates/lane-core`, `aav_lane_finder/(2 modules)` | `crates/lane-node` | `test/` | `config/`, `launch/` |
| [aav_lane_finder_learned](../ros/perception/aav_lane_finder_learned/README.md) | Rust | The learned lane_finder (TODO 262b), a challenger (lane_finder_impl:=learned) | `crates/ufld-core` | `crates/ufld-node` | `test/` | - |
| [aav_lane_geometry](../ros/perception/aav_lane_geometry/README.md) | messages | The LaneGeometry message | - | - | - | - |
| [aav_lidar](../ros/perception/aav_lidar/README.md) | Rust | lidar_scan in Rust (rclrs) | `crates/lidar-scan`, `aav_lidar/(2 modules)` | `crates/lidar-scan-node` | `test/` | - |
| [aav_lidar_group](../ros/perception/aav_lidar_group/README.md) | Rust | lidar_group (Rust, rclrs) | `crates/lidar-group-core` | `crates/lidar-group-node` | `test/` | - |
| [aav_radar_clusters](../ros/perception/aav_radar_clusters/README.md) | Rust | radar_clusters in Rust (rclrs) | `crates/radar-clustering` | `crates/clusters-node` | `test/` | `launch/` |
| [aav_stop_sign](../ros/perception/aav_stop_sign/README.md) | Rust | stop_sign_watcher in Rust (rclrs) | `crates/stop-sign-core`, `aav_stop_sign/(2 modules)` | `crates/stop-sign-node` | `test/` | - |
| [aav_things](../ros/perception/aav_things/README.md) | Rust | things in Rust (rclrs) | `crates/scene-core`, `crates/things-core` | `crates/things-node` | `test/` | `config/` |
| [aav_voxel_map](../ros/perception/aav_voxel_map/README.md) | Rust | voxel_map in Rust (rclrs), the simulator's default, the car's challenger (TODO 22, voxel_map:=) | `crates/voxel-map-core`, `crates/voxel-place` | `crates/voxel-map-node` | `test/` | `launch/` |
| [aav_voxels](../ros/perception/aav_voxels/README.md) | Rust | voxels in Rust (rclrs) | `crates/voxels` | `crates/voxels-node` | `test/` | - |

## ros/pose

| Package | Language | What | Logic | Node | Tests | Config |
|---|---|---|---|---|---|---|
| [aav_amcl](../ros/pose/aav_amcl/README.md) | Rust | AMCL in Rust (rclrs), in stock nav2_amcl's place (amcl_impl:=rust, the default) | `crates/amcl-core` | `crates/amcl-node` | `test/` | - |
| [aav_gps_guard](../ros/pose/aav_gps_guard/README.md) | Rust | gps_guard, in Rust (rclrs) | `crates/gps-guard-core` | `crates/gps-guard-node` | `test/` | - |
| [aav_gps_heading](../ros/pose/aav_gps_heading/README.md) | Rust | gps_heading in Rust (rclrs) | `crates/gps-heading-core` | `crates/gps-heading-node` | `test/` | - |
| [aav_lane_pose](../ros/pose/aav_lane_pose/README.md) | Rust | lane_pose in Rust (rclrs) | `crates/lane-fix` | `crates/lane-pose-node` | `test/` | - |
| [aav_level_body](../ros/pose/aav_level_body/README.md) | Rust | level_body in Rust (rclrs), TODO 5c | `crates/level-core` | `crates/level-node` | `test/` | - |
| [aav_localization](../ros/pose/aav_localization/README.md) | launch, config | robot_localization configuration | - | - | - | `config/`, `launch/` |
| [aav_localization_health](../ros/pose/aav_localization_health/README.md) | Rust | localization_health in Rust (rclrs) | `crates/health-core` | `crates/health-node` | `test/` | `config/` |
| [aav_ndt](../ros/pose/aav_ndt/README.md) | Rust | NDT in Rust (rclrs), a trial | `crates/ndt-core` | `crates/ndt-node` | `test/` | `config/`, `launch/` |
| [aav_pose_check](../ros/pose/aav_pose_check/README.md) | Rust | pose_check (Rust, rclrs), a challenger (TODO 210, pose_source:=ndt) | `crates/pose-check-core` | `crates/pose-check-node` | `test/` | `config/` |

## ros/plan

| Package | Language | What | Logic | Node | Tests | Config |
|---|---|---|---|---|---|---|
| [aav_behaviour](../ros/plan/aav_behaviour/README.md) | Rust | The behaviour planner in Rust (rclrs) | `crates/behaviour-core` | `crates/behaviour-node` | `test/` | - |
| [aav_costmap](../ros/plan/aav_costmap/README.md) | Rust | Our own costmap in Rust (rclrs) | `crates/costmap` | `crates/costmap-node` | - | - |
| [aav_nav_group](../ros/plan/aav_nav_group/README.md) | Rust | The navigation group (TODO 23, nav_group:=true, the default in sim.launch.py and car.launch.py since 15 Dec) | `crates/nav-group-core` | `crates/nav-group-node` | `test/` | - |
| [aav_navigation](../ros/plan/aav_navigation/README.md) | launch, config | Navigation as a driver | - | - | `test/` | `config/`, `launch/` |
| [aav_navigator](../ros/plan/aav_navigator/README.md) | Rust | Our own navigator in Rust (rclrs) | `crates/navigator` | `crates/navigator-node` | `test/` | - |
| [aav_planner](../ros/plan/aav_planner/README.md) | Rust | Our own path planner in Rust (rclrs) | `crates/lattice-planner` | `crates/planner-node` | - | - |
| [aav_routes](../ros/plan/aav_routes/README.md) | Rust | Street routes, for real streets later (the lot first) | `crates/route-core`, `aav_routes/(3 modules)` | `crates/router-node` | `test/` | `config/`, `launch/` |

## ros/control

| Package | Language | What | Logic | Node | Tests | Config |
|---|---|---|---|---|---|---|
| [aav_ego](../ros/control/aav_ego/README.md) | Rust | ego and look_ahead in Rust (rclrs), one process with both nodes | `crates/ego-core`, `aav_ego/(9 modules)` | `crates/ego-node` | `test/` | `config/`, `launch/` |
| [aav_mpc](../ros/control/aav_mpc/README.md) | Rust | mpc in Rust (rclrs) | `crates/follow-core`, `crates/mpc-core` | `crates/mpc-node` | `test/` | `config/` |
| [aav_smoother](../ros/control/aav_smoother/README.md) | Rust | Our own velocity smoother in Rust (rclrs), for a car | `crates/car-smoother` | `crates/smoother-node` | - | - |

## ros/safety

| Package | Language | What | Logic | Node | Tests | Config |
|---|---|---|---|---|---|---|
| [aav_command_mux](../ros/safety/aav_command_mux/README.md) | launch, config | Configuration and launch for twist_mux | - | - | `test/` | `config/`, `launch/` |
| [aav_io_mux](../ros/safety/aav_io_mux/README.md) | Rust | The sensor mux and the output mux in Rust (rclrs) | `crates/io-mux-core`, `aav_io_mux/(4 modules)` | `crates/io-mux-node` | `test/` | `launch/` |
| [aav_joy_alive](../ros/safety/aav_joy_alive/README.md) | Rust | joy_alive in Rust (rclrs) | `crates/joy-alive-core` | `crates/joy-alive-node` | - | - |
| [aav_mux_state](../ros/safety/aav_mux_state/README.md) | Rust | command_mux_state (Rust, rclrs) | `crates/mux-state-core` | `crates/mux-state-node` | - | - |
| [aav_safety](../ros/safety/aav_safety/README.md) | Rust | The geofence, the stop hold and the goal leash in Rust (rclrs) | `crates/safety-core`, `aav_safety/(6 modules)` | `crates/safety-node` | `test/` | `config/`, `launch/` |
| [aav_self_test](../ros/safety/aav_self_test/README.md) | Rust | The boot self-test in Rust (rclrs), TODO 255 | `crates/self-test-core` | `crates/self-test-node` | `test/` | `launch/` |
| [aav_stop_zone](../ros/safety/aav_stop_zone/README.md) | Rust | The stop zone in Rust (rclrs) | `crates/stop-zone` | `crates/stop-zone-node` | `test/` | - |
| [aav_watchdog](../ros/safety/aav_watchdog/README.md) | Rust | The sensor watchdog in Rust (rclrs) | `crates/watchdog-core` | `crates/watchdog-node` | `test/` | - |

## ros/spine

| Package | Language | What | Logic | Node | Tests | Config |
|---|---|---|---|---|---|---|
| [aav_legacy](../ros/spine/aav_legacy/README.md) | Rust | legacy_uart_bridge in Rust (rclrs) | `crates/legacy-bridge`, `aav_legacy/(6 modules)` | `crates/legacy-node` | `test/` | `config/`, `launch/` |
| [aav_spine](../ros/spine/aav_spine/README.md) | Rust | spine_bridge in Rust (rclrs) | `crates/spine-bridge` | `crates/bridge-node` | - | - |
| [aav_spine_py](../ros/spine/aav_spine_py/README.md) | Python | Backend for the real car on the CAN spine | `aav_spine_py/(5 modules)` | `aav_spine_py/spine_bridge.py` | `test/` | `config/`, `launch/` |

## ros/inputs

| Package | Language | What | Logic | Node | Tests | Config |
|---|---|---|---|---|---|---|
| [aav_actuator_tests](../ros/inputs/aav_actuator_tests/README.md) | Python | The actuator tests (docs/tests.md stages 3 and 4) | `aav_actuator_tests/(11 modules)` | `aav_actuator_tests/actuator_test.py`, `aav_actuator_tests/car_test_node.py`, `aav_actuator_tests/hallway.py` | `test/` | - |
| [aav_drive_to_point](../ros/inputs/aav_drive_to_point/README.md) | Rust | point_driver and drive_to_point in Rust (rclrs) | `crates/point-core`, `aav_drive_to_point/(5 modules)` | `crates/point-node` | `test/` | `config/`, `launch/` |
| [aav_joy_teleop](../ros/inputs/aav_joy_teleop/README.md) | Rust | The joystick as an Ackermann driver in Rust (rclrs), a challenger to stock teleop_twist_joy | `crates/joy-teleop-core` | `crates/joy-teleop-node` | - | - |
| [aav_language](../ros/inputs/aav_language/README.md) | Python | Plain-English driving | `aav_language/(9 modules)` | `aav_language/agent.py`, `aav_language/drive_server.py`, `aav_language/run_eval.py` | `test/` | - |
| [aav_rc](../ros/inputs/aav_rc/README.md) | Rust | rc_driver in Rust (rclrs), and its launch file (rc.launch.py | `crates/rc-core` | `crates/rc-node` | - | `launch/` |
| [aav_scripted](../ros/inputs/aav_scripted/README.md) | Rust | Scripted driver in Rust (rclrs) | `crates/scripted-core`, `aav_scripted/speed_profile.py` | `crates/scripted-node` | `test/` | `config/`, `launch/` |
| [aav_teleop](../ros/inputs/aav_teleop/README.md) | launch, config | Human drivers | - | - | `test/` | `config/`, `launch/` |

## ros/sim

| Package | Language | What | Logic | Node | Tests | Config |
|---|---|---|---|---|---|---|
| [aav_bench](../ros/sim/aav_bench/README.md) | Python | Bench mode's pretend sensors | `aav_bench/(4 modules)` | - | `test/` | `config/` |
| [aav_drone](../ros/sim/aav_drone/README.md) | Rust | The virtual drone's eyes and its landing (Rust, rclrs) | `crates/drone-core` | `crates/drone-node` | - | - |
| [aav_ghost](../ros/sim/aav_ghost/README.md) | Rust | Ghost obstacles | `crates/ghost-core` | `crates/ghost-node` | `test/` | `config/` |
| [aav_peer](../ros/sim/aav_peer/README.md) | Rust | The peer-to-peer world (docs/designs/2026-12-14_p2p-world.md | `crates/peer-core` | `crates/peer-node` | `test/` | `launch/` |
| [aav_sim_cameras](../ros/sim/aav_sim_cameras/README.md) | Rust | The simulator's cameras | `crates/camera-core`, `crates/sky-look`, `crates/world-look` | - | `tests/` | `config/` |
| [aav_sim_models](../ros/sim/aav_sim_models/README.md) | Python | Ravensim's Python side (Ravensim | `aav_sim_models/(5 modules)` | `aav_sim_models/truth_localizer.py` | `test/` | `launch/` |
| [aav_sim_nodes](../ros/sim/aav_sim_nodes/README.md) | Rust | Ravensim's car and sensor nodes in Rust (rclrs), one process each, as on the car | `crates/sim-parts` | `crates/sim-node` | `test/` | - |
| [aav_simulator](../ros/sim/aav_simulator/README.md) | Rust | Ravensim, our own simulator, in Rust (rclrs) | `crates/sim-core` | `crates/sim-node` | - | - |
| [aav_spine_sim](../ros/sim/aav_spine_sim/README.md) | Rust | spine_sim, for bench mode | `crates/bench-car`, `crates/spine-sim`, `crates/virtual-esp32` | - | - | `launch/` |
| [aav_stands](../ros/sim/aav_stands/README.md) | Rust | The stands model (the digital twin, step 7, G5 | `crates/stands-core` | `crates/stands-node` | `test/` | `config/`, `launch/` |
| [aav_turtlesim](../ros/sim/aav_turtlesim/README.md) | Python | Backend that drives turtlesim like a car (bicycle model) and reports its speed as /vehicle/odom | - | `aav_turtlesim/turtlesim_adapter.py` | - | `launch/` |

## ros/hud

| Package | Language | What | Logic | Node | Tests | Config |
|---|---|---|---|---|---|---|
| [aav_hud](../ros/hud/aav_hud/README.md) | Rust | hud | `crates/debug-app`, `crates/debug-core`, `crates/hud-app`, `crates/hud-core`, `crates/map-app`, `crates/map-core`, `crates/panel-app`, `crates/panel-core`, `crates/panel-feed`, `crates/results-core`, `crates/rl-state`, `crates/views-wire`, `crates/web-app` | - | `test/` | `config/`, `launch/` |

## ros/view

| Package | Language | What | Logic | Node | Tests | Config |
|---|---|---|---|---|---|---|
| [aav_dev_window](../ros/view/aav_dev_window/README.md) | Rust | The developer window, as a test of Bevy | `crates/feed-ros`, `crates/ladder-core`, `crates/nav-core`, `crates/world-view` | - | - | `config/` |
| [aav_web_views](../ros/view/aav_web_views/README.md) | Rust | The views in a browser | `src` | - | - | - |
| [aav_world](../ros/view/aav_world/README.md) | Rust |  | `crates/world-app`, `crates/world-core`, `crates/world-ros` | - | - | - |

## ros/bringup

| Package | Language | What | Logic | Node | Tests | Config |
|---|---|---|---|---|---|---|
| [aav_bringup](../ros/bringup/aav_bringup/README.md) | launch, config | Start the whole stack | - | - | `test/` | `config/`, `launch/` |
| [aav_description](../ros/bringup/aav_description/README.md) | launch, config | The car's measurements (config/vehicle.yaml), its URDF, launch files to publish and view its frames, and a... | `aav_description/(16 modules)` | `aav_description/place.py` | `test/` | `config/`, `launch/` |
| [aav_parts](../ros/bringup/aav_parts/README.md) | Rust | car_announcer, who this car is (Rust, rclrs) | `crates/parts-core` | `crates/parts-node` | - | - |
| [aav_run_info](../ros/bringup/aav_run_info/README.md) | Rust | run_info in Rust (rclrs | `crates/run-info-core` | `crates/run-info-node` | - | - |
| [aav_watch](../ros/bringup/aav_watch/README.md) | Rust | Rust ROS nodes watching themselves (0.9) | `crates/car-timer`, `crates/map-loaded`, `crates/watch-core`, `crates/watch-rclrs`, `crates/watch-trace` | - | - | - |

## ros/interfaces

| Package | Language | What | Logic | Node | Tests | Config |
|---|---|---|---|---|---|---|
| [aav_interfaces](../ros/interfaces/aav_interfaces/README.md) | messages | AAV message and action definitions | - | - | - | - |

## firmware/spine/crates (Rust, `no_std` where it runs on a board)

| Crate | What |
|---|---|
| `aav-inputs` | Clean digital inputs for every board |
| `ad5311` | The throttle DAC |
| `adaptive-brake` | The adaptive brake |
| `app-update` | The checks around a firmware update over WiFi (the ESP32's wifi-update) |
| `bench-core` | The ESP32 page's bench |
| `hd44780` | A character LCD with an HD44780 controller (16x2, 20x4), on six GPIO pins in 4-bit mode, write only |
| `ibus` | The FlySky iBUS protocol from the RC receiver |
| `jrk-g2` | Pololu Jrk G2 motor controller over I2C |
| `legacy-link` | The 2025-26 UART link from the Motor-Pi to the ESP32 |
| `mcp2515` | The Microchip MCP2515 CAN controller over SPI |
| `pca9555` | The PCA9555 16-bit I/O expander on I2C |
| `sentinel` | The status display's logic (the 2025-26 AAV_sentinel Pico 2) |
| `spine-board` | The glue between spine-core and the car's devices, for any board |
| `spine-core` | Hardware-independent spine logic |
| `status-lines` | The ESP32's JSON status lines (firmware/status) |
| `wheel-core` | The wheel nodes' logic, for any board |
| `wheel-encoder` | The wheel's two spoke sensors, counted the 2025-26 way, and the wheel encoder's UDP packet to the Motor Pi |

## Elsewhere

| Folder | Holds |
|---|---|
| `firmware/can/` | `aav.dbc`, the CAN contract, and its shared test vectors |
| `firmware/legacy/` | the 2025-26 ESP32 firmware, kept to compare; the Rust one is on the car since 28 Nov (#52) |
| `firmware/status/`, `firmware/udp/` | the boards' status lines; the wheel encoder's UDP vectors |
| `tools/` | scripts and checks (`pixi run ...`); their tests in `tools/tests/` |
| `docs/` | the guide; `interfaces.yaml` is the topic contract |
| `maps/`, `models/` | maps and trained models (most made, not kept in git) |
| `ros/bringup/aav_description/map-chunks/`, `map-tiles/`, `lanelet-map/`, `map-edit/`, `map-edit-web/` | the map crates (Rust, no ROS): 64 m chunks; every layer of a tile and its reader (`docs/map-tiles.md`); Lanelet2; the map editor's logic, and its page |
