# aav_bringup

## Overview

Starts the whole stack. One launch file per **profile**: who plays the car (turtlesim,
Ravensim, the bench's stand-ins or the real car). Above the backend, every profile
runs the car's own nodes and configs. This package holds only launch files, machine
files and their settings: no nodes of its own.

## Interface

### Profiles

| Profile | Launch file | Command | Who plays the car | Source | Clock |
|---|---|---|---|---|---|
| turtle | `turtle.launch.py` | `pixi run turtle` | turtlesim (`aav_turtlesim`) | SIM | wall |
| sim | `sim.launch.py` | `pixi run virtualcar` (`setup:=car`: the campus, the ESP32 and the stop-sign detector, the virtual car; `pixi run virtualcar` its old name; the launch file alone: `world:=empty`) | Ravensim (`aav_simulator`, `aav_sim_cameras` and `aav_sim_models`; `simulator:=ravensim`, the only one since Gazebo went, 16 Nov); with `spine:=true`, `spine_bridge` + `spine_sim` in the loop | SIM | simulated |
| bench | `bench.launch.py` | `pixi run bench` | `spine_sim` and mock sensors (`aav_bench`, `aav_spine_sim`) | BENCH | wall |
| car | `car.launch.py machine:=<m>` | `pixi run car orin` | the real car: `legacy_uart_bridge` (`actuators:=uart`, today) or `spine_bridge` (`actuators:=can`) | REAL | wall |
| replay | `replay.launch.py` | `ros2 launch aav_bringup replay.launch.py` + `ros2 bag play` | nobody: it drives nothing | REPLAY | the bag's |

Two helpers:

| File | Does |
|---|---|
| `stack.launch.py target:=turtle\|ravensim\|bench\|car [source:=]` | one launch for every target; refuses a `source:=` that isn't the target's own |

Each launch file's docstring lists all its arguments. The common ones:

| Argument | Profiles | Does |
|---|---|---|
| `nav`, `teleop` | sim, bench | navigation (our stack), the joystick |
| `perception`, `lane`, `camera_obstacles` | sim, bench | the object detector and the stop-sign watcher; lane keeping; boxes into the costmap |
| `hud` | sim, bench | the HUD window (`aav_hud`, raylib); needs a screen |
| `io_mux_impl:=rust` | sim, car (the others pass it through) | which sensor mux and output mux: `aav_io_mux` (the default since 17 Nov; the Python, `aav_io_mux`'s, removed 22 Nov) |
| `reversing` | car, sim, bench | may navigation back up (at 0.5 m/s at most). `true` everywhere; on the car only where the lidar watches behind. Until the wheels tell direction (H5), the sign is the last command's |
| `max_speed`; `sim_speed` | car; sim | the top speed, m/s |
| `start_y` (m), `start_yaw` (rad); the car and sim also `start_x` | car, sim, bench | where the car starts in the map frame. `world:=campus` starts in lot P4 unless told otherwise |
| `arm` | sim (`spine:=true`), bench | `arm_when_open` arms the spine after 12 s |
| `pose`, `path`, `steer`, `lanes` | sim | one level's option by its name in `stacks.yaml` (`path:=hybrid`), over `stack:=`'s pick; a single switch given by hand still wins (`docs/league.md`) |
| `keeper` | sim | `true`: the parts keeper (`aav_parts`) starts the gps and follower parts and swaps them on `/system/swap_part`, a virtual car only (the digital twin, step 3); `web_parts`, `web_port`: the web page's Parts tab buttons and port |
| `stands_twin` | car, sim | the stands model (`aav_stands`, twin step 7), off by default. car: the car on its stands drives a twin on the campus (target stands; the IMU and GPS drivers off; the lidar through `lidar_merge`; NDT off). sim: the virtual check, Ravensim's car on its stands playing the real one (`tools/stands_check.py`), with `stands_publisher:=` |
| `watch`, `trace` | sim, car (and `navigation.launch.py` alone) | `watch:=true` (the default since 23 Dec; `false`: nothing set): every watched Rust node publishes `/system/<node>/health` once a second (`aav_watch`; SetParameter, the included files' nodes too; the detector, the camera streams and the parts keeper's parts by hand); `trace:=true` also writes each one's trace. Off by default: nothing is set. The safety locks aren't wired (the design's W10) |
| `watch_screens` | sim | screens whose heartbeat commands need, such as `dev_window,hw_panel`. A test: the real car refuses it (`docs/simulation.md`) |

### Machine files (`config/machines/`)

`car.launch.py` reads `<machine>.yaml`: which **parts** run on that computer, and the
detector's and camera streams' settings. Arguments win over the file (`gps:=false`,
`lidar:=false`).

| Machine | Runs |
|---|---|
| `orin` | description, mux, ego, scripted, drive_to_point, sensors, lidar, camera_stream, detector (Rust, on the streams' pictures, 17 Dec), stop_signs, localization, navigation, spine |
| `motor_pi` | `legacy_uart` only: the Pi wired to the ESP32's UART |
| `motor_pi_alone` | the first moves: mux, ego, stop_signs, teleop and `legacy_uart`, all on the Motor Pi, so the heartbeat is made there. Never with `car orin` too (docs/car-day.md, A9b) |
| `laptop` | teleop (its detector off since 17 Dec: it read JPEG over WiFi, which only the removed Python detector could) |
| `laptop_orin` | the laptop in the Orin's place: mux, ego, stop_signs and teleop, so the heartbeat is made on the laptop and crosses the WiFi; the Motor Pi runs `car motor_pi`. The hardware screen beside it. Never with `car orin` or `motor_pi_alone` too (docs/esp32-safety.md, section 7) |
| `orin_sensors` | the Orin as eyes only, beside `laptop_orin`: description, lidar, camera_stream (no detector), localization. Decides nothing: for recording a drive by hand |
| `all` | everything on one computer |

The parts are listed in `PARTS` in `car.launch.py` and its docstring.

### Other files

| File | Holds |
|---|---|

## Invariants

- **Exactly one backend** runs at a time. `stack.launch.py` checks `source:=` against
  the target (`aav_io_mux.provenance.choose`); the sensor and output muxes check again
  while it runs.
- The real car runs only on REAL data; a simulator never drives on real sensors.
- Stand-ins (`turtle`, `sim`, `bench`) run through `tools/ros.sh --local`,
  so they never reach a real car on the network. `pixi run car` does not.
- Car measurements come from `aav_description`'s `vehicle.load()`. Never copy a number
  into a launch file.
- Included launch files share their arguments, so pass every one. That is why
  the HUD's arguments start with `hud_`.
- `legacy_encoder` and `spine` never run together: two `/vehicle/odom` publishers stop
  the output mux.
- A part that can't run here (no PyTorch, no model, no usb_cam) is skipped with a warning.
- Only stand-ins arm the spine themselves, and only once the output mux says OPEN. On
  the car, a person arms.
- Every machine uses the same `ROS_DOMAIN_ID` (docs/platforms.md).

## Side Effects

- Spawns every node of the chosen profile, as child processes.
- `car`: opens the real devices through their drivers (serial, CAN, USB, UDP).
- `replay`: publishes `/system/source` (REPLAY), latched, as the node `replay_source`.

## Verification

```sh
pixi run build && colcon test --packages-select aav_bringup && colcon test-result --verbose
```

The tests (`test/`) load each launch file and check what it starts; `test_rust_overrides.py`
starts ego, the legacy bridge and the output mux and reads launch's values back. `pixi run test`
runs every package's tests. Against a running profile: `pixi run check <profile>`,
`pixi run bench-check`, `pixi run sim-check`.
