# Python and Rust (and the C++ we don't write)

New ROS nodes are Rust (Ben, 16 Nov: "lets remove python were possible. I trust rust more
then python"); the older ones are Python, and the firmware and hardware drivers are Rust. The C++ we
inherited is now Rust (Ben, 10 and 15 Oct): none of our ROS code is C++. Only today's
ESP32 firmware still is, and the hardware lead's wheel-sensor Arduino (Ben, 23 Oct). ROS 2 lets each program pick its own language, because
programs only meet through messages.

## How languages fit into ROS 2

![How the languages stack up](img/languages.svg)

- Every node is its own program, so a Python node and a C++ node talk without knowing it.
- Each `.msg` file is generated into Python, C++ and Rust, so every language sees the
  same types.
- The client libraries all wrap one C core, `rcl`, so they behave the same.

## What we use, and where

| Code | Language | Why |
|---|---|---|
| New ROS nodes | Rust (`rclrs`) | Ben, 16 Nov: "I trust rust more then python". Exceptions: ML on the GPU (train in PyTorch; inference later through ONNX), launch files, tools and tests |
| ego + look_ahead, behaviour, the sensor watchdog, localization_health | Rust (`rclrs`): `aav_ego`, `aav_behaviour`, `aav_watchdog`, `aav_localization_health` | Ports of the Python nodes, the same answers. The default on the car and in the simulator since 16 Nov (Ben). The only ones: the Python behaviour, watchdog and localization_health removed 20 Nov, the Python ego and look_ahead 22 Nov (ego's maths stays in `aav_ego`) |
| The sensor mux and the output mux, `aav_io_mux` | Rust (`rclrs`) | Ports of `aav_io_mux`'s nodes (Ben, 17 Nov: "Rust tomorrow"): the same answers, step by step. The only ones: the Python nodes removed 22 Nov (their rules stay in `aav_io_mux`, the yardstick) |
| The point driver and its client, `aav_drive_to_point`; arm_when_open (`aav_spine`) | Rust (`rclrs`) | Ports of `aav_drive_to_point`'s two nodes and `aav_spine_py`'s `arm_when_open` (18 Nov): the same answers, drive for drive. The only ones: the Python nodes removed 22 Nov (`aav_drive_to_point` keeps its maths, launch file and config) |
| The ESP32's UART bridge and rc_driver, `aav_legacy`, `aav_rc` | Rust (`rclrs`) | Ports of `legacy_uart_bridge` and `rc_driver` (Ben, 17 Nov: "Rust tomorrow"): the same frames, byte for byte, packed by the firmware's own `legacy-link`. The only ones: `rc_driver`'s Python went 15 Dec, the bridge's 17 Dec |
| `joy_alive`, the stop-sign watcher, `aav_joy_alive`, `aav_stop_sign` | Rust (`rclrs`) | Ports (Ben, 17 Nov: "I don't think we want to do this again later"): the same answers on shared vectors. The only ones: the Python joy_alive removed 20 Nov, the Python stop-sign watcher 22 Nov (its rules, `stop_sign.py`, stay in `aav_detector_py`) |
| The geofence, the stop hold, the goal leash, `aav_safety` | Rust (`rclrs`) | Ports of `aav_safety`'s three nodes (batch 7, 19 Nov): the Python's answers on shared vectors, to the bit. The only ones; the Python nodes removed 20 Nov |
| The GPS heading, `aav_gps_heading` | Rust (`rclrs`) | A port of `aav_gps_heading` (batch 7, 19 Nov): `course.py`'s answers to the bit on 4,000 cases. The default; the Python removed 20 Nov |
| The lane pose, `aav_lane_pose` | Rust (`rclrs`) | A port of `aav_lane_pose_py` (13 Dec): `lane_fix.py`'s answers on shared vectors, every gate. The only one: the Python went 15 Dec |
| The lane finder, `aav_lane_finder` | Rust (`rclrs`), no OpenCV | A port of `aav_lane_finder` (18 Nov): the Python's lanes on 45 pictures; 3.7 % of a core against 17.4 %. The only classic one: the Python node removed 22 Nov (its maths stays in `aav_lane_finder`, the yardstick) |
| The camera stream, `aav_camera_stream` | Rust (`rclrs`) | A port of `aav_camera_stream_py` (18 Nov); the only one since 17 Dec (the Python removed, tag `save/camera-stream-detector-py-2026-12-17`). It runs no model: the detector (`aav_detector`, Rust) reads its pictures |
| AMCL, `aav_amcl` | Rust (`rclrs`) | A port of Nav2's `nav2_amcl`, its last node (18 Nov, TODO 231): a tie with stock on the lot. The only one; stock `nav2_amcl` removed 20 Nov (TODO 232) |
| Our older ROS nodes: drivers, bridges, adapters | Python | Glue that runs 50 times a second or less. Ported to Rust where possible (Ben, 16 Nov) |
| Launch files | Python | That's how ROS 2 launch works |
| Stock packages: the EKFs, twist_mux (Nav2 until 17 Nov) | C++ | Not ours: we only configure them |
| The IMU driver, `aav_imu_yahboom` | Rust (`rclrs`) | Ben's rewrite of the 2025-26 C++ driver, which it replaced on 11 Oct |
| The radar clustering, `aav_radar_clusters` | Rust (`rclrs`) | A rewrite of the 2025-26 C++ node, which it replaced on 15 Oct |
| The lidar's cubes, `aav_voxels` | Rust (`rclrs`) | A port of `aav_voxels_py`' Python node (TODO 185, 15 Nov): the same cubes, 8 times faster. The default since 9 Dec (Ben: "we already have it"); the only one now |
| The flat scan and the things, `aav_lidar`, `aav_things` | Rust (`rclrs`) | Ports of `aav_lidar`'s and `aav_things`' Python nodes (TODO 185, 17 Nov): the same scan and things, at a third and a fifth of the CPU. The only ones, in the simulator and on the car: the Python things removed 20 Nov, the Python `lidar_scan` 22 Nov (`aav_lidar` keeps `scan.py` and `ground.py`) |
| The CAN bridge, `aav_spine` | Rust (`rclrs`) | A port of `aav_spine_py`'s Python node (T1.8), on the firmware's own CAN code. The default since 23 Oct; the Python one stays until the Rust one has run on the car (no record of that yet) |
| The spine firmware, `firmware/spine` | Rust, `no_std` | Memory-safe, and its logic is tested on a laptop |
| The in-car HUD and the map window, `aav_hud` | Rust (`rclrs`, raylib) | One program that is also its ROS node (Ben, 11 Oct). They stay raylib, on the Pi (Ben, 5 Nov) |
| Screens on a laptop or desktop: the developer window (`aav_dev_window`), our simulator's cameras | Rust (Bevy) | Bevy only off the car: the Orin runs no graphics and no simulator (Ben, 5 Nov) |
| Our navigation (costmap, planner, navigator, smoother, the MPC, stop zone) and our simulator | Rust (`rclrs`) | Where Rust pays off; each replaced Nav2's or Gazebo's part once it won |
| Bench mode's spine, `aav_spine_sim` | Rust (`rclrs`) | Runs `spine-core` itself on the CAN frames |
| Today's ESP32 firmware | C++ (Arduino, PlatformIO) | Inherited. Its Rust version (`boards/esp32-umod`) replaces it once flashed and proven: [Firmware](firmware.md) says where that stands |
| The wheel sensors' Arduino | C++ (Arduino) | The hardware lead's board: it sends CAN 0x200/0x201 (the exception in CLAUDE.md) |
| The wheel encoder and status display Pico 2s | Rust, Embassy | Rewrites of the 2025-26 C++, 15 Oct; not yet flashed |

## Is C++ too risky?

Memory bugs and crashes are a fair worry with C++. In this stack:
- The C++ we run is almost all stock packages that thousands of robots use. We wrote none
  of it.
- Our own code is Python and Rust, and both are memory-safe. The inherited C++ is now
  Rust; only today's ESP32 firmware is still C++, until its Rust version replaces it (and the
  hardware lead's Arduino).
- Each node is a separate process. A crash takes down one node, not the whole system.
- Safety never rests on one program: ego's timeout and the spine's watchdog stop the car
  if a node dies.

## What if everything were Rust?

| You'd get | You'd give up |
|---|---|
| Memory safety and speed in every node | Official support: `rclpy` and `rclcpp` are official; `rclrs` is a community project |
| One language from the firmware up | Examples: most ROS answers and tutorials are Python or C++ |
| Cargo, and its tooling | Simple builds: colcon needs a cargo plugin, and builds get slower |
| | Nothing in robot_localization or twist_mux: they stay C++, and we only configure them |
| | Launch files: they stay Python |
| | An easy hand-over: the 2027-28 team has to know Rust |

Where Rust stands (written October 2026):
- **Message crates ship with Jazzy.** Our Pixi install already has them, for example
  `share/sensor_msgs/rust/`.
- **`rclrs`**, the library for writing nodes, comes from crates.io and is still 0.x (since
  20 Dec with one fix from Ben's fork: "rclrs from Ben's fork", below).
- **It works here.** The IMU driver (`aav_imu_yahboom`), the radar clustering, the CAN
  bridge (`aav_spine`) and the HUD are `rclrs` nodes, built by colcon. A first
  example, `examples/rust-listener`, showed it in October; it was removed on 26 Oct,
  once these real nodes showed the same.

**After adding a message type: `library not found for -l<package>__rosidl_typesupport_c`.**
Seen 14 Nov, when `RoadAhead` was added. rclrs's build script finds the libraries' folders
once and keeps them until `ROS_DISTRO` changes; `ros-env` looks again whenever the messages
change. So an old build folder links a message package without its folder. A fresh build
(CI) never sees it. On your laptop, clear rclrs's kept answer and build again:

```sh
rm -rf build/*/target/release/build/rclrs-* build/*/target/release/.fingerprint/rclrs-*
pixi run build
```

## Rust's version

Two Rusts, each pinned in one place:

| Rust | Version | Pinned in | Builds |
|---|---|---|---|
| Pixi's (conda-forge) | **1.100.1** (since 20 Dec; 1.98.1 before) | `pixi.toml`: `rust` and every `rust-std-*` | the ROS nodes, the tools, the Pico 2 boards, the views in a browser |
| Espressif's Xtensa Rust | **1.100.0.0**, toolchain `esp-1.100.0.0` (since 20 Dec; `esp` 1.97.0.0 before) | `tools/esp32.sh` and the board's `rust-toolchain.toml` | the ESP32 board only (`pixi run esp tools` installs it) |

**What moved on 20 Dec** (Ben, 19 Dec: a quiet lab and sim period):

| What | Before | After |
|---|---|---|
| criterion (`pixi run benchmark`) | 0.7 | 0.8 |
| esp-hal, and its release train (`esp-rtos`, `esp-radio`...) | 1.2.2 | 1.3.0: **QEMU only so far; bench-test it on the board before it goes on the car** |
| Every `Cargo.lock` | | `cargo update` within each crate's version range; rclrs stays at the fork's rev |
| Clippy's new finds | | fixed the Rust way: an iterator for an index loop, a dependency only ROS needs made optional |
| The benchmarks | | the same within 2.5 % (38 of them, 20 Dec, Ben's Mac) |

## rclrs from Ben's fork

**Since 20 Dec, every Rust package builds rclrs 0.8.0 plus one fix**, from Ben's fork,
until ros2-rust releases it.

| | |
|---|---|
| The bug | `rcl_wait` can wake up and say "timeout" when no timeout was asked for. rclrs 0.8.0 then ends the spin: the node stops serving, with nothing in its log (ros2-rust issue 741) |
| Seen here | `pose_check` exited once in 24 campus tours (19 Nov; the watchdog held the car); `aav_web` after a few minutes (29 Nov); `parts_keeper` 4 s into a busy `pixi run test` (18 Dec) |
| Our trigger | Cyclone DDS waits until a wall-clock (`CLOCK_REALTIME`) deadline; rclrs 0.8's timers count on the steady clock. When the wall clock runs a hair ahead, the wait ends just before the timer is due: "timeout" |
| How often | Under load, about once a minute or two per node with a 1 ms timer (table below) |
| The fix | `WaitSet::wait` waits again for the time that is left; a timeout comes back only once the asked-for time has passed, never with none asked |
| Where | a `[patch.crates-io] rclrs = { git = "https://github.com/zander1976/ros2_rust", rev = ... }` block at the end of each workspace's `Cargo.toml` that builds rclrs (59 of them): branch `aav/0.8-fixes-params`, rev `0b5741d`, since 27 Dec (before: `aav/0.8-fixes`, `a3aedca`) (v0.8.0 + the fix, and the upstream fixes we need: [rclrs issues](rclrs-upstream.md)); before it `rclrs-0.8.0-wait-retry` (v0.8.0 + the fix). The same fix on upstream's main, for Ben's pull request: branch `fix/wait-timeout-retry` |

**What it means for us:**

- Every build of those workspaces uses it, colcon's too, from any folder; each of their
  `Cargo.lock` records it. The firmware and the crates with no ROS never see it.
- A new Rust ROS package copies the block from its neighbours (the test below says so).
- The car kit carries it: `cargo vendor` vendors the git source, `car_install.sh` writes
  its source line into the car's cargo config.
- Our three nodes no longer spin again by hand (`parts_keeper`, `pose_check`,
  `panel-feed`).

**The tests that keep it:**

| Test | Checks |
|---|---|
| `tools/tests/test_rclrs_patch.py` | every `Cargo.lock` that builds rclrs builds the patched one, all at one rev; no other workspace carries the patch; the three nodes have no workaround left |
| `aav_parts` `spin_guard` (colcon test) | 8 nodes with 1, 10 and 100 ms timers spin 45 s beside 4 busy threads; none may stop |
| rclrs's own (in the fork) | a timer cancelled during a wait, with and without a timeout; 2000 waits on a 1 ms timer |

**Measured on Ben's Mac (16 cores, 20 Dec):**

| rclrs | `spin_guard` (8 nodes, 45 s, 4 busy threads) |
|---|---|
| 0.8.0 from crates.io | failed 5 runs of 5 (16 busy threads: 5 of 5; no load: passed 3 of 3) |
| the fork | passed 10 runs of 10 (colcon test); 3 of 3 with 16 busy threads, 60 s |

**To drop it** once a release has the fix: delete the block from each `Cargo.toml`
(`grep -rl zander1976/ros2_rust --include=Cargo.toml ros`), raise `rclrs` to that release,
run `cargo metadata` in each, and add the release to `FIXED_RELEASES` in
`test_rclrs_patch.py`. To move to another commit: change the rev in every block.

The other open rclrs issues, and which touch us: [rclrs issues](rclrs-upstream.md).

## Launch overrides: `namespace='/'` on every Rust node

**The trap (found 18 Nov).** rclrs 0.8 reads a parameter file's `/**` entries first, then
the entry under the node's own name, whatever order the files came in. rclpy and rclcpp
take the files in order. launch_ros writes a launch dict under `/**` when the Node has no
namespace. So with a config YAML (`legacy_uart_bridge:`) and a launch dict:

| Who started | The YAML says | Launch says | Python uses | Rust used |
|---|---|---|---|---|
| `legacy_uart_bridge` | `port: /dev/ttyAMA0` | `port:=socket://...` | launch's | **the YAML's** |

**The fix.** Give the Node `namespace='/'` (the same names and topics). launch then writes
its dicts under `/legacy_uart_bridge` too, and the later file wins in both languages.
`tools/tests/test_rust_launch_params.py` fails a Rust Node with several parameter sources
and no namespace; `aav_bringup`'s `test_rust_overrides.py` starts ego, the legacy bridge and
the output mux in both languages and reads the values back.

**Since 27 Dec our rclrs has the fix**: it takes the files in the order C++ and Python do,
and names such as `/**/joy_alive` match. **Keep `namespace='/'` all the same.** All three
languages put a second `/**` with the first, so in this order the node's own name still wins:

| Files, in order | C++, Python and our rclrs use |
|---|---|
| the name, then `/**` | `/**` |
| `/**`, then the name | the name |
| `/**`, the name, then `/**` again (a launch file with `SetParameter`) | **the name** |

`aav_bringup`'s `test_rclrs_parameters.py` checks all three beside a Python node.

**Before that:** rclrs matched only `/**` and the exact name. A YAML key such as `/**/joy_alive`
reached the Python node and **not** the Rust one.

What the audit found (18 Nov, every launch profile run without starting anything):

| Node (Rust) | Key in both | YAML | Launch | Was it lost? | Now |
|---|---|---|---|---|---|
| `legacy_uart_bridge` | `max_steering_angle` | 0.5 (legacy.yaml) | vehicle.yaml's | yes, hidden: both 0.5 today; a new measurement would never have reached Rust | `namespace='/'` |
| `legacy_uart_bridge` | `port`, `frame_version` | legacy.yaml | new `port:=`, `frame_version:=` | (no launch argument before) | tested both languages |
| `hud` | `max_speed` | hud.yaml | ego's cap, `max_speed:=` | yes, with `max_speed:=0.3`: the redline kept hud.yaml's 1.0 | `namespace='/'` |
| `ego` (rust), `point_driver` | - | ego.yaml as a dict / one file per node | | no | already safe |
| `ndt`, `lane_finder` | - | | | no: fixed before (5 and 18 Nov) | `namespace='/'` |
| spine_bridge, lidar_scan, voxels, things, mpc, velocity_smoother, localization_health, sensor_watchdog, imu_node, behaviour, rc_driver, spine_sim | none today | | | no | `namespace='/'`, so a future key can't be lost |
| `joy_alive` | its whole YAML | `/**/joy_alive:` | | would have been: rclrs skips wildcards (its built-in values equal the file's) | fixed 18 Nov: `/drivers/joy/joy_alive:` |

## Rust on the Pi and the ESP32

| Target | Rust there | A ROS node? |
|---|---|---|
| Orin, Raspberry Pi (Linux, ARM) | `aarch64-unknown-linux-gnu` | Yes, with `rclrs` |
| ESP32 (bare metal) | `no_std` with `esp-hal` | No: today it talks UART to `legacy_uart_bridge` on the Motor Pi (`actuators:=uart`, the default); CAN to `spine_bridge` with `actuators:=can`. No micro-ROS for now: we think again once we see the hardware (Ben, 11 Oct) |
| Raspberry Pi Pico 2 | `no_std`, `thumbv8m.main-none-eabihf` | No, the same as the ESP32 |

## The plan

| When | What |
|---|---|
| Now (16 Nov) | Rust for new ROS nodes, the firmware (`spine-core`, tested on a laptop) and the four ports above, the car's defaults; Python for ML, launch files, tools and tests |
| Done | the first `rclrs` nodes: the IMU, the radar clustering, the CAN bridge, the HUD; since 5 Nov our own navigation (Nav2's parts ported) and our simulator |
| Later | port the other Python nodes where possible (Ben, 16 Nov) |
