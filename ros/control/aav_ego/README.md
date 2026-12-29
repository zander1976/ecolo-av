# aav_ego

## Overview

ego and look_ahead in Rust (rclrs), **one process holding both nodes**: the default, in
place of `aav_ego`'s two Python nodes. The same node names, topics, QoS, parameters and
answers. Ben, 14 Nov: "convert anything that uses a lot of resources to rust" (TODO 185).
The simulator's default since 16 Nov (below), and the car's too (Ben, 16 Nov). The only
ego since 22 Nov: the Python nodes were removed (tag `save/python-fallbacks-1`);
`aav_ego` keeps the launch file, the config and the Python maths.

```
/control/cmd_vel ──► ego ──► /ego/actuator_cmd (50 Hz)          one process: `ego`
                      ├────► /ego/trace, /ego/stop_point (10 Hz)
                      ▼
                 look_ahead ──► /ego/plan_ahead, /ego/ahead (10 Hz)
```

How fast: see "Measured" below.

## Interface

### Crates

| Crate | Is | ROS? |
|---|---|---|
| `crates/ego-core` | the maths: ego's step, the body, the pedal, the lead, the stopping law, the road ahead, the trace, the stop point, the trajectory line, a small TF tree | no: `cargo test` on any laptop |
| `crates/ego-node` | the process, binary `ego`: the nodes `ego` and `look_ahead` | yes (rclrs 0.8, `ros-env` 0.3) |

colcon builds it through `CMakeLists.txt` (`cargo build --release --locked`), installed as
`lib/aav_ego/ego`. It uses the shared crates `car-model` (the twin, the trace, the stop
point) and `spine-core` (the speed loop): reused, not copied.

### Node `ego`

The same as `aav_ego`'s (its README): `/control/cmd_vel` in (TwistStamped, or Twist with
`use_stamped` false); `/vehicle/odom`; `/drivers/<d>/lag_aware` (latched) and
`/drivers/<d>/cmd_vel`; `/safety/estop`; with `road_ahead` true, `/world/road_ahead` and
`/localization/odom/global`; with `car_cmd_drivers` (none by default; `ego.launch.py
car_command:=true`: `[nav, joy, rc]`), `/drivers/<d>/car_cmd`. Out: `/ego/actuator_cmd`, `/ego/trace`,
`/ego/stop_point`.

**The car command** (1 Dec, `ego-core` `car_command.rs`, a challenger): while the twist
from twist_mux is a listened driver's car command's twin (the same stamp, not 0, and
speed), ego steers by that command's angle (`EgoModel::angle`): no `atan`, and the wheels
turn at a standstill. A twist from a driver that sends none, or one the stop zone
changed, has no twin and steers as before; twist_mux still decides who drives, with every lock. People's drivers
send one too when asked (the joystick's `joy_teleop:=ackermann`, the RC's `car_command`):
then the stick turns the wheels standing still. Rust only, as the
matching is node plumbing; `ackermann.py` has `angle` too, so the vectors still match.

Every parameter of `ego.yaml` and `vehicle.py`'s `ego_params`, the same names and
defaults. Live: `max_steering_rate`, `payload`, `lag_lead` (checked when set); the rest
read only.

| Parameter | Rust only |
|---|---|
| `vehicle_yaml` | `''`: `aav_description`'s `vehicle.yaml`, found on `AMENT_PREFIX_PATH` (`ego.launch.py` passes the path) |

### Node `look_ahead`

The same topics as the Python's: `/ego/trace`, `/ego/stop_point`, `/drivers/nav/local_plan`,
`/plan`, `/local_costmap/costmap`, `/world/road_ahead`, `/tf`, `/tf_static` in;
`/ego/plan_ahead` and `/ego/ahead` (the same keys) out. The same parameters, and:

| Parameter | Means |
|---|---|
| `body` | `[front, rear, half width]`, m from `base_link`: `vehicle.yaml`'s outline (the Python reads it itself). No default: `ego.launch.py` passes it |

`--ego-only` (before `--ros-args`) starts ego alone: `ego.launch.py look_ahead:=false`.

### Its parameters

The two nodes share one process, so `ego.launch.py` writes one parameter file, by node
name (`/ego:`, `/look_ahead:`): both have a `rate_hz`, and a plain dict would reach both.

### `ego-core`

| Module | Holds | From |
|---|---|---|
| `ackermann` | `Limits`, `EgoModel::step` → `Output`, `steering_angle`, `slew_speed`, `ease_speed`, `curvature` | `ackermann.py` |
| `dynamics` | `Body` (limits, curve speed, stopping distance), `describe` → `LogLine`s | `dynamics.py` |
| `pedal` | `Pedal::slow_rate`, `Pedal::may_shift` | `pedal.py` |
| `lag_lead` | `LeadMode` (auto, on, off), `LagLead`, `LeadTimes`, `LeadLimits`, `lead_wanted`, `LagAwareWatch`, `CommandKey` | `lag_lead.py` |
| `stop_law` | `StopCurve` (`from_car_model`, `from_numbers`, `cap`, `distance`), `CurveError` | `aav_description/stop_law.py` |
| `road_ahead` | `Strip`, `along_of`, `room_at`, `limit_at`; `allowed`, `cap` | `road_ahead.py` (readers), `road_limit.py` |
| `trace` | `Twin`, `ego_commands`, `trace` → `Pose`s | `trace_ahead.py` |
| `stop_ahead` | `stop_point` → `StopPoint` | `stop_ahead.py` |
| `car_command` | `CarCommands` (`sent`, `twin`), `CarCommand::twin_of`: the car command whose twist ego obeys | new (1 Dec) |
| `lease` | `RateLease`: a lifted steering rate lasts while the actuator tests are heard | new (24 Dec) |
| `look_ahead` | `crop_ahead`, `cut`, `gap`, `grade` → `Level`, `to_goal`, `Grid`, `extend`, `first_hit`, `describe`, `road`, `Frame2D` | `look_ahead.py`, `look_ahead_node.py` |
| `frames` | `Tree`, `Transform`: the newest of each TF link, looked up through the common root | new |
| `hypot` | Python's own `math.hypot` (CPython's `vector_norm`) | new |

## Invariants

- The same answers as the Python modules: `tests/vectors.rs` reads `vectors.json`, which
  `gen_vectors.py` writes from them. Change one, change both, and write the vectors again.
- The node names and topics the Python had. The
  watchdog's `node_ego` and `node_look_ahead` find both nodes.
- The safety rules are ego's own, unchanged: a stale command stops at full deceleration;
  braking is never softened; a change of direction passes through a stop; the lead never
  touches a stop.
- `ego-core` has no ROS. Rust API Guidelines: enums (`LeadMode`, `Level`, `LogLine`),
  `Result` (`CurveError`, `ModelError`), no `unwrap` in library code; `cargo fmt` and
  `cargo clippy -D warnings` clean. `Cargo.lock` committed; builds use `--locked`.

## How it matches the Python

`gen_vectors.py` runs the Python modules (no ROS) on random and hand-picked cases.

| Part | Numbers | Largest difference |
|---|---|---|
| ego's step: speed, steering, accel (9 runs: plain, body and jerk, loaded, three pedals (one with wheel speeds), the lead, unfiltered, car commands' angles) | 9,000 | 0 |
| the pedal's slowing; may it shift | 200; 100 | 0; the same |
| the body's limits, and its log lines (as text) | 64 | 0 |
| the stopping law (3 cars × 4 speed loops × 3 limit sets) | 474 | 0 |
| the road ahead: along, room, limits, allowed, the cap, look_ahead's `road` | 940 | 0 |
| the stop point (3 cars, pedal states with dead times) | 245 | 0 |
| ego's commands over a trace | 5,400 | 0 |
| the twin after 60 ticks | 189 | 1.6e-8 (allowed 1e-3) |
| the trace's poses | 3,402 | 3.7e-8 (allowed 1e-3) |
| look_ahead: length, project, crop, cut, gap, grade, to_goal, nearest | 498 | 0 |
| look_ahead: extend, the first obstacle, the grid's cells | 345 | 0 |
| look_ahead's message (as text) | 135 lines | the same |

Why the twin and trace differ: the Rust runs spine-core's own speed loop, in `f32` (the
spine's chip); the Python's `SpeedLoop` is its `f64` port. Everything else is the same
bit for bit, with two details:

| Detail | Why |
|---|---|
| `hypot` is Python's own algorithm | libm's `hypot` may differ in the last bit; a segment exactly 0.1 m long then needs 2 bumper checks instead of 1, and the obstacle distance moved by 5 cm |
| the test reads JSON with `float_roundtrip` | serde_json's default number parser may be 1 bit off |

## Measured

Our simulator's road world, headless (`pixi run sim-check`, through `tools/ros.sh
--local`), Ben's MacBook (M4 Max), 15 Nov. CPU: each process's CPU seconds a second over
the same 35-40 s of the run, sampled with `ps`.

| `/clock` | Python `ego` | Python `look_ahead` | Python, both | Rust, both (one process) |
|---|---|---|---|---|
| 100 Hz (`--with clock_hz:=100`) | 10.5 % | 6.5 % | **17 %** | **2.4 %** |
| 1000 Hz (the simulator's default) | 34 % | 24 % | **58 %** | **4.0 %** |

| The drive (sim-check's road world) | Python | Rust |
|---|---|---|
| every check (start-up, the graph against the contract, sensors, the scripted drive, the EKF) | pass | pass |
| scripted drive | 5.83 m (plan 6.5), +0.00 m to the side | 5.83 m, +0.00 m |
| `--behaviour-only` (`road_ahead` on: an obstacle, then a goal) | pass: stopped 0.93 m short, goal 1.40 m off | pass, twice: 0.97 and 0.90 m short, goal 0.14 and 0.27 m off |
| ego trims navigation to the road ahead; the lead turns off for the lag-aware `nav` | logged | logged, the same lines |

Navigation's runs differ a little from run to run, whichever ego drives.

Most of the Python's cost at 1000 Hz is `/clock` itself: rclpy wakes for each message.

### Rust against the Python

Since 16 Nov this is the ego of the simulator and the car (Ben, 16 Nov). Both gates were no worse with Rust (ego, behaviour and voxels all Rust, against all Python):

| Gate | Python | Rust |
|---|---|---|
| sim-check, the road world | pass | pass (scripted drive 5.83 m, the same) |
| lot, 8 legs (two runs of 2) | 8/8; sway 0.019, 0.022 | 8/8; sway 0.022, 0.021 |
| lot, left-right changes per 100 m | 4.9, 6.3 | 6.8, 4.5 |
| lot, off the path worst (m) | 0.48, 0.64 | 0.48, 0.50 |
| university_box, 2 legs | 2/2; sway 0.069, 0.070 | 2/2; sway 0.057, 0.066 |
| university_box, off the path worst (m) | 0.47, 0.38 | 0.35, 0.57 |

`pixi run measure controllers --stacks own_calm_chunks --tours lot university_box --runs 2
--reversing --launch behaviour:=true lane_route:=true` once in each language. The
differences are within one run to the next.

## Side Effects

- Publishes the five topics above. Stops cleanly on SIGINT, SIGTERM or SIGHUP (`ctrlc`).
- `ego.launch.py` writes its parameter file in the system's temp folder.
- colcon builds into its own `target/` folder in the build directory.

## Verification

```sh
cd ros/control/aav_ego && cargo test --locked -p ego-core            # no ROS; tools/test.sh
python3 ros/control/aav_ego/gen_vectors.py                           # after changing the Python
pixi run build && colcon test --packages-select aav_ego && colcon test-result --verbose
```

| Test | Covers |
|---|---|
| `ego-core` unit tests | each module's own cases |
| `tests/vectors.rs` | the Python's answers (above); `-- --nocapture` prints each largest difference |
| `test/test_ego_node.py` | the process: a command drives, the bicycle's steering, the trace and stop point, look_ahead's keys, a stop when the command goes silent, a clean Ctrl-C; no `body` stops it; `--ego-only` |
| `aav_ego`'s `test_ego_launch.py` | one process, both nodes' parameter files |

In the simulator: `pixi run virtualcar world:=road`. Not yet run on the car.

## The Python half: the launch file, the config and the maths

Until 13 Dec a package of its own (the Python `aav_ego`, beside the Rust `aav_ego_rs`); merged into this one, which installs both. The Python has no node: its modules are the Rust's yardstick in the tests, and other packages import them.

Ego is the virtual car between the command mux and the backends. It turns the one
velocity command, `/control/cmd_vel` (v, w), into one Ackermann command,
`/ego/actuator_cmd` (speed, steering angle), within the car's limits.

The nodes `ego` and `look_ahead` run in Rust: [`aav_ego`](../aav_ego/README.md), one
process. This package's two Python nodes were removed on 22 Nov 2026 (Ben: "lets start
removing the python fall back after being tested enough times"; git tag
`save/python-fallbacks-1`).

| Here | What |
|---|---|
| `launch/ego.launch.py` | starts the Rust process; every profile includes it |
| `config/ego.yaml` | ego's parameters (navigation, the geofence, the HUD and tools read it too) |
| `ackermann.py`, `dynamics.py`, `vehicle_model.py` | maths other packages and tools import |
| `pedal.py`, `lag_lead.py`, `road_limit.py`, `trace_ahead.py`, `stop_ahead.py`, `look_ahead.py` | the rest of the maths: the Rust's yardstick (`aav_ego`' `gen_vectors.py`) |

```
twist_mux -> /control/cmd_vel -> ego -> /ego/actuator_cmd (50 Hz, always)
          -> output mux (aav_io_mux) -> one backend: spine, legacy serial, Ravensim, turtlesim
```

### Overview

Every backend gets the same command through the output mux, so the drivers never know
which car they drive. Ego holds the limits every driver gets, whatever it asks for: top
speed, reverse speed, acceleration, jerk, steering angle and rate, and a body model
(mass, load, tyres) that slows the car for turns.

### Interface

| Item | What |
|---|---|
| Node `ego` (`aav_ego`) | `ros2 launch aav_ego ego.launch.py [use_sim_time:=false] [max_speed:=0.3] [sim_max_speed:=]` |
| Subscribes | `/control/cmd_vel` (`geometry_msgs/TwistStamped`; plain `Twist` when the parameter `use_stamped` is false, in `ego.yaml`: not a launch argument) |
| | `/vehicle/odom` (`nav_msgs/Odometry`): the measured speed, for the trace's twin |
| | `/drivers/<d>/lag_aware` (`std_msgs/Bool`, latched) and `/drivers/<d>/cmd_vel`, for each `d` in `lag_aware_drivers`: is a lag-aware driver driving? |
| | `/drivers/<d>/cmd_vel` for each `d` in `pedal_drivers`, and `/safety/estop` (`std_msgs/Bool`): the pedal |
| | `/world/road_ahead` (`aav_interfaces/RoadAhead`) and `/localization/odom/global`, only with `road_ahead` true: an automatic driver's forward speed (`road_ahead_drivers`) never above what the road ahead allows where the car is; no road, or a stale pose, allows 0. People are never trimmed |
| Publishes | `/ego/actuator_cmd` (`ackermann_msgs/AckermannDriveStamped`) at `rate_hz`: speed (m/s), steering_angle (rad, + left), acceleration (m/s²: the limit used; while speeding up with `max_jerk` > 0, the eased acceleration now), steering_angle_velocity (`max_steering_rate`) |
| | `/ego/trace` (`nav_msgs/Path`, frame `base_link`) at `trace_rate_hz`: where the car goes over `trace_horizon` s |
| | `/ego/stop_point` (`geometry_msgs/PoseStamped`, frame `base_link`, with each trace): where a full brake now stops the car |
| Node `look_ahead` (`aav_ego`) | started by `ego.launch.py` (`look_ahead:=true`, the default): the trajectory line's numbers for the screens. Subscribes `/ego/trace`, `/ego/stop_point`, `/drivers/nav/local_plan`, `/plan`, `/local_costmap/costmap`, `/world/road_ahead`, TF; publishes `/ego/plan_ahead` (Path, base_link) and `/ego/ahead` (DiagnosticStatus: gap_m, plan, stop_m, goal_m, obstacle_m, room_m, front_m, rear_m, half_width_m, road_mps, road_m, road_why). Parameters in its docstring (`look_ahead_node.py`) |

Launch arguments:

| Name | Meaning |
|---|---|
| `max_speed` | m/s, a lower forward cap than `ego.yaml`'s (a first drive on stands); it caps reverse too, never above `vehicle.yaml`'s `max_reverse_speed` (17 Nov). Must be above 0 and at most `ego.yaml`'s |
| `sim_max_speed` | m/s, a higher cap, up to 5.0, only with `use_sim_time:=true` |
| `look_ahead` | `true`: also start `look_ahead` (the screens' trajectory line); `false`: ego alone |
| `road_ahead` | `false`; `true`: hold navigation to `/world/road_ahead` (`sim.launch.py` sets it with `behaviour:=true`, its writer) |
| `speed_loop` | `default`: the spine's speed loop profile the car runs (`default`, `smooth`, `lqi`, `firm`), set as `trace_speed_loop` over `ego.yaml`'s, so the trace's twin assumes it; `sim.launch.py` and `bench.launch.py` pass theirs (TODO 163). An unknown name is refused |

Parameters. From `config/ego.yaml`:

| Name | Default | Meaning |
|---|---|---|
| `max_speed` | 1.0 m/s | forward cap |
| `max_acceleration` | 1.0 m/s² | speeding up |
| `max_deceleration` | 2.0 m/s² | slowing down, also when commands go stale |
| `max_jerk` | 2.0 m/s³ | speeding up only; 0 = no limit |
| `max_steering_rate` | 0.6 rad/s | live: may change while running (0.05 to 5.0). Set above ego's own, it is a lease: back to ego's own 5 s after `/drivers/tests/cmd_vel` goes quiet, so an actuator test killed before it could put it back can't leave it lifted (ego-core `lease`; 24 Dec, the audit's 9 gate 6) |
| `min_speed_for_steering` | 0.05 m/s | below this the wheels hold |
| `payload` | 0 kg | live: people and cargo aboard (0 to 300) |
| `max_lateral_accel` | 2.0 m/s² | sideways comfort limit in a turn |
| `cmd_timeout` | 0.3 s | since the last command **arrived**, then stop |
| `rate_hz`, `frame_id`, `use_stamped` | 50, `base_link`, true | |
| `lag_lead` | `auto` | live. The lag lead: `auto` in a simulator only (off on the car, SAFE); `on` the car too, once tests 3.10-4.5 measured the lags; `off` never. Never while a lag-aware driver drives |
| `lag_lead_filter`, `lag_lead_max_speed`, `lag_lead_max_steer` | 0.1 s, 0.3 m/s, 0.1 rad | the request's filter; the most the lead adds or takes |
| `lag_aware_drivers` | scripted, point, nav, ai | whose `/drivers/<d>/lag_aware` ego watches |
| `pedal_drivers`, `pedal_let_off`, `pedal_full`, `pedal_shift_hold`, `pedal_stop_speed` | joy, rc, keyboard; 1.0 m/s²; 1.0 m/s; 1.0 s; 0.05 m/s | the pedal (`pedal.py`): while a person drives, the stick is an accelerator and a brake. Let off slows (let go: `pedal_let_off`), pulled back brakes by how far (all the way: `max_deceleration`), then reverses only after `pedal_shift_hold` s held at 0, the brake on (Ben, 17 Nov), and while `/vehicle/odom` is fresh (0.5 s), once its speed is under `pedal_stop_speed`; `pedal_full` is what a full stick asks. 0 s: no hold. Off during an e-stop (`/safety/estop`), and for a stale command or a turn's cap. `[]`: off |
| `road_ahead`, `road_ahead_drivers`, `road_pose_timeout` | false, nav and point, 1.0 s | the road ahead's limit (`road_limit.py`): on or off, whose commands (each also in `lag_aware_drivers`), how old the pose, or the road ahead, may be (since 23 Dec a stale road allows 0, as a stale pose does) |
| `trace_horizon`, `trace_rate_hz`, `trace_speed_loop` | 2.0 s, 10 Hz, `default` | the trace; 0 Hz: none |
| `vehicle_yaml` | `''` | the car model's numbers (`''`: `aav_description`'s) |

From `ros/bringup/aav_description/config/vehicle.yaml` (the launch file passes them):
`wheelbase`, `max_steering_angle`, `max_reverse_speed`, and the body (`mass`, `track`,
`cg_height`, `tyre_grip`, `full_throttle_accel`, `full_brake_decel`).

Modules:

| Module | Holds |
|---|---|
| `ackermann.py` | `Limits`, `EgoModel.step(cmd, dt)` -> (speed, steering, accel); `steering_angle`, `turn_rate`, `slew_speed`, `ease_speed`, `curvature`; `LIVE_LIMITS`, `live_change()` |
| `dynamics.py` | `Body`; `speed_up_limit`, `braking_limit`, `lateral_limit`, `curve_speed`, `stopping_distance`, `energy`, `describe()` (start-up log lines) |
| `vehicle_model.py` | the car as a linear model (transfer functions, state space, margins), for tuning and the report: `VehicleModel`, `from_vehicle_yaml()`, `summary()`. Never drives the car. Used by `tools/vehicle_model.py` (`pixi run python3 tools/vehicle_model.py`, `docs/vehicle-model.md`) |
| `pedal.py` | `Pedal`, `slow_rate(pedal, current, target, max_deceleration)`: how hard a person's let-off or pull-back slows; `may_shift(pedal, held, wheel_speed)`: may the car change direction yet |
| `lag_lead.py` | `LagLead` (the lead), `LeadTimes`, `LeadLimits`, `lead_wanted(mode, sim, aware)`, `LagAwareWatch` (whose command is it?), `command_key` |
| `road_limit.py` | the road ahead's limit: `allowed(strip, pose, age, timeout, curve, base)`, `cap(cmd, limit)` (keeps the curvature) |
| `trace_ahead.py` | `Twin` (ego's copy of the car), `trace(...)` -> poses in `base_link`, `ego_commands` |
| `stop_ahead.py` | `stop_point(cfg, state)` -> `StopPoint` (where a full brake now stops, base_link; the car model), `s_of_v` (the design's S(v)) |
| `look_ahead.py` | the trajectory line's maths: `crop_ahead`, `gap`, `grade`, `to_goal`, `Grid`, `first_hit`, `extend`, `describe` |

### Invariants

- `ackermann.py`, `dynamics.py`, `vehicle_model.py`, `lag_lead.py`, `trace_ahead.py`,
  `stop_ahead.py`, `road_limit.py` and `look_ahead.py` have no ROS imports. The car model is `aav_description`'s `car_model.py` (`docs/car-model.md`).
- The lag lead runs before every limit: `max_speed`, the steering limit and rate, the slews,
  the jerk and the body still apply after it. It never softens a slow-down, never changes
  direction, never touches a stop, and never runs while a lag-aware driver drives.
- Bicycle model about the rear axle (`base_link`): `steering = atan(L w / v)`, clamped
  to `max_steering_angle`. Below `min_speed_for_steering` the wheels hold: a car can't
  turn on the spot.
- A capped speed keeps the requested curvature `w / v`.
- No fresh command (older than `cmd_timeout` since it arrived) means stop: speed slews
  to 0 at `max_deceleration`, steering holds. Header stamps only log a warning when
  more than 0.5 s off (check chrony).
- A change of direction passes through a stop.
- The pedal grades only a person's own slowing: a stop, an e-stop and a turn's cap always brake at `max_deceleration`.
- With the pedal, a change of direction waits at a standstill: `pedal_shift_hold` s at 0, and a fresh wheel speed (if any) under `pedal_stop_speed`. Going the same way again, or from rest after start-up, does not wait.
- Jerk limits only speeding up. Braking is never softened, and never weaker for a heavy
  car; a turn slows the car rather than steering less.
- Turn speed stays under `max_lateral_accel` and under half of what slides or tips the car.
- Publishes every tick, at 50 Hz, even with no command.
- Only `max_steering_rate`, `payload` and `lag_lead` change while running; others are
  refused with "restart ego". `max_speed:=` only lowers the cap; `sim_max_speed:=` only in a simulator.
- Ackermann appears only from here on (`/ego/actuator_cmd`); drivers send `TwistStamped`.

### Side Effects

- Publishes `/ego/actuator_cmd`, `/ego/trace` and `/ego/stop_point` (`look_ahead`: `/ego/plan_ahead`, `/ego/ahead`); logs the limits, what the body allows
  and the lag lead's numbers at start-up, and each time the lead turns on or off.
- No files, no hardware.

### Verification

```sh
pixi run build && colcon test --packages-select aav_ego && colcon test-result --verbose
```

Quick, without ROS: `cd ros/control/aav_ego && python3 -m pytest -q` (`tools/test.sh` runs
it; `test_ego_launch.py` skips without ROS). `pixi run test` runs everything.

| Test | Covers |
|---|---|
| `test_ackermann.py` | the conversion, slew, jerk, live changes |
| `test_dynamics.py` | the body's limits |
| `test_vehicle_model.py` | the linear model (needs numpy, scipy) |
| `test_ego_launch.py` | the `max_speed` and `sim_max_speed` caps; `look_ahead` on by default, and off |
| `test_pedal.py` | the pedal: let off more slows more, back harder brakes harder, full back stops, holds `shift_hold`, then reverses (and backwards then forward); a turning wheel blocks the shift; the same way or from rest goes at once; let go rolls to a stop; a stale command and the e-stop still brake fully at once |
| `test_lag_lead.py` | the lead: when it runs, its limits, ego's limits after it, it helps on the car model |
| `test_road_limit.py` | the road ahead's limit: no road or a stale pose allow 0; it falls to 0 at the end; the curvature kept; reverse untouched |
| `test_trace_ahead.py` | the trace and the twin |
| `test_stop_ahead.py` | the stop point: parked, S(v), dead time, turning, backwards, no brake |
| `test_look_ahead.py` | the plan cut ahead, the gap and its grade, the goal, the costmap's first obstacle |
