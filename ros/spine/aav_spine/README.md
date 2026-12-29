# aav_spine

## Overview

`spine_bridge` in Rust (rclrs): it turns ego's commands and the e-stop into CAN frames,
and the spine's and wheel nodes' frames into `/vehicle/*`. It packs frames with the
firmware's own code (`spine-core`), so the Orin and the spine share one CAN implementation. A Cargo
workspace that colcon builds through `CMakeLists.txt`.

| Since 29 Dec | |
|---|---|
| One package | `aav_spine_py` folded in: its launch file, `spine.yaml` and modules came here; its Python node went (tag `save/spine-bridge-py-2026-12-29`) |
| The Python modules (`aav_spine/`) | the Rust's **yardstick**, never installed: `firmware/can/gen_test_vectors.py` runs the codec |
| No Python on the car | only the two Rust binaries, the launch file and the config are installed |

## Interface

### Crates

| Crate | Holds |
|---|---|
| [`spine-bridge`](./crates/spine-bridge/README.md) | the logic, no ROS: commands to frames, frames to motion |
| `crates/bridge-node` | the ROS node, binary `spine_bridge`: messages in, calls to `spine-bridge`, messages out; and binary `arm_when_open` |

### Node `spine_bridge` (role `spine`)

| Direction | Topic | Type |
|---|---|---|
| sub | `/control/<target>/actuator_cmd` (`car`, `bench` or `sim`, by `source`) | ackermann_msgs/AckermannDriveStamped |
| sub | `/safety/estop` | std_msgs/Bool |
| sub | `/safety/output_mux/state` | std_msgs/String |
| sub | `/safety/self_test/status` (counts only with `require_ready`) | diagnostic_msgs/DiagnosticStatus |
| sub | `/can/rx` | can_msgs/Frame |
| pub | `/can/tx` | can_msgs/Frame |
| pub | `/vehicle/odom` (twist only, `base_link`) | nav_msgs/Odometry |
| pub | `/vehicle/wheels` | aav_interfaces/WheelSpeeds |
| pub | `/vehicle/status` | aav_interfaces/VehicleStatus |
| pub | `/vehicle/joint_states` | sensor_msgs/JointState |
| pub | `/vehicle/steering`, `/vehicle/throttle`, `/vehicle/brake` | aav_interfaces/ActuatorState |
| pub | `/system/source` (latched) | aav_interfaces/DataSource |
| service | `/spine/arm` | std_srvs/SetBool |

Role `sensors` (today's wiring) reads only the wheel frames: it publishes
`/vehicle/odom`, `/vehicle/wheels` and `/system/source`, and has no `/can/tx`, no
`/spine/arm` and no e-stop.

### Parameters

| Name | Default | Unit | Set in |
|---|---|---|---|
| `cmd_timeout` | 0.1 | s | `config/spine.yaml` |
| `wheel_timeout` | 0.1 | s | the node's default only |
| `gate_timeout` | 1.5 | s | `config/spine.yaml` |
| `require_ready` | false (the car: true) | | `spine.launch.py`'s `require_ready` |
| `ready_timeout` | 2.0 | s | the node's default only |
| `drive_rate_hz`, `estop_rate_hz` | 50.0, 10.0 | Hz | `config/spine.yaml` |
| `speed_variance`, `yaw_rate_variance` | 0.01, 0.02 | (m/s)², (rad/s)² | `config/spine.yaml` |
| `wheelbase`, `track` | from `vehicle.yaml` | m | the launch file |
| `source` | `real` (`bench`, `sim`) | | the node's default; bench and sim launches set it |
| `role` | `spine` (`sensors`) | | the node's default, or `spine.launch.py`'s `role` |
| `steering_joints` | front left and right steering joints | | `config/spine.yaml` |

### Launch

`spine.launch.py [interface:=can0] [role:=spine|sensors] [require_ready:=false] [use_sim_time:=false]`:
ros2_socketcan's receiver (to `/can/rx`), its sender (from `/can/tx`, role `spine`
only), and `spine_bridge`.

Extended-id CAN frames are ignored (another device's). The parameters are read once.

### `arm_when_open`

In bench mode and Ravensim's `spine:=true`: it asks `/spine/arm` each `retry` s
while the gate alone refuses, for `give_up` s; exits 0 once armed, 1 otherwise. The rule is
`spine-bridge`'s `try_again`. It never retries after an e-stop refusal, and never arms twice.

### The yardstick (`aav_spine/`, Python, never installed)

| Module | Holds |
|---|---|
| `can_codec.py` | `pack`, `unpack`, `FRAMES`, the CAN ids, `crc8_sae_j1850`, `counter_step`; VEHICLE_STATUS's modes `MODE_MANUAL` 0, `MODE_RC` 1, `MODE_COMPUTER` 2, `MODE_TEST` 3 |
| `wheel_speed.py` | `FrontWheels`, `Reading`, `drive_sign`, `rear_axle_speed` |
| `output_gate.py` | `OutputGate`, `try_again`, `GATE_SHUT`; `ReadyGate`, `NOT_READY` (the boot self-test) |
| `estop_view.py` | `EstopView`: the e-stop as a bridge hears it (`/safety/estop/state` first, then `/safety/estop`) |

## Invariants

- CAN ids and layouts come from `firmware/can/aav.dbc`. After a change, update
  `can_codec.py` and `protocol.rs`, run `firmware/can/gen_test_vectors.py`, and run
  both test suites.
- Every frame ends in a CRC-8/SAE-J1850 over the id and data, with a 4-bit counter.
- Reads only `/control/<target>/actuator_cmd`, never `/ego/actuator_cmd`.
- `DRIVE_CMD` goes out at 50 Hz only while ego's command is younger than `cmd_timeout`.
  When it stops, the spine's 100 ms watchdog brakes: at most 0.2 s in all.
- `/spine/arm` is refused during an e-stop, and unless the output mux said OPEN for
  this bridge's target within `gate_timeout` (the car's bridge also takes target
  `stands`, the real car on its stands, whose commands are on its topic); with `require_ready` (the car), also
  unless the boot self-test said READY within `ready_timeout` (TODO 255). Disarming
  always works, and the self-test never touches the e-stop.
- Arming sends a few `armed=0` frames before `armed=1`: the spine arms on the edge.
- Gate times use a steady clock, never the node's (simulated time may pause).
- `/vehicle/odom`'s speed: the front wheels' mean while both are fresh, else the spine's.
- `spine_bridge` packs frames with `spine-core`'s `protocol`; the yardstick only checks it.
- Role `sensors` never publishes on `/can/tx`.
- rclrs has no signal handling yet: `ctrlc` catches SIGINT, SIGTERM and SIGHUP.
- Rust API Guidelines; `cargo fmt` and `cargo clippy` clean.

## Side Effects

- Publishes CAN frames on `/can/tx` (ros2_socketcan sends them on `can0`).
- Bring the bus up first: `sudo ip link set can0 up type can bitrate 500000` (Linux only).
- The build runs `cargo build --release --locked` into colcon's build folder.

## Verification

```sh
cd ros/spine/aav_spine && cargo test --locked -p spine-bridge
cd ros/spine/aav_spine && python3 -m pytest -q      # the yardstick, the DBC, the vectors
```

`tools/test.sh` runs both. `colcon test --packages-select aav_spine` runs the
same through CMake, and `pixi run test` runs everything. Building needs Rust 1.85 or
newer: `pixi run build`.
