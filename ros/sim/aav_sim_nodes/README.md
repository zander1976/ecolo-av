# aav_sim_nodes

Ravensim's car and sensor nodes in Rust (rclrs): one process each, as each sensor on the
car has its own driver. Drop-ins for the Python nodes of `aav_sim_models` and
`aav_bench` (0.6, 17 Dec): the same node names, parameters, topics, QoS, timing and
noise, so nothing upstream can tell. `docs/interfaces.yaml` is the contract.

`aav_sim_models` keeps the worlds, the models and `ravensim.launch.py`, which starts
these nodes.

## Overview

| Crate | What | ROS? |
|---|---|---|
| `crates/sim-parts` | the rules: the car (the actuator model, free wheels on stands, the overrides, the wheels), faults on purpose, the radar, GPS and IMU readings, the sources, the battery | no |
| `crates/sim-node` | one binary per node (`src/bin/`), and what they share (`src/lib.rs`) | yes |

| Node | Was (Python) | Since |
|---|---|---|
| `mock_battery` | `aav_bench` `sensors.py` | 17 Dec |
| `sim_radar`, `sim_lidar_relay`, `sim_camera_relay`, `sim_gps`, `sim_imu` | `aav_sim_models` `sim_*.py` | 17 Dec |
| `real_lidar`, `real_camera` | new | 28 Dec |
| `sim_adapter` | `aav_sim_models` `sim_adapter.py`, `jacks.py`, `wheels.py`, `actuator_overrides.py` | 17 Dec |

```text
ego ─/control/sim/actuator_cmd─▶ sim_adapter ─/vehicle/sim/cmd_vel─▶ simulator
simulator ─/vehicle/sim/odom, /joint_states─▶ sim_adapter ─▶ /vehicle/odom, status, wheels...
simulator ─/vehicle/sim/imu, odom──▶ sim_imu ──▶ /sensors/imu/data_raw
          ─/vehicle/sim/navsat, truth▶ sim_gps ──▶ /sensors/gps/fix, fix_velocity
          ─/vehicle/sim/radar/points─▶ sim_radar ▶ /sensors/radar/points (the TI radar's)
          ─/vehicle/sim/lidar/points─▶ sim_lidar_relay ▶ /sensors/lidar/points  (faults:=true)
cameras   ─/vehicle/sim/camera/...───▶ sim_camera_relay ▶ /sensors/camera/front_left/...
```

Each sensor node passes its sensor on through `fault.<sensor>` (`pixi run sim-fault gps
stop`), checked when set: ok, stop, freeze; nan for the IMU; nan, jump and drift for the
GPS. A frozen sensor sends its last good message with the new stamp.

## Interface

### `mock_battery`

The bench's battery; Ravensim borrows it (`sim.launch.py esp32:=true`, `source: sim`).

| Direction | Topic | Type | Notes |
|---|---|---|---|
| Publishes | `/vehicle/battery` | `sensor_msgs/BatteryState` | 1 Hz on the node's clock, `base_link`; the voltage drains from full to empty over `hours`; DISCHARGING |
| Publishes | `/system/source` | `aav_interfaces/DataSource` | latched, once: battery is BENCH (SIM with `source: sim`) |

Parameters: `full_voltage` (50.9 V), `empty_voltage` (46.0 V), `hours` (2.0): the
numbers are `aav_bench`'s `config/bench.yaml`; `source` (bench or sim; never real).

### `sim_adapter`: the car

Ego's command (or a firmware's outputs, `spine:=true` or `esp32:=true`) goes through the
actuator model (`sim-parts` `car.rs`: spine-core's speed loop, the adaptive brake when on,
the actuators' faults, then `car-model`'s step with `vehicle.yaml`'s numbers) to Ravensim
as a speed and turn rate, 50 Hz on the simulator's clock. Ravensim's odometry and wheel
spin come back as the car's.

| Direction | Topic | Type | Notes |
|---|---|---|---|
| Subscribes | `control/sim/actuator_cmd` | `ackermann_msgs/AckermannDriveStamped` | ego's, not with spine or esp32; stale after `cmd_timeout`: speed 0 |
| Subscribes | `vehicle/sim/spine_outputs`, `vehicle/sim/esp32_outputs` | `aav_interfaces/SpineOutputs` | only with spine, esp32; stale: full brake |
| Subscribes | `vehicle/sim/odom`, `joint_states`, `vehicle/sim/jacks` (latched) | | the car's speed, the wheels' spin, on stands |
| Publishes | `vehicle/sim/cmd_vel` | `geometry_msgs/Twist` | the model's speed and turn rate |
| Publishes | `vehicle/odom`, `vehicle/status` | `nav_msgs/Odometry`, `aav_interfaces/VehicleStatus` | not with spine |
| Publishes | `vehicle/steering`, `vehicle/throttle`, `vehicle/brake` | `aav_interfaces/ActuatorState` | asked, and what the car did; with spine only the steering, on `vehicle/sim/steering` |
| Publishes | `vehicle/wheels` | `aav_interfaces/WheelSpeeds` | with spine on `vehicle/sim/wheels` |
| Publishes | `system/source` | `aav_interfaces/DataSource` | latched: SIM (STANDS with `source: stands`) |

Parameters: as the Python's (`aav_sim_models`' README). Live: `payload` (kg, whole or
not), `adaptive_brake`, `fault.odom` (both streams), `fault.steer`, `fault.throttle`,
`fault.brake`; each checked when set, and applied at the next tick.

### The sensor nodes

Each binary's doc comment lists all it subscribes, publishes and takes; in short:

| Node | Subscribes | Publishes | Parameters |
|---|---|---|---|
| `sim_imu` | `vehicle/sim/imu`, `vehicle/sim/odom` | `sensors/imu/data_raw` (`imu_link`, no orientation, covariances), `system/source` | `gyro_stddev`, `accel_stddev`, `model_file`, `model_rate`, `model_noise`, `imu_x`, `gyro_bias` (live), `accel_from`, `seed`, `fault.imu`, `source` |
| `sim_gps` | `vehicle/sim/navsat`, `/vehicle/sim/truth` | `sensors/gps/fix` (`gps_link`), `sensors/gps/fix_velocity`, `system/source` | `gps_stddev`, `gps_speed_stddev`, `antenna_x`, `antenna_y`, `every` (live), `seed`, `announce_delay`, `fault.gps`, `source` |
| `sim_radar` | `vehicle/sim/radar/points` (best effort), `vehicle/sim/odom` | `sensors/radar/points` (best effort, `radar_link`: x, y, z, intensity, velocity) | `radar_range`, `fault.radar` |
| `sim_lidar_relay` | `vehicle/sim/lidar/points` | `sensors/lidar/points`, as it came | `fault.lidar` |
| `sim_camera_relay` | `vehicle/sim/camera/front_left/image_raw` (reliable, last 1) | `sensors/camera/front_left/image_raw` | `fault.camera` |
| `real_lidar` (`lidar:=real`) | `vehicle/sim/lidar/points`, `vehicle/sim/real/lidar/points` (reliable, last 1) | `sensors/lidar/points`: Ravensim's scan with what stands in front of the real lidar, less what that hides | `lidar_xyz`, `lidar_rpy`, `height`, `from`, `to`, `width`, `max_age` |
| `real_camera` (`cameras:=real`) | `vehicle/sim/camera/front_left/image_raw`, `vehicle/sim/real/camera/front_left/image_raw`, `sensors/camera/front_left/camera_info` | `sensors/camera/front_left/image_raw`: the real picture through the virtual lens | `view`, `max_age` |

The real sensors ([how](../../../docs/real-sensors.md)) take Ravensim's stamps, and send
nothing once the real one is silent for `max_age`: the watchdog then stops the car.

`source` is sim or stands (`aav_stands` runs `sim_imu` and `sim_gps` on the real car on
its stands). The noise is seeded (`seed`): `sim-core`'s SplitMix64 and Box-Muller, not
Python's Mersenne Twister, so a seed gives other numbers than the Python did, with the
same spread.

## Invariants

- A stand-in never says REAL on `/system/source`.
- `sim-parts` has no ROS; `cargo fmt` and `cargo clippy -D warnings` clean.
- Each node is its own process.

## Side Effects

- Publishes the topics above; reads nothing from disk except the IMU's sensor model file.

## Verification

```sh
(cd ros/sim/aav_sim_nodes && cargo test -p sim-parts)    # also in tools/test.sh
colcon build --packages-select aav_sim_nodes
colcon test --packages-select aav_sim_nodes              # + each process, on its own domain
```
