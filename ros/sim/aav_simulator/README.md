# aav_simulator

## Overview

**Ravensim**, our own simulator, in Rust (`sim.launch.py simulator:=ravensim`,
`docs/own-simulator.md`). It took the place of `gz sim` and its `ros_gz_bridge`s (Gazebo was
removed 16 Nov). It reads SDF world files, moves the car, casts the lidar's and radar's rays,
and publishes on `/vehicle/sim/*`. `aav_sim_models`'s nodes (`sim_adapter`, `sim_imu`, `sim_gps`, `sim_radar`) and
the whole stack above them run unchanged. The cameras are their own program,
`aav_sim_cameras`, drawing the same world file; the launch starts both. **The default
since 8 Nov, the only simulator since 16 Nov** (its old name, `simulator:=own`, went on 20 Nov).

```text
/control/sim/actuator_cmd ─> sim_adapter ─> /vehicle/sim/cmd_vel ─> simulator (the car)
                             (actuator model)                       │
  /clock, /vehicle/sim/odom, imu, navsat, radar/points, /joint_states, ◄─┘
  /vehicle/sim/truth, /sensors/lidar/points ─> the same nodes as on the car
```

## Interface

### Crates

| Crate | Holds | ROS? |
|---|---|---|
| `crates/sim-core` | the worlds (SDF, `model://`, OBJ), the car (`CarModel`), the ground under each wheel (`ground.rs`: slopes, kerbs), the lidars, the IMU and GPS, the loop, the camera plug-in point (`SensorPlugin`), camera lockstep (`lockstep.rs`: `CameraGate`) | no, no Bevy |
| `crates/sim-core`, feature `shared` | `SharedCar`: the shared `car-model` crate (`aav_description`) behind `CarModel`, the same states as `ActuatorCar` to 1e-9 (`shared_car.rs`). The node doesn't use it yet: it runs `TwistFollower` behind `sim_adapter`'s model | no |
| `crates/sim-core`, `sensors/` | sensor components (physics and sensor parts, step 1): `NoiseProfile` (`sensor_noise:=plain`, today's streams bit-for-bit, the default; `measured`), `ImuModel` and `ImuNoise` (white noise, a bias drawn once, a random walk, a Gauss-Markov bias; a mount error), each component on its own seed (`noise.rs` `component_seed`; `Noise::portable`, through `libm`, the same numbers on a Mac and on Linux). `tests/plain_streams.rs` checks plain against the streams saved before the change. Step 2: `GpsModel` and `GpsNoise` (`sensors/gps.rs`): a Gauss-Markov drift, 16 sky rays into the world's scene (the buildings the lidar sees), multipath jumps away from the blocked sky, no fix under deep cover, a sigma that grows with them; `tests/measured_gps.rs`. One sky (W2): `noise.rs` `SkySeed`, `SharedDrift`; `GpsNoise::share`, `Simulator::set_sky`; `node.rs` `SkyDoor` decides when one counts | no |
| `crates/sim-core`, `jacks.rs` | the car on stands (TODO 272): `Stance`, which wheels spin (`FreeWheels`), what the odometry reads (`SpeedWheels`), and when the car may go up or come down (`switch`, `Refusal`) | no |
| `crates/sim-core`, `node.rs` | what the node decides, without ROS (S5, 18 Nov): parameter checks, which service requests it accepts and why not (`Refusal`), stamps, its pace against the wall (`Pace`). Tested on any laptop | no |
| `crates/sim-core`, `lifeline.rs` | ending with the run: the parent's death seen by polling (macOS has no `PR_SET_PDEATHSIG`), and `_exit` 1.5 s after a stop if the way out hangs (Cyclone DDS's teardown can wait forever) | no |
| `crates/sim-node` | the node, binary `simulator` (rclrs): ROS's messages to and from `sim-core`. `tests/stops.rs` starts the binary and checks it ends within 3 s of SIGINT, SIGTERM or its parent's death (colcon test `sim_node_stops`); the rest needs a ROS harness (call its services, read its topics), like `aav_navigation`'s `test_respawn.py` | yes |

### Node `simulator`

| Direction | Topic | Type, rate |
|---|---|---|
| sub | `/vehicle/sim/cmd_vel` | Twist: speed and turn rate, kept until the next |
| sub | `/vehicle/sim/cameras/free_until` | Clock: the cameras' next picture's sim time; with `camera_lockstep`, the clock holds there until a later one comes |
| sub | `/vehicle/sim/sky` | SkySeed, latched: one sky for every virtual car (the world sim's, `pixi run world --sky`; W2). Taken only before the first fix (it waits `sky_wait` s, 1, at the start), at real time and with `sensor_noise:=measured`: then 70 % of the GPS drift's variance is shared with the other cars (`noise.rs` `SharedDrift`, the same value at the same wall-clock second), and its own drift shrinks so the total stays the receiver's. Otherwise its own drift, said once in the log |
| pub | `/clock` | 1 kHz |
| pub | `/vehicle/sim/odom` | Odometry, 50 Hz, `odom` |
| pub | `/vehicle/sim/truth` | Odometry, 50 Hz, `map`: height and tilt on the ground too |
| pub | `/vehicle/sim/imu` | Imu, 50 Hz (`sensor_noise:=measured`: the IMU component's rate, 200), `imu_link`, gravity +9.8 (`World::gravity`). Since 18 Nov (S3) it reads as a real IMU: turn rates on all three axes, from how the car turned since the last reading (slopes too); the mean acceleration since then (the car model catches each command in 1-2 ms at up to 10 m/s², so an instant's would read 10 or 0); the turn's pull at the sensor's place; gravity as the tilted car feels it. The car's IMU sends 200 Hz; under plain this one stays at Gazebo's 50 |
| pub | `/vehicle/sim/navsat` | NavSatFix, 5 Hz, `gps_link`: status FIX, covariance UNKNOWN. `sensor_noise:=measured`: the GPS component's (`sensors/gps.rs`), status FIX or NO_FIX, a known diagonal covariance from its sigma; `gps_noise:=false` (`gps_part:=world`): no noise at all |
| pub | `/joint_states` | JointState, 100 Hz: four wheels, two steering joints |
| pub | `/sensors/lidar/points` | PointCloud2, 10 Hz, `lidar_link`, 1800 x 16, reliable (`lidar`) |
| pub | `/vehicle/sim/radar/points` | PointCloud2, 10 Hz, `radar_link`, 61 x 3, best effort (`radar`). Both clouds carry one field more than Gazebo's did: `speed`, how fast what each ray hit moves along it (a person walking; 0 for the still world), so `sim_radar` gives a mover its own Doppler speed (TODO 194) |
| pub | `/vehicle/sim/jacks` | Bool, latched: true while the car is on stands |
| pub | `/vehicle/sim/entities` | MarkerArray, latched: every placed model (its SDF file, its pose), for the cameras; sent again only when a model comes or goes |
| pub | `/vehicle/sim/entity_poses` | PoseArray, latched, `map`: where each placed model stands, in the entities list's order; on every `set_entity_state` (the world sim moves the other virtual cars at 10 Hz) |
| service | `/vehicle/sim/spawn_entity`, `/vehicle/sim/delete_entity` | `simulation_interfaces`: place or remove a model |
| service | `/vehicle/sim/set_entity_state` | `simulation_interfaces/SetEntityState`: put the car (`aav`) at a pose, standing still; or a placed model at a pose, then moving at the twist (map frame: x, y, turn), as a person walking (TODO 170; the cameras draw it where it was put). A zero twist holds it there: another virtual car's body. The model's shape is read once, at spawn |
| service | `/vehicle/sim/set_jacks` | `std_srvs/SetBool`: true puts the car on stands, false back on the ground; refused, in words, unless it stands still and no speed is commanded |

### The car on stands

`on_stands:=true`, or `pixi run jacks up --sim` while it runs
([Actuator tests](../../../docs/actuator-tests.md#the-simulated-car-on-stands-pixi-run-jacks)).

| On stands | Says |
|---|---|
| rear wheels (`/joint_states`) | spin at the car model's speed; the front wheels stand |
| steering joints | turn as commanded |
| `/vehicle/sim/odom` | the wheels' speed and the distance they count (`speed_wheels:=rear`; `front`: 0, as today's car) |
| `/vehicle/sim/truth`, the IMU, the GPS, the lidar, the radar | still: the body is put back where it stood each step |

Lowered, the car starts from rest, and the odometry keeps what the wheels counted in the
air. The car is not raised: its height stays the ground's. The car's weight comes off in
`sim_adapter` (`aav_sim_models/jacks.py`), which holds the actuator model.

Parameters: `on_stands` (false), `speed_wheels` (rear), `world`, `models`, `start_x`, `start_y`, `start_yaw`, the car's size and sensor
mounts (`aav_sim_models`'s `ravensim.launch.py` passes `vehicle.yaml`'s), `lidar`, `radar`,
`obstacle`, `body_length` (0: drives through things), `ground_step` (0.1 m: the highest step
a wheel rolls up; 0: flat ground), `seed`, `sensor_noise` (plain, the default: today's noise; measured: the sensor components', with `imu_model.gyro_white`, `.gyro_bias_walk`, `.gyro_bias_start`, `.gyro_bias_gm_sigma`, `.gyro_bias_gm_tau`, the same five `accel_*`, `imu_mount_error_xyz`, `imu_mount_error_rpy`, `imu_rate` (200), `imu_seed` (11); the GPS's `gps_model.<key>` (`node.rs` `GPS_MODEL_KEYS`; unset: a perfect GPS), `gps_model.sky_elevations` (rad), `gps_mount_error_xyz`, `gps_rate` (5), `gps_seed` (12): `ravensim.launch.py` writes them from the car file, `aav_description` `car_file.py` `sensor_params`), `gps_noise` (true; false: no GPS noise, `gps_part:=world`), `wheel_noise` (m/s on each wheel reading) and `wheel_slip` (a fraction: the wheels read that much too far), both 0, off, by default (the odometry then integrates the readings and drifts; `ravensim.launch.py` `wheel_noise:=`, `wheel_slip:=`, `noise_seed:=`), `step` (0.001 s), `clock_hz`
(1000), `real_time_factor` (1.0; 0 = as fast as it can), `threads`, `camera_lockstep` (false;
`ravensim.launch.py camera_lockstep:=auto` turns it on under `tools/software_gl.sh`),
`camera_timeout` (10 s: run free if the cameras say nothing that long), `sky_wait` (1 s: how long
to wait for a sky at the start; 0: never). The node's docstring has
them all.

### For the eye only: `<visibility_flags>`

A visual whose SDF `<visibility_flags>` leaves out bit 1 (`sim-core`'s `RAY_FLAG`), such as
`<visibility_flags>2</visibility_flags>`, is drawn by the cameras but never hit by a ray:
the lidar, the radar and the ground under the wheels pass through it (29 Nov). The proving
ground's rung-5 cars and kerbs use it: painted into the costmap, not sensed. One that leaves out bit 2 (`CAMERA_FLAG`), `<visibility_flags>1</visibility_flags>`, is hit
by the rays but never drawn: `models/car`'s measured outline (3 Dec). A visual
without the element is seen by everything, as in Gazebo.

## Invariants

- Same names, types, frames, rates and QoS as Gazebo's bridges had: `pixi run drop-in` checks.
- The same seed gives the same sensor streams, on any number of `threads` (the lidar forks one noise stream per ring).
- `sim-core` has no ROS and no Bevy, and its own tests.
- Rust API Guidelines; `cargo fmt` and `cargo clippy` clean.

## Side Effects

- Publishes `/clock`: run it only through `tools/ros.sh --local`, never beside a car.
- Ends within 1.5 s of SIGINT, SIGTERM or SIGHUP, and when the process that started it
  dies: a simulator left behind holds its ROS domain (4 Dec).
- The build runs `cargo build --release --locked` into colcon's build folder.

## Verification

```sh
cd ros/sim/aav_simulator && cargo test --locked -p sim-core --features shared
pixi run sim-check
```

`tools/test.sh` runs the first; `pixi run test` runs it through colcon too.
