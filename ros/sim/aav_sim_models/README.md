# aav_sim_models

Ravensim's Python half: the car behind the same topics as the real one. It holds the
worlds and their models and `ravensim.launch.py`. The car itself
(`sim_adapter`) and the node per sensor, as on the car (`sim_imu`, `sim_gps`,
`sim_radar`, `sim_camera_relay`, `sim_lidar_relay`), are Rust since 17 Dec:
[`aav_sim_nodes`](../aav_sim_nodes/README.md), the same names, parameters and topics. Ravensim's Rust half is `aav_simulator` (the world, the
rays, the clock) and `aav_sim_cameras` (the cameras).

Until 16 Nov this package was `aav_gazebo`, and its nodes were `gazebo_*`: Gazebo was
removed then ([Gazebo, as it was](../../../docs/history/gazebo-as-it-was.md)).

`aav_bringup`'s `sim.launch.py` starts it, with everything else as on the car and
`use_sim_time:=true`. `pixi run virtualcar` runs that.

## Overview

```
/control/sim/actuator_cmd ─> sim_adapter ─> /vehicle/sim/cmd_vel ─> simulator (Rust)
                               (the actuator model)
simulator: /vehicle/sim/imu, navsat, radar ─> sim_imu, sim_gps, sim_radar ─> /sensors/...
simulator: /vehicle/sim/odom, /joint_states ─> sim_adapter ─> /vehicle/odom, wheels, status...
```

| World (`worlds/`) | Gives |
|---|---|
| `empty.sdf` | flat ground; renders nothing, runs headless anywhere |
| `test_lot.sdf` | the walls, building and parked cars of `aav_navigation`'s example lot map; renders the sensors too |
| `road.sdf` | a two-way road, one lane each way (Ben, 20 Dec), with a stop sign, dressed as the campus: grass, kerbs and sidewalks, lamps, trees and buildings (none solid within 12 m of the road); renders the cameras, the radar stand-in and the roof lidar. The car starts in the east lane, which is the bench's road. Its lane map: `road.lanes.yaml` (`sim.launch.py lane_map:=world`; the pretty pictures paint its lines); its lane layer: `road.lanemap/` (the edge lines and the dashed centre, the lanes east and west, the stop line at 25 m across the east lane; `sim.launch.py lanemap:=world`, `worlds.lanemap_folder`). **Made** by `tools/road_world.py` with its trees in `worlds/road/`: change the tool, not the files |
| `lot.sdf` | an open tarmac lot round RUN ALL's 60 x 36 m area (20 Dec), its edge lined, stalls, lamps; trees and buildings far off (none solid within 12 m); renders the sensors, so the chase camera shows RUN ALL (`run_all.py --world lot`). **Made** by `tools/lot_world.py` with its trees in `worlds/lot/` |
| `proving_ground.sdf` | the test ladder's world (29 Nov): one road, a station per rung (the stands pad, the straight with a post every 5 m, the crosswalk, the lot, rung 5's painted road: its cars and kerbs for the cameras only), trees, parked cars, buildings; the dry run's world. **Made** by `tools/proving_ground.py` with its meshes and pictures in `worlds/proving_ground/`: change the tool, not the file ([Proving it](../../../docs/proving-it.md#the-proving-ground-29-nov)) |
| `campus` | Carleton, from OpenStreetMap; made by `pixi run campus` into `maps/campus/`, not kept in git (`docs/campus.md`) |

A world renders sensors only if it carries the marker `<plugin filename="ravensim"
name="ravensim::sensors"/>` (`worlds.has_sensors`; Gazebo's old Sensors system counts too).
`test_lot.sdf` and `road.sdf` both do. In such a world the lidar and the radar run by
default (`lidar:=true`, `radar:=true`); set either to false to leave it out.
So does a chase camera behind and above the car (`chase_camera:=true`), for the developer window's
cockpit layout: `/vehicle/sim/chase_camera/compressed`.
The cameras need a GPU, or `tools/software_gl.sh` (then the clock waits for each picture:
camera lockstep, `docs/own-simulator.md`). Every world is named
`aav`, and its origin must sit on the datum in `navsat.yaml`.

With `spine:=true` the spine is in the loop: `spine_bridge` takes ego's commands, and
`spine_sim` (`aav_spine_sim`) runs the spine's logic. Its outputs come back here, to the
actuator model.

With `esp32:=true` today's car is in the loop instead: the car's own `legacy_uart_bridge`
takes ego's commands and writes its 13-byte frames over local TCP to `sim_esp32`:
`aav_spine_sim`'s `virtual_esp32`, the Rust firmware's own logic, with Controls, Measure
and Tests at `http://127.0.0.1:8766/bench` (web screens step 4). `esp32_loop:=pi|open` is
the bridge's `speed_loop.mode`. The 2025-26 C++ in Python it replaced went on 17 Dec
(`save/sim-esp32-py-2026-12-17`); `esp32_impl:=` takes only `rust`.

## Interface

### Launch: `launch/ravensim.launch.py`

Arguments: `world` (empty, test_lot, road, lot, proving_ground, or a path), `obstacle`, `start_x`, `start_y` (m),
`start_yaw` (rad), `lidar`, `cameras` (true, false, or chase: the chase camera alone), `camera_lockstep` (auto, true, false; auto = on
under `tools/software_gl.sh`), `graphics` (auto, simple, pretty; auto = pretty on a GPU), `chase_camera`, `radar`, `actuator_model`, `speed_loop`,
`payload` (kg aboard), `adaptive_brake`, `lag_scale`, `on_stands` (the car starts on stands),
`speed_wheels` (rear, or front as today's car), `free_wheel_mass` (20 kg, a guess), `faults`, `spine`, `arm`, `bridge`
(rust or python), `rc_pad` (with `spine`: an RC receiver on the spine and a PS4 gamepad as
the FS-i6X, `aav_spine_sim`'s `rc_pad`), `rc_pad_mode` (high or low), `esp32`, `esp32_loop` (pi or open), `esp32_sim_speed` (empty: the firmware's 1.0 m/s cap; `sim.launch.py` passes its `sim_speed`, so the stand-in's overspeed rule trips past ego's own top speed), `esp32_impl` (rust only), `esp32_status_port` (8766), `noise_seed`, `wheel_noise`,
`wheel_slip`, `body_springs` (false; true: the body on springs, `vehicle.yaml`'s `body_springs:`: the sensors pitch and roll with it, the cameras from `/vehicle/sim/sprung`; docs/vehicle-model.md), `clock_hz`, `real_time_factor` (1.0; 0: as fast as it can), `gps_part` (real, world, off: the GPS part, below), `imu_part` (sim, off: the IMU part, below), `sensor_noise` (plain, the default: today's sensor noise exactly; measured: the car file's sensor components, from `car_file` (empty: the default virtual car's), `imu_model.<key>:=` typed by hand winning; physics and sensor parts, step 1; the GPS's since step 2, `gps_model.<key>:=`), `stands_twin` (the virtual check of the stands model, `aav_stands`: this car on its stands, its body's truth, IMU and GPS on `/vehicle/sim/body/*`, its lidar on `/sensors/lidar/points_raw`, `sim_adapter` on `/control/car/actuator_cmd` and STANDS; no `sim_imu` or `sim_gps` here).

### Launch: `launch/vehicle.launch.py`

One virtual vehicle that is not our car, from its vehicle file (RavenBody step 7, level B of
`docs/join-the-world.md`): `car_file` (default: the sample rover's), `world` (road),
`start_x`, `start_y`, `start_yaw`, `real_time_factor`, `name`. It starts `simulator`, with
the file's `physics` (`diff_drive`) and its URDF, in the vehicle's own namespace (its name's:
`rover-1` -> `/rover_1`; `bodies.namespace`); the vehicle takes `/control/sim/cmd_vel`. A
robot also gets its sensor nodes and TF tree, as our car (0.8): its lidar on
`/rover_1/sensors/lidar/points`, `sim_imu` on `/rover_1/sensors/imu/data_raw`, and on
`/rover_1/tf`, `/rover_1/tf_static` odom -> its root (Ravensim's `publish_tf`) and its URDF's
links (`robot_state_publisher`, the wheels from Ravensim's `/rover_1/joint_states`).
Our car's file (`physics: car_model`) is refused: that is `sim.launch.py`'s. `pixi run robot`.

Robots (`robots/`): `rover` (our own sample: a 0.6 x 0.4 m box on two drive wheels and a
caster, a 2D lidar, an IMU and a GPS; `rover.urdf` and its vehicle file `rover.yaml`) and `quad`
(step 8: a 1.5 kg quadrotor, an IMU and a GPS; `quad.urdf`, `quad.yaml`). A drone flies
`mission:=` first (`'takeoff 3; hold 2; goto 10 5; land'`); `world_peer:=true` shares the
vehicle's body on the world domain 101, this computer only (`aav_peer` `world_link`,
`car_kind` drone or robot). `pixi run drone`. A drone also takes `wind:=x,y,up` and `gusts:=`
(m/s), `eyes:=true` (its `cameras.yaml`'s camera and `aav_drone`'s `drone_eyes`),
`people:=true` (the detector on it) and `land:=true` with `near_x:=`, `near_y:=` (`drone_land`:
onto the marker, `models/landing_pad`).

### Launch: `launch/part_gps.launch.py`

The GPS alone, a car file's gps slot (the digital twin, step 2); `ravensim.launch.py` includes it. `gps_part:=real` is `sim_gps` as always; `world` is `sim_gps` with `gps_stddev` and `gps_speed_stddev` 0, and `ravensim.launch.py` turns the simulator's GPS noise off too (`gps_noise:=false`, set at start: a keeper's swap to `world` later changes only `sim_gps`); `off` starts nothing.

### Launch: `launch/part_imu.launch.py`

The IMU alone, a car file's imu slot (physics and sensor parts, step 1); `ravensim.launch.py` includes it. `imu_part:=sim` is `sim_imu` as always; `off` starts nothing. `model_file`, `model_rate`, `model_noise` (empty by default: `sim_imu`'s own covariances): under `sensor_noise:=measured` the IMU component's model file, rate and overrides, so the covariances say what Ravensim adds.

### Nodes

`sim_adapter` and the sensor nodes run from `aav_sim_nodes` (Rust); their parameters are below as before.

| Node | Subscribes | Publishes |
|---|---|---|
| `sim_adapter` | `/control/sim/actuator_cmd` (AckermannDriveStamped; not with spine), `/vehicle/sim/spine_outputs` (SpineOutputs; only with spine), `/vehicle/sim/esp32_outputs` (SpineOutputs; only with esp32), `/vehicle/sim/odom`, `/joint_states` | `/vehicle/sim/cmd_vel` (Twist), `/vehicle/odom`, `/vehicle/status`, `/vehicle/steering`, `/vehicle/throttle`, `/vehicle/brake`, `/vehicle/wheels` (with spine: `/vehicle/sim/wheels`, `/vehicle/sim/steering`), `/system/source` (latched, all SIM) |
| `sim_imu` | `/vehicle/sim/imu`, `/vehicle/sim/odom` | `/sensors/imu/data_raw` (Imu, `imu_link`, no orientation) |
| `sim_gps` | `/vehicle/sim/navsat`, `/vehicle/sim/truth` | `/sensors/gps/fix` (NavSatFix, `gps_link`), `/sensors/gps/fix_velocity` (TwistWithCovarianceStamped) |
| `sim_radar` | `/vehicle/sim/radar/points` (best effort), `/vehicle/sim/odom` | `/sensors/radar/points` (best effort, `radar_link`, the TI driver's fields); only with `radar:=true` (the default) in a world that renders sensors |
| `sim_esp32` | TCP 127.0.0.1:47000 + the ROS domain: `legacy_uart_bridge`'s frames; only with `esp32:=true` (`aav_spine_sim`'s `virtual_esp32`, which also reads `/vehicle/wheels`, `/vehicle/steering`, `/vehicle/brake`, `/vehicle/sim/jacks`) | `/vehicle/sim/esp32_outputs` (SpineOutputs, 50 Hz) |
| `sim_camera_relay` | `/vehicle/sim/camera/front_left/image_raw` | `/sensors/camera/front_left/image_raw`; only with `faults:=true` in a world that renders sensors |
| `sim_lidar_relay` | `/vehicle/sim/lidar/points` (the simulator's lidar, remapped there) | `/sensors/lidar/points`, as it came; only with `faults:=true` and the lidar (TODO 246) |
| `truth_localizer` | `/vehicle/sim/truth`, TF `odom → base_link`; only with `sim.launch.py truth_pose:=true` (a test: the wiggle, TODO 149) | `/localization/odom/global` (the truth), TF `map → odom` so that `map → base_link` is the truth; `ekf_global` doesn't run |
| `simulator` (`aav_simulator`, Rust) | `/vehicle/sim/cmd_vel`, `/vehicle/sim/cameras/free_until` | `/clock`, `/joint_states`, `/vehicle/sim/truth`, `odom`, `imu`, `navsat`, `radar/points`, `/sensors/lidar/points`, `/vehicle/sim/contacts` (what the car touched: a wall, a person, a pushed cone) |
| `sim_cameras` (`aav_sim_cameras`, Rust, a process) | `/vehicle/sim/truth` | the cameras, `/vehicle/sim/cameras/free_until` |

### Parameters

| Node | Parameters |
|---|---|
| `sim_adapter` | `source` (sim; stands: `ravensim.launch.py stands_twin:=true`, announced STANDS), `actuator_model` (true), `speed_loop` (default, smooth, lqi or firm), `payload` (0 kg aboard, live), `adaptive_brake` (false, live; not with spine or esp32: `docs/stopping.md`), `spine` (false), `esp32` (false), `rate_hz` (50), `cmd_timeout` (0.2 s), `wheelbase`, `wheel_radius` (m, from `vehicle.yaml` via the launch file), `rendered`, `radar`, `lidar`, `speed_variance`, `fault.odom`; the actuators' `fault.steer` (ok, stuck), `fault.throttle` (ok, stuck), `fault.brake` (ok, weak, dead) |
| `sim_imu` | `gyro_stddev` (0.02 rad/s), `accel_stddev` (0.2 m/s²), `model_file` (empty: those; a sensor model file: its covariances at `model_rate` Hz, 200, with `model_noise`'s overrides, `sim-parts` `imu.rs` `covariances`), `imu_x` (m), `gyro_bias` (rad/s), `fault.imu`, `accel_from` (simulator: Ravensim's own reading, the default since 18 Nov; odometry: the way before, `imu.rs`), `seed` (3) |
| `sim_gps` | `gps_stddev` (0.5 m; under `sensor_noise:=measured` the simulator's covariance and status instead), `gps_speed_stddev` (0.05 m/s), `antenna_x`, `antenna_y` (m), `every` (1), `fault.gps`, `seed` (5: the velocity noise), `source` (sim; stands: the stands model's GPS, announced STANDS, `aav_stands`) |
| `sim_radar` | `radar_range` (8.4 m), `fault.radar` |
| `sim_camera_relay` | `fault.camera` |
| `sim_lidar_relay` | `fault.lidar` (ok, stop, freeze) |

`fault.<sensor>` is one of ok, stop, freeze, nan, jump and drift (GPS only: 5 m north
over a minute, then held; TODO 210). Set it live:
`pixi run sim-fault gps stop`.

The actuators' faults (TODO 159, the actuator model only) sit between the speed loop and
the car: a stuck steering actuator or throttle holds what it was asked for when it failed;
a weak brake gives 30 % of what is asked, a dead one none. `/vehicle/steering`, `throttle`
and `brake` still carry what was asked as `command`, and what the car did as `measured`.
`pixi run sim-fault brake weak`; `pixi run sim-check --actuator-faults` measures each.

### Modules

| Module | Holds | ROS? |
|---|---|---|
| `faults.py` | the sensors' fault modes, `Fault`; the actuators', `ActuatorFaults` | no |
| `sources.py` | what `/system/source` announces | no |
| `worlds.py` | which world renders which sensors (`has_sensors`); each world's lane map (`lane_map_file`); the simulator's name (`check_simulator`; the old name `own` went on 20 Nov) and `camera_lockstep` | no |
| `pose_frames.py` | `map_to_odom`: the `map → odom` that puts the car on the truth (`truth_localizer`) | no |
| `truth_localizer.py` | the node still in Python (a test's truth pose); the car's and the sensor nodes' rules are `aav_sim_nodes`' `sim-parts` (each wheel's speed, the car on stands, the actuator overrides: `car.rs`) | yes |

Models (`models/`): `cone` (a course's cone: 1 kg and not static, so a car that touches it pushes it, 19 Dec), `obstacle` (the bench's 1 m box), `post` (person-sized, for the
lidar's obstacle check in `tools/sim_check.py`), `kerb` (0.3 m high, `sim-check --kerb`), `stop_sign`,
`car` (another car, from `vehicle.yaml`'s numbers: the world sim places it in every other
virtual car's Ravensim, the digital twin's step 5. The rays meet the measured box; the
cameras draw a car inside it: the body, a glass cabin and roof, wheels, bumpers, lights, a plate and the sensor mast (19 Dec: a slab and a seat box before, a bench to the detector from behind). `test_car_model.py`),
`person` and `person_walking` (19 Dec: a figure, standing or mid-step, for the cameras' detector to name; the rays meet the post's box: a course's `things:` person and its walkers, `tools/course_run.py`; `test_worlds.py`),
`drone` (another peer's drone, the quad's 0.5 x 0.5 x 0.25 m outline: a virtual car's
Ravensim places it at the drone's height).

Robots (`robots/`, RavenBody): `rover` (step 7, `diff_drive`) and `quad` (step 8, `drone`), each a
URDF of our own and its vehicle file; `bodies.py` reads a URDF's outline for the world link
(`test_bodies.py`).

## Invariants

- Logic modules have no ROS imports and have their own tests.
- Exactly one backend takes ego's commands: `sim_adapter`, or `spine_bridge` with
  `spine:=true`, or `legacy_uart_bridge` with `esp32:=true`.
- No command for `cmd_timeout` (0.2 s): target speed 0. This copies the spine's
  watchdog, though the spine's own is shorter (0.1 s). With the spine, `spine_sim`
  quiet for `cmd_timeout`: full brake.
- The actuator model, not the simulator, sets the limits. Its numbers are `vehicle.yaml`'s
  `actuators:` section.
- Each sensor node is its own process, so a slow one can't make another late.
- The simulator's truth (`/vehicle/sim/truth`) is for checks and the GPS's velocity only;
  it never reaches localization, except in one test that asks for it by name
  (`truth_pose:=true`: `truth_localizer` in `ekf_global`'s place).
- Units: m, m/s, rad, s. Positive steering turns left. Throttle and brake are 0 to 1.

## Side Effects

- Starts `simulator` (with `obstacle:=true`, the obstacle in the car's path) and, in a world
  that renders them, the `sim_cameras` process (no window).
- Publishes `/clock` and the topics above.

## Verification

```sh
pixi run build && colcon test --packages-select aav_sim_models && colcon test-result --verbose
```

`pixi run test` runs everything. The whole loop: `pixi run sim-check` (on a machine
with no GPU: `tools/software_gl.sh pixi run sim-check`).
