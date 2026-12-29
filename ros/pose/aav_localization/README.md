# aav_localization

## Overview

Where the car is. Stock `robot_localization` (3.8.3, Jazzy), configured here. No code of
our own: a launch file and its config files.

| Node | Gives | Used by |
|---|---|---|
| `ekf_local` | TF `odom → base_link`: smooth, never jumps, slowly drifts | the path follower and local costmap |
| `ekf_global` | TF `map → odom`: GPS-anchored, can jump | the planner, global costmap, goals |
| `navsat_transform` | each GPS fix as a map-frame position | `ekf_global` |
| `gps_heading` ([aav_gps_heading](../aav_gps_heading/README.md)) | the heading from the GPS velocity | `ekf_global` |

The two EKFs never read each other's topic. They meet only in TF.

```
/vehicle/odom, /sensors/imu/data ──> ekf_local ──> /localization/odom/local, TF odom → base_link
  + /localization/gps/odom_ekf, /localization/gps/heading ──> ekf_global ──> /localization/odom/global, TF map → odom
/sensors/gps/fix, /localization/odom/global ──> navsat_transform ──> gps_guard ──> /localization/gps/odom_ekf, /localization/gps/odom, /localization/gps/fix
```

## Interface

### Launch `launch/localization.launch.py`

`ekf_global` is in `launch/part_localization.launch.py`, which this file includes: a car
file's localization slot (the digital twin, step 2), so it can also start alone with the
same arguments (`gps`, `global_ekf`, `ndt_ekf`, `pose_source`, `ndt_gate`, `lane_pose`, the
start pose).

| Argument | Default | Means |
|---|---|---|
| `gps` | true | false (bench, indoors): only `ekf_local`, and a static identity `map → odom` |
| `gps_heading` | true | false leaves out `gps_heading` |
| `global_ekf` | true | false: no `ekf_global`; a test, sim only (`sim.launch.py truth_pose:=true`: `aav_sim_models`'s `truth_localizer` gives `map → odom` from the simulator's truth) |
| `ndt_ekf` | false | `ekf_global` also takes NDT's pose (`/localization/ndt/pose`: x, y, yaw), with `config/ekf_global_ndt.yaml` on top. `sim.launch.py` and `car.launch.py` decide it (`ndt_ekf:=auto`, their default since 3 Dec: on where the world or the car has an NDT map, `vehicle.check_ndt_ekf`) and start NDT too |
| `pose_source` | gps | `ndt`: a challenger (TODO 210), NDT leads, the GPS checks. [aav_pose_check](../aav_pose_check/README.md)'s `pose_check` runs, and `ekf_global` reads NDT's pose and the GPS's only through it (`config/ekf_global_ndt.yaml`, then `config/ekf_global_ndt_leads.yaml`); `pose_trust_score` (empty: its file's) is NDT's score that wins a disagreement. `sim.launch.py pose_source:=ndt` starts NDT and changes the watchdog's and geofence's GPS too; the car refuses it |
| `ndt_gate` | narrow | `wide`: a challenger (6 Dec): `ekf_global` refuses NDT's fits only past 20 sigma, not 5 (`config/ekf_global_ndt_wide.yaml` on top, only where NDT feeds it), so NDT pulls the filter back at once after a stretch on a drifting GPS ([Trials](../../../docs/history/trials-2026-12.md#the-gps-drifts-ndts-gate-in-the-global-ekf-6-dec)) |
| `lane_pose`, `lane_map`, `lanemap` | false, empty, empty | a trial (TODO 155): `lane_pose` ([aav_lane_pose](../aav_lane_pose/README.md)) runs on `lane_map` (a lanes.yaml; or `lanemap`, a tiles folder's lane layer, `lane_pose_impl:=rust` only), and `ekf_global` takes its x and y, with `config/ekf_global_lane.yaml` on top (`pose1` after NDT's). `sim.launch.py lane_pose:=true` starts the lane finder too |
| `gps_cov_scale` | 3.0 | `gps_guard`'s `cov_scale`: each GPS pose's sigma times this for `ekf_global`, not for the checks (at least 1; 3 since 26 Dec: [why](../../../docs/learn-localization.md#why-the-filter-trusts-the-gps-3-times-less-26-dec)). `sim.launch.py` and `car.launch.py` pass it on |
| `health` | true | false leaves out `localization_health` |
| `localization_health_impl` | rust | [aav_localization_health](../aav_localization_health/README.md) (Ben, 16 Nov); the only one since the Python went on 20 Nov |
| `start_x`, `start_y`, `start_yaw` | 0, 0, 0 | where the car starts: m east and north of the datum, rad counter-clockwise from east |
| `start_yaw_sigma` | empty | the start heading's doubt, rad: empty, `ekf_global.yaml`'s 0.32 (18°); 0.05 when `start_yaw` was measured (`car.launch.py` passes it on) |
| `use_sim_time` | false | |

### Topics

| Node | In | Out |
|---|---|---|
| ekf_local | `/vehicle/odom` (vx, vy, vyaw), `/sensors/imu/data` (yaw rate) | `/localization/odom/local`, TF |
| ekf_global | the same, plus `/localization/gps/odom_ekf` (x, y), `/localization/gps/heading` (yaw); with `ndt_ekf:=true`, `/localization/ndt/pose` (x, y, yaw); with `lane_pose:=true`, `/localization/lane/pose` (x, y: sure across the lane only) | `/localization/odom/global`, TF |
| navsat_transform | `/sensors/gps/fix`, `/sensors/imu/data`, `/localization/odom/global`, TF `base_link → gps_link` | `/localization/gps/odom`, `/localization/gps/fix` |

### Services

| Service | Server |
|---|---|
| `/ekf_local/set_pose`, `/ekf_global/set_pose` (also `enable`, `reset`, `toggle` under each) | the EKFs (renamed so they don't collide) |
| `/fromLL`, `/toLL`, `/datum` | navsat_transform |

### Config

| File | Key settings |
|---|---|
| `config/ekf_local.yaml` | 30 Hz, `two_d_mode`, `world_frame: odom` |
| `config/ekf_global.yaml` | 30 Hz, `world_frame: map`; GPS fixes refused past 3.4 sigma of 3 times the receiver's own (`odom1_pose_rejection_threshold`: about 10 of its own), GPS headings past 5 (`imu1_pose_rejection_threshold`, 15 Dec); yaw process noise 0.001 (0.01 until 26 Dec); x, y start 200 m unsure, so the first fix decides them |
| `config/ekf_global_ndt.yaml` | only with `ndt_ekf:=true`: `pose0` = NDT's pose, x, y, yaw; refused past 5 sigma; `smooth_lagged_data` with 1 s of history (NDT's poses carry the cloud's stamp, so they come late) |
| `config/ekf_global_ndt_leads.yaml` | only with `pose_source:=ndt`: `pose0` = `/localization/pose_check/ndt_pose`, `odom1` = `/localization/pose_check/gps_odom`: the two never reach the filter together |
| `config/ekf_global_ndt_wide.yaml` | only with `ndt_gate:=wide` and NDT on: NDT's fits refused past 20 sigma, not 5 |
| `config/ekf_global_lane.yaml` | only with `lane_pose:=true`: `pose0` = the lane pose, x and y; refused past 5 sigma; `smooth_lagged_data` (the picture's stamp) |
| `config/navsat.yaml` | `wait_for_datum: true`; `datum` [45.3860, -75.6960, 0] is a placeholder near Carleton (TODO: the test site) |

## Invariants

- REP-105: `map → odom → base_link`. `map` is x east, y north, origin = the datum.
- Keep the datum's third value, `magnetic_declination_radians` and `yaw_offset` at 0:
  they would rotate the map frame.
- No magnetometer: the start heading comes from `start_yaw`; then the gyro carries it,
  and GPS corrects it while moving.
- A GPS fix more than about 10 of its own sigma off (a 20 m jump) is refused, except the first; the sensor
  watchdog holds navigation for a jump meanwhile.
- Antenna offset comes from TF (`vehicle.yaml`), so its place there matters.
- Parameter names checked against robot_localization 3.8.3's source.

## Side Effects

- Publishes TF `odom → base_link` and `map → odom` (or a static `map → odom` without GPS).
- Publishes the topics and serves the services above.

## Verification

This package has no tests of its own (config only); `aav_bringup`'s
`test_sim_launch.py` checks `ndt_ekf` and `ekf_global_ndt.yaml`, `pose_source` and
`ekf_global_ndt_leads.yaml`, `ndt_gate` and `ekf_global_ndt_wide.yaml`, `lane_pose` and `ekf_global_lane.yaml`.

```sh
pixi run build && colcon test --packages-select aav_localization && colcon test-result --verbose
pixi run sim-check        # Ravensim: compares /localization/odom/global with the truth
pixi run tools/ros.sh --local python3 tools/heading_check.py    # the global EKF's heading, forward and reversing
```

`pixi run test` runs everything.
