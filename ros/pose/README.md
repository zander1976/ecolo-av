# ros/pose

## Overview

**Where am I?** Two stock robot_localization filters, as REP-105 asks:

```
map ──ekf_global (GPS, GPS heading)──▶ odom ──ekf_local (wheels, IMU)──▶ base_link
```

## Subdirectories & Boundaries

| Package | What it does | Main output |
|---|---|---|
| [aav_localization](./aav_localization/README.md) | config and launch for `ekf_local`, `ekf_global` and `navsat_transform` | TF `map→odom→base_link`, `/localization/odom/*` |
| [aav_gps_guard](./aav_gps_guard/README.md) | navsat_transform's GPS positions on to `ekf_global`, but for the map's origin navsat puts out before it can find the car in TF (4 Dec); Rust | `/localization/gps/odom` |
| [aav_gps_heading](./aav_gps_heading/README.md) | a heading from the GPS's Doppler velocity, while the car moves; Rust (the Python removed 20 Nov) | `/localization/gps/heading` |
| [aav_ndt](./aav_ndt/README.md) | NDT on a saved lidar map, in Rust; never TF; into `ekf_global` where there is an NDT map (`ndt_ekf:=auto`, the default since 3 Dec), never with `ndt_ekf:=false` | `/localization/ndt/pose` |
| [aav_pose_check](./aav_pose_check/README.md) | beside the default it watches NDT against the GPS and stops the car while they disagree (26 Dec); a challenger (TODO 210, `pose_source:=ndt`): NDT leads `ekf_global`'s pose, the GPS only checks it; says which is wrong when they disagree; seeds a lost NDT from AMCL or the GPS; HOLD (an ERROR the watchdog stops on) when neither is trusted | `/localization/pose_check/status` |
| [aav_amcl](./aav_amcl/README.md) | a trial: AMCL in Rust, stock `nav2_amcl`'s place (`amcl_impl:=rust`, the default; `stock` the fall-back); never TF, scored only | `/localization/amcl/pose` |
| [aav_lane_pose](./aav_lane_pose/README.md) | the lane finder's lines against the lane map, the car's place across its lane; into `ekf_global` with `lane_pose:=true` (`stack:=ours`); Rust (13 Dec; the Python went 15 Dec) | `/localization/lane/pose` |
| [aav_level_body](./aav_level_body/README.md) | the body's sway from the IMU (TODO 5c, `level_body:=true`, off by default): two leaf frames for `voxel_map` to level the lidar; the IMU's self-check while standing (warn only); Rust | `/tf` `base_link → body → body_lidar`, `/localization/level_body/status` |
| [aav_localization_health](./aav_localization_health/README.md) | warn-only checks: gyro bias, IMU mounting, GPS quality, stamps, frames, TF, front wheels, runaway EKFs; Rust (the Python removed 20 Nov) | `/localization/health`, `/diagnostics` |

## Invariants

- REP-105 frames; map x east, y north, origin at the datum.
- No magnetometer: the start heading is `start_yaw`, then GPS heading once moving.
- No GPS heading below 0.3 m/s, or when the GPS and wheel speeds disagree.

## Side Effects

- Publishes TF and odometry; serves the EKF `set_pose` and navsat `fromLL`/`toLL` services.

## Verification

- Run: `pixi run test`; `aav_localization` has no tests of its own (see its README);
  `aav_localization_health`'s checks are tested without ROS.
