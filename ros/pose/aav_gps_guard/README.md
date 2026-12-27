# aav_gps_guard

## Overview

**navsat_transform's GPS positions on to the global EKF, its placeholders held back**
(4 Dec). Ours, in Rust.

```
/localization/navsat/odom ──▶ gps_guard ─┬▶ /localization/gps/odom ──────▶ geofence, pose_check
                                         └▶ /localization/gps/odom_ekf ──▶ ekf_global
 (navsat_transform)           drops (0, 0), the identity
```

### Why

robot_localization's `navsat_transform` takes the antenna's offset off each fix by looking
up `map -> base_link`. When that isn't in TF yet (the EKFs still starting on a busy
computer), it logs "Could not obtain map -> base_link transform" and publishes the
**identity**: the car at the map's origin, the datum.

| Step | What happened (two-car runs, 4 Dec) |
|---|---|
| 1 | `ekf_global` starts at the start spot, 100 m unsure (`initial_estimate_covariance`) |
| 2 | its first GPS position is navsat's placeholder, (0, 0): taken whole, now sure |
| 3 | every true fix, 86 m away, is refused as a 10-sigma jump |
| 4 | the planner finds the car off the road: "the car doesn't fit at the start" (205) |

7 of the 30 virtual cars in the morning's 15 runs. A real fix exactly on the datum, to the
nanometre, doesn't happen; a fix near it passes.

## Interface

**`gps_guard`** (`crates/gps-guard-node/src/main.rs`), started by `aav_localization`'s
`localization.launch.py` wherever `navsat_transform` runs (`gps:=true`)

| Item | What |
|---|---|
| Subscribes | `/localization/navsat/odom` (nav_msgs/Odometry, map): navsat_transform's position of base_link for each fix |
| Publishes | `/localization/gps/odom` (nav_msgs/Odometry): the same messages, but for the placeholder (dropped, a warning every 5 s); for the checks (the geofence, `pose_check`)<br>`/localization/gps/odom_ekf` (nav_msgs/Odometry): the same again for `ekf_global`, each pose's covariance times `cov_scale`² |
| Parameters | `cov_scale` (1.0: the covariance as navsat says, bit for bit; at least 1, read once). `localization.launch.py gps_cov_scale:=`. 12 Dec, the GPS drift league's choice C (`docs/designs/2026-12-12_world-systems.md`): trust a drifting GPS less; the launch files' default is **3** since 26 Dec ([why](../../../docs/learn-localization.md#why-the-filter-trusts-the-gps-3-times-less-26-dec)). Only `ekf_global` sees the larger covariance: the checks judge the GPS by what it says of itself |

| Crate | Holds |
|---|---|
| `crates/gps-guard-core` | `check`: `Pass`, or `Placeholder` for exactly (0, 0) with the identity orientation; `CovScale` (`new` refuses below 1 or not finite, `BadScale`; `apply` on a 6x6 covariance) |
| `crates/gps-guard-node` | the ROS node, binary `gps_guard` |

## Invariants

- Messages pass unchanged: frame, stamp, and (on `/localization/gps/odom`; on `odom_ekf` at `cov_scale` 1) covariance.
- Only navsat's placeholder is dropped; no fix is judged here (`aav_pose_check` judges).

## Side Effects

- None beyond its topic.

## Verification

```sh
cd ros/pose/aav_gps_guard && cargo test --release -p gps-guard-core
```

`colcon test --packages-select aav_gps_guard` also starts the node: a place passes, the
placeholder doesn't.
