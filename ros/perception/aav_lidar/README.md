# aav_lidar

## Overview

`lidar_scan` in Rust (rclrs): the only one. A port of `aav_lidar`'s Python node: the same
node name, topics, QoS, frame and ranges. Ben, 17 Nov: "lets port the 4 expensive things to
rust ... so we get our performance under control" (TODO 185).

```
/sensors/lidar/points ──► lidar_scan (Rust) ──► /sensors/lidar/scan
   (0.9 MB cloud)                                  (720 ranges round base_link)
```

The default since 17 Nov, in the simulator and on the car. The Python node was removed on
22 Nov (tag `save/python-fallbacks-1`); `aav_lidar` keeps `scan.py` and `ground.py`.

## Interface

### Crates

| Crate | Is | ROS? |
|---|---|---|
| `crates/lidar-scan` | `ScanShape`, `body_box`, `flatten`, `tops`; `ground` (the body-roll sums) | no: `cargo test` on any laptop |
| `crates/lidar-scan-node` | the node, binary `lidar_scan` | yes (rclrs 0.8, `ros-env` 0.3) |

It reuses `aav_voxels`'s `voxels` crate: `Point`, `Body`, the lidar's `Mount` and the
`PointCloud2` reader.

### Node `lidar_scan`

| In / out | Topic | Type |
|---|---|---|
| in | `/sensors/lidar/points` | `sensor_msgs/PointCloud2`, reliable, depth 1 |
| out | `/sensors/lidar/scan` | `sensor_msgs/LaserScan`, best effort, `base_link`, the cloud's stamp; `intensities`: how high (m) the thing at each range stands (26 Dec), 0 where nothing is |

| Parameter | Default | Means |
|---|---|---|
| `min_height`, `max_height` | 0.3 m, 2.0 m | points between these heights count |
| `angle_min`, `angle_max`, `angle_increment` | -π, π, 0.5° | 720 directions |
| `range_min`, `range_max` | 0.2 m, 30 m | from `base_link` |
| `scan_time` | 0.1 s | |
| `lidar_xyz`, `lidar_rpy` | none: must be given | `vehicle.yaml`'s `lidar_link` |
| `body` | none: must be given | the car's own outline: [x from, x to, half width] |

The node reads no `vehicle.yaml`: the launch file passes it the car's
numbers (`voxels_car`, as for `aav_voxels`).

## How it matches the Python

| Vectors | Clouds | Ranges | Different |
|---|---|---|---|
| made up (`aav_voxels_py`' test lot) | 7 | 4,440 | 0 |
| recorded in Ravensim (every 12th point) | 3 | 2,160 | 0 |

A range may land in the next direction if a point sits on the line between two, at most 1
in 1,000; none did.

## Measured

Ravensim, `things:=true`, `/clock` at 100 Hz, standing; 60 s of `ps` after 75 s
(`/tmp/p1/sample_cpu.py`), Python then Rust back to back.

| World | Load at start | Python | Rust |
|---|---|---|---|
| road | 19.4 / 10.9 | 4.8 % of a core, 152 MB | **2.0 %**, 46 MB |
| campus | 19.4 / 19.2 | 5.1 %, 162 MB | **1.9 %**, 53 MB |

## Invariants

- The same ranges as `scan.py`: `tests/vectors.rs` reads `vectors.json`, which
  `gen_vectors.py` writes from the Python. Change one, change both, write the vectors again.
- `lidar_impl:=` takes `rust` only; it stays as a challenger's hook.
- `lidar-scan` has no ROS; `cargo fmt` and `cargo clippy -D warnings` clean.

## Verification

```sh
cd ros/perception/aav_lidar && pixi run cargo test -p lidar-scan
pixi run build && colcon test --packages-select aav_lidar
```

## The Python half: the launch file, the config and the maths

Until 13 Dec a package of its own (the Python `aav_lidar`, beside the Rust `aav_lidar_rs`); merged into this one, which installs both. The Python has no node: its modules are the Rust's yardstick in the tests, and other packages import them.

### Overview

The flat lidar scan's maths, in Python with no ROS: `scan.py` and `ground.py`. The node
that runs is Rust: [`aav_lidar`](../aav_lidar/README.md)'s `lidar_scan` (its topics
and parameters are there).

The Python node here (`lidar_scan.py`) was removed on 22 Nov 2026 (Ben: "lets start
removing the python fall back after being tested enough times"; git tag
`save/python-fallbacks-1`). The package stays for what still imports it:

| Who | Imports |
|---|---|
| `aav_navigation`'s `navigation.launch.py` | `scan.body_box` (the car's own outline, for the Rust nodes) |
| `aav_voxels_py`, `aav_voxels`' tests | `scan.to_base`, `scan.body_box`, `scan.rotation` |
| `aav_lidar`' `gen_vectors.py` and node test | `scan.flatten`, `ScanShape`, `to_base` (the Rust's yardstick) |
| `tools/sim_check.py`, `tools/tests/test_lidar_roll.py` | `scan`, `ground` |

### Interface

#### Modules

| Module | No ROS? | Holds |
|---|---|---|
| `scan.py` | yes | `ScanShape`, `rotation`, `to_base`, `flatten`; `body_box` (the car's own outline plus its margins, `SELF_MARGIN`, `FRONT_MARGIN`: `aav_voxels_py` uses it too) |
| `ground.py` | yes | body roll against the lowest beams: `ground_hit`, `worst_ground_height`, `max_safe_roll`, `VLP16_ELEVATIONS`. Sums only; the node doesn't use it (TODO 52e) |

There is no node, launch or config folder: `aav_navigation` starts `aav_lidar`'s node.

### Invariants

- `scan.py` and `ground.py` have no ROS imports, and their own tests.
- Output is in `base_link` (REP-105): x forward, y left, on the road under the rear axle.
- Each range is the nearest point between `min_height` and `max_height`; `inf` where none.
- Points inside the car's own outline never count.
- The body is taken as level. In a hard turn the road on the outside can rise above
  `min_height` (see `ground.py`). The simulator has no suspension, so it can't show this.

### Side Effects

- None: sums only.

### Verification

```sh
cd ros/perception/aav_lidar && python3 -m pytest -q        # the logic, no ROS
pixi run build && colcon test --packages-select aav_lidar && colcon test-result --verbose
```

`tools/test.sh` runs the first; `pixi run test` runs everything. In Ravensim:
`pixi run sim-check --lidar-obstacle`.
