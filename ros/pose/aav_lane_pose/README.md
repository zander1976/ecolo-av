# aav_lane_pose

## Overview

`lane_pose` in Rust (rclrs): **the default since 13 Dec** (Ben, 13 Dec: "Lets try to
update everything to the modern versions all in rust"); its Python twin
(`aav_lane_pose_py`) went on 15 Dec (git tag `save/python-fallbacks-2026-12-15`).

```text
 lane_finder ──lines──┐
                      ├─► lane_pose ──► /localization/lane/pose ──► ekf_global
 lane map ──centre────┤    (gates)       sure across, 50 m along     (x, y)
 TF map → base_link ──┘
```

What it does and why (the gates, the covariance): `aav_lane_pose_py`'s README.

## Interface

### Crates

| Crate | Is | ROS? |
|---|---|---|
| `crates/lane-fix` | `seen_from`, `LanePose::update` (the gates: `Refusal`, an enum), `across_covariance`, `Settings`, `Line`, `Seen`, `Fix`, `Pose` | no: `cargo test` on any laptop |
| `crates/lane-pose-node` | the process, binary `lane_pose` | yes (rclrs 0.8, `ros-env` 0.3) |

`lane-fix` uses `aav_behaviour`'s `behaviour-core` for the lane map (`LaneMap::lane_at`,
`roads_at`, `lanes::load`) and Python's `hypot`; the node uses its TF buffer. Reused, not
copied.

### Node `lane_pose`

| In / out | Topic | Type |
|---|---|---|
| in | `/perception/lane/geometry` | `aav_lane_geometry/LaneGeometry`: the lines in base_link (lane_finder) |
| in | `/tf`, `/tf_static` | where the filter has the car (`map → base_link`) at the picture's stamp, else the newest |
| out | `/localization/lane/pose` | `geometry_msgs/PoseWithCovarianceStamped`, map frame, the picture's stamp |

Parameters: `lane_map` (a `lanes.yaml`) or `lanemap` (a tiles folder: its lane layer, loaded whole and validated; the lane layer plan, step 6; one of the two needed) and the gates and covariance, by the same
names and defaults as the Python's (`aav_lane_pose_py`'s README). Every 10 s it logs how many
pictures each gate refused (`junction 14, ok 120, ...`).

### When it runs

`localization.launch.py`, with `lane_pose:=true`. `car.launch.py` and `sim.launch.py` pass it on.

## Invariants

- The same answers as `lane_fix.py`: `tests/vectors.rs` reads `vectors.json`, which
  `gen_vectors.py` wrote from the Python (1,500 line pairs, 300 covariances, 1,000
  `roads_at` points on 5 maps, 20 runs of 250 pictures: every gate). The reasons and
  roads the same; the numbers within 1e-9 (the same bits on the Mac that wrote them).
  The Python (`aav_lane_pose_py`) and its generator went on 15 Dec (git tag
  `save/python-fallbacks-2026-12-15`): the vectors are now the spec.
- `lane-fix` has no ROS; no `unwrap` in library code; `cargo fmt` and
  `cargo clippy -D warnings` clean. `Cargo.lock` committed; builds use `--locked`.

## Where it differs from the Python

| Python | Rust |
|---|---|
| waits up to 50 ms for TF at the picture's stamp | looks once, then takes the newest (as the Python does after its wait) |
| `step:=0` walks the lane for ever | `step` must be above 0: the node won't start |

## Side Effects

- Publishes `/localization/lane/pose`; reads the lane map once at start. Stops cleanly on
  SIGINT, SIGTERM or SIGHUP.

## Verification

```sh
cd ros/pose/aav_lane_pose && cargo test --locked -p lane-fix   # tools/test.sh
pixi run build && colcon test --packages-select aav_lane_pose && colcon test-result --verbose
```

| Test | Covers |
|---|---|
| `lane-fix` unit tests | the lines, a straight lane both ways, the gates and their counts, the covariance |
| `tests/vectors.rs` | `lane_fix.py`'s answers (above) |
| `test/test_lane_pose_node.py` | the process: a car 0.3 m left of its lane's centre, the pose there; no line, nothing |
