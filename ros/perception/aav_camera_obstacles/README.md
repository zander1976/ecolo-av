# aav_camera_obstacles

## Overview

`camera_obstacles` in Rust (rclrs): the detectors' boxes as points on the road, for our
local costmap. A pinhole camera over a flat road: the bottom edge of a person's or a car's
box is where it stands. Off by default until the cameras are calibrated (Q22).

```
/perception/detections ──┐
camera_info_topics ──────┼──► camera_obstacles ──► /perception/camera_obstacles (base_link)
/tf, /tf_static ─────────┘                    └──► /perception/camera_view (the far edge)
```

The port of `aav_detector_py`'s Python node (17 Dec, TODO 2a; the Python: tag
`save/camera-stream-detector-py-2026-12-17`). The same node name, topics and parameters.

## Interface

### Crates

| Crate | Is | ROS? |
|---|---|---|
| `crates/ground-core` | `Lens`, `Mount`, `on_road`, `box_points`, `view_edge`, `counts`, `Recent` (each camera's newest points), `xyz32` | no: `cargo test -p ground-core` |
| `crates/camera-obstacles-node` | the node, binary `camera_obstacles` | yes (rclrs 0.8, `ros-env` 0.3) |

### Node `camera_obstacles`

| In / out | Topic | Type |
|---|---|---|
| in | `/perception/detections` | `vision_msgs/Detection2DArray`; `header.frame_id` names the camera |
| in | each of `camera_info_topics` | `sensor_msgs/CameraInfo`: the lens, kept by its frame |
| in | `/tf`, `/tf_static` | `base_link` → each camera |
| out | `/perception/camera_obstacles` | `sensor_msgs/PointCloud2`, x y z float32, `base_link`, the picture's stamp |
| out | `/perception/camera_view` | the same: the far edge the cameras see; the costmap clears out to it |

| Parameter | Default | Means |
|---|---|---|
| `classes` | person, bicycle, car, motorcycle, bus, truck, cat, dog, horse | what counts; a stop sign never does |
| `min_score` | 0.5 | the lowest score that counts |
| `max_range`, `view_range` | 12.0 m | from the camera, on the road |
| `step` | 0.1 m | between points: the costmap's cells |
| `max_age` | 1.0 s | a camera silent this long drops out |
| `base_frame` | `base_link` | |
| `camera_info_topics` | `/sensors/camera/front_left/camera_info` | one per camera |

`config/camera_obstacles.yaml` holds the car's settings (`sim.launch.py`, `bench.launch.py`,
`car.launch.py` with `camera_obstacles:=true` or its part).

## Invariants

- Stop signs never become obstacles (they lock twist_mux instead).
- Every camera's newest points go out together, each time.
- No point beyond `max_range`, none above the horizon. What reads up to 1.5 times too far
  is put at `max_range` (26 Dec): the nose dips as the car brakes.
- The maths lives in `ground-core`, with no ROS, and its own tests.

## Side Effects

- None beyond its two topics.

## Verification

```sh
cd ros/perception/aav_camera_obstacles && cargo test -p ground-core   # tools/test.sh
pixi run build && colcon test --packages-select aav_camera_obstacles
```
