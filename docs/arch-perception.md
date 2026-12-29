# RavenPerception: what is around the car

**Its job:** turn the lidar, the radar and the cameras into things the car can reason
about: a scan, cubes, stop signs, lanes and tracked things.

One of the nine parts ([How it fits](how-it-fits.md#the-parts-by-name)). Folder:
`ros/perception/`.

## The picture

```text
 /sensors/lidar/points ──▶ ┌──────── lidar_group (one program) ────────┐
                           │ lidar_scan ─▶ /sensors/lidar/scan          │──▶ costmap, stop zone, AMCL
                           │ voxels ────▶ /perception/voxels/*          │──▶ costmap, stop zone
 /sensors/radar/points ──▶ │ radar_clusters ─▶ /perception/radar/clusters│
                           │ things ────▶ /world/things                 │──▶ behaviour, MPC, screens
                           └────────────────────────────────────────────┘
 the camera Pi's streams ─▶ camera_stream (detector inside) ─▶ /perception/detections
                                 ├─▶ stop_sign_watcher ─▶ /perception/stop_sign ──▶ twist_mux lock, behaviour
                                 └─▶ camera_obstacles ──▶ /perception/camera_obstacles ──▶ costmap
 /sensors/camera/*/image_raw ─▶ lane_finder ─▶ /perception/lane/geometry ──▶ lane_pose, costmap
```

The safety locks read the scan, the cubes and the steps straight from here, never from a
map ([RavenSafety](arch-safety.md)).

## Topics in and out

From [`interfaces.yaml`](interfaces.md), the main ones:

| In | From |
|---|---|
| `/sensors/lidar/points` | the VLP-16 driver, or RavenBody |
| `/sensors/radar/points` | the radar driver, or RavenBody |
| `/sensors/camera/<camera>/image_raw`, `camera_info` | the cameras, or RavenBody |
| `/localization/odom/local` | [RavenPose](arch-pose.md): to place the cubes and things |

| Out | Read by |
|---|---|
| `/sensors/lidar/scan` | costmap, stop zone, AMCL, behaviour |
| `/perception/voxels/cubes`, `ground`, `steps` | costmap, stop zone, things, screens |
| `/perception/radar/clusters` | things, screens |
| `/perception/detections` | the stop-sign watcher, `camera_obstacles`, the sensor watchdog |
| `/perception/stop_sign`, `/perception/stop_sign/distance` | twist_mux (a lock), behaviour, HUD |
| `/perception/camera_obstacles` | costmap, stop zone |
| `/perception/lane/geometry` | lane pose, costmap |
| `/world/things` | behaviour, the MPC, the screens |

## Packages

| Package | Language | Does |
|---|---|---|
| `aav_lidar_group` | Rust | one program: `lidar_scan`, `voxels`, `things`, `radar_clusters` |
| `aav_lidar` | Rust | `lidar_scan`: the cloud as a flat scan |
| `aav_voxels` | Rust | the cloud as 0.25 m cubes, ground and steps (kerbs) |
| `aav_things` | Rust | cubes and clusters as tracked things, with a speed |
| `aav_radar_clusters` | Rust | the radar's points as clusters |
| `aav_detector` | Rust | the object detector (ONNX; Core ML on a Mac). |
| `aav_stop_sign` | Rust | the stop-sign watcher: a 4 s stop, then time to pass |
| `aav_lane_finder` | Rust | lane lines from a camera |
| `aav_lane_geometry` | messages | the `LaneGeometry` message |
| `aav_voxel_map` | Rust | the one voxel map: feeds the simulator's costmap; off on the car |

The camera's stream and its detector start in `ros/sensors/aav_camera_stream`
([Camera pipeline](camera-pipeline.md)).

## What runs

| Job | What runs | Good to know |
|---|---|---|
| The lidar's nodes | one program (`lidar_group`) | it saves passing the cloud between programs |
| The costmap's lidar | the car: the flat scan. Ravensim: the one voxel map | the voxel map isn't on the car: slower, and it needs 320-430 MB ([its scores](history/trials-2026-12.md#the-one-voxel-map-feeds-the-costmap-15-dec)) |
| Lane lines | `aav_lane_finder` | |
| Things, tracked | `aav_things` | |

## What is tested

| What | How | Status |
|---|---|---|
| Each crate's logic | `cargo test` in each package (`tools/test.sh`) | [[works]] |
| The lidar stops the car for a post | `pixi run sim-check --lidar-obstacle` | [[works]] in Ravensim |
| Stop signs, the detector | `pixi run sim-check --perception`, `pixi run bench-check --perception` | [[works]] in Ravensim and on the bench |
| A parked car named by the cameras | the parked-car check | named in 3 of 4 runs (TODO 9) |
| On the car | the real VLP-16, radar and camera Pi | [[untested]] |

## Read more

[Perception](perception.md) · [Learn: lidar](learn-lidar.md) · [Kerbs](kerbs.md) ·
[Camera pipeline](camera-pipeline.md) · [Labelling](labelling.md)
