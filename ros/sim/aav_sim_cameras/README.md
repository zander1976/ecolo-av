# aav_sim_cameras

## Overview

**Our simulator's cameras.** Bevy draws the world from each camera on the car, offscreen,
and reads each picture back. The pictures go out on the car's camera topics, with Gazebo's old
picture size, lens, rate, encoding and frame, so nothing downstream can tell the two apart.
The plan: [our own simulator](../../../docs/designs/2026-11-05_own-simulator.md); how to
use it: [docs/own-simulator-cameras.md](../../../docs/own-simulator-cameras.md).

```text
 the core simulator ──/vehicle/sim/truth──► sim_cameras ──► /sensors/camera/<cam>/image_raw
   (or a scripted drive)                    (Bevy, no window) /sensors/camera/<cam>/camera_info
                                                              /vehicle/sim/chase_camera/image_raw
```

| Camera | Topic | Frame | Mount |
|---|---|---|---|
| front left | `/sensors/camera/front_left/` | `camera_left_link` | `vehicle.yaml` |
| front right | `/sensors/camera/front_right/` | `camera_right_link` | `vehicle.yaml` |
| rear | `/sensors/camera/rear/` | `camera_rear_link` | `vehicle.yaml` |
| chase | `/vehicle/sim/chase_camera/` (no camera_info) | `base_link` | `config/cameras.yaml` |

All four: 640 x 360, rgb8, 10 Hz. The three car cameras: focal 343 px, centre (320, 180),
no distortion. The chase camera: 70 degrees across.

## Subdirectories & Boundaries

| File | What it is |
|---|---|
| `crates/camera-core/` | no Bevy, no ROS: lenses and camera_info (`lens.rs`), what `graphics:=pretty` adds (`pretty.rs`: surfaces, their grain, the sky; `sky.rs`: which sky for a GPU; `lawn.rs`: where grass blades grow; `season.rs`: Christmas's date, the crowns, their snow caps, the bulbs and their twinkle; `winter.rs`: what each surface wears in winter, the snow-over-grass picture, evergreens, bare trees, snow banks; `paint.rs`: the road paint from the lane layer or `lanes.yaml`; `paint_source.rs`: which one a world takes; `water.rs`: which shape is the water, and its map (metres from a bank, river, canal or pond); `sun.rs`: where the sun is over Carleton at a `sun_time:=`, a time alone today in Ottawa, how much is night, and the dusk sky's numbers (`dusk`: more ozone and a brighter sun into the air round sunset; `night_glow`); `follow.rs`: the views' chase camera's spring (critically damped, 0.5 s, a jump over 20 m snaps) and the free camera; `stop_sign.rs`: where the world's stop signs are and their sizes, one source for the views and the map's cells; `lamps.rs`: the street lamps (`lamps.yaml`, RavenTiles' `lamps/`), on from the sun 1 degree under, the nearest few for real lights), mounts and topics (`rig.rs`), the shared world type (`world.rs`), the core's world as that type (`core_world.rs`), OBJ meshes, with their corners' colours (`obj.rs`), when each camera is due (`schedule.rs`), pictures (`frame.rs`), the `CameraRenderer` trait and `Cameras` (`lib.rs`) |
| `crates/sky-look/` | the pretty sky in Bevy (the Atmosphere, or the skybox and fog), shared with the views in a browser (`aav_web_views`); which sky is `camera-core`'s `sky.rs`, from the GPU's abilities |
| `crates/world-look/` | Ravensim's pretty world in Bevy (materials and pictures, the sun and shadows, ambient, Christmas, grass blades, the water), shared with the views in a browser; it reads no file itself |
| `src/lib.rs` | `BevyRenderer`: the trait in Bevy, offscreen, stepped by hand |
| `src/scene.rs` | a `SimWorld` as Bevy's meshes, materials, sky and sun (`world-look`, files from the disk), under one root turned from ROS's z-up to Bevy's y-up; pretty's sky is today's skybox and fog; with `sun_time:=`, Bevy's `Atmosphere` (the skybox where the adapter has no compute shaders) |
| `src/grass.rs` | the grass blades (GEMI's `bevy_grass`, MIT, through `world-look`) on the lawn, and their wind on sim time |
| `src/main.rs` | the program `sim_cameras`: the timing check, `--bench`, `--save`, `--ros` |
| `src/ros.rs` | the node `sim_cameras` (feature `ros`). Its docstring lists its topics |
| `config/cameras.yaml` | each camera's lens, rate, topic and frame |
| `tests/render.rs` | the pictures on this computer's GPU |

## Interface

```sh
pixi run sim-cameras                         # the test world, 10 s: the timing check
pixi run sim-cameras --save /tmp/pics        # and keep each camera's first picture
pixi run sim-cameras --from 18 --speed 0     # parked 7 m from the stop sign
pixi run sim-cameras --bench 300             # as fast as it can
pixi run sim-cameras --ros                   # publish, a scripted drive, wall-clock stamps
pixi run sim-cameras --ros --pose truth      # draw where /vehicle/sim/truth says, its stamps
pixi run sim-cameras --ros --pose sprung     # where /vehicle/sim/sprung says: the sprung
                                             # body (the simulator's body_springs)
pixi run sim-cameras --world maps/campus/campus.sdf --at 49,-71,0 --save /tmp/pics
                                             # an SDF world, parked there (x, y, yaw)
pixi run sim-cameras --world W --at 10,2,6,0,0.1,0.7 --rig R/cameras.yaml --save DIR
                                             # another vehicle's cameras, in the air there
                                             # (x,y,z,roll,pitch,yaw); R: robots/quad.
                                             # --namespace drone_1: its topics' first name
pixi run sim-cameras --world W --cameras front_left --poses p.csv --save DIR
                                             # one picture per camera at each x,y,yaw
                                             # line, then stop (tools/lane_data.py)
pixi run sim-cameras --world W --paint-from lanes_yaml   # the paint from lanes.yaml,
                                             # not the lane layer (--lanemap DIR: that one)
pixi run sim-cameras --graphics simple       # the plain look; pretty: grain, sky, haze,
                                             # grass blades, the season
                                             # (auto, the default: pretty on a GPU)
pixi run sim-cameras --graphics pretty --grass off      # no blades (light: fewer on the car's)
pixi run sim-cameras --season christmas      # winter (snow, wet roads, bare trees and
                                             # evergreens, banks), lights; none: no season
                                             # (auto, the default: Christmas 25 Nov to 6 Jan)
pixi run sim-cameras --graphics pretty --sun-time 2026-12-21T15:00
                                             # the sun where it is over Carleton then
                                             # (Ottawa's local time; empty: the world's)
```

| Switch | Default | Tests pin |
|---|---|---|
| `--graphics` (`graphics:=`) | `auto`: pretty on a GPU, simple in software | `simple` |
| `--season` (`season:=`) | `auto`: Christmas from 25 Nov to 6 Jan | `none` |
| `--grass` | `full` (pretty only) | - |
| `--sun-time` (`sun_time:=`) | empty: the world's own sun (pretty only); a time alone (`12:00`) is today in Ottawa | - |

With `--world`, the pretty pictures paint the road (centre, lane, edge and stop lines) in
place of the world's own paint shapes, from the world's **lane layer** (22 Dec; the lane
layer plan, step 11): `<world>.lanemap/` beside the world file (the road world's), else
`chunks/` beside it (the campus's). With no layer there, from its `lanes.yaml`
(`<world>.lanes.yaml`, else `lanes.yaml`); the log's one `road paint:` line says which,
and why. `--paint-from lanes_yaml` (as `lane_graph:=lanes_yaml`) skips the layer;
`--lanemap DIR` names a tiles folder (refused without a layer, as `lanemap:=`). The lots'
stall lines still come from `lanes.yaml` (the layer has none).

| Paint | From the lane layer | From `lanes.yaml` |
|---|---|---|
| edge lines | each kerb's, 0.5 m inside it | 0.5 m in from each road's edge |
| centre | yellow where a lane the other way is beyond the line; solid or dashed as the layer draws it | yellow: dashed, solid or double, as `centre:` says |
| lane lines | white, as drawn | white, dashed |
| side roads' mouths | no paint: the layer's lanes stop short of every junction | `sides:` break the edge lines |
| the public roads (Bronson, Riverside, Prince of Wales) | none: not in the campus's layer | painted |

How they look: [Grass blades](../../../docs/own-simulator.md#grass-blades-29-nov),
[Christmas](../../../docs/own-simulator.md#christmas-seasonchristmas-29-nov).

`pixi run virtualcar` (ours is the default) starts it with `--ros --pose truth --world <the world>`
(`aav_sim_models` `worlds.sim_cameras_command`). With `--ros` it also reads
`/vehicle/sim/entities` and draws each model placed while running, each under its own
entity, and `/vehicle/sim/entity_poses`, which moves them (one transform each, no rebuild:
the other virtual cars' bodies move at 10 Hz). With `faults:=true` the
front left picture goes elsewhere: `--image-topic front_left=/vehicle/sim/camera/front_left/image_raw`
(its camera_info stays). A virtual car file's `cameras` slot (RavenBody step 9, under
`sensor_noise:=measured`) adds `--camera-rate rear=5` (Hz) and
`--camera-mount-error front_left=x,y,z,roll,pitch,yaw` (where the camera really sits off
vehicle.yaml's mount: its picture moves, its frame and camera_info stay; `camera-core`
`Rig::set_rate`, `Rig::move_mount`). A computer with no GPU draws in software: put
`tools/software_gl.sh` in front (Mesa's lavapipe); `--software` asks for it beside a GPU.
The log's first line says which adapter draws.

In Rust, for the core simulator (no ROS needed):

```rust
let rig = Rig::from_yaml(CAMERAS_YAML, VEHICLE_YAML)?;
let renderer = BevyRenderer::new(&rig, &world)?;   // world: camera_core::SimWorld
let mut cameras = Cameras::new(rig, renderer);
let frames = cameras.tick(&car_in_map, sim_time)?;  // only the cameras due now
```

## Invariants

- **Its own Cargo workspace, no `package.xml`**: colcon and the car's builds never compile
  Bevy. Runs on a Mac or a Linux desktop (with no GPU: in software), never on the Orin.
- The camera mounts come from `vehicle.yaml`: the only place car measurements live.
- Pictures are stamped with the car pose's time, and drawn on the whole tenths of sim
  time, as Gazebo's 10 Hz sensors were. With `--pose truth` they also publish
  `/vehicle/sim/cameras/free_until`, the next picture's sim time: with camera lockstep
  Ravensim's clock waits there, so software drawing keeps 10 Hz in sim time.
- The car cameras never see the car's body; only the chase camera does.
- Logic goes in `camera-core`, with its own tests.

## Side Effects

- Uses the GPU, or with none a software renderer (lavapipe, on the CPU). With `--ros`: publishes the camera topics above, through
  `tools/ros.sh --local`, so it never meets a real car.
- It doesn't announce on `/system/source`: the simulator that starts it does, as
  `sim_adapter` does for the cameras (`aav_sim_models/sources.py`).

## Verification

```sh
cd ros/sim/aav_sim_cameras && cargo test -q -p camera-core   # tools/test.sh runs this
pixi run cargo test --release                                # the pictures too: needs a GPU
pixi run sim-cameras --seconds 20                            # the timing check
```
