# aav_things

## Overview

`things` in Rust (rclrs): a **drop-in** for `aav_things`' Python node. The same node name,
topics, QoS, parameters and answers. Ben, 17 Nov: "lets port the 4 expensive things to
rust ... so we get our performance under control" (TODO 185).

**The Python node was removed on 20 Nov** (Ben, 16 Nov: "lets remove python were possible"; tag `save/python-things`). `vectors.json` is now a **golden fixture**: the Python wrote it, and `gen_vectors.py` went with it, so never regenerate it; change it only with a reason.

```
/perception/voxels/cubes ─► the saved map's walls dropped ─► groups ─► to odom ─┐
/perception/radar/clusters ─► a speed along each ray ───────────────────────────┤
/perception/detections + camera_info ─► names ──────────────────────────────────┤
                                                                                 ▼
                                  tracker (a Kalman filter per thing) ─► /world/things
                                                                     └─► /world/things/markers
```

The default since 17 Nov with `things:=true`, in the simulator and on the car.

What it does, the gates and the memory: below.

## Interface

### Crates

| Crate | Is | ROS? |
|---|---|---|
| `crates/things-core` | grouping, the tracker, the radar's clusters, the background, the TF wait, the names, the looks | no: `cargo test` on any laptop |
| `crates/scene-core` | scenes (a still room recorded in passes, baked, its cubes dropped: `background_scene`), the keep-out pills by kind (the MPC's barriers, the web page's Monitor) and `coverage` (the web page's ① Map, live: each pass's rays, static against moved, the gaps); no dependencies | no: `cargo test -p scene-core` |
| `crates/things-node` | the node, binary `things` | yes (rclrs 0.8, `ros-env` 0.3) |

Reused, not copied: `ego-core`'s Python `hypot`, `map-chunks`' grid, `ndt-core`'s PCD
reader, `behaviour-core`'s TF buffer, `voxels`' point type.

### `things-core`

| Module | Holds | From |
|---|---|---|
| `groups` | `group`, `to_frame`, `Group`, `GroupShape` (`along_sight`, `joins`: far off, the gap reaches further along the line of sight, 19 Dec) | `groups.py` |
| `ahead` | `ahead`, `Ahead`, `Seconds`, `HORIZONS`, `widest_sigma`: where each thing will be 0.5, 1, 2, 3 s on, its filter run on with no sightings, so the doubt grows (rung 7, 29 Nov) | new |
| `camera_people` | `CameraPeople` (`look`, `listed`), `stands`, `feet_below`, `Held`: people only the camera sees (30 Dec, below) | new |
| `memory` | `Memory` (moved, still for, where it last moved, its last name), `MemoryShape`, `Lost`, `inherit` (19 Dec, TODO 0.8 5e) | new |
| `tracker` | `Tracker` (`step`, `radar`, `expire`, `at`, `rename`), `Track`, `TrackerShape`, `predict` (the motion model per kind, TODO 217, went on 13 Dec: tag `save/things-per-kind-2026-12-13`) | `tracker.py` |
| `radar` | `clusters`: a cluster cloud's rows as speeds along rays, in odom | `things_node.py` `use_clusters` |
| `background` | `Background`, `new_only`, `ChunkBackground` | `background.py` |
| `tf_wait` | `Waiting`, `Step` (an enum), `decide` | `tf_wait.py` |
| `naming` | `Namer` (`name`, `name_at`), `Lens`, `CameraMount`, `Axes` (an enum), `Standing` (with its `yaw`), `Place`, `thing_box`, `iou`, `best_label_by`, `CAR_SIZED` | `naming.py`, the Python `ground.py` (now `aav_camera_obstacles`' `ground-core`); the parked car's rules, 17 Dec |
| `whole` | `whole`, `Outline`, `is_vehicle`: a thing the camera named a vehicle goes out with a car's length (4.5 m), grown on the side the lidar can't see; the tracker keeps the face it saw (15 Dec, the parked-car runs: the box was only the near face). A near-square end (`SQUARE`) grows along the line of sight (17 Dec: it flipped across the road). `Wholes` holds each thing's way while it stays still (17 Dec, below). It grows only into what the lidar could have missed (`unseen_at_most`, 19 Dec): a side seen at a glance reaches at most two beams' spacing past its last hit | new |
| `looks` | `colour`, `caption` | `looks.py` |
| `cloud` | named columns of a `PointCloud2`, any number type | new |

### Node `things`

The same as the Python's was: every topic, QoS and parameter, with the same names and
defaults. It reads its own `config/things.yaml` (moved here from the Python, 20 Nov).

## How it matches the Python

`gen_vectors.py` played the node's whole pipeline in Python (until 20 Nov) (the map's walls, groups, odom,
the radar, the tracker, the names) and wrote every thing; `tests/vectors.rs` plays the same.

| Vectors | Clouds | Things listed | Largest difference |
|---|---|---|---|
| made up (a walker, a car, the radar, a row of posts; once with a motion model per kind, TODO 217) and recorded in Ravensim (a lidar-obstacle run) | 378 | 3,166 | 4.6e-15 m (allowed 1e-9) |

The same ids, kinds, positions, speeds, sizes and confidences. Names and the saved map's
background have their own vectors.

## Measured

Ravensim, `things:=true`, `/clock` at 100 Hz, standing; 60 s of `ps` after 75 s
(`/tmp/p1/sample_cpu.py`), Python then Rust back to back.

| World | Load at start | Python | Rust |
|---|---|---|---|
| road | 19.4 / 10.9 | 7.6 % of a core, 78 MB | **1.5 %**, 31 MB |
| campus (the 6400 x 6400 `/map` as background) | 19.4 / 19.2 | 7.4 %, 353 MB | **1.2 %**, 188 MB |

### On many cores (TODO 195)

`cargo run --release -p things-core --example timing -- maps/campus/chunks/ndt maps/campus/campus.yaml`
(Ben's MacBook, M4 Max, idle, 20 Nov):

| What | One core | rayon | Kept? |
|---|---|---|---|
| the campus `/map` (6400 x 6400) as the background, walls grown | 112 ms | **7.4 ms** | yes |
| a chunk crossing: the NDT map's 3 x 3 chunks read | 2.5 ms (worst 11.9) | **1.0 ms** (worst 3.0) | yes |
| one cloud, 700 cubes: background, groups, tracker (idle: 0.15 ms) | 0.16 ms\* | 0.20 ms\* (grouping's neighbours shared out) | no |
| one cloud, 15 cubes | 0.006 ms\* | 0.054 ms\* | no |

\* Measured while a sim league ran on the same Mac, one after the other. A cloud is too small
to share out: rayon's start-up costs more than the work.

### In the simulator

Python and Rust back to back, the same load (`ROS_DOMAIN_ID` 180-194):

| Check | Load at start | Python | Rust |
|---|---|---|---|
| `sim-check --movers-only` | 19.7 / 19.8 | 2 of 3 (the person along the roadside: goal not reached) | **3 of 3** |
| `sim-check --lidar-obstacle` | 7.7 / 26.7 | passes, 0.18 m | passes, 0.19 m |
| the movers in that first pair | 7.7 / 26.7 | 2 of 3 | 1 of 3; both logs: odometry stale, goals aborted (the load: so run again above) |
| lot + University Drive, 2 runs each, `own_calm_chunks`, reversing | 18.2 / 17.0 | 10 of 10 legs, 1 false hold | 10 of 10 legs (one run again\*), **0 false holds** |

\* One University Drive run never moved: the output mux latched STOP at start-up
(`sim_gps`, "which nobody announces on /system/source"). The same race is in both
languages' logs; not the things.

## What it does (from the Python package's README, 20 Nov)

The first form of "the things" ([the whole car](../../../docs/designs/2026-11-14_the-whole-car.md),
"Seeing: things, not just points"; TODO 156). Before it, nothing near the car had an id,
a speed or a memory. `things` turns the lidar's cubes into one list:

```
/perception/voxels/cubes ─► group (Euclidean, 0.6 m) ─► one Kalman filter each ─► /world/things
/perception/radar/clusters ─► speed along the ray ───────────┘    (odom, 10 Hz)  ─► .../markers
```

| Step | How |
|---|---|
| Group | cubes closer than `gap` (0.6 m, flat) are one thing; fewer than 2 cubes is noise; longer than 8 m is a wall (the map's job) |
| Track | one constant-velocity Kalman filter per thing (x, y, vx, vy in odom); greedy nearest association inside a 2 m gate. AB3DMOT (Weng 2020): the simple tracker is a strong baseline. Since 17 Nov (TODO 222) a pair must also pass three checks: inside the thing's own uncertainty (Mahalanobis distance² under 9.21), a like footprint (not 2.5 times larger or smaller and 0.6 m apart), and a small thing (0.8 m or less: a post, a person) no faster than 3.5 m/s since it was last seen; a parked thing unseen keeps a small speed doubt. Before, a row of thin posts hopped post to post at up to 13 m/s. The motion model per kind (TODO 217) went on 13 Dec (tag `save/things-per-kind-2026-12-13`) |
| Radar | where `radar:=true`, each cluster's mean radial speed, the car's own speed taken off, updates the nearest thing's speed along the ray |
| Memory | a thing seen 3 times stays listed 3 s after it leaves view, moving on its speed (slower than 0.5 m/s: parked). Within 4 m of the car, 30 s: the roof lidar can't see a low box there, so not seeing it says nothing. 17 Dec, only a sure speed is foretold: unseen, a thing whose speed was not told apart from standing still at its last sighting stops (`moving_chi2`), and a mover is kept no longer than it was followed (`mover_keep_ratio`). Before, pieces of a parked car slid as more of it came into view, and coasted off at 1.5-3 m/s for 3 s (below) |
| Background | `things_background:=true` (off by default): cubes on the saved map are dropped before grouping, so a wall seen again is not a new thing (`background.py`, TODO 175). Two saved maps, below. Safety never relies on it: the stop zone and the costmaps read the lidar's own topics, never `/world/things` |
| Names | `names: true` (off by default, `things_names:=true`): each thing's box is drawn into every camera's picture; the detector's box overlapping it most (IoU ≥ 0.3, score ≥ 0.5) gives its `kind` (person, car, stop sign), held 3 s unseen (`naming.py`, TODO 192). A thing reaching the cubes' 2 m ceiling (`name_ceiling`) has an unseen top, such as a stop sign's pole under its plate: it is matched on its bearing instead (`name_min_side`, 0.5). Passed in the sim: `pixi run -e ml sim-check --thing-names`. The lidar says where, the camera says what. On the car it needs the cameras' mounts calibrated (Q22). 14 Dec: a **still** thing may take a vehicle name from a weaker box, score ≥ 0.3 (`name_still_vehicle_score`): the detector scores Ravensim's parked car 0.3-0.5 as a truck most of the time, so it went unnamed in about half the `--parked-car` runs. A still thing is passed whatever its name, so this adds no risk; a moving thing keeps 0.5. The simulator's detector sends boxes from 0.3 with things named (the stop sign watcher and camera_obstacles keep their own 0.5); on the car the detector stays at 0.5. 17 Dec, a parked car keeps its name while the car goes past it (before: named 17.8 m away in 5 of 5 runs, but 0 % of the looks within 6 m of it): the detector stops boxing it near and at an angle, and the tracker starts a new thing as more of it comes into view. So for a **still** thing: a vehicle box names a car-sized one (0.9 m or more across) on its bearing too (`name_min_side`); its name is kept 30 s unseen (`name_still_hold`); and a new car-sized still thing within 0.5 m (`name_place_slack`) of a named still one's footprint in odom takes its name. The tracker's boxes lie along odom's axes: they are turned into base_link (`Standing.yaw`) before they are drawn into a picture. Scores: `docs/trials.md` |

#### The background: which saved map

| `things_background_chunks:=` | The background | Taken |
|---|---|---|
| empty | `/map`, the occupancy grid (`Background.from_grid`) | every wall cell, grown 0.25 m. On the campus that is all that isn't road or lot: a person on a path or the grass is dropped too |
| `maps/campus/chunks/ndt` | the NDT map's 3 x 3 chunks round the car (`ChunkBackground`), read again in each new chunk; the link `maps/campus/chunks` resolved once at start (the map joiner), so a link moved mid-run never mixes two folders | only where the saved 3D map has points over `background_min_z` (0.3 m): buildings and poles. 3 % of the cells round the campus start |

The scores (16 Nov, our simulator): TODO 175 in `TODO.md`.

#### Stock or ours?

| Looked at | Verdict |
|---|---|
| Autoware `multi_object_tracker` (Apache-2.0) | not on RoboStack Jazzy; pulls in Autoware's message and utility tree |
| Autoware `euclidean_cluster_object_detector` (on RoboStack, Apache-2.0) | the clustering only, in Autoware's messages, on the raw cloud; our cubes are already the cloud cut to the road |
| `laser_segmentation` (on RoboStack) | segments a 2D scan only, no tracking |
| `vision_msgs/Detection3DArray` for the output | no speed field; so `aav_interfaces/Things` |

So ours: about 300 lines of numpy, with tests.

### Interface

#### Node `things`

| In / out | Topic | Type |
|---|---|---|
| in | `/perception/voxels/cubes` | `PointCloud2`, `base_link` (aav_voxels_py) |
| in | `/perception/radar/clusters` | `PointCloud2`, the radar's frame (with `radar:=true`) |
| in | `/localization/odom/local` | `Odometry`: the car's speed, for the radar |
| in | TF | `odom ← base_link` at each cloud's stamp; `odom ← radar_link`. A cloud newer than /tf waits for it (below) |
| out | `/world/things` | `aav_interfaces/Things`, odom, 10 Hz; a named vehicle's box at least a car long (`whole`); each thing's `ahead` (`ThingAhead[]`) since 29 Nov: its place 0.5, 1, 2, 3 s on and the growing doubt (`sigma`) |
| out | `/world/things/markers` | `MarkerArray`, odom: a box coloured by kind, a speed arrow, the name and id ("person 3 1.2 m/s") |

#### Parameters (`config/things.yaml`)

| Parameter | Default | Means |
|---|---|---|
| `gap` | 0.6 m | cubes this close make one thing |
| `min_cubes`, `max_size` | 2, 8 m | noise below, walls above |
| `beam_step`, `graze`, `max_reach` | 0.2°, 3.5°, 2 m | far off, cubes join within `gap` across the line of sight and `r · tan(beam_step) / sin(graze)` along it (`max_reach` at most): a side seen at a glance stays one thing (19 Dec; `graze` π/2: `gap` alone) |
| `gate` | 2 m | farther from a thing is another thing |
| `confirm` | 3 | clouds seen before it is listed |
| `keep`, `keep_blind`, `blind_range` | 3 s, 30 s, 4 m | the memory |
| `still_speed` | 0.5 m/s | slower, an unseen thing is taken as parked |
| `gate_chi2` | 9.21 | a group further than this (Mahalanobis distance²) from a thing's own uncertainty is another thing |
| `shape_ratio`, `shape_slack` | 2.5, 0.6 m | a footprint that many times larger or smaller, and that much, is another thing |
| `small_size`, `small_speed`, `small_slack` | 0.8 m, 3.5 m/s, 0.3 m | a thing no wider never moves faster, give or take the slack |
| `moving_chi2` | 9.21 | unseen, a thing keeps its speed only if, at its last sighting, its speed against its doubt (Mahalanobis distance²) was over this; else it stops |
| `mover_keep_ratio` | 1.0 | a moving thing unseen is kept this many times as long as it was followed (`keep` at most) |
| `grow_slack` | 0.3 m | a group this much longer or shorter (wider, narrower) than its thing came into view or went out of it: the edge that moved least holds the thing, so a wall seen more and more gets no speed (19 Dec) |
| `split_gap` | 0 m (off) | a challenger (26 Dec): a group too big to be one thing (over `max_size`) is joined again with this gap (try 0.4), and a person-sized piece standing apart is a thing: someone beside a hedge |
| `creep_speed`, `creep_distance` | 0.3 m/s, 1 m | the same as `move_speed` and `move_distance`, for a thing the cameras named a vehicle: a queue that crawls up and stops is traffic (26 Dec) |
| `move_speed`, `move_time`, `move_distance`, `inherit_gate`, `inherit_for`, `inherit_across` | 0.8 m/s, 1 s, 2 m, 2.5 m, 5 s, 1 m | each thing's memory (TODO 0.8 5e, 19 Dec; `memory.rs`): it has **moved** once it went `move_speed` or faster for `move_time` s on end and `move_distance` m from where it began (a piece sliding under a second is not one); how long it has stood (`still_for`), where it last moved, the last name it had. A new thing within `inherit_gate` m of where one lost (or unseen) was last seen, in the last `inherit_for` s, takes its memory; from one that was moving, only straight on along its way (`inherit_across` m to a side): a lead car that stops, not a car coming the other way past one parked. Out on `/world/things` as `moved`, `still_for`, `moved_x`, `moved_y` (NaN: never), `named` |
| `name_vehicle_side` | 0.9 m | a thing narrower never takes a vehicle's name: a piece of a car is not a car (19 Dec) |
| `radar` | false | the launch file sets it to `radar:=` |
| `background` | false | the launch file sets it to `things_background:=` (never in `things.yaml`: a node's own block there outranks the launch's) |
| `background_scene` | empty | the launch's `things_scene:=` (`car.launch.py lab:=`): a baked scene's file (`scene-core`, the web page's Lab: BAKE). With a `voxels/` folder beside the file (a BAKE since 15 Dec writes it: the room's 0.25 m voxels, `voxel-map-core` `room.rs`), cubes on a voxel, or one beside it, are dropped (they keep the height: a person under a table stays); without one, cubes on its still cells, or a cell beside one, are dropped first, in the cubes' own frame (`base_link`: the car on stands); read again within 2 s of a new bake. Safety never relies on it |
| `cubes_from` | `voxels` | `voxels`: `/perception/voxels/cubes` (in memory in the lidar group); `voxel_map`: `/perception/voxel_map/new`, only the cubes not on the baked map (the one voxel map with a background; `lab.launch.py` sets it when a bake is there; 17 Dec). Its topic always, never in memory (`things-core` `cubes_from.rs`) |
| `background_chunks` | empty | the launch's `things_background_chunks:=`: a folder of NDT chunks, `chunks.yaml` beside it |
| `background_slack`, `background_min_z` | 0.25 m, 0.3 m | walls grown for pose error; NDT points lower are the ground |

#### Modules

| Module | No ROS? | Holds |
|---|---|---|
| `groups.py` | yes | `GroupShape`, `Group`, `group`, `to_frame` |
| `tracker.py` | yes | `TrackerShape`, `Track`, `Tracker`, `predict`, `update`, `RadarCluster`, `ground_radial_speed` |
| `looks.py` | yes | `colour`, `caption`: a thing's colour by kind and its words, for the markers (the Rust screens use the same colours: `hud_core::things`) |
| `background.py` | yes | `Background` (`from_grid`, `from_points`, `on_map`), `new_only`, `ChunkBackground`, `read_pcd`, `read_grid` |
| `tf_wait.py` | yes | `Waiting`, `decide`, `Step`, `WaitShape`: clouds waiting for their transform (tf2's MessageFilter, in short) |
| `things_node.py` | no | the node |

### Ghosts from a parked car (17 Dec)

`pixi run perception` (`tools/courses/perception.yaml`) drives past two parked cars, two
people and two cones. Things "made up": 1 m or more from all of them.

| | Run 1 | Run 2 | Run 3 | Made up, moved 3 m or more |
|---|---:|---:|---:|---:|
| before | 4 | 8 | 6 | 7 things |
| after (`moving_chi2`, `mover_keep_ratio`) | 1 | 3 | 6 | 0 |

The cause, from the cubes recorded and played through `things-core`: far off, a parked
car's roof came out as 1-2 cubes apart from its near face. Each look, the piece's middle
slid along the car (0.25 m a look) as the lidar's rings swept it; after 3-5 looks it joined
the car's own group and went unseen, and coasted at its 2-2.5 m/s for 3 s. Run 3's after
count is mostly map → odom jumps late in the run (every thing moved 1-2 m at once), not the
tracker. `vectors.rs` plays the Python's rules (`moving_chi2: 0`, `mover_keep_ratio: inf`).

### A parked car's box held still (17 Dec)

`whole` chose the way a named vehicle's box grows again in every message. Passing the
parked car, two things went wrong (the same runs, recorded):

| What | Why |
|---|---|
| the box jumped 2.15 m back | the car passed the seen side's middle, so "away from the viewer" changed sides |
| the box turned across the road (2.36 x 4.5 m, its middle 1.67 m off) | the seen side's middle slid 0.7 m/s for half a second as the view changed: taken as moving sideways |

Now `Wholes` keeps the way first chosen while the thing stays still; only a thing moving
0.5 m/s or more for `MOVING_FOR` (1 s) on end goes by its speed. `pixi run perception`,
3 runs each, the named cars' messages:

| | Turned | Jumps over 1 m | Mean off (m) |
|---|---:|---:|---:|
| before (6 runs) | 3-34 a run | 3-7 a run | 0.67-0.81 |
| after | 0 | 0 | 0.34-0.65 |

### The perception course again (19 Dec, 0.8 item 5)

`pixi run perception` now also counts turned boxes and moving statics, and scores the
things on the car's true pose (a map → odom jump is localization's, not perception's).

| Seen | Cause | Now |
|---|---|---|
| a parked car's box across the road for its whole pass (1 run in 3) | the first look was its roof, 2.1 x 1.1 m: an end by `whole`'s table; `Wholes` kept that way | the way is chosen again on a side seen `REVISE_LONGER` (0.3 m) longer, for `REVISE_FOR` (0.5 s) on end; the evidence only grows, so it never flips back |
| a wall's thing moving along itself | its middle slid as more of it came into view, and the filter learnt that as a speed | `grow_slack`: the edge that moved least holds it (`tracker.rs` `Edges`) |
| a 0.3 m piece behind a parked car named truck, then grown 4.5 m | drawn from the road up, its box overlapped the car's | `name_vehicle_side`: only a thing 0.9 m or more across takes a vehicle's name |
| the car seen from behind never named | Ravensim's car was a slab and a seat box: a bench to the detector (0.27) | a car's cabin, windows, lights and plate (`aav_sim_models` `car`) |

The scores: [docs/trials.md](../../../docs/history/trials-2026-12.md#the-perception-course-19-dec).

### Moving statics and the parked car's box (19 Dec, 0.8 row 5a)

`pixi run perception`, the cubes recorded beside each run and played through
`things-core` (`cargo run --release -p things-core --example replay -- CUBES.jsonl`).

| Seen | Cause | Now |
|---|---|---|
| 1-2 cube pieces of a parked car's side, 22-30 m off, moving 1-5 m/s for under a second (3-9 a run) | the side seen at a 4-5° glance: one beam every 0.8-1.5 m along it, each hit its own group with `gap` alone, and each hit moves with the car (a beam keeps its bearing) | `groups`: far off, the gap reaches along the line of sight (`beam_step`, `graze`, `max_reach`); across it stays `gap`, so a person beside a car stays apart. 0-1 a run, none of a car |
| a named parked car's box 4.5 m, its middle 1 m off | `whole` grew every vehicle to a sedan's length, even when the lidar saw its end and its side's last hit (Ravensim's car is our own 2.1 m car) | `whole::unseen_at_most`: a side seen at a glance reaches at most two beams' spacing and a cube past its last hit; `Wholes` holds the smallest bound while it stays still. Seen end on, or under 3.5°: 4.5 m as before. Off 1.0 → 0.2 m |

Walkers and an oncoming car are found moving as soon as before (`sim-check
--people-only`, `--movers-only`). Grouping costs 0.25 ms for a 695-cube cloud, not 0.15
(`--example timing`). The scores: [docs/trials.md](../../../docs/history/trials-2026-12.md#moving-statics-and-the-parked-cars-box-19-dec).

### People only the camera sees

30 Dec (TODO A68). The lidar makes the things; a person it missed was only drawn, and the car
drove on. With `camera_people:=true` (the default in the simulator, with perception, and on
the car) they are on the list too, so [the stop for people](../../../docs/stopping.md#only-the-camera-sees-them-30-dec)
slows the car, then stops it.

```
a box named person ─► where they stand, guessed ─► the lidar has them? ─► yes: its thing is enough
                                                             └─► no: 3 pictures ─► listed
```

| Rule | Why |
|---|---|
| The distance: the **nearer** of where the feet meet a flat road and how far someone 1.7 m tall would look that big | feet cut off read too far; a child reads too far by height |
| The doubt: 0.1 m for each metre (`camera_people_doubt`) | added to how far they may walk |
| Kept 2 s unseen; 10 s while their feet would be below the picture | the camera can't see the road at the bumper |
| No speed, and `still_for` 0 | the place wobbles, so no speed can be trusted; and the car waits for them, never goes round |
| Their `id` is 500 000 000 or more | the screens say *camera only* |

**What it can't do:** a poster of a person is a person. A flat road is assumed. A camera with
no lens (`camera_info`), so not yet calibrated, gives nobody. Logic: `things-core`'s
`camera_people.rs`.

## Invariants

- The same answers as the Python modules: `tests/vectors.rs` reads `vectors.json`, a golden
  fixture since the Python went (20 Nov): never regenerate it.
- Only the tracker uses the background. The stop zone and the costmaps see every point.
- `things-core` has no ROS; `cargo fmt` and `cargo clippy -D warnings` clean.

## Verification

```sh
cd ros/perception/aav_things && pixi run cargo test -p things-core
# recorded cubes through grouping and the tracker: which things moved
pixi run cargo run --release -p things-core --example replay -- CUBES.jsonl
pixi run build && colcon test --packages-select aav_things
```
