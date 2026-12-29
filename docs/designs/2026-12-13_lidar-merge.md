# The lidar group: four parts, one program

* **Author:** Ben Woodhead
* **Status:** Decided (Ben, 13 Dec: "we certainly should merge all the lidar stuff together
  and fix that problem"). Steps 1-4 built (13 Dec): `aav_lidar_group`, the default;
  step 5 waits for car day
* **Date:** 2026-12-13
* **Builds on:** [the load check](../history/load-check-2026-12-13.md)

---

## The problem

Four programs work on the lidar and radar. Each was built or ported on its own.

```text
/sensors/lidar/points ──┬──▶ lidar_scan ──▶ /sensors/lidar/scan
   (the big cloud)      ├──▶ voxels ──────▶ /perception/voxels/cubes ──▶ things ──▶ /world/things
                        │                   /perception/voxels/ground, steps, status
                        ├──▶ ndt, the watchdog, the screens
/sensors/radar/points ────▶ radar_clusters ─▶ /perception/radar/clusters ──▶ things
```

| Cost | Why |
|---|---|
| The cloud is received twice (`lidar_scan`, `voxels`) | each program has its own subscription, and its own copy |
| The cubes go out and come back in (`voxels` → `things`) | a publish and a subscribe between two programs on the same computer |
| Four programs: four DDS participants, four sets of threads, about 60-120 MB each | each one is a whole ROS process |

## The answer

**One program, `lidar_group`, with the same four ROS nodes inside it.**

```text
                    ┌──────────────── lidar_group (one process) ────────────────┐
/sensors/lidar/points ─▶ one cloud callback ─▶ lidar-scan ──▶ /sensors/lidar/scan │
                    │          │                                                 │
                    │          └────────────▶ voxels ─────▶ /perception/voxels/* │
                    │                           │ cubes, passed in memory         │
/sensors/radar/points ─▶ radar-clustering ──▶ things-core ──▶ /world/things      │
                    │                         /perception/radar/clusters         │
                    └────────────────────────────────────────────────────────────┘
```

| Rule | So that |
|---|---|
| The **same node names** (`lidar_scan`, `voxels`, `things`, `radar_clusters`), the same parameters, the same topics | nothing downstream changes; `docs/interfaces.yaml` stays as it is; launch overrides still work |
| The maths stays in the crates it lives in today (`lidar-scan`, `voxels`, `things-core`, `radar-clustering`) | no maths is copied; each crate's tests stay |
| **One** subscription to the cloud; scan and cubes from the same message | the cloud is read once |
| The cubes go to `things-core` **in memory**; `/perception/voxels/cubes` is still published for the costmap, the stop zone and the screens | one fewer trip through DDS |
| The radar's clusters go to `things-core` in memory too | the same |
| A node can still be turned off (`lidar:=`, `voxels:=`, `things:=`, `radar:=`) | the switches work as today |

Ego already does this: `ego` and `look_ahead` are two nodes in one program
(`aav_ego_rs`).

## What stays separate

| Part | Why |
|---|---|
| `ndt` | it is localization, not perception, and it is heavy: it must not slow the scan |
| the safety locks, the stop zone, the watchdog | a crash in the lidar group must not take a lock down |
| the lidar's driver | it can hang on its device |

## Steps

| # | Step | Done when |
|---|---|---|
| 1 | New package `ros/perception/aav_lidar_group` (the plain name: no `_rs`, ros/README.md): one binary that builds the four nodes from the existing crates | it builds; `cargo clippy` clean. **Done** (13 Dec): each node's logic moved from its program's `main.rs` into its own crate's `lib.rs`, which both programs build from; `lidar-group-core` (no ROS) holds the wiring and the newest-only slot |
| 2 | The same answers: the group's topics against the four separate programs', on the same recorded clouds and radar points (the crates' golden vectors) | a test, to the bit. **Done**: `test_same_answers.py`, 261 messages the same, byte for byte (the scan, cubes, road, kerbs, status but its `ms`, clusters, boxes, and 9 things lists with 12 radar speeds) |
| 3 | Launch: `lidar_group:=true` (the default) starts the group; `false` starts the four programs as today | `sim.launch.py` and `car.launch.py` tests. **Done**: `navigation.launch.py`, and `sim`, `car`, `bench`, `carla` pass `radar_clusters:=true` to it; a test checks each node in the group gets the parameters it gets alone |
| 4 | Measure: the virtual car round the campus, before and after (the load check's way) | CPU, memory and process count written on the load-check page. **Done**: [the load check, "The lidar group"](../history/load-check-2026-12-13.md#the-lidar-group-13-dec): the four nodes 4 processes, 10.5 % of a core and 234 MB before; 1, 7.5 % and 158 MB after |
| 5 | After car day: the four separate programs go (a `save/` tag first) | the group has run on the car |

## Risks

| Risk | What we do |
|---|---|
| One slow step (things) holds the scan back | `things` runs on its own thread, fed by a channel holding only the newest cubes; the scan and cubes never wait for it |
| A crash takes all four down | `respawn` as today; the watchdog sees every topic go quiet and holds the car |
| A cloud arrives while the last is still being worked | keep only the newest (depth 1), as the separate programs do |

## Not in this step

* Merging the navigation group (costmap, planner, navigator, smoother, follower): next, the
  same way, once this one has been measured.
* Zero-copy between processes (shared memory in DDS): not needed once they share one process.
