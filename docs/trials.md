# Trials: a challenger beside the champion

A **trial** is a new algorithm that runs **beside** today's default, chosen at launch, and
is **scored on the same routes**. It becomes the default only once it wins (Ben, 29 Oct).

**The current list of areas, champions and challengers, and how they are scored, is
[The league](league.md).** This page keeps the commands and the fair-scoring rules for
localizers.

| You want | Go to |
|---|---|
| Which algorithm leads each area, and its challengers | [The league](league.md) |
| The latest scores (2 Dec) | [League results, 2 Dec](league-results-2026-12-02.md) |
| Every trial's dated results (29 Oct-15 Nov, most in Gazebo inside Nav2) | [The trials' log](history/trials-log.md) |
| The followers | [the one MPC](../ros/control/aav_mpc/README.md) ([MPPI](mppi.md): removed 15 Dec, git tag `save/mppi-2026-12-15`) |
| The first design | `designs/2026-10-29_trials.md` (removed 17 Dec; tag `save/designs-2026-12-17`) |

## Run it

```bash
pixi run virtualcar world:=test_lot tracker:=mpc                # watch the one MPC
pixi run virtualcar world:=test_lot amcl:=true                         # AMCL beside the EKF
pixi run measure controllers --trackers mpc --runs 3
pixi run measure controllers --amcl                              # score AMCL too
pixi run ndt-map drive                                          # NDT's map, once (~6 min)
pixi run measure controllers --amcl --ndt                        # score NDT beside AMCL
pixi run measure controllers --ndt-ekf --runs 3 --tours lot      # NDT into the global EKF
pixi run sim-check --lidar-obstacle --voxels                     # the cubes stop for a post?
pixi run measure controllers --voxels --tours lot                 # the lot tour on cubes
```

| Localizer trial | Scored against | Switch |
|---|---|---|
| AMCL (ours in Rust, `aav_amcl`) | the global EKF | `amcl:=true` |
| NDT on a saved lidar map | the global EKF, and AMCL | `ndt:=true` (after `pixi run ndt-map drive`) |
| NDT's pose into the global EKF | the global EKF on GPS alone | `ndt_ekf:=true` (`pose:=ndt_ekf`) |
| The lidar as 0.25 m cubes (`aav_voxels`) | the flat scan | `voxels:=true` |

## Scoring a localizer fairly

| Number | Why |
|---|---|
| off: mean, worst; heading worst | each pose against the truth at its own stamp |
| the same on one 10 Hz grid (each pose held until the next) | one that publishes more often isn't scored on more samples |
| time over 1 m off, or no pose yet; the longest stretch | lost, and how long it took to recover |
| NDT: share of clouds that gave a pose; each match's wall-clock time | simulated time can hide a slow match |

## Scoring an odometry fairly (KISS-ICP, ekf_local)

An odometry says only **how far the car moved**, in its own frame. So:

| Number | Why |
|---|---|
| lined up with the truth at its first pose (position and heading) | its frame starts anywhere |
| drift per 100 m driven: the last pose's gap, over the distance | the usual odometry number (KITTI's is a % of distance) |
| worst gap; heading off at the end | a drift that comes back still steered the car wrong |
| per leg, and over the whole tour | short legs flatter it |
| KISS-ICP's match time (wall clock) | simulated time hides a slow match |

The simulated lidar has **no sweep** (one instant per turn), so KISS-ICP's deskew does
nothing there; the car's VLP-16 has a `time` field, and its scans are smeared by the car's
motion.

## Before a winner goes on the car

- The simulator's map is perfect and its GPS noise simple: **AMCL feeds the EKF only after
  it also wins on a bag from the real lot.** On the car, slam_toolbox's map needs aligning
  to the GPS `map` frame first.
- AMCL publishes only after the car moves (`update_min_d`): parked, few samples.
- A follower must also pass the obstacle tours: MPPI reads the costmap, the one MPC keeps
  off things by its barriers.

## The GPS drifts: NDT's gate in the global EKF (6 Dec)

**Decided 14 Dec (Ben):** both are Ravensim's default: `ndt_gate:=wide` and the campus's
floor 1.3 (`worlds.CAMPUS_NDT_MIN_SCORE`). The car keeps the narrow gate until it is
scored on real drives.

With Ravensim's measured GPS (`sensor_noise:=measured`: a slow drift, about 1 m over
300 s), `ekf_global` sat 1.4-1.8 m off for about 100 s on the campus's route north, while
NDT was right to 5 cm. The real GPS drifts too.

### Why: two steps, from a bag of the run

| Step | Time | What happened |
|---|---|---|
| 1. NDT lost | 77 s | Near the roundabout NDT's score per point sits at 1.4-1.5, on the campus floor (1.5). Its fits were still right to 2 cm, but under the floor: LOST, 153 restarts. `ekf_global` had only the GPS, and followed its drift 1.1 m off |
| 2. NDT refused | 35 s | NDT came back right, 1.1 m from the filter. The filter, on the GPS alone, said it was sure to 0.19 m (it takes the GPS's drift as white noise and averages it away): 6 sigma, so the 5-sigma gate refused every fit (311 of 311) until the GPS drifted back |

The GPS was never refused (its gate is 10 sigma, its own sigma 1.04 m).
Tool: `gate_check.py` (in the run folder, below) puts each NDT fit and GPS position
against the filter's output and covariance, as robot_localization's gate does.

### The challengers

| Switch | Changes | Aims at |
|---|---|---|
| `ndt_gate:=wide` | NDT refused only past 20 sigma, not 5 (`ekf_global_ndt_wide.yaml`). NDT's own checks still hold back a poor fit | step 2 |
| `ndt_min_score:=1.3` | NDT's poor-fit floor on the campus, 1.3, not 1.5 | step 1 |
| both | | steps 1 and 2 |
| `pose_source:=ndt` | NDT leads, the GPS checks (TODO 210): the GPS kept out while NDT is trusted | both, in part |

### Scores

On their way (6 Dec): each against the default, on the same seeds, measured and plain.

## The one voxel map feeds the costmap (15 Dec)

`voxel_map:=true` (TODO 22, [the design](designs/2026-12-14_one-voxel-map.md)): the local
costmap's lidar layer reads the live voxel map's cubes instead of the flat scan. The stop
zone keeps the scan. Run: `pixi run course s-course --launch voxel_map:=true`.

| What ran | one virtual car (MPPI), the campus's s-course on lot P5, no cameras |
|---|---|
| Where | Ben's MacBook, busy (load 8 to 15: other sims running) |

| Run | Gates | Closest cone | Time | `voxel_map` CPU, memory | costmap CPU, memory |
|---|---|---|---|---|---|
| scan (today), s-course | **5 of 5** | 2.74 m | 126 s | - | 2.7 %, 66 MB |
| map, s-course, first try | 0 of 5 | 0.29 m | 79 s | 19 %, 327 MB | 2.9 %, 136 MB |
| map, s-course | **5 of 5** | 1.50 m | 228 s | 16 %, 323 MB | 2.9 %, 83 MB |
| scan (today), a cone in the way | **5 of 5** | 1.99 m | 158 s | - | 2.5 %, 66 MB |
| map, a cone in the way, first try | 4 of 5 | 1.27 m | 121 s | 26 %, 427 MB | 2.6 %, 89 MB |
| map, a cone in the way | **5 of 5** | 0.46 m | 147 s | 17 %, 360 MB | 2.7 %, 85 MB |

* **First tries:** the band's floor was the screens' 0.12 m (the campus's grass kerb, 0.3 m,
  became a wall) and each cloud was placed with the newest odometry, not the car at the
  cloud's stamp. Both fixed: the band is `lidar_scan`'s, poses are interpolated. The
  second first try's end was the whole stack stalling (every input STALE, the costmap
  2 s old), not the map.
* **Verdict: no win.** It drives the course, but slower and nearer the cones, and costs a
  sixth of a core and 320-430 MB beside the scan's few MB. The scan stays the default.
* **What to do next:** memory first (a block holds a `BTreeMap`; a dense array, the
  design's 3.3, or only levels 0-2 live); then 3 runs each and the parked-car check
  (`pixi run sim-check --voxel-map --parked-car-only`), not yet run.
* `cargo run --release -p voxel-map-core --example drive`: 5.9 ms a cloud for a
  28,800-point turn on a MacBook (the design's budget: 2 ms), down from 10.8 ms (a fast
  hash; one miss per voxel per cloud, as OctoMap).

### The dense blocks (15 Dec)

Each block's voxels were a sorted tree (`BTreeMap`). Now the design's 3.3
(`voxel-map-core` `block.rs`): a bit a voxel for "anything here?", the sums in a sorted
list while the block is mostly air, a dense array of all 512 from a quarter full. The rays
read the bits, so only voxels that hold something are gathered (`rays.rs`). The same voxels
and sums as before (every test, the 99.8 % golden band).

| `cargo run --release -p voxel-map-core --example drive -- 60`, 3 runs each, load 3 | Before (the tree) | After (dense blocks) |
|---|---|---|
| ms a cloud (28,800 points) | 5.13 | **3.07** (-40 %) |
| the map's heap (every allocation counted) | 10.0 MB | **7.9 MB** (-21 %) |
| the design's budget | 2 ms | still 1 ms over: the rays (1.7 ms) and the cloud in (1.5 ms) |

The s-course, `--follower mpc`, 3 runs each way, scan then map, each started at load
under 6 (peaks 5.9 to 9.5), the navigation group on:

| Run | Gates | Closest cone | Time | `voxel_map` CPU | `voxel_map` memory |
|---|---|---|---|---|---|
| scan 1 / map 1 | 5 of 5 / 5 of 5 | 3.15 / 1.99 m | 114 / 133 s | - / 13.4 % | - / 381 MB |
| scan 2 / map 2 | 5 of 5 / 5 of 5 | 3.15 / 1.45 m | 115 / 120 s | - / 13.2 % | - / 428 MB |
| scan 3 / map 3 | 5 of 5 / 5 of 5 | 2.26 / 3.51 m | 140 / 121 s | - / 13.3 % | - / 411 MB |

* **Verdict: still no win.** The map now drives every gate every time, but no faster and
  no further from the cones, at 13 % of a core and about 410 MB. The scan stays the default.
* The node's 410 MB is not the map's sums (8 MB in the drive above): next, find where the
  process's memory goes (the clouds kept for the rays? the coarse levels, never forgotten?),
  then the rays at 1.7 ms.

### Memory and time (15 Dec, the evening)

**Where the 410 MB went:** not the map. macOS's `vmmap` on the running node: 335 MB of
its 390 MB was **freed large blocks** the allocator kept ("Malloc Large (empty)"); each
cloud handed out 8.8 MB in 14 large pieces (the points copied three times, the cloud's
sums in a hash that grew, the rays' sorted list, a sorted copy of every level-1 voxel for
the status line). The map itself: about 23 MB.

**The fix:** `voxel-map-core` `feed.rs` (`Feed`, no ROS) does the node's whole cloud with
buffers kept from cloud to cloud; the cloud's sums go by block (`fresh.rs`), the rays'
by block (bits, not a sorted list), and the status counts without copying.

**And the time:** each point into its ring's level only, then every level carried up; a
ray jumps over an empty block or an empty 8 x 8 layer of one; misses handed up a block at
a time; past 7.5 m one ray to each 0.5 m voxel (`fine_rays`), not to each 0.25 m one;
forgetting twice a second; the road fit (today's `voxels`) settles each run of one cell
before sorting. The same voxels, the same cubes (368 against 367 a cloud).

Recorded: the s-course drive (MPC, 93 s, 931 clouds of 28,800 points, `ros/perception/aav_voxel_map/tools/clouds_from_bag.py`),
`cargo run --release -p voxel-map-core --example replay -- drive.bin`:

| A cloud, MacBook | Before (load 2) | After (load 5.7) |
|---|---|---|
| the cloud in (to `base_link`, the road, to `odom`) | 0.88 ms | 0.35 ms |
| into the map | 1.59 ms | 0.95 ms |
| rays | 2.56 ms | 1.02 ms |
| halve, forget | 0.22 ms | 0.10 ms |
| the band out | 0.42 ms | 0.30 ms |
| **all** | **5.41 ms** | **2.71 ms** |
| handed out a cloud | 8.8 MB, 14.5 large | 2.1 MB, 5.0 large |
| the made-up drive (`--example drive`) | 3.07 ms | **1.41 ms** |

| The node, on the s-course (`vmmap`) | Before | After |
|---|---|---|
| memory (physical footprint) | 390 MB (peak 470) | **56-58 MB** (peak 64) |
| of which freed blocks kept | 335 MB | 0 |

* **Verdict:** memory fixed (target was under 50 MB: the map's 23 MB, its buffers 7 MB,
  ROS the rest). The made-up drive is inside the 2 ms budget; the recorded campus drive,
  with 4 times the voxels near the car, is at 2.7 ms: **still 0.7 ms over**. The rays
  (1 ms) and the insert (1 ms) are what is left: each now one look-up a block, not a
  voxel.
* The node's status now shows each part's ms (`ms_in`, `ms_insert`, `ms_rays`,
  `ms_upkeep`, `ms_band`).
* The s-course after it, once: 2 of 5, then the whole stack went STALE (every input,
  as in the first try above: the load, not the map). To run again.
* **The simulator's default since 15 Dec** (Ben: once a voxel step works, make it the
  default; "not worried about breaking things"): `voxel_map:=` empty turns it on wherever
  the lidar is drawn. The default's first s-course (MPC, load 5, 15 Dec 16:54): **5 of 5**,
  no cone touched, closest 1.45 m, 136 s, 156 m, stopped 0.99 m short. The scan's runs
  above are the baseline to beat on time and distance from the cones (`voxel_map:=false`). The car keeps the scan
  until a car day. The stop zone keeps the scan everywhere.

## NDT's cubes from the voxel map (15 Dec)

`ndt_cubes:=voxels` (TODO 22, the design's steps 3-4): NDT's 4, 2 and 1 m cubes from the
one voxel map's place map (levels 5, 4, 3: each voxel's count, mean and covariance), not
from the PCD chunks' points. `voxel-bake` (`aav_voxel_map` `voxel-place`) bakes a map's
`ndt/i_j.pcd` into `voxels/i_j.bin` (RavenTiles' new layer; `voxels: N` in `chunks.yaml`).

```sh
cd ros/perception/aav_voxel_map
cargo run --release -p voxel-place --bin voxel-bake -- ../../../maps/campus/chunks 3
cargo run --release -p voxel-place --bin ndt-replay -- DRIVE.bin ../../../maps/campus/chunks voxels
```

| The campus's map | PCD chunks (today) | `voxels/`, levels 3-6 |
|---|---|---|
| on disk | 142 MB | **107 MB** (levels 1-6: 1.06 GB; 2-6: 389 MB) |
| the bake | - | 1.7 s for 12.3 M points, 699 chunks |
| cubes round the start (4, 2, 1 m) | 209, 667, 1,954 | the same |
| the 3 x 3 chunks loaded | 3 ms | **2 ms** |

The same recorded s-course drive (931 clouds), `ndt-replay`: the same localizer, the
same settings (the campus's floor 0.45 m, score 1.3), only the cubes differ:

| | Fits | Off, mean | 95 % | Worst | ms a cloud |
|---|---|---|---|---|---|
| PCD | 837 (90 %) | 0.014 m | 0.024 m | 0.036 m | 0.60 |
| voxels | 837 (90 %) | 0.014 m | 0.024 m | 0.036 m | 0.59 |

Live, one s-course each (MPC), `/localization/ndt/pose` against the truth:

| Run | Poses | Off, mean | 95 % | Worst | Course |
|---|---|---|---|---|---|
| PCD (93 s recorded) | 837 | 0.014 m | 0.024 m | 0.036 m | 5 of 5 |
| voxels | 1,098 in 129 s | 0.012 m | 0.030 m | 0.047 m | 5 of 5, 123 s |

* **Verdict: a tie on the pose, a smaller and faster map.** The design's bar ("the same
  or better off, and a smaller, faster-loading map") is met on one drive. **The default
  in the simulator since 15 Dec** where `voxels/` was baked (Ben: "not worried about
  breaking things"; `pixi run campus` bakes it); `ndt_cubes:=pcd` is today's, the
  baseline above.

## The planner on the voxel map: fine near, coarse far (15 Dec)

With the voxel map (the simulator's default), the planner's costmap reads its 0.25 m
cubes to 18 m and its 0.5 m cubes (level 2, `/perception/voxel_map/far`) from 12 to 30 m;
the follower's costmap the 0.25 m cubes; the stop zone the scan. Like for like against
the scan (`voxel_map:=false`): MPC, the same build, one after another at load under 6.

`pixi run course s-course --follower mpc [--launch voxel_map:=false]`:

| Run | Gates | Closest cone | Time | Distance |
|---|---|---|---|---|
| voxel map 1 | 5 of 5 | 2.47 m | 144 s | 150 m |
| voxel map 2 | 5 of 5 | 1.44 m | 137 s | 155 m |
| voxel map 3 | 5 of 5 | 1.49 m | 163 s | 170 m |
| scan 1 | 5 of 5 | 3.18 m | 112 s | 142 m |
| scan 2 | 5 of 5 | 3.55 m | 113 s | 143 m |
| scan 3 | 5 of 5 | 2.29 m | 116 s | 147 m |

`pixi run sim-check --parked-car-only [--no-voxel-map]` (a car parked in the lane 15 m on):

| Run | Went round, reached the goal | Clear at the closest | Slowest beside it | Stop zone |
|---|---|---|---|---|
| voxel map 1, 2, 3 | yes, yes, yes | 1.21, 1.16, 1.09 m | 0.83, 0.82, 0.00 m/s | never |
| scan 1, 2, 3 | yes, yes, yes | 1.18, 1.21, 1.36 m | 0.00, 0.83, 0.68 m/s | never |

* **Verdict: the scan still drives the s-course better** (about 30 s faster, 1 m further
  from the cones); **a tie on the parked car** (both seen 17.8 m away, both round it).
  The voxel map stays the simulator's default (Ben: make each voxel step the default,
  "not worried about breaking things"; scores, not gates); these are the numbers to beat.
  Where to look next: the cubes stand on the cones' full height, so the costmap inflates
  them wider than the scan's thin ring; and the time is lost in slow sections, not stops.
* One contract check (voxel map 2's parked car) missed `/control/command_mux/state`'s
  publisher at the start: the stack starting, not the map.

### The ring of road after gate 2: "no path (208)" (15 Dec, evening)

After gate 2 the planner said `no path (208) ... lattice (off_map)` for the leg between
the rows. `off_map` only says there is no lane map on the lot, so the lattice plans the
whole leg; 208 says its search ran out of places to go.

| What | Found |
|---|---|
| The planner's costmap | arcs of lethal cells 15 to 30 m round where the car had been; the goal inside one |
| Where they came from | a few clouds' far cubes standing on bare road (z = 0), thousands of them |
| Why | the body leaned for a moment (braking, reversing at gate 2); that cloud's fitted road leaned with it, and the map's road voxels, laid down level by earlier clouds, stood more than 0.3 m above it far out (1 degree is 0.3 m at 18 m) |
| Why they stayed | the planner's costmap keeps a mark until a ray crosses it; the road's rays cleared only to 21 m, the far cubes mark to 30 m |

**The fix** (two small steps):

1. `voxel-map-core` `feed.rs`: each cloud's points go into the map as heights above that
   cloud's own fitted road, so a lean is no obstacle. Test:
   `cargo test -p voxel-map-core a_pitched_body` (2 degrees put 14,667 cubes on the road before).
2. `vehicle.py`: with the far cubes, the planner's road clears out to 33 m too.

**Before** (this evening, the far cubes, `05b1d86e1`): 10 s-course runs (MPC), **3 passed**,
**all 10 with 208s** (4 to 11 a run); the 3 league runs above passed with 208s too.

**After**, one after another at load under 6:

| Run | Gates | Closest cone | Time | Distance | 208s |
|---|---|---|---|---|---|
| voxel map 1 | 5 of 5 | 3.53 m | 115 s | 143 m | 0 |
| voxel map 2 | 5 of 5 | 3.41 m | 113 s | 143 m | 0 |
| voxel map 3 | 5 of 5 | 3.35 m | 113 s | 143 m | 0 |
| scan 1 | 5 of 5 | 3.17 m | 113 s | 144 m | 0 |

Two more voxel runs with a recorder beside them also passed with no 208; one of them had
a single `207` (the costmap 2.0 s old, at the 2.0 s limit) at the same goal, retried at once.

* **Verdict: the voxel map now drives the s-course as the scan does** (the same time,
  slightly further from the cones). The 30 s and the 1 m it lost in the table above were
  this ring: the planner went round old marks.

## The room baked in voxels (15 Dec)

The Lab's BAKE and a hall's BAKE also write the voxel map's `voxels/` layer beside
`scene.yaml` (TODO 22, the design's step 3): the Lab's passes as 0.25 m voxels (each kept
if hit in 30 % of a pass's clouds, in every pass; their sums carried up to 8 m), a hall's
NDT map through `voxel-bake`. The things node drops the cubes on the room's voxels, or one
beside, when the folder is there; else the cells, as before.

Made-up room, the same three passes (someone in a different place in each), then four
people: `cargo test -p voxel-place --test room -- --nocapture`.

| Person afterwards | Cubes | Kept by the cells (today, 0.2 m in x, y) | Kept by the voxels (0.25 m in x, y, z) |
|---|---|---|---|
| in the open | 14 | 14 | 14 |
| 0.25 m from a wall | 14 | 14 | 14 |
| crouched under the table | 4 | **0** | **2** |
| 0.25 m from a shelf | 14 | 7 | 7 |
| the room's own cubes dropped | 4,976 | all | all |

* **Verdict: the same on the room, better under a table.** The cells can't see under
  anything (they have no height). **The default since 15 Dec** wherever the bake wrote
  `voxels/` (a new BAKE does); a scene without it keeps the cells, the baseline above.
  Not yet scored on the real room (16 Dec, the Lab).

## The navigation group: one program (15 Dec, the default)

`nav_group:=true` (TODO 23, [the design](designs/2026-12-14_navigation-group.md)):
`costmap`, `planner`, `navigator`, `velocity_smoother` and the follower in one program,
`aav_nav_group`. **The default in the sim and on the car since 15 Dec**; `nav_group:=false`
starts the five programs, as before.

**The same answers** (`aav_nav_group`'s `test/test_same_answers.py`): `navigation.launch.py`
alone and as the group, on the same clock, map, car and goal. Every parameter of the five
nodes, both costmaps, the plan and 119 follower and 118 smoother commands match.

| What ran | `pixi run course s-course --follower mpc --launch nav_group:=...`, no cameras |
|---|---|
| Where | Ben's MacBook, each run started at load under 6 (peaks 5.3 to 9.0) |
| Order | false, true, false, true, false, true |
| CPU, memory | the navigation processes, a look every 5 s from start to stop |

| Run | Gates | Closest cone | Time | Processes (navigation, all) | CPU (% of a core) | Memory |
|---|---|---|---|---|---|---|
| five programs, 1 | **5 of 5** | 2.62 m | 115 s | 5, 47 | 13.0 | 205 MB |
| five programs, 2 | **5 of 5** | 3.03 m | 113 s | 5, 47 | 10.2 | 207 MB |
| five programs, 3 | **5 of 5** | 3.65 m | 113 s | 5, 47 | 9.8 | 204 MB |
| the group, 1 | **5 of 5** | 3.49 m | 113 s | 1, 43 | 11.3 | 85 MB |
| the group, 2 | **5 of 5** | 3.21 m | 113 s | 1, 43 | 10.5 | 83 MB |
| the group, 3 | **5 of 5** | 3.65 m | 113 s | 1, 43 | 11.0 | 85 MB |

* **Verdict: the group wins.** The same drives (every gate, the same times, no nearer the
  cones), the same CPU (11.0 % against 10.9 % of a core on average), **four fewer
  processes** and **120 MB less memory** (205 to 84 MB, -59 %).
* Ben, 14 Dec: fewer processes. So `sim.launch.py` and `car.launch.py` default to
  `nav_group:=true` (`navigation.launch.py` alone, and the bench, keep `false`).
* Left: the car (the Orin) is still to run it; the design's step 5 (the grids in memory)
  only if the numbers ask for it.

## The 0.6 timing fixes (17 Dec)

Five timing faults from the 15-16 Dec runs, each fixed or measured, then every test run
three times, one at a time, on Ben's MacBook (16 cores), with the computer's load under 6.

### What changed

| Fault (15-16 Dec) | Measured on 17 Dec | Fix |
|---|---|---|
| `car-test --sim` stopped on "no /vehicle/odom for 0.5 s" (stands 1 of 3, hallway 0 of 3, cold) | `/vehicle/odom` (Ravensim's `sim_adapter`) **never paused**: at most 0.12 s of wall time, 0.06 s of its stamps, over 9 runs, one with 14 busy processes during the start. Not reproduced | Not a cause found, so **the rule is unchanged**. Its words now give the last message's age on both clocks, to tell next time which side stalled |
| The navigator dropped a goal: the pose 1.2 s old against the planner's 1.0 s | the planner failed at once (202), and the navigator never retries a TF error | the planner waits up to 1 s for a current pose and costmap (Nav2's `costmap_update_timeout`) |
| "the costmap is 2.0 s old (limit 2.0 s)" (207) once | not an off-by-one: the comparison is `<=`; the age was just over 2 s (one late 1 Hz costmap) | the same wait: the next costmap comes within 1 s |
| The car waited 50-110 s (once over 5 min) behind a pacing walker | holds of 5-7 s, released 1-2 s, again and again (37 s on the first straight) | after 10 s of holds, only a walker on the road's first 8 m within 1 s holds the car |
| `course_run`'s cone spawn reply lost (1 run in 17) | - | each cone and person asked up to 3 times |

### Scores, after (3 runs each)

| Test | Before (15-16 Dec) | After (17 Dec) | Notes |
|---|---|---|---|
| `car-test --stands --sim` | 1 of 3 cold | **3 of 3** | 217 s each; 5f and 5g are car only (SKIPPED) |
| `car-test --hallway --sim` | 0 of 3 cold | **3 of 3** | 350 s each |
| `course s-course` | 5 of 5 | **3 of 3** | 112-113 s, 142-143 m; first straight 19-20 s |
| `course s-course-walker` | 3 of 5; waits 50-110 s | **3 of 3** | 138-148 s; first straight 45-56 s (62 s on 17 Dec before the fix, 154 s in all) |

No goal failed on an old costmap or pose in the six course runs. The runs:
`/tmp/aav-timing/` on Ben's MacBook (not kept).

## The simulator's nodes in Rust (17 Dec)

`sim_adapter` (the car), `sim_imu`, `sim_gps`, `sim_radar`, `sim_lidar_relay`,
`sim_camera_relay`, `scripted_driver` and the bench's `mock_battery` went from Python to
Rust (`aav_sim_nodes`, `aav_scripted`), as drop-ins. Then every driving test again, one at
a time, on Ben's MacBook, with the load under 6 before each.

### Scores: does the sim still drive the same?

| Test | Python (17 Dec, timing fixes) | Rust (17 Dec) | Notes |
|---|---|---|---|
| `car-test --stands --sim` | 3 of 3, 217 s | **2 of 2**, 219-229 s | no step failed; 5f and 5g car only (SKIPPED), as before |
| `car-test --hallway --sim` | 3 of 3, 350 s | **2 of 2**, 353 s | 12 of 12 passes; the fit finds `vehicle.yaml`'s car (max_accel 1.50, throttle_lag 0.10, steer_lag 0.10) |
| `course s-course --follower mpc` | 3 of 3, 112-113 s, 142-143 m | **3 of 3**, 112-113 s, 142-143 m | first straight 19 s each; closest cone 2.75-3.33 m |
| `course s-course-walker` | 3 of 3, 138-148 s | **3 of 3**: 225, 152, 147 s | the 225 s run: the walker kept the first straight's path blocked (the navigator planned again 25 times; 132 s, 178 m); the other two as before (first straight 55-60 s) |

The plain course is the same to the second and the metre. The walker's long run is the
walker in the way, not the car: the car's numbers (the hallway fit) are unchanged.

### CPU and memory (`ps`, every 5 s, over the s-course runs)

| Node | Python: CPU, memory | Rust: CPU, memory |
|---|---|---|
| `sim_adapter` | 10.2 %, 66 MB | 3.1 %, 28 MB |
| `sim_lidar_relay` | 9.1 %, 149 MB | 6.5 %, 49 MB |
| `sim_imu` | 5.5 %, 65 MB | 1.3 %, 27 MB |
| `sim_radar` | 5.3 %, 66 MB | 1.3 %, 26 MB |
| `sim_gps` | 5.1 %, 65 MB | 1.2 %, 27 MB |
| `scripted_driver` | 5.0 %, 64 MB | 1.1 %, 27 MB |
| `mock_battery` | 4.0 %, 122 MB | 1.0 %, 26 MB |
| **The seven** | **44 %, 597 MB** | **16 %, 210 MB** |
| `sim_esp32` (still Python) | 4.6 %, 65 MB | 4.0 %, 66 MB |
| `simulator` (Rust, unchanged) | 15.3 %, 177 MB | 16.2 %, 184 MB |

CPU is % of one core. The runs: `/tmp/aav-port/` on Ben's MacBook (not kept).

## The parked car keeps its name (17 Dec)

`pixi run sim-check --parked-car-only`: a virtual car (our own body: 2.12 m long, 1.0 m
wide) parked in the lane 15 m ahead. 5 runs before, 5 after, one at a time, the load
under 6 before each (Ben's MacBook).

### What was wrong

From each run's trace (`/tmp/aav-sim-parked-car.json`: every camera box, every thing
near the parked car):

| Seen | Why |
|---|---|
| named a truck 17.8 m away in 5 of 5 runs | far off, the lidar's box (its back) and the camera's box match well: IoU 0.8-0.9 |
| **never named within 6 m of it** (0 of 466 looks) | the detector stops boxing it about 10 m away, at an angle; the name was held only 3 s |
| the name lost as the car came near | the box's middle seems to move as more of the car comes into view (0.3-0.8 m/s), so the thing was no longer "still"; or the tracker started a new thing |
| so the 4.5 m box (P5, 15 Dec) never showed while passing | it goes out only with a vehicle's name |
| the 4.5 m box flipped across the road | an end seen at an angle is near square: which side is its depth was a guess |

### What changed (`things-core`'s `naming` and `whole`)

For a **still** thing (moving things keep the old rules):

| Change | |
|---|---|
| its name is kept 30 s unseen, not 3 (`name_still_hold`) | still when the camera named it, whatever its box does after |
| a new car-sized still thing where a named one was takes its name (`name_place_slack`, 0.5 m, in odom) | not a person's size: one beside a parked car keeps its own name |
| a vehicle box names a car-sized one (0.9 m across or more) on its bearing too | the camera's box is the whole car, the lidar's only what it sees |
| the tracker's boxes, along odom's axes, are turned into base_link before they are drawn into a picture (`Standing.yaw`) | at a 0.3 rad heading the drawn box was too wide |
| a near-square end grows along the line of sight (`whole`'s `SQUARE`) | the 4.5 m box stays along the road |

### Scores

| | Before | After |
|---|---|---|
| named a vehicle | 5 of 5, 17.8 m away | 5 of 5, 17.8 m away |
| **named within 6 m of it** (looks) | **0 %** (0 of 466) | **100 %** in runs 1-4 (392 of 392); run 5 15 % (121 of 796: it stood beside it 2.5 min, below) |
| **the 4.5 m box beside it** | **never** | whenever named |
| the grown box's middle off the car's, at the closest | 0.63-0.70 m | 0.31-0.66 m |
| went round it | 5 of 5 | 5 of 5 |
| reached the goal | 5 of 5 | 4 of 5 |
| clear at the closest | 1.26, 1.32, 1.01, 1.20, 1.15 m (mean 1.19) | 1.13, 0.94, 1.31, 1.19, 1.19 m (mean 1.15) |
| slowest beside it | 0.00, 0.78, 0.73, 0.83, 0.79 m/s | 0.00, 0.00, 0.71, 0.71, 0.75 m/s |
| the MPC's barriers asked a stop (ticks) | 2, 43, 0, 0, 2 | 36, 13, 8, 6, 6 |

* **The name now holds all the way past the car**, and with it the 4.5 m box: the MPC's
  pill covers the whole car while it passes (P5 scored for the first time).
* After run 5 went round the car, the sensor watchdog latched OVERSPEED at the stop line
  (asked 0.23 m/s, did 0.46 for 2 s: a latch only a person clears), so it never reached
  the goal and stood near the car until the check ended. Not the names: a speed-loop
  matter at the stop line, left for the timing list.
* The parked car here is 2.12 m long, so the 4.5 m box is 2.4 m too long for it: the
  barriers ask a stop a little more often (a few ticks), and the clearance is about the
  same. For a real car (4.5 m) it is right.
* `sim-check --parked-car` now prints "within 6 m of it, named N of M looks, a car long K"
  and writes the trace for any miss.

## The Rust ESP32 stand-in, and OVERSPEED at the stop line (17 Dec)

Two faults the first nightly run found (TODO 10a, 7a). Each cause found, fixed and pinned by
a test, then `pixi run nightly` once and `car-test` three times, one run at a time, on
Ben's MacBook with the load under 6.

### 10a: the courses went in loops

| | |
|---|---|
| Seen | since `virtual_esp32` became the only ESP32 stand-in, `course s-course` (`esp32:=true`) went round in loops: 0 of 5 gates, 6 of 6 runs |
| How it was found | the same bridge frames fed to both stand-ins: the Python one at tag `save/sim-esp32-py-2026-12-17` and the Rust one. Throttle, brake and direction the same; **the steering the other way** |
| Cause | the bridge sends with `legacy.yaml`'s `steering_sign` -1 (the frame's +1 is a right turn). The Rust firmware's `Calibration::TODAY` reads the Jrk's 3500 (the frame's +1) as left. The Python stand-in undid the bridge's sign; the Rust one didn't |
| Fix | `virtual_esp32` takes `steering_sign` (the launch passes the bridge's), and the virtual car's calibration reads the counts that way |
| Test | `cpp_vectors.txt`: the Python stand-in's outputs for 13 holds of the bridge's frames, written once from the tag (`gen_cpp_vectors.py`); the Rust must end each hold on the same steering, brake, direction and throttle. With the old sign it fails at the first turn |
| The real car | **drives as before**: the Rust firmware sends the C++'s Jrk counts, byte for byte. But the two configs disagree on which way is left. With the uplink on, the board's steering in radians (`/vehicle/steering`) comes back the wrong sign, and the ESP32 page's ◀ ▶ arrows turn the wheels the wrong way. Settle Q2 on stands: which way does 3500 turn the wheels? Then make `Calibration::TODAY` and `legacy.yaml` agree |

### 7a: OVERSPEED at the stop line

| | |
|---|---|
| Seen | one parked-car run: the sensor watchdog latched OVERSPEED at the stop line (asked 0.23 m/s, did 0.46 for 2 s). Its rule: over 0.2 m/s too fast while not slowing at 0.3 m/s² |
| How it was found | a bag of a passing run: at every slow-down the car stayed 0.3-0.4 m/s over the command, braking 3-11 %, for up to 2.1 s; an OVER warning once |
| Cause | the speed loop (spine-core's PI, which Ravensim's car runs) braked only on what was **past** its 0.2 m/s coast band: 0.23 over gave 1.5 % brake. So a car 0.2-0.3 m/s too fast slowed at 0.1-0.25 m/s². On the car model, every gentle slow-down (0.1-0.3 m/s²) latched OVERSPEED with `default` and `smooth` |
| Fix | past the band, the brake takes **the whole overspeed** (0.23 over: 11.5 %, about 0.35 m/s²). The band still says when to brake. **The watchdog is unchanged.** spine-core, `car_model.py` and the MPC's model alike |
| Tests | `test_a_gentle_slow_down_never_latches` (3 profiles, 84 slow-downs each); spine-core's `past_the_coast_band_it_brakes_on_the_whole_overspeed` |
| Side effects | the car model's stops are 4-13 % shorter (1 m/s at 1 m/s²: 1.15 m, now 1.00 m). A throttle stuck low (0.14) is now held by the brake at 1.20 m/s, inside the margin, so it no longer latches; one stuck half open still does (tested) |
| Left | the LQI profile (a comparison only) is its own law and still latches on a gentle slow-down |
| The real car | today it drives through `legacy_uart_bridge`'s own loop and the ESP32's direct commands: neither runs this law. The future CAN spine does |

### Scores

| Test | Before | After (17 Dec) | Notes |
|---|---|---|---|
| `course s-course` (nightly) | 0 of 3 | **3 of 3** | 176-186 s, closest cone 3.0-3.1 m |
| `course s-course-walker` (nightly) | 0 of 3 | **3 of 3** | 234-237 s, closest 1.1-1.4 m |
| parked car (nightly) | 3 of 3 (one OVERSPEED in 5, on 17 Dec) | **3 of 3** | clear 0.96-1.23 m; no OVER warnings |
| parked car, a bag of each | over the margin up to 2.1 s; an OVER warning | over the margin at most 0.9 s; none | 1 run before, 2 after |
| `car-test --stands --sim` | | **2 of 2** | about 219 s each; 5f and 5g are car only (SKIPPED) |
| `car-test --hallway --sim` | | **1 of 1** | about 350 s; the fitted model matches 12 of 12 passes |

* **The courses are slower than with the Python stand-in** (176-186 s against 112-113 s).
  The course asks 1.5 m/s, and the Rust firmware's overspeed rule (1.0 m/s and a 0.25 m/s
  trip) cuts the throttle near 1.25: the drive's top was 1.33 m/s. The Python stand-in had
  no cap. The real ESP32 has the same rule once it gets a wheel speed (frame version 4).
* One OVER warning (asked 0.21 m/s, did 0.53 for 1.1 s, no latch) in one s-course run, as a
  gate was reached. That chain is the bridge's own pi loop, not the law changed here: to watch.
* The runs: `/tmp/aav-10a/`, `/tmp/aav-7a/` and `~/aav-tests/nightly/2026-12-17/` on Ben's MacBook.

## The perception course (19 Dec)

0.8 item 5: `pixi run perception` (two parked cars, two people, two cones on lot P5),
4 runs before, 3 after, on this MacBook, one at a time. The fixes: `aav_things`'
[README](../ros/perception/aav_things/README.md#the-perception-course-again-19-dec-08-item-5).

### What the score counts now

| New | Why |
|---|---|
| things put on the car's true pose | they are tracked in odom; the run turned them into the map frame by map -> odom, which jumped 1-2 m late in a run and moved every thing with it |
| turned boxes | a vehicle box across a parked car; counted by hand from `things.jsonl` before |
| moving statics | things moving 0.5 m/s or more: nothing on this course moves |
| a row for each placed thing | car 1 is seen from behind, car 3 from the front |

### Scores

| Run | Car named % (car 1, car 3) | Car off (m) | Person named % | Made up (on truth / by map -> odom) | Turned boxes | Moving statics |
|---|---|---:|---:|---|---:|---:|
| before 1 | 52 (0, 95) | 0.61 | 95 | 1 / 3 | 0 | 9 |
| before 2 | 53 (0, 94) | 0.66 | 47 | 1 / 1 | 0 | 3 |
| before 3 | 29 (0, 92) | 0.46 | 32 | 1 / 1 | 548 (1 box) | 7 |
| before 4 | 52 (0, 95) | 0.62 | 46 | 0 / 1 | 0 | 6 |
| **after 1** | **98 (100, 96)** | 1.01 | 95 | 2 / 3 | **0** | 8 |
| **after 2** | **97 (100, 95)** | 1.00 | 95 | 1 / 2 | **0** | 8 |
| **after 3** | **97 (100, 95)** | 1.02 | 50 | 1 / 1 | **0** | 4 |

Found and kept: every thing, 100 % (before 3: car 3 kept 47 %, its box turned off it).

### What the numbers say

* **Turned**: gone. Before 3 is the 18 Dec fault: car 3 first seen as its roof (2.1 x
  1.1 m, an end by `whole`'s table), grown across the road for its whole pass.
* **Named**: car 1, seen from behind, 0 % to 100 %. Ravensim's car was a blue slab and a
  seat box; RF-DETR called it a bench (0.27) from behind. With a cabin, windows, lights and
  a plate it is a bus or truck at 0.34-0.68 (`sim-cameras --world`, the course's start).
* **Off** went up for car 1 (0.15 to 1.06 m): named now, its box grows to a real car's
  4.5 m, but Ravensim's parked car is our own 2.1 m car. Car 3 was there already (1.0 m).
* **Made up**: map -> odom's jumps added 0-2 a run; on the true pose, 0-1 before and 1-2
  after. With the name rule off (an in-between run set), pieces named truck and grown made
  3-4: the rule took those away.
* **Moving statics**: about the same (3-9 before, 4-8 after). They are not walls: almost
  all are 1-2 cube pieces of car 3's side, 22-30 m off, 1.25 m high, which the lidar's
  rings hit in a different place each look, so each piece moves 1-5 m/s for under a
  second. Grouping, not tracking: fixed the same day ([below](#moving-statics-and-the-parked-cars-box-19-dec)).
* **Walls**: none on this course. `things-core`'s test plays a wall coming into view:
  0.75 m/s learnt before, under 0.1 after, coming or going.

### The parked car (`pixi run sim-check --parked-car-only`, seen from behind)

| | Named | Within 6 m, named | Its box's middle at the closest | Clear | Barrier stops |
|---|---|---:|---:|---:|---:|
| before | 17.8 m away | 103 of 103 | 0.37 m off | 0.95 m | 33 of 1091 ticks |
| after | 17.8 m away | 105 of 105 | 0.62 m off | 0.94 m | 12 of 1113 ticks |

### The walker and the nightly (after)

* The s-course-walker with names on (`course_run.py s-course-walker --cameras --launch
  things:=true --launch things_names:=true`): PASS; the walker named a person in 70 % of
  the looks while 2-20 m in front (within 45° of the nose), 66 % on 19 Dec before (8bcac31f9).
* `pixi run nightly --runs 1`: s-course, s-course-walker and the parked car all PASS.

## Moving statics and the parked car's box (19 Dec)

0.8 row 5a: `pixi run perception`, 3 runs each, one at a time on this MacBook. The fixes:
`aav_things`' [README](../ros/perception/aav_things/README.md#moving-statics-and-the-parked-cars-box-19-dec-08-row-5a).

### Scores

| Runs | Moving statics | Car named % | Car off (m) | Person named % | Made up |
|---|---|---|---|---|---|
| before | 3, 9, 4 | 97, 97, 96 | 1.02, 1.01, 1.00 | 47, 48, 83 | 1, 4, 0 |
| the grouping | 0, 0, 1 | 100, 100, 100 | 1.03, 1.01, 1.06 | 47, 91, 48 | 1, 1, 1 |
| **the grouping and the box** | **1, 0, 0** | **100, 100, 100** | **0.21, 0.23, 0.24** | 47, 90, 48 | **0, 0, 0** |

* The moving statics left: a campus stop sign and a thin pole off the lot (20-26 m, 0.8-1.0
  m/s in 3 messages); none of a car.
* Person named: the person on the right is named 0 % in 2 runs of 3, before and after:
  the camera, not the grouping (found and kept 100 %, 0.08-0.10 m off, in every run).
* The named car's box: 4.50 m long (the median) before, 2.66 m after; Ravensim's car
  is 2.1 m, 2.35 m as cubes.

### The cause, from the cubes

The cubes and the car's pose recorded beside each run, played through `things-core`
(`cargo run --example replay`):

| What | Seen |
|---|---|
| car 3's near end | dense: a cube every 0.1 m across it |
| its side, at a 4-5° glance 22-30 m off | one hit every 0.8-1.5 m along it: a beam every 0.2°, so `r · 0.0035 / sin g` apart |
| with `gap` (0.6 m) alone | each hit (2 cubes, two rings) its own group |
| each look | the hit moves: a beam keeps its bearing as the car drives on |
| the tracker | a 2-cube thing moving 1-5 m/s, under a second |

Replayed, all of car 3's and car 1's pieces went with the new grouping (9, 13, 12 to 8,
11, 8; what is left is off the lot, where the saved map drops it live).

### Moving things still found as fast

`sim-check --people-only` (2 runs each) and `--movers-only` (1 each), before against after:

| Case | Before | After |
|---|---|---|
| walker along the road: found; moving (half its speed) | 0.39 s; 0.57, 0.57 s | 0.39-0.40 s; 0.58, 0.58 s |
| walker crossing: found; moving | 0.40 s; 0.43, 0.36 s | 0.39-0.40 s; 0.39, 0.35 s |
| speed error, first 6 s (along, crossing) | 0.17-0.18, 0.11-0.12 m/s | 0.18-0.19, 0.10 m/s |
| oncoming car: held, clear | yes, 1.93 m | yes, 1.92 m |
| cross traffic | FAIL (never held) | FAIL (never held): the same, not this change ([fixed below](#cross-traffic-held-again-19-dec)) |

### Which side was wrong: the box

| Evidence | Says |
|---|---|
| the lidar sees car 3's end and its side's last hit, 2.1 m apart | the car ends there |
| the box grew 2.4 m past it, where beams went on to the ground | the box claimed space the lidar saw empty |
| Ravensim's car is our own car (2.1 m), as every other virtual car in the twin | a real vehicle; a short car or a cart on campus is the same |

So the box grows only into what the lidar could have missed: past a side's last hit, at
most two beams' spacing and a cube. Seen end on, or at a glance under 3.5°, it still
grows to 4.5 m.

`sim-check --parked-car-only` (seen from behind, 1 run; before: the 19 Dec row above):

| | Named | Its box's middle at the closest | Clear | Barrier stops |
|---|---|---:|---:|---:|
| before | 17.8 m away | 0.62 m off | 0.94 m | 12 of 1113 ticks |
| after | 17.8 m away | 0.09 m off | 1.20 m | 0 of 1086 ticks |

Seen end on from behind, its box still goes out 4.5 m; within 6 m, its side seen, it is
the car's own size.

Cost: grouping a 695-cube cloud 0.15 to 0.25 ms (`--example timing`).

## Cross traffic held again (19 Dec)

`sim-check --movers`: cross traffic failed, the car never held (above). It held on 17 and
29 Nov.

### Where the chain broke

| Link | Found |
|---|---|
| the test | not changed: the box 22 m ahead, 12 m right, 3 m/s across |
| the things | found it moving; no camera name, so `unknown` |
| who it is | unnamed and moving is a person (`Who::of`, 29 Nov) |
| the hold for a person | since 15 Dec (39596b7fd, a walker alongside on a skewed road held the car): only the road's first 10 m (`person_hold_ahead`) |
| so | the box crossed 19 m out: never on the first 10 m, no hold |

The proof: the same run with `person_hold_ahead` 1000 m held it (WAIT(moving), 19.7 m clear).

### The fix

Past the first 10 m, a thing still holds the car if its path comes onto the road
**across** it: 45° or more to the road there (`Nearby::across`, `person_hold_across`).

| Case | Angle to the road | Holds? |
|---|---|---|
| cross traffic | 90° | yes |
| the 15 Dec walker alongside, road skewed 0.24 rad | about 15° | no |
| the long wait's gap rule (`moving_patience`) | any | no: first 8 m only, as before |

Nothing that held before stops holding: this only adds holds.

### Scores (19 Dec, `--movers-only`, 3 runs)

| Mover | Run 1 | Run 2 | Run 3 |
|---|---|---|---|
| oncoming car | held (person), 1.99 m clear | held, 2.00 m | held, 1.98 m |
| person along the roadside | not held (as it should), 4.23 m | 4.23 m | 4.38 m |
| cross traffic | **WAIT(moving)**, 19.71 m | **WAIT(moving)**, 19.51 m | **WAIT(moving)**, 19.08 m |

Also after the fix, all PASS:

| Check | Runs | Result |
|---|---|---|
| `sim-check --people-only` (rung 7) | 2 | box and walker alongside: no false stop; crossing walker 1.37, 0.90 m clear |
| `sim-check --pass-oncoming-only --no-cameras` | 3 | goal reached; 0.15-0.18 m out while the other was ahead; no stop zone |
| `course s-course` | 1 | passed, 111 s, closest cone 3.18 m |
| `course s-course-walker` | 1 | passed, 151 s, closest cone 1.26 m |
| `perception` | 1 + 3 | passed; 0 made up, 0 moving statics |

## The things tracker after the fixes (22 Dec)

The old TODO's "Perception" row ([todo-done](history/todo-done.md)): ghost pieces off parked cars, a car's box turned 90°, naming. All
three were fixed 17-19 Dec (above). Read back from the runs since; no new sim run.

### Where each stands

| Issue | Fixed | Pinned by | Since (`~/aav-tests/perception`, 21-22 Dec, 3 runs) |
|---|---|---|---|
| ghost pieces off a parked car | 17 Dec (`moving_chi2`), 19 Dec (grouping along the line of sight) | `a_parked_cars_side_is_never_a_thing_moving`, `a_side_seen_at_a_glance_stays_one_group` | made up 0, 0, 0; moving statics 1, 1, 0 |
| a car's box turned | 17 Dec (`Wholes`), 19 Dec (`REVISE_LONGER`) | `whole.rs`: `a_wrong_first_look_is_put_right_by_a_longer_side` and 5 more | turned boxes 0, 0, 0 |
| naming | 17 Dec (`name_still_hold`, `name_place_slack`), 19 Dec (`name_vehicle_side`) | `a_new_thing_where_a_named_parked_car_was_takes_its_name` and 4 more | cars named 95-100 % |
| cross traffic (`sim-check --movers`) | 19 Dec (`person_hold_across`) | `paths.rs`: `a_walker_alongside_far_up_a_skewed_road_does_not_hold_but_one_entering_near_does` | showcase, 4 of 4 (20-22 Dec): held, 19.1-21.3 m clear |

### What is left: car 3's first looks

The one moving static a run is always car 3 (parked on the right, facing back), when it is
first listed 30-31 m out:

| Run | Listed moving | For |
|---|---|---|
| 21 Dec | 1.15 → 0.52 m/s, across the road | 3 looks |
| 22 Dec, run 1 | 0.69-0.96 m/s, across the road | 4 looks (named car) |

* **Cause, as far as it goes:** at its third look (when it is listed) the filter's speed is
  only the slope of three middles. The outline jumps 0.3-0.6 m a look: the cube grid rides
  with the car, and the side's hits come and go. `grow_slack`'s edge rule then holds one
  edge of an outline that shrank on both sides, and the measured middle lands outside
  every look's.
* **Reproduced** in `things-core` (`a_parked_cars_end_far_off_is_never_listed_moving`): a
  ray-cast car 3 from 40 starts. Up to 1.1 m/s on the first 1-2 looks; never 3, so the
  test guards the score's rule but does not show the live 3-4 looks.
* **Tried, not kept:** (1) the edge rule standing still when the edges move opposite
  ways; (2) a box that already holds the look not moved. Both took car 3 to 0-1 look at
  0.54 m/s, but they keep a wrong speed the prediction already carries: the side at a
  glance (19 Dec) and the wall going out of view then learnt 0.44-0.67 m/s. (3) Listing a
  speed only once it is sure (`speed_sure`): a crossing walker is found moving 0.3 s later
  (0.2 → 0.5 s). Not done without a decision.
* **Next:** record car 3's cubes in a perception run (`/perception/voxels/cubes` and the
  pose, as on 19 Dec) and play them through `--example replay`.

## Clouds tipped by a lot's paint (19 Dec)

Seen in the perception course: in a few clouds, the cubes far off came out 0.5-0.9 m
higher than in the clouds before and after.

### What the recordings say

One run recorded: the raw lidar, `/perception/voxel_map/cubes` and `ground`.

| Look | Found |
|---|---|
| the voxel map's cubes | 2-3 clouds a run lifted, more the further right: a tilt of about 1°, not a lift |
| its fitted road | flat in every cloud but those: there tilted 0.95° roll, 0.46° pitch, the same numbers each time |
| the raw lidar cloud (Ravensim) | tilted the same, in the same clouds |
| `/perception/voxels/cubes` | never tilted: each cloud is cut to its own fitted road |

So the voxel map did as designed (its cubes go out "as the body leans now"). The lean was
the simulator's.

### Why Ravensim tipped

| Number | Value |
|---|---|
| one wheel up h: roll = h / 2 / track (0.75 m), pitch = h / 2 / wheelbase (1.561 m) | h = 2.5 cm for both |
| a lot's height (`campus_world.py` `LOT_Z`) | -0.03 m |
| its stall lines (`PAINT_Z`) | -0.005 m: **2.5 cm proud** |

A wheel crossing a stall line rose 2.5 cm for a cloud. A road's paint is 5 mm.

### The fix

A lot's stall lines lie 5 mm over the lot (`LOT_PAINT_Z`), as a road's over the road.
The campus world must be made again to take it (`pixi run campus`): not done here, it
writes the main checkout's `maps/`. Left in TODO (0.8, 5f).

### Checked (21 Dec)

The campus made again (19 Dec), then `pixi run perception` once, with a probe on
`/vehicle/sim/truth` and both ground clouds (a plane fitted to each).

| Look | Before | Now |
|---|---|---|
| the body's tilt, largest (2,940 poses) | 0.95° roll, 0.46° pitch | 0.19° roll, 0.18° pitch |
| the voxel map's fitted road (579 clouds) | 2-3 a run at about 1° | none over 0.5° |
| the voxels' fitted road (573 clouds) | the same | none over 0.5° |
| made up, turned boxes | - | 0, 0 |

The lot's 2 cm step down from a road (`LOT_Z` against `ROAD_Z`) is not on this course.

### The step (21 Dec)

Every lot's mouth had the same fault: a lot lay 2 cm under the road, so each wheel
dropped or climbed 2 cm there (h = 2 cm: 0.8° roll, 0.4° pitch).

| Surface (`campus_world.py`) | Before | Now |
|---|---|---|
| road, `ROAD_Z` | -0.010 m | -0.010 m |
| road paint, `PAINT_Z` | -0.005 m | -0.005 m |
| lot, `LOT_Z` | -0.030 m | **-0.012 m** (`ROAD_Z - 0.002`) |
| lot paint, `LOT_PAINT_Z` | -0.025 m | -0.007 m |
| a road's paint where it reaches a lot | -0.005 m (2.5 cm proud) | `LOT_PAINT_Z` |

- **The 2 mm** keeps the road drawn over the lot where the two overlap, so the cameras
  see no flicker (as `lot_world.py` lays its lot 2 mm under its road).
- **The test:** `tools/tests/test_campus_steps.py` builds a small lot with a driveway,
  an aisle and a road across it, and checks no two touching 5 cm squares of drivable
  surface differ by over 5 mm. At the old heights it finds a 25 mm step.
- **Still to do:** make the campus world again (`pixi run campus`, on Ben's checkout).
  The campus twin's far grass (`twin_world.py`) moved up with the lot, so it stays flush.

## Pass or wait behind it (19 Dec, 0.8 row 5e)

The rule and the cases: [stopping.md](stopping.md#pass-or-wait-behind-it-19-dec).
`pixi run sim-check --pass-wait-only --pass-wait-runs 3 --no-cameras`, Ravensim's road
world, Ben's MacBook.

| Case | Runs passed |
|---|---:|
| box, parked-car, traffic, stop-line, long-blocked | 3 of 3 each |
| person | 2 of 3 (0.67 m clear, the check wants 0.7) |

### What the runs found on the way

| Seen | Cause | Now |
|---|---|---|
| a stopping lead car passed (4 m out) | the tracker split it: the new piece never "moved" | a new thing straight on from where a moving one was last seen takes its memory (`inherit_across`) |
| a 1 m box waited for as a person | its cubes read 1.25 m tall | a person is 1.4 m or taller |
| the stop sign's post, 2 m off the lane, waited for 24 m out | the global pose's heading wanders: the lane's line turned under the things by a metre | the map's heading smoothed (2 s), the margin shrinking with range |
| the slices of a parked car's cabin (0.4 m wide, 1.8 m tall) waited for as people | a shape alone can't tell them apart | a new piece within 1 m of something gone round is part of it: gone round, slowly if person-shaped |
| the car went round a person at full speed | the person dropped out of the lane's line beside the car | the slow speed holds until the person is 2 m behind the rear axle |
| the lattice round two parked cars pulled out with a car coming | the oncoming hold looked only at the planner's pass | it looks at any plan into the oncoming lane |
| the car crawled at 0.2 m/s going round | "going round" was a stop 0.9 m ahead: the trajectory ended there | a speed, not a stop: the cap carries it |
| on a course, the car slowed at every gate | without a lane map the lane was the plan ± 0.8 m: the gate's cones were "in it" | ± 0.3 m (the plan already bends round things) |

### The regression runs (20 Dec)

| Run | Result |
|---|---|
| `sim-check --movers-only` | 3 of 3: the oncoming car (held, 2.07 m clear), the person along the roadside (never held), cross traffic (held) |
| `sim-check --pass-oncoming-only --no-cameras` | passed: 0.21 m out while it was ahead, no stop zone |
| `sim-check --people-only` | 3 of 3: box, walker alongside, walker crossing |
| `pixi run course s-course` | passed, 5 of 5 gates, 110 s, 143 m (twice) |
| `pixi run course s-course-walker` | **failed twice, then passed** once the lot's margin was cut: the plan ± 0.8 m counted each gate's cones, so the car slowed to 1.0 m/s through every gate, and the walker walked into it standing (0 m/s). With 0.3 m: passed, 5 of 5, no one hit |
| `pixi run perception` | passed: 2 cars, 2 people, 2 cones found and kept 100 %, 0 made up, 0 turned boxes, 2 moving statics |

### The two leftovers (20 Dec)

| Leftover | Change | Runs | Result |
|---|---|---|---|
| a person passed 0.67 m clear (0.7 wanted) | the behaviour says when it goes round a person (`round_person`); the planner's pass then wants 1.5 m more than the least, not 1.0; a pass with too little room goes as wide as fits, not back to the least | `sim-check --pass-wait --pass-wait-case person`, 3 runs | **3 of 3**: 1.05, 0.75 and 1.14 m clear, at most 0.47 m/s beside them |
| the margin with no lane map cut 0.8 to 0.3 m | none: checked | `--pass-wait-no-lanes`, box and parked car, 3 runs each | **6 of 6**: 2.1-4.1 m out beside it, never waited |
| | | `pixi run course s-course-walker`, once | passed: 5 of 5 gates, no one hit, no cone touched, 123 s |
| | | `pixi run course s-course`, once | passed: 5 of 5 gates, 110 s |

The person's 0.75 m is close to the line: the road world is 4.5 m wide, so the pass is
held by the kerb there.

## The lane layer, gate 1 (18 Dec)

The lane layer plan's step 7: the planner routed on our own lane layer
(`path:=lane_lanemap`: `lane_graph:=lanemap` on `maps/campus/chunks-1`) against
`lanes.yaml` (`path:=lane`) and Lanelet2's `.osm` (`lane_graph:=lanelet2`), the MPC
following, the University Drive and campus tours.

| Map | Runs | University: legs, sway, off path | Campus: legs, sway, off path |
|---|---|---|---|
| `lanes.yaml` (the default) | 2 | 6/6, 0.041, 0.13 m | 6/6, 0.112, 0.18 m |
| **the lane layer** | 2 | **6/6, 0.046, 0.11 m** | **6/6, 0.129, 0.20 m** |
| Lanelet2's `.osm` | 1 | 3/3, 0.048, 0.12 m | 3/3, 0.123, 0.17 m |

Sway: m/s² RMS, the whole tour. Every leg reached on every map.

| Gate | Must hold | Result |
|---|---|---|
| **1, format** | the same lanes as Lanelet2 (centres within 5 cm, the same stop lines: the step 2 and 3 tests); every leg driven; sway within one run's noise of Lanelet2's | **passes**: 12/12 legs; sway 0.046 against 0.048 and 0.129 against 0.123, inside one leg's run-to-run spread (0.11 to 0.15 on the campus's first leg) |
| 2, quality | 3 runs a leg on the lot, the campus and University; sway at most 10 % above `lanes.yaml`'s | not run here: [gate 2](#the-lane-layer-gate-2-19-dec) (19 Dec), 3 runs a leg: not passed (University 29 % over, after three fixes); [again](#the-lane-layer-gate-2-again-19-dec-afternoon), lots left to the lattice: not passed (University 29 %, campus 18 % over); [the third time](#the-lane-layer-gate-2-the-third-time-20-dec) (20 Dec), the joins bending least: **passed** (lot +5 %, University +3 %, campus +8 %) |

How it ran: `pixi run measure controllers --trackers mpc --tours university campus --runs 2
--launch path:=lane_lanemap` (and `path:=lane`; `path:=lane lane_graph:=lanelet2 --runs 1`),
each on its own ROS domain. The lane layer and Lanelet2 ran at the same time on one Mac;
the first `lanes.yaml` run beside them failed every leg (the sensor watchdog: odometry
disagreed, a busy computer) and was run again alone: those are its numbers. Gate 2 runs
each alone.

After gate 1, step 10 removed the Lanelet2 run-time paths (`lane_graph:=lanelet2`,
`lanes_from:=tiles`, the tiles' `lanes/`): git tag `save/lanes-osm-2026-12-18`.

## The lane layer, gate 2 (19 Dec)

The lane layer plan's gate 2: `lane_graph:=lanemap` (`path:=lane_lanemap`, on
`maps/campus/chunks-1`) against the default `lanes.yaml` (`path:=lane`), the MPC
following, **3 runs a leg** on the lot, University Drive and the campus tour. Each map ran
alone on this Mac. The bar: every leg reached, sway at most 10 % above `lanes.yaml`'s.

**Result: not passed.** The lot ties, the campus is within the runs' spread, University
Drive is 29 % over. The default stays `lanes.yaml`; steps 9 and 11 wait.

### Sway (m/s² RMS, the whole tour) and legs

| Map | Lot | University | Campus |
|---|---|---|---|
| `lanes.yaml`, before the fixes | 12/12, 0.023 (0.022-0.023) | 9/9, 0.041 (0.035-0.047) | 9/9, 0.103 (0.097-0.108) |
| the lane layer, before | 12/12, 0.020 (0.020-0.021) | 9/9, 0.047 (0.046-0.048) | 9/9, 0.128 (0.122-0.136) |
| the lane layer, fix 1 only (the detour) | 12/12, 0.020 (0.019-0.021) | 9/9, 0.049 (0.048-0.050) | 9/9, 0.121 (0.113-0.130) |
| **`lanes.yaml`, after** | 12/12, **0.020** (0.017-0.023) | 9/9, **0.038** (0.034-0.041) | 9/9, **0.110** (0.100-0.119) |
| **the lane layer, after** | 12/12, **0.021** (0.019-0.022) | 9/9, **0.049** (0.048-0.051) | 9/9, **0.120** (0.114-0.123) |
| the lane layer against `lanes.yaml`, after | tie | **+29 %** | +9 %, inside the spread |

Brackets: the three runs' lowest and highest. Every leg reached on every run. The lot
has no lanes on either map: the lattice alone (`lane_graph:=lanemap` there started
nothing before this gate: fixed first).

### Keeping the lane (by `lanes.yaml`'s lanes)

| Map | University: in the lane, over the centre line, past the kerb | Campus: in the lane, over the centre line, crossings, past the kerb |
|---|---|---|
| `lanes.yaml`, before | 100 %, 0 %, 0 % | 91 %, 8 %, 5, 0 % |
| the lane layer, before | 100 %, 0 %, 0 % | **27 %, 71 %**, 6, 0 % |
| `lanes.yaml`, after | 100 %, 0 %, 0 % | 92 %, 8 %, 6, 0 % |
| the lane layer, after | 100 %, 0 %, 0 % | **97 %, 2 %**, 5, 0 % |

`tools/lane_score.py` on each `results.json` (seconds on a road, summed over the runs).
Scored by the lane layer's own lanes (`--lanemap`) the picture is the same: the lane
layer, after: University 99 %, 1 %; campus 98 %, 3 %, 0.1 % past the kerb.

### Why the lane layer swayed more, and the fixes

`lattice-planner`'s `lanelets --curves` puts each leg's first lane line and plan side by
side: spacing, curvature over 1 m and 4 m, and how far apart the two maps' lines lie.

| # | Cause | Seen | Fix |
|---|---|---|---|
| 1 | A lane route longer than 1.5 x the straight line + 20 m was called a detour, and the whole path was the lattice's: the campus legs' 231 m route to a goal 117 m away. The lattice drove the same loop (the roads go round a building), but astride University Drive's centre line | campus: 71 % of the time over `lanes.yaml`'s centre line, 2.1 m off its lane centre | the lattice's own path decides: the lanes unless they are more than 1.2 x + 10 m longer than it (as from a lot). A test: a wall between the roads, the lanes driven |
| 2 | The campus's lanes run to the kerb, so a lane's centre lay 0.25 m nearer the kerb than `lanes.yaml`'s (between the middle and the edge line). Every goal, set on `lanes.yaml`'s centre, was eased 0.25 m sideways at each end | University: the two lines 0.25 m apart all the way | a lane with a kerb on one side has its centre half `EDGE_INSET` off it; a join with no kerb eases from the lane before's to the one after's; a run-on step eased over 8 m (`lanelet-map`) |
| 3 | The lane layer's centres come a point a metre, each a few mm off; the planner rounded every point as a corner at full lock | down University Drive: curvature 0.006 1/m RMS against 0.002 | the route line simplified to 5 cm before the corners are rounded (`lane.rs` `simplify`, a test) |

Down University Drive and round the bend south, the two lines now lie 0.00 m apart
(median), 0.01-0.03 m at 90 %, curvature 0.0023 against 0.0022 and 0.027 against 0.027
1/m (`lattice-planner/tests/lanemap.rs`, gate two's test: median under 2 cm, 90 % under
5 cm, curvature within 0.005). Those legs now sway the same: 0.008 against 0.009, and
0.026 against 0.025.

### What is left: the lot exit

Per leg, after the fixes (mean of 3 runs):

| Leg | `lanes.yaml` | the lane layer |
|---|---|---|
| University: onto University Drive (from lot P4) | 0.110 | **0.147** |
| University: down University Drive | 0.009 | 0.008 |
| University: round the bend south | 0.025 | 0.026 |
| Campus: out of the lot (from lot P4) | 0.133 | 0.152 |
| Campus: along the road | 0.113 | 0.125 |
| Campus: round the bend | 0.103 | 0.106 |

The gap is the two legs that start in lot P4. `lanes.yaml` has no lanes there, so the
lattice drives out of the lot (83 m, 272° turned). The lane layer has P4's aisles as
lanes (from OpenStreetMap's parking aisles), so the car follows their line: 95 m, 422°
turned, with corners at 1.3-1.8 m radius, tighter than the car turns (`lanelets
--spots`: (64.5, -68.4), (65.6, -66.2), (64.9, -41.7), (74.9, -39.9)). That is the
importer's lot geometry, not a road both maps share. Next: the aisles' joins no tighter
than the car (as the road joins, 2 Dec), or the lots left to the lattice; then gate 2
again.

How it ran: `AAV_SIM_DOMAIN=<n> pixi run measure controllers --trackers mpc --tours lot
university campus --runs 3 --launch path:=lane_lanemap` (and `path:=lane`), one at a
time; `tools/lane_score.py` (and `--lanemap maps/campus/chunks-1`) on each
`results.json`. The runs: `log/controller-compare/20261219-063525` and `-070605`
(before), `-074017` (fix 1), `-083417` and `-090551` (after).

## The lane layer, gate 2, again (19 Dec, afternoon)

Gate 2 left one cause: lot P4's aisles. The lane layer has them as lanes (OpenStreetMap's
`service=parking_aisle`); `lanes.yaml` has no lanes in lots, so the lattice drives out.

**Result: still not passed.** The two legs out of P4 got better (one now ties), but
University Drive is still 29 % over and the campus 18 % over, outside the spread. The
default stays `lanes.yaml`; steps 9 and 11 wait.

### The choice: lots left to the lattice

| Option | Measured first (`lanelets --spots`, offline) | Chosen? |
|---|---|---|
| (a) no join tighter than the car (2.86 m, full lock, `vehicle.yaml`) | the importer already does it in P4: of the campus's 17 joins under 2.86 m, **none** is in P4. The tight bits (1.3-1.8 m, 1.7 m of 95) come from the planner rounding short pieces of line. The real cost is the way: along the aisles 97 m and 424° turned, against 83 m and 272° | no: it cannot remove the extra 150° |
| **(b) the planner leaves a lot's aisles to the lattice** | 83 m, 327° (University's first leg); 46 m, 231° (the campus's, 58 m and 306° before; `lanes.yaml` 47 m, 285°) | **yes**: the map stays true (an aisle is a lane, for parking later), and it scores best |

How it works:

| Part | What |
|---|---|
| `campus_lanelet.py` | each lanelet carries OpenStreetMap's `highway=` tag; an aisle `service=parking_aisle`, and so does a join into or out of one |
| `lanemap-import` | the lane's `kind`: the `highway` value, or `parking_aisle` (`lanelet_map::PARKING_AISLE`) |
| the planner | `LaneRouter::from_layer` drops `parking_aisle` lanes from its routing copy: a car in a lot is off the lanes, the lattice drives it out, the lanes start at the lot's exit (as on `lanes.yaml`) |
| everything else | behaviour, the costmap, the MPC's corridor, lane pose, the views: the aisles are still lanes |
| tests | `lanelet-map`: an aisle imports as `parking_aisle`, kept through the text and the routing model; `lattice-planner --test lanemap`: an aisle stays in the map, the planner's line takes the road's lane; `test_campus_lanelet.py`: the aisle and its joins tagged |

### Sway (m/s² RMS, the whole tour) and legs

| Map | Lot | University | Campus |
|---|---|---|---|
| `lanes.yaml` (this afternoon) | 12/12, **0.021** (0.020-0.023) | 9/9, **0.035** (0.034-0.037) | 9/9, **0.105** (0.100-0.109) |
| the lane layer, the morning (aisles as lanes) | 12/12, 0.021 (0.019-0.022) | 9/9, 0.049 (0.048-0.051) | 9/9, 0.120 (0.114-0.123) |
| **the lane layer, aisles to the lattice** | 12/12, **0.019** (0.017-0.021) | 9/9, **0.045** (0.042-0.048) | 9/9, **0.124** (0.118-0.132) |
| the lane layer against `lanes.yaml` | tie | **+29 %** | **+18 %**, outside the spread |

Brackets: the three runs' lowest and highest. Every leg reached on every run.

### Per leg (mean of 3 runs)

| Leg | `lanes.yaml` | the lane layer, morning | the lane layer, now |
|---|---|---|---|
| University: onto University Drive (from P4) | 0.097 | 0.147 | **0.133** |
| University: down University Drive | 0.009 | 0.008 | 0.009 |
| University: round the bend south | 0.025 | 0.026 | 0.029 |
| Campus: out of the lot (from P4) | 0.111 | 0.152 | **0.111** (tie) |
| Campus: along the road | 0.107 | 0.125 | 0.133 |
| Campus: round the bend | 0.101 | 0.106 | 0.118 |

`lanes.yaml`'s own legs moved between the morning and now (onto University Drive 0.110 to
0.097, along the road 0.113 to 0.107): one leg's runs spread by 0.03-0.05.

### Keeping the lane (by `lanes.yaml`'s lanes)

| Map | University: in the lane, over the centre line | Campus: in the lane, over the centre line, crossings |
|---|---|---|
| `lanes.yaml` | 100 %, 0 % | 89 %, 11 %, 8 |
| the lane layer, now | 100 %, 0 % | **98 %, 1 %**, 4 |

The lane layer keeps its lane better; it sways more.

### Tried and dropped: every service road to the lattice

A trial (not kept): the planner also left every unpainted service road to the lattice
(`lanes.yaml` has lanes on painted roads only). University: 0.046, no better; the campus
failed 6 of 9 legs ("no path (208)": the car in the lot was too far from any lane left).
So the service roads are not the cause.

### What is left

The gap is now on the turns: onto University Drive from P4's exit road, and the campus's
two long legs. Next: compare the two maps' plans turn by turn there (`lanelets --curves
--dump`), the way the University Drive straight was fixed; then gate 2 again. Done 20 Dec:
[the third time](#the-lane-layer-gate-2-the-third-time-20-dec).

### What Ben must run

The new `kind` is only in a lane layer made by this branch's importer. Today's campus
layers (`maps/campus/lanemap.yaml`, `chunks-1/lanemap/`) have none, so on them the
planner still routes along the aisles; the car's own tiles (`maps/campus/chunks`) have
no lane layer at all, and `lane_graph:=lanemap` refuses them, saying so.

| Step | Command (main checkout) | What it does |
|---|---|---|
| 1 | `pixi run get campus-osm` | moves the old `maps/carla/` download to `maps/osm/`, where `pixi run campus` reads it |
| 2 | `pixi run campus` | `campus.osm`, `lanemap.yaml` with kinds, and the lane layer into `maps/campus/chunks` (a real folder today, not the link) |
| 3 | `cd ros/bringup/aav_description/map-tiles && cargo run --release --features sdf --bin tile-layers -- ../../../../maps/campus/chunks-1 --lanemap ../../../../maps/campus/lanemap.yaml` | the same layer into `chunks-1`, which the simulator's `lanemap:=world` reads |

Until then `lane_graph:=lanemap` behaves as this morning; the default (`lanes.yaml`) is
untouched.

How it ran: as gate 2, one at a time, alone on this Mac:
`AAV_SIM_DOMAIN=150 pixi run measure controllers --trackers mpc --tours university campus
--runs 3 --launch path:=lane_lanemap lanemap:=<tiles>` (a copy of `chunks-1` in `/tmp`
whose `lanemap/` this branch's importer made: the same lanes, with kinds); `--tours lot
--launch path:=lane_lanemap` (the lot has no lanes); `--tours lot university campus
--launch path:=lane`; `tools/lane_score.py` on each `results.json`. The runs:
`log/controller-compare/20261219-102618` (the lane layer), `-104801` (`lanes.yaml`),
`-111834` (the lane layer, lot), `-112859` (the service-road trial).

## The lane layer, gate 2, the third time (20 Dec)

The turns were left. The campus was made again from fresh OpenStreetMap data (19 Dec,
`maps/osm/`), so every map here is that one.

**Result: passed.** Every leg reached; sway within 10 % of `lanes.yaml`'s on the lot,
University Drive and the campus. The lane layer also keeps its lane better.

### Where the turns swayed

`lanelets --dump=DIR` writes each drive's poses (replanned every 10 m, as the navigator
does); put through the sway filter, the worst 10 m were the turn onto University Drive
from P4's exit road. The curvature there, metre by metre:

| Map | The turn onto University Drive |
|---|---|
| `lanes.yaml` | one right turn (curvature up to 0.28 1/m), then a gentle 0.06 back onto the road |
| the lane layer | right, **left** (0.11), right at full lock past the road's heading (**-91°** against -67°), then **left as hard** (0.24) back onto it |

The cause is in `campus_lanelet.py`'s joins (`turn_join`). It kept the **widest** join
that reached the lane. For a right turn that is an S: the turn at the car's radius, then
the swing back at the car's radius too. Where one arc fitted, a slightly wider S could win.

| Joins on the campus | Before | After |
|---|---|---|
| S-shaped (the curvature changes sign) | 839 of 2,099 | 726 of 2,092 |
| how much each bends (the sum of its curvature's changes), 90 % | 1.13 1/m | **0.75 1/m** |

### The fix

| Part | What |
|---|---|
| `turn_join` | keeps the join that **bends least**, not the widest; each of an S's two arcs has its own radius, so the swing back can be wide |
| landing | a join may land up to 4 m past the nearest landing (`EASE_PAST`): the lane after the junction starts a little later; a lane a turn-round runs into keeps the nearest |
| tests | `test_campus_lanelet.py`: the right turn swings back gently and bends under 0.6 of before; one arc, never an S, where one fits; `bend` |

Onto University Drive the turn now goes right once (to -80°) and eases back in two small
steps (0.12 1/m). The campus was made again (`pixi run campus`); its lane layer is the one
measured here, byte for byte. `lattice-planner --test lanemap`: 6 of 6.

### Sway (m/s² RMS, the whole tour) and legs

| Map | Lot | University | Campus |
|---|---|---|---|
| `lanes.yaml` | 12/12, **0.021** (0.020-0.022) | 9/9, **0.037** (0.033-0.042) | 9/9, **0.100** (0.098-0.102) |
| the lane layer, the joins before | - | 9/9, 0.044 (0.043-0.045) | 9/9, 0.125 (0.121-0.129) |
| **the lane layer, the joins now** | 12/12, **0.022** (0.021-0.023) | 9/9, **0.038** (0.036-0.040) | 9/9, **0.108** (0.105-0.110) |
| the lane layer against `lanes.yaml` | +5 %, a tie | **+3 %** | **+8 %** |

Brackets: the three runs' lowest and highest. The lot has no lanes on either map (the
lattice alone), so the joins can't change it: its run is this morning's.

### Per leg (mean of 3 runs)

| Leg | `lanes.yaml` | the joins before | the joins now |
|---|---|---|---|
| University: onto University Drive (from P4) | 0.104 | 0.128 | **0.108** |
| University: down University Drive | 0.008 | 0.008 | 0.008 |
| University: round the bend south | 0.025 | 0.029 | 0.027 |
| Campus: out of the lot (from P4) | 0.089 | 0.119 | **0.099** |
| Campus: along the road | 0.101 | 0.130 | **0.115** |
| Campus: round the bend | 0.101 | 0.120 | **0.101** |

### Keeping the lane (by `lanes.yaml`'s lanes)

| Map | University: in the lane, over the centre line | Campus: in the lane, over the centre line, crossings, past the kerb |
|---|---|---|
| `lanes.yaml` | 100 %, 0 % | 91 %, 8 %, 6, 0 % |
| the lane layer, the joins now | 100 %, 0 % | **97 %, 3 %**, 4, 0 % |

### What next

Gate 2 passed, but steps 9 (the lane layer the default) and 11 (`lanes.yaml` removed)
are not small: the default is read by `sim.launch.py`, `car.launch.py` and navigation; on
the campus `lanemap:=world` still opens `chunks-1`, made on 18 Dec from the old download
(no aisle kinds, the old joins); and a world with a lane map but no lane layer would be
refused. They are a TODO row. Until then the default stays `lanes.yaml`.

How it ran: one at a time, alone on this Mac: `AAV_SIM_DOMAIN=150 pixi run measure
controllers --trackers mpc --tours university campus --runs 3 --launch
path:=lane_lanemap lanemap:=<tiles>`, the tiles a copy of `maps/campus/chunks` with the
new lane layer (`tile-layers --lanemap`); the same with `maps/campus/chunks` itself (the
joins before); `lanes.yaml`: `--tours lot university campus --launch path:=lane`; the lot:
`--tours lot --launch path:=lane_lanemap`. `tools/lane_score.py` on each `results.json`.
The runs: `log/controller-compare/20261220-115948` (now), `-122424` (before), `-070218`
(`lanes.yaml`), `-082223` (the lot).

## The diffusion planner (gone 13 Dec)

Its Orin trial is kept with the code in git: tag `save/diffusion-2026-12-13`.
