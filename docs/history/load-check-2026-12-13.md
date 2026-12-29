# How much the car's stack costs (13 Dec)

Ben, 12 Dec: "I feel like things are getting tight for how much stuff we have running
with all the layers." This page measures it once.

## How it was measured

| | |
|---|---|
| What ran | one virtual car (`pixi run virtualcars mppi_lag --loop`), round the campus's routes |
| Where | Ben's MacBook (Apple silicon) |
| How long | 150 s to start, then 5 minutes, a look every 5 s (60 looks) |
| Two runs | without the camera detector, then with it (Rust, Core ML) |
| Did it drive? | yes: 5 goals reached in each run, no `odom DISAGREE` |

The processes are split in two:

- **car side**: what the Orin and the Motor Pi would run;
- **simulator side**: what only the simulator runs.

## The answer: not tight on CPU or memory

| | Car side | Simulator side |
|---|---|---|
| Processes | 38 | 15 |
| CPU (the Mac's cores) | **1.0** (0.8 without the detector) | 1.9 (the cameras alone 0.9) |
| Memory | **2.2 GB** (the detector 0.7 GB) | 2.1 GB |
| ROS nodes, topics | 54 nodes, 137 topics (both sides together) | |

**On the Orin, a guess:** one Mac core does about the work of two Orin cores, so this is
about 2 of the AGX Orin's 12 cores, and 2.2 of its 32 GB. That rule of thumb is a guess:
**the Orin is still to measure** (car day).

So the computers have room. What is tight is **how many parts there are**: 38 processes
and 137 topics to keep in your head.

## The biggest parts on the car side

| Part | CPU (% of one Mac core) | Memory | Language |
|---|---|---|---|
| the camera detector | 9.4 | 672 MB | Rust here; **Python on the Orin** until its TensorRT is tested |
| lane_pose | 8.0 | 84 MB | Python (see below: the real car doesn't run it) |
| voxels (the lidar's cubes) | 5.9 | 56 MB | Rust |
| behaviour | 5.7 | 38 MB | Rust |
| run_info | 5.2 | 64 MB | Python |
| NDT | 4.9 | 94 MB | Rust |
| the two EKFs | 3.2 each | 26 MB each | C++ (stock) |
| every other part | 3 or less each | 25-120 MB each | Rust, or stock C++ |

## Python on the car

| Part | On the real car? | Notes |
|---|---|---|
| the camera detector (RF-DETR) | yes, on the Orin | the biggest one; the Rust one replaces it once TensorRT runs on the Orin |
| `run_info` | yes | publishes what ran, once every 2 s, yet 5 % of a core: that is Python's own ROS cost (below) |
| the radar and battery readers | yes, if fitted | small (here: the simulator's stand-ins) |
| `lane_pose` | **no** | only the virtual car runs it (below) |
| the Motor Pi's Python fallbacks | no | `legacy_impl:=python`, `rc_impl:=python`: off |

**A Python node costs about 5 % of a core just by being there.** `run_info` publishes once
every 2 s; the simulator's `mock_battery` and `sim_esp32` do little more. All three sit at
4-7 %. Most Rust nodes sit at 1-2 %. So each Python node moved to Rust, or folded into
another node, saves a few percent, whatever it does.

## Found: the virtual car doesn't run the real car's stack

`pixi run virtualcar` uses `stack:=ours`. `car.launch.py` runs `stack:=car` (each
level's champion). They differ:

| Level | The real car (`car`) | The virtual car (`ours`) |
|---|---|---|
| pose | `ekf` | `ekf_lane` (adds lane_pose, Python) |
| costmap | `ours` | `ours_all_chunks` |
| path | `lattice_rs` | `lane` |
| steer | `mppi_lag` | `mppi_lag_1k` (here `mppi_lag`: virtualcars picks it) |
| behaviour | off | on |
| kerbs | off | on |

So most simulator testing tests a different car from the one that drives. For the
testing phase, the virtual car should run what the real car runs.

## Also found

- **A stopped `virtualcars` could leave its car running.** One Ctrl-C arrives twice (from
  the terminal, and again from pixi); the second landed before the stop began and killed
  `virtual_cars.py`, leaving its car's simulator and cameras running. **Fixed** (TODO 340):
  the first signal now ignores the rest. Tested once by hand: nothing left behind.
- **`aav_lane_pose`'s README says "off by default"**, but `stack:=ours` turns it on.

## What could go (a list only, nothing deleted)

The rule (Ben, 19 Nov): strip what we know won't work, with a `save/` tag first.

| Candidate | Why |
|---|---|
| `aav_mpc_data` | CLAUDE.md: "not for this project" |
| the Python fallbacks (`aav_legacy`, `aav_rc`, `aav_camera_stream`'s Python) | once the Rust ones have run on the car |
| trials that never won (`kiss_ekf`, `kinematic_ekf`, `diffusion`, `lattice_rs_strong`...) | each one's league score first; the keepers are the ones the car runs |
| `ekf_lane` and `lane_pose` | only if the car won't run them; else put them in `car` |

## The lidar group (13 Dec)

[The lidar group](../designs/2026-12-13_lidar-merge.md), step 4: `lidar_scan`, `voxels`,
`things` and `radar_clusters` in one program (`aav_lidar_group`), measured the same way
as above, before and after.

| | |
|---|---|
| What ran | one virtual car, `pixi run tools/ros.sh --local python3 tools/virtual_cars.py mppi --loop`, cameras on |
| Where | Ben's MacBook (Apple silicon), nothing else running |
| How long | 150 s to start, then 5 minutes, a look at every process under the launcher every 5 s (60 looks); CPU from each process's CPU time over the 5 minutes |
| Two runs | `lidar_group:=true` (the default), then `lidar_group:=false` (the four programs, as before) |
| Did it drive? | yes, both: goals 2, 3 and 4 of the ring reached; stopped by its process group, nothing left |

### The four nodes

| | Before: four programs | After: the lidar group | Saved |
|---|---|---|---|
| Processes | 4 | **1** | 3 |
| CPU (% of one Mac core) | 10.5 | **7.5** | 3.0 (29 %) |
| Memory | 234 MB | **158 MB** | 76 MB (33 %) |

Before, one by one:

| Program | CPU (% of a core) | Memory |
|---|---|---|
| `voxels` | 5.8 | 46 MB |
| `lidar_scan` | 1.9 | 41 MB |
| `things` | 1.7 | 119 MB |
| `radar_clusters` | 1.1 | 29 MB |

### The whole run

| | Before | After |
|---|---|---|
| Processes (the launcher's, wrappers too) | 55 | 52 |
| CPU (the Mac's cores) | 3.30 | 3.24 |
| Memory | 4.19 GB | 4.27 GB |

The whole run's CPU and memory move by about as much from run to run as the group
saves: the simulator's cameras (1 core, 1 GB) and the detector (0.6 GB) are most of it.
The four nodes' own numbers are the ones to read. One run each: run it again before
quoting the last digit.

**So:** three fewer programs, about a third less CPU and memory for the lidar's and
radar's nodes, the same answers (`aav_lidar_group`'s `test_same_answers.py`, to the
bit). The Orin is still to measure (car day).

## The navigation group (15 Dec)

[The navigation group](../designs/2026-12-14_navigation-group.md), step 4: `costmap`,
`planner`, `navigator`, `velocity_smoother` and the follower in one program
(`aav_nav_group`, `nav_group:=true`), measured as the lidar group was.

| | |
|---|---|
| What ran | one virtual car, `pixi run tools/ros.sh --local python3 tools/virtual_cars.py mppi --loop --no-cameras nav_group:=...` |
| Where | Ben's MacBook, **busy**: other people's simulators ran too (load 8 to 15) |
| How long | 150 s to start, then 5 minutes, a look every 5 s |
| Two runs | `nav_group:=false` (five programs, the default), then `true` |

| | Before: five programs | After: the group | Saved |
|---|---|---|---|
| Processes | 5 | **1** | 4 |
| CPU (% of one Mac core) | 26.7 | **20.2** | 6.5 (24 %) |
| Memory | 255 MB | **123 MB** | 132 MB (52 %) |
| The whole run | 44 processes, 1.69 cores, 2.23 GB | 40, 1.60 cores, 2.12 GB | |

Before, one by one: `mppi` 20.4 % and 38 MB, `costmap` 2.2 % and 92 MB, `navigator` 1.7 %
and 36 MB, `planner` 1.5 % and 60 MB, `car_smoother` 0.9 % and 29 MB.

| Did it drive? | |
|---|---|
| five programs | 4 goals reached, 2 failed (the follower silent 4 s, the costmap 5.8 s old: the busy computer) |
| the group | 1 reached, 1 failed (no progress; the costmap 2.5 s old once) |

**So:** four fewer programs, half the memory, a quarter less CPU. Not yet the default: the
drives differ (one run each on a busy computer; MPPI's CPU follows how much it drives),
and step 2, the same answers on recorded goals, is still to write. Run both again on a
quiet computer, 3 times, before the swap.

**15 Dec, the swap.** Step 2 written (`test_same_answers.py`: the same parameters,
costmaps, plan and commands), then 3 runs each way on the s-course, at load under 6: all
passed; CPU the same (10.9 against 11.0 % of a core), memory 205 to 84 MB, 5 processes to 1.
The group is the default in the sim and on the car ([the scores](trials-2026-12.md#the-navigation-group-one-program-15-dec-the-default)).
