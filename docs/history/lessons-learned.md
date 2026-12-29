# Lessons learned: what we tried and removed

Things we built, scored and then took out. Each one's code is kept in git under its
`save/` tag: `git checkout <tag>` brings it back. Scores are in the pages linked.

Sway is m/s² RMS (lower is calmer). "Lot" and "Univ." are the league's tours.

## The table

| What | Built | Removed | Its best score | Why it went | Tag |
|---|---|---|---|---|---|
| **Nav2** (the stock navigation stack) | 10 Oct | 17 Nov | 16 Nov league: its navigator tied ours; Nav2 MPPI 3/6 legs on Univ.; RPP 42 sway changes per 100 m ([16 Nov](league-results-2026-11-16.md)) | we run our own stack, in Rust; each part was ported and matched first ([Nav2, as it was](nav2-as-it-was.md)) | - (the page keeps it) |
| **Stock AMCL** (`nav2_amcl`) | 29 Oct | 20 Nov | a localizer scored beside the EKFs | our Rust AMCL does the same job | `save/nav2-amcl` |
| **Gazebo** (the simulator) | 10 Oct | 16 Nov | drove every test until 8 Nov | Ravensim (ours, Rust) took its place: faster, runs on a Mac ([Gazebo, as it was](gazebo-as-it-was.md)) | - (the page keeps it) |
| **Stanley, LQR, pure pursuit** (path followers) | 14-20 Nov | 26 Nov | lot, 8 legs: Stanley sway 0.034, 8/8; LQR 0.051, 8/8, closest to the path (0.12 m); pure pursuit 0.044, 6/8 ([20 Nov](league-results-2026-11-20.md)) | MPPI (0.030), then the MPC, were calmer; three more followers to keep up | `save/trackers-stanley-lqr-pp-2026-11-26` |
| **Foxglove and Lichtblick** (watch from a laptop) | 24 Oct | 28 Nov; for good 17 Dec | three layouts at once: 0.17 MB/s over WiFi ([bandwidth](../bandwidth.md)) | the developer window and the web page show the same, on our own code | `save/rviz-foxglove-2026-11-28`, `save/foxglove-2026-12-17` |
| **The Python MPCs** (`mpc`, `mpc_full`, `mpc_lag`, `mpc_smooth`, `mpc_calm`) | Nov | 3 Dec | - | joined into the one MPC, in Rust | `save/mpc-variants` |
| **Data-driven MPC** (`aav_mpc_data`) | 29 Nov | 13 Dec; for good 17 Dec | lot, 3 runs: 11/12 legs, sway 0.044 (the MPC then: 12/12, 0.054) | lost a leg; forward only; not for this project | `save/mpc-data`, `save/mpc-data-2026-12-17` |
| **Diffusion planner** (a learned path planner) | 2 Nov | 13 Dec; for good 17 Dec | 2 Dec league: 7/7 legs, sway 0.020 lot / 0.081 Univ. (base 0.021 / 0.057) ([2 Dec](../league-results-2026-12-02.md)) | never beat the lattice it fell back on | `save/diffusion-2026-12-13`, `save/diffusion-2026-12-17` |
| **MPPI** (sampling path follower, `aav_mppi`) | 17 Nov (Nav2's before) | 15 Dec | 13 Dec, 3 runs: lot 0.038, Univ. 0.069, campus 0.090; 30/30 legs ([13 Dec](../league-results-2026-12-13.md)) | the MPC was calmer (lot 0.021, Univ. 0.038, campus 0.093) and keeps out of round things; one follower, not two | `save/mppi-2026-12-15` |
| **The safety filter** (`aav_safety_filter`) | 1 Dec | 15 Dec | in shadow, 13,263 commands: would have trimmed 2 %; switched on, the MPC reached 9 of 12 legs (12 of 12 without) | its job moved into the MPC's own limits; it cost legs | `save/safety-filter-2026-12-15` |
| **The Python fall-backs** (`*_impl:=python`: ego, behaviour, the watchdog, localization health, the muxes, GPS heading, and others) | Oct-Nov | 20 Nov-15 Dec | each Rust twin gave the Python's answers on the same inputs | Rust first: one version of each node, less CPU | `save/python-behaviour`, `save/python-safety-nodes`, `save/python-fallbacks-1`, `save/python-fallbacks-2026-12-15` |
| **CARLA** (a photo-real simulator, `aav_carla`) | 15 Oct | 17 Dec | built and tested without a server; never run against one | no Mac version, needs an NVIDIA computer; Ravensim draws the cameras | `save/carla-2026-12-17` |
| **The Python camera stream and detector** (`aav_camera_stream_py`, `aav_detector_py`: RF-DETR or YOLO through PyTorch, Core ML or a TensorRT `.engine`, inside each stream on the Orin; JPEG input for a laptop; `build_engine.py`) | 20-24 Oct | 17 Dec | the Rust detector gave the same boxes (IoU 0.9999 on 7 pictures; 7 ms a picture on Core ML, half a core); the Rust stream 6 % of a core against 17 % | Rust first, no PyTorch on the car (Ben, 17 Dec: "worth moving to rust now even on the orin"); the Rust detector reads the streams' pictures. Lost: YOLO and JPEG input (the laptop's detector is off until the Rust one reads JPEG) | `save/camera-stream-detector-py-2026-12-17` |
| **The Python UART bridge** (`aav_legacy_py`'s `legacy_uart_bridge.py`) | 9 Oct | 17 Dec | the Rust bridge gave its answers frame for frame (`legacy-bridge`'s vectors), and both passed the same chain tests | Rust first (Ben, 15 Dec: one path); it ran only in the chain tests after 15 Dec. Lost: the chain tests' second run, with the Python node in the test's own process. Kept: its modules, as the Rust's yardstick in `aav_legacy` | `save/legacy-py-2026-12-17b` |
| **Rapier** (a physics library, `sim-rapier`, `physics:=true`, off; Dimforge's `rapier3d-f64`, Apache-2.0) | 17 Dec | 18 Dec | a live `simulator` with it: no hit at a cone (without: hit); its cost budget never measured; never on by default | do the work ourselves (Ben, 18 Dec): the body's ride is our own spring-damper in `car-model` ([the body on springs](../vehicle-model.md#the-body-on-springs)); pushing cones was its only other job. A drone may bring it back from the tag | `save/rapier-2026-12-18` |
| **The Python ghost** (`aav_ghost_py`: `ghost_obstacle` and the `ghost` command, `ghost_impl:=python`) | 16 Oct | 22 Dec | `sim-check --ghost`, 3 runs each: Rust stood 0.82, 0.79, 0.89 m before the ghost, Python 0.85, 0.88, 0.93 m; both: the stop zone fired, the local costmap 100 of 100, the goal reached; all PASS | Rust first (TODO 5): the last Python node the sim launch ran; the `ghost` command is Rust too now (`aav_ghost`) | `save/ghost-obstacle-py-2026-12-22` |
| **The Python CAN bridge** (`aav_spine_py`'s `spine_bridge.py`, `bridge:=python`) | 9 Oct | 29 Dec (the switch 15 Dec) | 23 Oct `bench-check`: 5.03 m of a 5 m drive (Rust 5.02 m), both e-stops; the Rust crate carries its test cases | Rust first: it ran only in its own tests after 15 Dec. Kept: its codec and maths as the Rust's yardstick, in `aav_spine`, never installed | `save/spine-bridge-py-2026-12-29` |
| **Passing with a jerk limit** (`path:=lane_jerk`: Apollo's piecewise-jerk path, a QP by Clarabel) | 19 Nov | 29 Dec | a box in the lane, 20 Nov: sway 0.108 (the half cosine 0.148), but off its path 0.22 m mean, 0.92 worst (0.11 and 0.75); on the tours the same ([20 Nov](league-results-2026-11-20.md)) | further off the path beside the thing it passes; the half cosine does the job with no solver | `save/lane-jerk-2026-12-29` |
| **The lattice's 32 headings** (`lattice_headings:=32`, `lattice_ackermann_32.json`) | 30 Oct | 29 Dec | 30 Oct, the lot, reversing: every leg, 197 s a tour (16 headings: 184 s) ([the runs](trials-log.md#planners-30-oct-reversing-on-hybrid-lattice-and-lattice32)); 15 Nov, our stack: sway 0.104 against 0.110, 14 of 14 legs both, within the runs' spread | slower plans and no win; the staircase it was to cure came from the smoother (`plan_smoothing:=strong` took it out) | `save/lattice32-2026-12-29` |
| **The one-choice `*_impl:=` switches** (`ego_impl`, `watchdog_impl`, `io_mux_impl` and 19 more) | Nov, each beside its Rust port | 29 Dec | each took only `rust` since 20 Nov-17 Dec | a switch with one answer. A challenger brings its own switch with it (as `lane_finder_impl:=learned` has) | `save/impl-switches-2026-12-29` |

The trials stripped on 13 Dec (the calm and smooth MPPI, `lattice_rs_strong`,
`lattice_rs_smooth`, `lane_lanelet2`, `kiss_ekf`, `kinematic_ekf`, `patchwork`,
`on_per_kind`, `ours_chunks`) have their own table:
[the league, "Removed 13 Dec"](../league.md#removed-13-dec).

## What we took from them

| Lesson | From |
|---|---|
| Score a new idea beside the default on the same tours, then decide | every row |
| A tie is not a win: keep the simpler one | Nav2's navigator, `on_per_kind` |
| Calm (low sway) matters as much as reaching the goal | Stanley, pure pursuit, MPPI |
| A safety layer that costs legs needs a fix before it goes on | the safety filter |
| A part that never runs on our computers is a cost, not a feature | CARLA, Rapier |
| Port first, match the old answers, then delete | Nav2, the Python fall-backs |
