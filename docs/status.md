# Status: what works and what doesn't yet

The one-page version, with pictures: [Status in pictures](status-pictures.md).

Where things stand on 26 December 2026: 0.9, the release candidate for car day,
[what's in it](release-0.9.md), on Ben's fork, branch `next-09`, waiting for review (the
next car day: [Before the live car test](before-the-car.md)). Read [How it fits](how-it-fits.md)
and the parts first; this page says how far each part has got. Each row carries the date
of its last run.

| Word | Means |
|---|---|
| "Works" | it ran under ROS 2 Jazzy through Pixi, on Linux or a Mac |
| "On the bench" | [Bench mode](bench.md): the car's own software, with stand-ins for the hardware |
| "In Ravensim" | `pixi run virtualcar`, our simulator ([RavenBody](arch-virtual.md)) |
| "Untested" | the code and its config exist, but it hasn't run there yet |

The work left is in `TODO.md` and [The plan](plan.md). The older box-by-box tables (October
and November, many of them run in Gazebo before it went on 16 Nov) are in
[the status log](history/status-log.md#each-box-in-the-picture-as-of-13-dec).

## By part

| Part | Works | Not yet |
|---|---|---|
| [RavenPerception](arch-perception.md) | the lidar group, cubes, kerbs, things, stop signs and the detector, in Ravensim and on the bench | the real VLP-16, radar and camera Pi together; cameras name a parked car 3 times in 4 |
| [RavenPose](arch-pose.md) | the two EKFs on the turtle and the bench; NDT's wide gate in Ravensim; the lane pose | the real IMU, GPS and wheels together; a lidar map of anywhere real |
| [RavenWorld](arch-world.md) | the campus from OpenStreetMap; maps from Ravensim drives; the Lab and Hall bakes; the lane layer the default (22 Dec); the map joiner, steps 1-7 | a real lidar drive; the cameras' lane paint in the layer |
| [RavenPlan](arch-plan.md) | route, behaviour, lattice and lane paths; replan round a parked car in 1-2 s; pass or wait behind what stands in the lane: 18 of 18 (22 Dec) | a goal on the real car |
| [RavenControl](arch-control.md) | the MPC, the default since 13 Dec: 30 of 30 legs; the only follower (MPPI removed 15 Dec, git tag `save/mppi-2026-12-15`); ego on the bench | the MPC on the car at walking pace |
| [RavenSafety](arch-safety.md) | every lock in its tests, in Ravensim (`sim-check --faults`) and on the bench | the whole chain timed on stands |
| [RavenSpine](arch-spine.md) | the Rust ESP32 drives the car (28 Nov); the firmware's tests; QEMU brakes in 111-120 ms | the ESP32's stop timed on stands; the CAN spine board |
| [RavenBody](arch-virtual.md) | the virtual car, every topic the car has; up to 4 cars; the contract check in CI | sensors as components, the IMU's gravity (design) |
| [RavenView](arch-view.md) | the web page, the developer window, the world sim, the trajectory line on the web views | the screens in the car since the 0.5 changes |
| [One world](arch-one-world.md) | the world link, the crowd and virtual things on virtual cars | the real car on domain 101 (step 6) |

## On the car

| When | What happened | Record |
|---|---|---|
| 16, 21 Oct | two read-only audits: every computer, port and connection | `docs/history/audit-2026-10-16-car.md`, `audit-2026-10-21-car.md` |
| 6 Nov | "drive as is", nothing of ours flashed or installed: the car didn't move (a fuse and a circuit board, Ben), then moved forward | `docs/history/audit-2026-11-06-car.md` |
| 13 Nov | the car drove "and stopped well" (Ben), with **only the localization update installed**. The full suite isn't on the car yet | `docs/history/messages-2026-11-13.md`: no recording, numbers or audit page in the repo yet |
| 18 Nov | the team upgraded the car (Ben: "People are upgrading the car now"). 0.4-rc1 was ready to install ([on the car](history/release-0.4-rc1.md)); the ESP32 flash and Motor Pi upgrade rehearsed the night before, the ESP32 in QEMU ([rehearsal](history/rehearsal-2026-11-18.md)). The Orin moves to JetPack 7.2 or newer: the hardware lead's call | no result of that day in the repo yet: until one is, our stack is [[untested]] on the car |
| 28 Nov | the **Rust ESP32** drives the car, replacing the 2025-26 C++ (start at 475/525, steer at 2.2 rad/s) | #52 (Arsh) |
| 2-3 Dec | the RC's **Eco and Sport** modes; the open loop says 0.9 m/s at full throttle | #60 (Senura), #65 (Arsh) |
| 3 Dec | the ZED-F9R's antenna input failed; a **NEO-M9N** went on the car | [the GPS guide](learn-gps.md#3-our-receiver-u-blox-neo-m9n), #80 (Senura) |
| 4 Dec | a 22-minute RC drive, about 1.2 km: a 3D GPS fix in every one of 13,449 epochs | bag `2026-12-04-0126_full-route-2` |
| 8 Dec | 18 measured values into `vehicle.yaml` (T5.5) | #69 (Arsh) |

So every row below is [[untested]] on the car unless it says otherwise. What goes on the
car, in what order: [Rolling out](history/rollout.md).

## Since 15 December (0.6 to 0.9)

| Box | Status |
|---|---|
| Python off the car: every node the car starts is Rust | [[works]] in Ravensim and the launch tests. [[untested]] on the car |
| The lane layer the default (`lane_graph:=lanemap`) | [[works]] in Ravensim: s-course, the walker, the parked car 3 of 3 each (22 Dec) |
| rclrs from our fork's `aav/0.8-fixes` (8 upstream fixes) | [[works]]: rclrs's own tests, then the whole stack (23 Dec) |
| The ROS watcher in every Rust node, on by default | [[works]]: about 2 % of a core more (23 Dec) |
| A panic ends a program at once (`panic = "abort"`) | [[works]] in the build and tests (23 Dec) |
| Any program crashes while the car drives: it stops, or the e-stop still stops it | [[works]] in Ravensim (`sim-check --crashes`, 27 Dec). [[untested]] on the car |
| The audit's fixes (24-26 Dec): the e-stop kept, arming, the guard, the watching, reversing, the boards | [[works]] in the tests; the simulator's part in [Release 0.9](release-0.9.md#audit-fixes-24-26-dec). [[untested]] on the car and on a board |

## Since 13 December

The real car runs the same stack as the virtual car (Ben, 13 Dec: "Car = ours"). None of
it has run on the car yet: [car day A15](car-day.md#a15-car-equals-ours).

| Box | Implemented by | Status |
|---|---|---|
| The car runs ours' picks | `car.launch.py stack:=car` (the default); `stacks.yaml`'s car stack copies ours' | [[works]] in the launch tests: the car's defaults equal ours' picks, each can be turned back by hand, `stack:=best` gives the car as before. [[untested]] on the car |
| The car's lane map | `car.launch.py lane_map:=` (empty: `~/aav/maps/campus/lanes.yaml`, from `pixi run campus --to-orin`) | [[works]] in the launch tests: with the file the lane pose, the lane route and the road ahead's lane run; without it each falls back and one log line says so. [[untested]] on the Orin |
| The lane pose in Rust | `aav_lane_pose` (the Python went 15 Dec) | [[works]] against `lane_fix.py`'s answers on shared vectors (every gate), and a process test. [[untested]] in a Ravensim drive and on the car |

## Since 20 November

Ravensim on Ben's MacBook unless the row says so; none of it on the car yet.

| Box | Implemented by | Status |
|---|---|---|
| The test ladder (22 Nov) | `pixi run ladder`, the tests window (`ladder-core`) | [[works]] the tool and the window's tests; rungs 1, 2, 3, 4, 5 and 7 PASS in one simulator on the proving ground (`ladder all --sim`, 29 Nov); the window redone to Ben's layout (29 Nov). [[untested]] Linux (TODO 271, 277); every rung on the car |
| The car on jacks (22 Nov) | `pixi run jacks up/down --sim`, `on_stands:=true` | [[works]] `car-test --stands --sim`: 12 PASS, 2 SKIPPED. The free wheels' mass is a guess (TODO 272, 285) |
| The virtual car (25-26 Nov) | `pixi run virtualcar` (`setup:=car`): the ESP32 stand-in, the Pi's bridge, the Orin's nodes | [[works]] `pixi run check virtual`: 0 failed; drive-to-point through the UART bridge stopped 0.06 m from B (TODO 278, 288) |
| Our navigation view (23 Nov) | `pixi run nav-view`, `nav-core` | [[works]] beside `barrier-watch`; some layers only with pretend data (TODO 276) |
| The corridor (26 Nov) | `mpc_corridor:=true`, a challenger | [[works]] University Drive: 5 of 6 legs, 100 % in the lane (TODO 284) |
| The Orin's web page (27-28 Nov) | `aav_web` (`aav_hud`), started by `virtualcar` | [[works]] on the virtual car: CAR all OK, ROS 65 of 65 live, the hops ego, mux and Pi OK; the ESP32 hop NOT TESTED (version 1 frames). [[untested]] on the Orin (TODO 289) |
| The ESP32 page's bench (27 Nov; the hardware panel's features 28 Nov) | `bench-core` (firmware) | [[works]] in its 37 tests and on the virtual car's ESP32 in Ravensim (`esp32:=true`, the only stand-in since 17 Dec); no board runs it yet (TODO 289, step 5) |
| The radar survives a short frame (28 Nov) | `aav_radar_ti` | [[works]] in its test; [[untested]] on the radar (TODO 290) |

| The follower corrects its line slowly (29 Nov) | `map_correction:=slow`, the default in the sim and on the car | [[works]] the straight-line wander 0.63 to 0.18 m RMS, every leg on the lot and the box ([league](history/league-results-2026-11-29.md)) |
| The weak points (30 Nov) | every area scored once ([weak points](history/weak-points-2026-11-30.md)) | five ranked; TODO 316-321 |
| A held car backs up and looks (30 Nov) | the navigator's 4.94 m back up; the kerb memory's `forget_seen_gone` | [[works]] `sim-check --kerb-only` 2 of 2 (was 0 of 2), `--lidar-obstacle`, `--rear-obstacle` ([kerbs](kerbs.md#a-held-car-backs-up-and-looks-30-nov-todo-319)) |

## Since 16 November

Ravensim on a Mac unless the row says so; none of it on the car yet.

| Box | Implemented by | Status |
|---|---|---|
| **Our own stack, the only one** (Nav2 deleted 17 Nov, Gazebo 16 Nov) | `stack:=ours`: our costmap, planner, navigator, the one MPC (`mpc`, since 13 Dec; `mppi` before), smoother, stop zone, map server | [[works]] in Ravensim: the league's final, 16 Nov, 30 of 30 legs on three tours ([League scores](history/league-results-2026-11-16.md)) |
| Rust by default (16-18 Nov) | ego, behaviour, the watchdog, localization_health, the muxes, the Motor Pi's bridge and RC, `lidar_scan`, things, `joy_alive`, the stop-sign watcher, the lane finder, the point driver, `arm_when_open`, `camera_stream`, AMCL. The Python nodes were removed on 20 and 22 Nov; the camera stream's and the detector's last on 17 Dec (`save/camera-stream-detector-py-2026-12-17`) | [[works]] against the Python's answers (shared vectors) and in Ravensim; [[untested]] on the car ([Languages](languages.md)) |
| AMCL in Rust (18 Nov) | `aav_amcl`, `amcl_impl:=rust` (stock removed 20 Nov) | [[works]] the lot, 3 runs each: a tie with stock (5-9 cm a leg). `nav2_amcl` still in `pixi.toml` (TODO 232) |
| The lane's centre as the path (16 Nov) | `path:=lane`, ours' default | [[works]] University Drive, 3 runs: 0 % over the centre line ([Our planner](own-planner.md)) |
| Stop for anything moving (17 Nov) | the behaviour planner, `moving_*` parameters | [[works]] `sim-check --movers --moving`: every mover held the car, the parked box never ([Stopping](stopping.md)) |
| Kerbs (16 Nov) | `kerbs:=true`: the Rust voxels' step finder, the costmap's `kerb_layer` | [[works]] a 0.15 m kerb, at 1 m/s; a 0.10 m one never seen ([Kerbs](kerbs.md)). [[untested]] on a real kerb |
| The pedal waits to change direction (17-18 Nov) | ego's `pedal_shift_hold` | [[works]] in tests and the rehearsal; [[untested]] on the car |
| The speed loop and its model apart (18 Nov) | `speed_loop_model:=` | [[works]]: `firm` car, `smooth` model stops best, sways a little more; not the default (TODO 163) |
| The navigator's follow call (18 Nov) | `aav_navigator` `call.rs` | [[works]] here, with software GL and load; CI's nightly to be counted (TODO 240) |
| The watchdog reads our nodes' status (18 Nov) | `kind: status`, warn only | [[works]] in tests, Python and Rust tick by tick (TODO 171) |
| The detector in Rust, through ONNX (17 Nov) | `aav_detector`, `detector_impl:=auto`, the default since 10 Dec: Rust where it is built and has its model (a Mac today), else Python | [[works]] `sim-check --perception` on Core ML; TensorRT on the Orin [[untested]] ([ONNX](onnx.md)) |
| A prettier Ravensim (17 Nov) | `graphics:=pretty` | [[works]]: the scored checks pass as before |
| Grass blades and Christmas (29 Nov) | with pretty; `season:=` auto, christmas or none | [[works]] on Ben's Mac, cameras at 10 Hz; tests pin `graphics:=simple season:=none` |

## Builds and tests

| Check | Result |
|---|---|
| `colcon build`, Jazzy | [[works]] on Linux and the Mac: 37 packages on 25 Oct; 51 on 13 Nov; 72 on 18 Nov (counted by `package.xml`), plus two Bevy crates outside colcon |
| `pixi run test`: build, tests, lint, `colcon test` | [[works]] 26 Dec (0.9, `next-09`, the version for the car): 2,233 tests, 0 failures, 5 skipped (fewer than 0.5: the Python twins went). 12 Dec (0.5, the fork's `checks`): 2,374 tests, 0 failures, 8 skipped, 81 packages. 25 Oct: 1110 tests, 0 failures, 4 skipped, 37 packages. 3 Nov (0.2): 1575 tests, 0 failures. 15 Nov: 1934 tests, 0 failures, 6 skipped, 54 packages. CI runs it on Linux (x86_64 and 64-bit ARM) for every pull request and every push to `main` |
| Live graph vs `docs/interfaces.yaml`: turtle, sim, road, replay and bench | [[works]] 0 failures each (sim and road again on 15 Oct, after the topic renaming) |
| `pixi run bench-check` (`--perception`, `--lane`, `--obstacle`) | [[works]] on `main`, 11 Oct: the default checks, the stop sign, lane keeping and the obstacle |
| Sim, headless: drive commands (the keyboard's topic) and goals | [[works]] (Ravensim) |
| Replay of a recorded drive | [[works]] the EKFs match the recording within 0.03 m |
| Car, with no hardware attached | comes up; only the missing sensors (IMU, GPS) fail the graph check, as expected. Checked again on 11 Oct, with the perception parts |
| The same `pixi.toml` on macOS | [[works]] on an Apple Silicon Mac (macOS 27), 10 Oct: build 18 s, `pixi run test` all green after one fix (GNU `coreutils`, see [Your Mac](mac.md)) |
| On the Mac: the turtle, Ravensim headless, a goal, the docs, `pixi run doctor`, recording a drive | [[works]] |
| On the Mac: Ravensim's developer window | [[untested]] by a person: `pixi run ravensim` opens it beside the sim (17 Nov) |
| On the Mac: rqt_graph | [[untested]] it opens; nobody has looked at it yet (RViz went 28 Nov) |
| The same `pixi.toml` on 64-bit ARM Linux | [[works]] in CI on Ubuntu 24.04 ARM (25 Oct): `pixi run test`, and the car kit installed with no network. [[untested]] on the car's own computers (Ubuntu 22.04, JetPack 6) |

## Is it all on Jazzy?

Yes. Everything builds against Jazzy, and the turtle, virtual car and replay profiles run. Every
configuration key was checked against what the running Jazzy nodes accept. The fixes were
small: clean shutdowns, Nav2 on simulated time (Nav2 went on 17 Nov), and the simulated GPS noise. The details
are in `docs/history/audit-2026-10-10-*.md`.

## Next

The work list is [TODO.md](../TODO.md); what 0.9 still needs is in
[Release 0.9](release-0.9.md#before-09-is-done). Older "Next" lists are in
[the status log](history/status-log.md).

| # | Next |
|---|---|
| 1 | [#87](https://github.com/AAV-2025-2026/ecolo-av/pull/87) (0.5 to 0.9 in one) reviewed and merged |
| 2 | The car: the car kit on the Orin and the Motor Pi, then the ladder on stands |
| 3 | The safety questions for the hardware lead (B3, B4, Q3, Q6) |
| 4 | Gate 3, closed loop: steering, wheel speed and brake read back |
| 5 | The GPS retune for the NEO-M9N ([world systems](designs/2026-12-12_world-systems.md), step 1) |
