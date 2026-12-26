# TODO

Only what is left (Ben, 17 Dec). Finished work is in git and in
[features](docs/features.md); the list as it was before is in
[todo-done](docs/history/todo-done.md#the-whole-list-as-it-was-on-17-dec-before-only-what-is-left).
What we tried and removed: [lessons learned](docs/history/lessons-learned.md).

- Ben's messages, word for word: `docs/history/messages-*.md`.
- Status: ⬜ not started · 🔧 started · 🟡 built, not yet proven · ✅ done (then the row goes).

## Now: on the car (Ben, 19 Dec)

Ben installs the 0.8 car kit (`next-08`, 7485a36d6, made 19 Dec 16:03) on the car and runs
the Lab test himself. The steps: [car day](docs/car-day.md). Rows 4, 5 and 7 follow the
**Lab's checklist** on the page (Places → Lab; [the Lab](docs/car-day.md#lab-the-lab-page-on-stands)),
rehearsed whole in Ravensim with `pixi run lab-sim` (20 Dec). A kit made before 20 Dec has
no checklist: make a new one from `next-08`.

| # | What | Status |
|---|---|---|
| 1 | Back up every car computer ([A2](docs/car-day.md#a2-back-up-every-machine)) | ⬜ |
| 2 | The kit on the Orin and the Motor Pi, beside the old software in `~/aav-jazzy` ([from a USB stick](docs/car-install.md)): first time on both | ⬜ |
| 3 | The Rust nodes are the ones running ([4f](docs/car-day.md#4f-the-rust-nodes-are-the-ones-running)) | ⬜ |
| 4 | The Lab, on stands: the checklist's steps 1-7 and 10 (safety, wheels up, sensors, the room, pedals, brake, people walking in front) ([Lab](docs/car-day.md#the-lab-checklist)) | ⬜ |
| 5 | The IMU standing still, 10 min: the checklist's step 9, IMU STANDING STILL (or `pixi run imu-still`); the page fits it and says same, noisier or quieter than Betsi's ([step 9](docs/car-day.md#step-9-the-imu-standing-still)) | ⬜ |
| 6 | Then from the recordings: the level body's `wheels_lag` and fits (0.8 rows 2 and 5c) | ⬜ |
| 7 | The steering's lag, from the Lab's steering steps. RUN ALL's turn-arounds sweep the steering; a slow steering trails a moving command by about sweep rate × lag, and the sensor watchdog's stuck-steering rule (0.15 rad for 1 s) ends the run (Ravensim, 19 Dec, hidden lag 0.3 s). About 0.1 s (`vehicle.yaml`): nothing to do. 0.2-0.3 s: slower steering sweeps when turning around; the rule stays as it is. Slower: the steering itself (hardware). The checklist's step 8, STEERING STEPS ×3: the page fits each run and says which ([step 8](docs/car-day.md#step-8-the-steerings-lag)); in Ravensim it found a hidden 0.25 s lag as 0.25 s | ⬜ waits on the Lab |

## 0.6: feature complete, or close to it

In #84 with 0.5 and 0.7 (one PR). Only the rows still open are left here.

| # | What | Status |
|---|---|---|
| 2 | **Python off the real car**: `street_router`, the Victron battery, the radar's `pcl_pub`, `camera_stream`, the legacy bridge; the detector after the Rust detector runs on the Orin | 🟡 17 Dec: battery, radar, `street_router`, the encoder over UDP and `steering_limits` in Rust, their Python removed (tags `save/*-py-2026-12-17`). `camera_stream` and the detector (2a). 2b ✅ 17 Dec. Left: 2a on the Orin |
| 2a | **`aav_camera_stream_py` off the car**: on the car it hosted the Python detector in the same process, so it went with the detector ([the upgrade runbook](docs/car-computer-upgrade.md#the-last-python-off-the-car-todo-2a)) | 🟡 17 Dec: the Orin's `orin.yaml` runs the Rust streams and the Rust detector on their pictures (`detector_impl:=rust`, the only one); on Linux the detector opens ONNX Runtime at start (TensorRT, then CUDA, then the CPU); `aav_camera_stream_py` and `aav_detector_py` deleted (tag `save/camera-stream-detector-py-2026-12-17`). Left: build the Jetson ONNX Runtime on the Orin after the reflash (no download exists for JetPack 7.2: [steps](docs/onnx.md#the-jetson-build-jetpack-72-no-download-yet)), then run it there; the laptop's detector needs JPEG in the Rust detector |
| 9 | **First-drive safety checklist**: e-stop, RC override, speed cap, the watchdogs on stands; signed off ([test card](docs/test-card.md)) | 🟡 17 Dec: written, [first-drive checklist](docs/first-drive-checklist.md); signed on stands at rung 2a |
| 12 | Profiling: see [Profiling (down the road)](#profiling-down-the-road), 0.7 | - |

## The real-car testing ladder

Each rung on the virtual car first, then the real one ([try the car](docs/try-the-car.md),
[test card](docs/test-card.md)). Record every drive.

| Rung | Where | What | Status |
|---|---|---|---|
| 1 | **The Lab, on a Mac** | the real lidar and a USB camera on a Mac, no Orin: record, bake the room, walk in front ([Lab on the Mac](docs/lab-on-the-mac.md)) | 🟡 tried 16 Dec |
| 2a | **The first-drive checklist, on stands** | every stop proved and signed before the car drives itself: e-stops, RC and joystick, speed cap, watchdogs, one backend, link loss ([first-drive checklist](docs/first-drive-checklist.md)) | ⬜ |
| 2b | **The car on stands** | wheels off the ground: the pedals, the steering's ends, every stop, the watchdogs; needs 2a signed | ⬜ |
| 3 | **The Hall** | point to point indoors, no GPS: learn the hall, NDT with AMCL as a check, slow | ⬜ |
| 4 | **The Lot** | a test course (`pixi run course s-course`) on a closed parking lot; the stop at B; three hard stops from 3 m/s and a step steer each way, recorded, for the body's springs (`tools/fit_springs.py`) | ⬜ |
| 5 | **The campus** | record a drive with the lidar and cameras; the campus map in time | ⬜ |

## The hardware lead's items

Hardware choices are the hardware lead's ([hardware layer](docs/hardware-layer.md)).

| What | Status |
|---|---|
| The Orin on JetPack 7.2, after every car computer is backed up and a restore proven ([the runbook](docs/car-computer-upgrade.md)) | ⬜ |
| The ESP32 on a fixed address on the router | ⬜ |
| The ESP32 firmware on esp-hal 1.3 (20 Dec) on the bench before its next flash on the car: QEMU passes, no board yet ([the bench](docs/esp32-bench.md), [why](docs/rust-firmware.md#the-toolchain-installed-15-oct)) | 🟡 |
| What each stop cuts; the brake on power loss; the e-stop input (B3, B4, Q3, Q6) | ⬜ |
| CAN: U7 fitted, the actuators' wire counts, the rotors ([CAN plan](docs/can-plan.md)) | ⬜ |
| Power: 5 V for the Pis, the 12 V rail, the Orin's supply, a wiring diagram, a 1 h soak | ⬜ |
| A speed sensor on the driven wheels; steering and brake position sensors | ⬜ |
| Weigh the car; the wheel diameter; the tracks; the sensors' positions on tape ([car numbers](docs/car_measurements.md)) | ⬜ |
| The steering actuator's ends and centre; then brake and throttle | ⬜ |
| Cameras on the Orin and the Pi, and their calibration | ⬜ |
| An RTK receiver (ZED-F9P or F9R), if wanted: the NEO-M9N is not one | ⬜ |
| A big SSD for recording (87 GB an hour) | ⬜ |
| The people named for car days: e-stop person, safety driver | ⬜ |

## 0.8

Ben, 18 Dec: "lets move some of this to version 0.8".

| # | Work | Status |
|---|---|---|
| 1 | [Places as the home](docs/designs/2026-12-18_places-home.md): pick a place (Lab, Hall, Test track, Campus), each with ① Map ② Watch ③ Test ④ Record ⑤ Process. The record strip (REC, MARK, the last 60 s kept, tags) on the Orin; Map live (passes, gaps); Watch (walk in front: the pill, the camera's name; noise; the body; speed, braking, turning); Process on the Orin while parked, or a laptop, through Approve; the tabs regrouped | 🔧 18 Dec: step 1 (the [review](docs/designs/2026-12-18_places-home_review.md), folded in), step 2 (the record strip, tried on this Mac), step 3 (① Map, live), step 4 (② Watch: the layouts, the Body panel; seen in Ravensim with the walker), step 5 (⑤ Process: `car-fit` reads bags in Rust, the jobs, parked-only), 5b (RUN ALL in Ravensim: a hidden steering lag 0.30 s found 0.304, dead time 0.06 found 0.07); 19 Dec: step 6 (the tabs grouped: Home, Driving, After, Inside), step 7 (the Test track place; the s-course run from the page PASSED); leftovers: `car-fit` reads zstd bags (a mapping drive's; `ruzstd`); Betsi's Allan report and picture in Rust (`car-fit allan`, `pixi run allan`), matched to her Python on 4 inputs (every number equal), the Python removed (tag `save/allan-python-2026-12-19`); the walker named in Watch: Ravensim's person a figure, not a post, and on the ground (it floated 0.9 m up): person named on perception's course 0 % → 93 %, the s-course's walker in front 0 % → 66 % |
| 2 | The level body's fits from a real drive: τ, the pivots, the springs (`car-fit`, rung 4's hard stops) | ⬜ needs the car |
| 3 | RUN ALL and sim against real ([the car is what it is](docs/designs/2026-12-18_places-home.md#the-car-is-what-it-is)): each place's tests run by the scripted driver, fitted, replayed in Ravensim, the numbers taken by the data's checks; tried first on a virtual car with hidden numbers | 🟡 19 Dec: the steering on a virtual car with hidden numbers (`pixi run run-all`): lag 0.300 → 0.304 s, dead time 0.060 → 0.070 s, all 5 checks PASS, taken into a copy. 19 Dec (later): the brake (lag 0.350 → 0.352) and the springs (pitch 1.40 Hz → 1.41, roll 2.60 → 2.57, the delays 0.080 → 0.074 and 0.030 → 0.029 s), every check PASS ([hidden against found](docs/designs/2026-12-18_places-home.md#sim-against-real)); the stop check turned the right way (a quicker brake is refused, a slower one taken). 19 Dec (Ben's answers): RUN ALL straight through in the lot's area, no NEXT (`run_all_plan.py`: each run planned to fit with room to stop, shortened or skipped; the car drives itself to each start, `nav_speed:=1`, stands 3 s; any safety event ends it): in Ravensim a 60 x 36 m lot ran everything (20 checks PASS, 5 starts reached first try), a 30 x 20 m lot shortened the steering to 0.73 m/s and skipped the springs; a quicker brake is taken at the stopping law's numbers, the measured shown (hidden 0.12 s, measured 0.109, taken 0.200); a steering lag of 0.3 s trips the watchdog's STUCK while repositioning (a finding for the real car). Left: the pivots, the replay through the whole `car-model` (today the lag model), the real car's RUN ALL from its page (the Test track's mapped area), the springs' drive by the scripted driver (today `/drivers/tests/cmd_vel` from `run_all.py`), the wheel node's window (the pitch needs a better speed than the measured-wheels guess) |
| 4 | Left from 0.7: the lane layer's gate 2, then its steps 9 and 11; the map joiner's step 8 (real drives) and 9 (kerbs); RavenBody's walls as colliders, people, pushed cones, a robot's sensor nodes (PQ6) | 🟡 **Gate 2 passed on 20 Dec, the third time** ([scores](docs/trials.md#the-lane-layer-gate-2-the-third-time-20-dec)): lot a tie, University +3 %, campus +8 %; step 9 (the default) built 22 Dec (row 4b). Before that, 19 Dec: gate 2 run, 3 runs a leg ([scores](docs/trials.md#the-lane-layer-gate-2-19-dec)): not passed, the default stayed `lanes.yaml`. Lot tie, campus +9 % (inside the spread), University +29 %. Fixed on the way: the lot started nothing on `lane_graph:=lanemap`; a "detour" the lattice drove anyway (campus: 71 % over the centre line → 2 %); lane centres 0.25 m toward the kerb; a full-lock corner every metre. Afternoon: lots left to the lattice (a lane's `kind: parking_aisle`, kept in the map), gate 2 again ([scores](docs/trials.md#the-lane-layer-gate-2-again-19-dec-afternoon)): **still not passed**, out of P4 ties, University +29 %, campus +18 %. Ben: `pixi run get campus-osm`, `pixi run campus`, then `tile-layers` into `chunks-1` (the trials page says how) to give the tiles the kinds. 19 Dec, RavenBody's leftovers ([built](docs/designs/2026-12-15_raven-body.md#built-in-08-19-dec)), our own physics, no engine: walls stop the car (never through), a person touched is a hit (the course fails in a big red line), a cone touched slides away (the course counts it and how far); `/vehicle/sim/contacts`; a robot in its own namespace with its lidar, IMU and TF tree (`pixi run robot`: PASS, 7 of 7 links). The scores unchanged: s-course PASS (109 s), nightly 3 of 3 (s-course 110.9 s, the walker 143.0 s, the parked car named). 20 Dec: the turns found and fixed (the campus's joins swung past their lane and back at full lock; now the join that bends least), gate 2 the third time **passed** ([scores](docs/trials.md#the-lane-layer-gate-2-the-third-time-20-dec)): lot a tie, University +3 %, campus +8 %. 22 Dec: a pushed cone stops at walls and knocks other cones (`contact.rs`, tested); a robot's GPS, odom and own command planned as [RavenBody step 14](docs/designs/2026-12-15_raven-body.md#step-14-plan-the-rest-of-a-robots-parts-for-pq6) (14a-c any time, 14d waits on PQ6). 22 Dec, the joiner's step 9 built ([what it decided](docs/designs/2026-12-15_map-joiner.md#built-22-dec-step-9-kerbs)): `kerb-bake` measures an area's kerbs from its drives (the car's step finder, 2 drives agreeing within 0.2 m) into the joined folder's `kerbs/`, run by the Campus page's BAKE after `tile-join`; the lane layer's kerb check reads it. Tested on cast drives past a 0.3 m kerb (one line within 0.12 m of it); **not yet run on Ravensim drives of a lot**. Left: step 11 (row 4b); the kerbs' Ravensim check; the joiner's 8 (real drives); RavenBody step 14; a partner's own robot (PQ6) |
| 4b | The lane layer's steps 9 and 11 ([plan](docs/designs/2026-12-15_lane-layer-plan.md)): the lane layer the default (`DEFAULT_LANE_GRAPH`, `stacks.yaml`'s `lane` pick; `sim.launch.py`, `car.launch.py`, navigation); the campus's `lanemap:=world` opens a current layer (`chunks-1` is 18 Dec's, the old download: make it again, or point it at `maps/campus/chunks`); a world with a lane map but no lane layer (the proving ground?) not refused; then `lanes.yaml` and its readers removed (tag `save/lanes-yaml` first). `pixi run test` each | 🟡 22 Dec, step 9 built: the lane layer the default (`DEFAULT_LANE_GRAPH`, `stacks.yaml`'s `lane` and `lane_jerk`; `lane_yaml` keeps `lanes.yaml` to compare); the sim, the car and navigation resolve it once (`lane_map.lane_layer`); the campus's `lanemap:=world` is `maps/campus/chunks` (current since 20 Dec; `chunks-1` unread); tiles without a layer: `lanes.yaml`, said in one line, never refused. Tours with the new default: ✅ 22 Dec, lot, University and campus, 2 runs each, three times; the default found three behaviour bugs, fixed (the lane line off every road, a lot read as out of the lane, the oncoming lane never found: `aav_behaviour` PROVENANCE, 22 Dec). Step 11 waits: the cameras' paint, the street maps and views, the tiles' stops and the public roads still come from `lanes.yaml` ([what blocks it](docs/designs/2026-12-15_lane-layer-plan.md#step-11-what-blocks-it-22-dec)) |
| 5a | Moving statics: 1-2 cube pieces of a parked car's side, 22-30 m off, hit in a new place each look, move 1-5 m/s for under a second (4-8 a run). Grouping, not tracking; and Ravensim's parked car is 2.1 m long, so its 4.5 m box sits 1 m off | ✅ 19 Dec ([scores](docs/trials.md#moving-statics-and-the-parked-cars-box-19-dec)): the side at a 4-5° glance is hit once every 0.8-1.5 m, each hit was its own group; far off, cubes now join further along the line of sight: moving statics 3, 9, 4 → 1, 0, 0 (none of a car; the 1 a pole off the lot). The box was wrong, not the sim: it grows only into what the lidar could have missed: off 1.0 → 0.2 m, made up 0-4 → 0. Walkers found moving as soon as before. Cross traffic, failing then, held again the same day (row 5f), and in all 4 showcase runs since (20-22 Dec, 19.1-21.3 m clear) |
| 5c | The level body reads 14-27 % high at a hard stop's peak in Ravensim (`pixi run hard-stop`, 19 Dec; 45 % before the 18 Dec fix; target under 10 %); find what is left (the push still late or too small, the springs model's lever arm, the filter's gravity weight) | 🟡 19 Dec ([found](docs/vehicle-model.md#what-was-left-found-19-dec)): the four runs were one noise draw (one seed, one stop time); the push was still 0.02 s late (fixed: each odometry step against the IMU's mean force over it; the bias +4-5 % → about 0); the rest is Ravensim's plain gyro, 43× the car's noise: ±20 % a run (6 seeds live: +2, +32, +17, −4, −42, −29 %), 12 of 14 within 10 % with its noise taken out. 20 Dec ([a fair verdict](docs/vehicle-model.md#a-fair-verdict-20-dec)): judged on the mean of 64 replays a run with fresh gyro noise; 6 live runs pooled: **+7 %, passes** (one run ±20 %); with no gyro noise about 0 %, ±7 % a run (11 runs). 22 Dec ([why it swung](docs/vehicle-model.md#why-the-verdict-swung-found-22-dec)): the verdict swung +3 to +14 %: a run's 64 replays share its other noise (±7 % a run, not ±2.5); the stop crossed the road world's stop line (6 mm proud: +12 %); the EKF's speed ran ahead of the wheels (its control term: −7 %). Fixed: the push from the wheels (`/vehicle/odom`), the stop on even tarmac, the verdict the mean of the runs' means with its uncertainty (3 runs by default), Ravensim's clock, stops in fits left out. 14 live runs: **+5 % (±1), ±4 % a run, passes**; the model +1 %. Left: `wheels_lag` on the car; the road world's paint 6 mm proud. ✅ in the sim: 23 Dec, 6 live runs on `next-09`, **+6.7 % (±2.2), good**; the car's half is the car-day row 6 |
| 5b | Flaky tests: `aav_ntrip` `test_frames_out_login_and_position_back` ("no RTCM published", passes 4 of 6 alone). rclrs 0.8's `executor.spin` sometimes returns RCL_RET_TIMEOUT with no timeout asked: `parts_keeper` died of it in a busy test run and now spins again (19 Dec), as `pose_check` and `panel-feed` do; the other Rust nodes still call `spin` once and would end the same way. **Fix the source** (Ben, 19 Dec): rclrs's spurious RCL_RET_TIMEOUT (upstream issue #741, PR #742 under review) fixed as its reviewer asked (wait again until the real deadline), on Ben's fork (`zander1976/ros2_rust`, `~/Code/ros2_rust`), used through one `[patch.crates-io]`; then **remove our three workarounds** (`parts_keeper`, `pose_check`, `panel-feed`) with tests that catch it coming back (rclrs tests for the cancel, the clock step and our early wake; our nodes under load; a guard if the unpatched rclrs returns). Ben posts upstream himself (AI as his language aid). The other open rclrs issues that may hit us: next week (✅ 21 Dec: checked, [rclrs issues](docs/rclrs-upstream.md); for Ben: build the `is_ready` fix, `panic = "abort"`, keep 25 parameter handles; ✅ 23 Dec: `panic = "abort"` in the car's 56 Rust workspaces, not the sim's or the screens' (`aav_sim_cameras` catches its own panic); rclrs at `a3aedca`, with #652) | ✅ 20 Dec: rclrs's `WaitSet::wait` waits again until the real deadline (fork branches `fix/wait-timeout-retry` on upstream main, for Ben's PR, and `rclrs-0.8.0-wait-retry` = v0.8.0 + the same fix, which we build); the same `[patch.crates-io]` block in each of the 57 workspaces that build rclrs (the firmware untouched); our trigger found: Cyclone waits on the wall clock, rclrs 0.8's timers on the steady clock; the three workarounds removed; `aav_parts` `spin_guard` (unpatched: failed 5 of 5; the fork: passed 10 of 10) and `test_rclrs_patch.py` keep it ([languages](docs/languages.md)). `aav_io_mux`'s "another run shares this ROS domain": `aav_peer`'s world link test used the run's domain + 1 and + 2, another package's; now held from domain_coordinator, and a check. `aav_ntrip`: fixed 19 Dec (the caster streams until done): 30 of 30 alone, 20 of 20 beside 16 busy threads |
| 5e | Flaky: `sim-check --behaviour-only`'s "obstacle (the stop zone)" (22 Dec: 5 passes in 11 runs). The car's own stop for the box lands 1.1-1.5 m short, right at the stop zone's edge, so which stops it first is a coin flip; the check wants the stop zone. Not the lot rule (its code never runs there) and not rclrs (old rev: 1 of 2). Decide: the check accepts either stop under 2 m, or the stop zone's test drives faster. Also: `plan around` (the parked box) failed 1 of 2 the same night, standing 4.8 s in two short WAIT(oncoming lane) with nothing coming; the same brief waits showed on lanes.yaml the night before, so the oncoming hold is a little over-careful, not new | ✅ 22 Dec: decided (Ben: "do whatever you think"): with behaviour on, either stop under 2 m passes; `--obstacle` (behaviour off) still needs the stop zone. The oncoming hold's brief waits stay open. Likely cause (23 Dec, read from the code, not yet measured): the box being passed counts for itself: under 20 clouds old, or counted in the last 5 s (`as_oncoming`: "unsure = wait"), and within the check's 1 m right of the pass's line (plus half its size). For Ben: should a thing in the car's own lane, the one it goes round, be left out of the oncoming check? |
| 5f | `sim-check --obstacle` fails 3 of 3 (24 Dec): the controller stops the car 1.2-1.6 m short, so the stop zone never fires ("stop zone fired: False"). The same with the guard off, so not the guard. Likely the stop box (21 Dec, `stop_box_check:=true`): the planner now keeps the zone's box clear, as designed, so the check's "the stop zone must fire" may be out of date. Decide: the check accepts the controller's stop under 2 m (as `--behaviour`), or drives with `stop_box_check:=false` | ✅ 26 Dec: decided (Ben, 24 Dec): the controller's stop under 2 m passes too, and the result says which it was; the stop zone has a test of its own node (`test_stop_zone_node.py`) |
| 5e | Pass or wait behind a stopped car (Ben, 19 Dec: "if the car is moving and stopps then we don't want to ... if its setting not moving like something in the way not like traffic"): a thing seen moving and then stopped is traffic, so the car waits behind it; a thing never seen moving is in the way, so the car goes round (the pass, the oncoming-lane hold). Also: a long blocked stretch with a car coming; where there is no lane map, a careful rule (slower, keep right of the way) | 🟡 19-20 Dec ([stopping](docs/stopping.md#pass-or-wait-behind-it-19-dec), [scores](docs/trials.md#pass-or-wait-behind-it-19-dec-08-row-5e)): the things remember if they really moved; the behaviour waits behind traffic and queues and never lets the planner pull out; boxes and parked cars gone round, a person waited for 30 s then passed slowly; `sim-check --pass-wait`, 17 of 18 (the miss: 0.67 m clear of the person, the check wants 0.7). 20 Dec: the pass round a person wider than round a box: the person 3 of 3 (1.05, 0.75, 1.14 m clear); with no lane map the box and parked car 6 of 6; s-course and s-course-walker passed ([scores](docs/trials.md#the-two-leftovers-20-dec)). Left: not tried on the car; long-blocked: the stop zone had to stop the car once in 2 showcase runs (20 Dec). 21 Dec: the planner checks the stop box ([page](docs/own-planner.md#the-stop-box-21-dec)): built, sim runs pending 21 Dec: scene 6's two causes fixed: the planner checks the stop box (never plans what the stop zone would stop) and the oncoming check waits when unsure ([stopping](docs/stopping.md#unsure--wait-21-dec)); scene 6 10 of 10, the pass cases all pass |
| 5f | Cross traffic held again (`sim-check --movers`): an unnamed mover is a person, and since 15 Dec a person held the car only on the road's first 10 m; now also one coming across the road further on (`person_hold_across`, 45°) | ✅ 19 Dec: 3 of 3 runs, all three movers ([trials](docs/trials.md#cross-traffic-held-again-19-dec)) |
| 5g | Clouds tipped in Ravensim: a lot's stall lines stood 2.5 cm proud of the lot, so a wheel crossing one tipped the car 1° for a cloud and the far cubes rose 0.5-0.9 m. `campus_world.py` now lays them 5 mm over the lot (`LOT_PAINT_Z`); **make the campus world again** (`pixi run campus`, on Ben's checkout), then check the perception course's clouds stay level. Left: a lot meets a road 2 cm lower (`LOT_Z` against `ROAD_Z`), a step each wheel feels | 🟡 19 Dec: the campus made again from next-08 (fresh OpenStreetMap data; a new driveway hairpin left out, 7f27bf953). 21 Dec ✅: the perception course's clouds stay level: the body's tilt at most 0.19° roll and 0.18° pitch (0.95° and 0.46° before), no fitted road over 0.5° in 579 clouds ([check](docs/trials.md#checked-21-dec)). Still left: the 2 cm step where a lot meets a road (`LOT_Z` against `ROAD_Z`), not on this course. 21 Dec: the step fixed in code: a lot lies 2 mm under the road, not 2 cm, and a road's paint on a lot lies 5 mm over the lot (`tools/tests/test_campus_steps.py`, [the step](docs/trials.md#the-step-21-dec)). **Ben: run `pixi run campus` in the main checkout** to make the world again |
| 5i | `pixi run showcase`: the sim and the web page, a tour of scenes with captions (pass, wait behind, cross traffic, a person, RUN ALL), to watch it all with one command | ✅ 20 Dec (Ben, 19 Dec: "showcase can go in this release i want to see it"): `pixi run showcase`, nine scenes, each an existing check run as it is, its caption from what happened; Enter = next, `p` = pause, Ctrl-C stops all; `--headless`, two full runs: every scene passed at least once, the second 8 of 9 in 18 min. Left: the parked cars with one coming (`sim-check --pass-wait-case long-blocked`) needed the stop zone once in 2 (row 5e); the scenes take 1-4 min each (Ravensim's start-up), not 30-90 s. 20 Dec, after Ben watched it: the road world two lanes and pretty; the lane held behind traffic (no swing out, the replan line said once); the hard stop, RUN ALL (the lot world) and the Lab with the chase camera, the costmap's fence on the map; the Lab on stands no longer latches WHEELS DISAGREE; the Lab's steps as captions; a scene fails on any contact; the terminal's ld and chrony noise gone. Headless: 9 of 9 in 17.8 min. `sim-check --pass-wait --movers --pass-oncoming`: all but long-blocked (the stop zone fired once more) |
| 5j | **The Monitor** (Ben, 20 Dec: "a monitor like this ... something you can just see what all the sensors and actuators are doing"): the Car tab grown into one live page: actuators asked against actual (steering, throttle, brake, speed), motion (IMU accel and gyro, the four wheels, pitch and roll), sensors (GPS fix and accuracy, lidar and radar rates and counts, cameras with a thumbnail, battery), health chips that jump to their graphs; a time window, pause; read only; the same on the sim and the car. Before the new car kit, for the lab weeks | ✅ 20 Dec: the Car tab is the Monitor (`monitor.rs`, `monitor_ros.rs`; [run note](docs/car-day.md#the-monitor-on-stands)): actuators asked against actual with OK, LAGGING, STUCK, NO FEEDBACK; the IMU, wheels, pitch and roll (springs dotted); GPS, lidar, radar, cameras with pictures, battery; chips that jump to their graphs; 10 s, 30 s, 2 min, pause, compact; subscribes only while open (dropped 10 s after), the car picked at the top. Checked in Ravensim (domain 187, `level_body:=true body_springs:=true`, cameras on, a drive with a stuck steering: STUCK; `cameras:=false`: "off"; another car's domain, watch only) in headless Chromium: the page 1.3 % of a core, the Monitor 6 kB/s, pictures 17-23 kB/s, aav_web +1-3 % of a core. The snapshot the page polls (~780 kB/s on its own, every tab) cut 21 Dec: only the heavy parts the tab shown draws, those once a second, numbers rounded; a busy sim's Car tab 407 → 33 kB/s, Places (with a full voxel map) 1048 → 168 kB/s (modelled in `snapshot.rs`'s `snapshot_size`; not yet measured on a live run). hw_panel takes its row words from the same rule as the page (a quiet twist_mux IDLE, panel-core's `RowStatus`). Left: on the car untested; the Places monitor's voxel map is still ~106 kB a second |
| 6 | On the Orin, after the JetPack 7.2 reflash: the Jetson ONNX Runtime build, the Rust detector on TensorRT, P3's `perf` flame graphs | ⬜ needs the Orin |

## 0.9

Ben, 19 Dec: "The debbugin can go in 0.9".

| # | Work | Status |
|---|---|---|
| 1 | **Results on the debug website** (Ben, 19 Dec: "maybe we can make the results of all of this be on the debug website"; "run everything on my computer and if we see changes then we can start asking questions like why"): one store of every run (date, commit, computer, how busy; nightly, perception, sim-check, hard-stop, run-all, benchmark, profile, latency), the Tests tab grown into Ladder, Scores, Perception, Safety, Car fits and **Performance**. Performance: the last N runs overall, CPU and memory stacked by program (a new module shows as a new band), what changed since the last run (new programs, biggest moves, the commits between); then drill down package ▸ file ▸ function (benchmarks, and every hot function from the profiler's samples), each with its graph over time, commits marked. Read only; scores, not gates. Design first (EGM) | 🟡 21 Dec: design written ([results website](docs/designs/2026-12-21_results-website.md)); steps 1-6 built: the one store (`tools/results.py`, `~/aav-tests/results/<computer>.jsonl`), each tool's files read into it (`pixi run results-import`), every test tool adds its run at its end, `results-core` (Rust) reads it, `aav_web`'s `/api/results/*` and the Tests tab's Scores, Perception, Safety, Car fits and Performance (checked in headless Chromium on made-up answers); the nightly runs the benchmarks every night and the profile on Sundays. Not yet seen: a real tool's run landing in the store and on the page. Left: step 7, samply's hot functions |
| 2 | **Watching ROS itself** (Ben, 19 Dec: "we want to build a full functioning like all the ros2 messaging stuff ... the delay on or waiting queue or just how much of the network is being used by each"): per topic its rate, jitter, message age, size and bandwidth, drops (queue overflow, sequence gaps), QoS mismatches; per node each callback's time against its period, executor overruns; TF's age; the clocks between computers; per program CPU, memory growth, GPU, disk IO, network; on the Orin temperature, throttling, power. A small crate in every Rust node reporting its own numbers at 1 Hz; a Health page on the debug website; into 1's store. **ros2_tracing's idea, our own in Rust** (Ben, 19 Dec: "add ros2_tracing too" ... "we will need to port it to rust because it only runs on linux and we cant have that"): ros2_tracing writes into LTTng (Linux only) and hooks rclcpp, so it misses our rclrs callbacks. Ours: hooks in the shared crate (each publish, receive, callback, the message's stamp) through Rust's `tracing`, to a file on the Mac, Linux and the Orin, read in Perfetto (one timeline of every node) and into the store; off by default on the car. Real ros2_tracing on Linux only if we need the DDS layer's inside (was 0.7's P5). Design first (EGM), with what others use (topic statistics, tegrastats, Autoware) | 🟡 design written (21 Dec): [Watching ROS itself](docs/designs/2026-12-21_watching-ros.md). 21 Dec, steps 2-4 built: `aav_watch` (`watch-core` no ROS, 65 ns a callback; `watch-rclrs`; `watch-trace merge` for Perfetto, arrows from publish to take: 150 of 150 joined), wired into `localization_health`, `run_info`, `behaviour` and `things` behind `watch:=false`; the web page's System > Health tab (`/api/health`). 22 Dec, step 6: every other Rust node wired (stack and Ravensim) but the safety locks, ego and the spine bridges (W10; `tools/tests/test_watch_wiring.py`), and one switch for a run, `watch:=true` (`sim`, `car`, `navigation`; `pixi run profile --launch watch:=true`). Left: step 5 (`pixi run profile` off, then `--launch watch:=true`, on a quiet computer; then on by default), the locks (W10, Ben), the screens, step 8 |

## Audit, 23 Dec

Ben, 23 Dec: "Save everythin gyou have suggested and I will work on them tomorrow". Each row
is a finding of [the audit](docs/history/audit-2026-12-23-code-and-design.md), by its
section and row; the page has the why and the lines. What 0.9 already fixed:
[release 0.9](docs/release-0.9.md#audit-fixes-23-dec).

### Decided, 24 Dec (Ben): the order

**None of this changes normal driving**: only what happens when something breaks (a frozen
tracker, a fallen wheel wire, a forgotten e-stop, a failed MPC answer, a blind reverse).
Ben went through every group and chose (24 Dec; his words:
[messages](docs/history/messages-2026-12-24.md)). Each group ends with a full test and the
sim checks it touches.

| Step | Group | Rows | Decision |
|---|---|---|---|
| 1 | Fail-safe core | A2, A3, A4, A6, A7, A11, A12, A15 | do, before car day |
| 2 | Who may drive | A9, A14, A16, A17, A18, A57, A58, A60 | do, before car day |
| 3 | Watching | A5, A10, A13, A23, A25, A28 | do, before car day |
| 4 | Car-day operations | A61, A62 | do, before car day |
| 5 | Firmware logic, and Ben's two calls | A38, A39, A41, A44; A43: the RC stick's middle is a **light hold brake**; A46: `IDLE_BRAKE` is **full brake within `safe_max`** (3200 counts until A42 measures it) | do; one bench reflash before the car |
| 6 | Reversing safety | A36, A37 | do (reversing stays on) |
| 7 | Pose fixes | A19, A20, A21, A26 | do |
| 8 | Cheap sim honesty | A49, A51, A52, A54 | do |
| 9 | Leftovers | 5b (rclrs spin at its source), 5e (the check takes either stop under 2 m), 0.9 row 1 step 7 (samply's hot functions) | do |
| 10 | After the rest | passing and junctions (A30-A35), the big sim work (A47, A48, A50, A53, A55, A56), the rest of perception (A22, A24, A27, A29) | do, after steps 1-9 |
| 11 | The car kit | made again from the newest `next-09` | do, last |
| - | Later, kept here | A63, A64, A65, A66 (ops; A65 is Arsh's, A64 the hardware lead's) | after car day |
| - | The hardware lead's | A1, A40, A42, A45 | questions written for them |
| - | Watch list | Alpamayo 2 Edge Robotics (NVIDIA, waypoints from cameras): no Orin support, research-only weights; look again if the car moves to a Thor | not now |

**Progress** (on `next-09`, not pushed yet):

| Row | State | What |
|---|---|---|
| A2 | ✅ 24 Dec | the navigator ends every goal after an e-stop or a latched fault (watchdog, geofence, gate); normal stops carry on |
| A3 | ✅ 24 Dec | `estop_keeper`: `/safety/estop/state`, cleared only by `/safety/estop/clear`; a `false` clears nothing; kept in a file on the car |
| A4 | ✅ 26 Dec | a person arms the UART car (`/spine/arm`, `pixi run arm`, the Lab's ARM); an e-stop or a stale command disarms; the ESP32's latch lets go only on the armed bit ([how](docs/esp32-safety.md#a-person-arms-the-car)). Left: flash the new firmware on the bench (step 5's one reflash) |
| A13 | ✅ 26 Dec | arming the UART car waits for the self-test's READY (`require_ready:=auto`; not on `motor_pi_alone`) |
| A6 | ✅ 24 Dec | the MPC slows to a stop when the things list goes silent (`things_timeout`, 1 s) |
| A7 | ✅ 24 Dec | an unsolved MPC answer is never steered on: the last solved steering held, the speed ramped down |
| A11 | ✅ 24 Dec | the smoother and the stop zone wait 0.5 s, not 1 s; the time budget table in `docs/safety-case.md` |
| A5 | ✅ 26 Dec | the watchdog watches the joystick (`/drivers/joy/status`, `watch_joy:=true` on the car): dead, every program is held; its nodes start again by themselves |
| A10 | ✅ 26 Dec | `stands:=true` means the wheels are up: the front wheels rolling 1 m hold every program (`MOVED`). Indoors on the ground: `geofence:=false` (no fence; the stop zone, the guard and the coasting hold stay). Navigation with no lidar or radar is refused on the ground |
| A12 | ✅ 26 Dec | ego, the CAN bridge and the watchdog time every age on a steady clock; stamps stay on the wall clock |
| A15 | ✅ 24 Dec | the output mux keeps a latched STOP in a file on the car, so a restart stays shut |
| A3 follow-up | ✅ 24 Dec | every reader of the e-stop (point and scripted drivers, behaviour, the panel feed and web page, language_drive) follows the keeper's state, so a clear lets them go |
| A9 | ✅ 26 Dec | publishers counted by endpoint; only `ego` may send `/ego/actuator_cmd`; both bridges take the command and its counter only from one `output_mux` (anyone else: disarmed, and not armed until they are gone); `pixi run play` never replays a command. Not done, on purpose: one message for command and counter (the same single sender now sends both); a Cyclone peer list (the laptops' addresses change: Ben to say) |
| A14 | ✅ 24 Dec | the guard holds the tests slot (60) for an obstacle on the ground; off on stands, where RUN ALL runs today (the lidar sees the garage) |
| A16 | 🔧 part | done: `--car` moves reach 15 m at most; `/system/source` decides stand-in or car (a `/clock` alone no longer counts). The obstacle stop: the guard (24 Dec) ✅ |
| A17 | ✅ 24 Dec | a scripted goal ends past twice its ideal time (and 3 s), or when it asks to move and the odometry doesn't; ego's 1 m/s² cap already ramps a released lock |
| A18 | ✅ 24 Dec | the actuator test restores on SIGTERM and SIGHUP; ego treats a lifted steering rate as a lease (back 5 s after the tests slot goes quiet) |
| A23 | ✅ 26 Dec | the Orin's detector is `device: tensorrt`: that or nothing. Not opened: the watchdog holds the programs, the screens say NO CAMERA or a silent stream |
| A25 | ✅ 26 Dec | the rear camera is its own stop-zone source (`/perception/camera_obstacles/rear`, an empty cloud when nobody is there): dead, it stops the car |
| A28 | ✅ 26 Dec | a camera stream with no picture for 2 s is started again |
| A61 | ✅ 26 Dec | each kit installs beside the version in use and changes over only once built; `car_install.sh --back`; recordings and baked scenes in `~/aav`, which the undo keeps. Tried on a pretend car; CI's ARM job installs the real kit |
| A62 | ✅ 26 Dec | a part that already runs on this computer is refused, with who has it (`one_stack.py`); the car's launch starts at 0.3 m/s |
| A38 | ✅ 26 Dec | open mode brakes when it slows, by the wheels' speed or a guess (`open.*` in `legacy.yaml`; the level waits for test 4.3); the car sends frame version 4, so the ESP32's own speed limit works. **Needs the flash** |
| A39 | ✅ 26 Dec | a wheel frame that repeats its counter counts for nothing; `pi` disarms after 3 s of throttle with the wheels at 0 (the CAN spine latches the same). The hardware lead's Arduino must count its frames (it is in `aav.dbc`) |
| A41 | ✅ 26 Dec | a Jrk's own error stays until a person arms, or pulls the RC's right stick down. Left for the bench: each Jrk's serial timeout above 0 (Pololu's utility) |
| A43 | ✅ 26 Dec | the RC stick's middle is a light hold brake (0.3, a guess); the pages say the same |
| A44 | ✅ 26 Dec | the throttle starts at the code where the wheels do, so the 0.8 s is gone and the models hold; the RC taking the car latches the computer: a person arms it again |
| A46 | ✅ 26 Dec | `IDLE_BRAKE` full on every board, "full" = `safe_max` (3200); the Pico 2's wheel is the car's 0.455 m; tests compare both with `vehicle.yaml` |
| A36 | ✅ 26 Dec | a car the stop zone holds waits 20 s (`held_wait`), drives on at once if it clears, and only then backs up |
| A37 | ✅ 26 Dec | the back up's line is checked on the local costmap: cut 0.4 m short of anything there, refused under 0.5 m of room or with an old costmap |
| A19 | ✅ 26 Dec | NDT beside the GPS: `pose_check` compares them (over 1.5 m apart for 5 s stops the car); on the car NDT finds the ground square by square and never claims better than 7 cm. Its poor-fit floor is still the simulator's: measure it on the lot |
| A20 | ✅ 26 Dec | one projection, true metres, in the GPS node, the navigator, the screens, the map tools and the simulator; checked with GeographicLib. The campus map made before is up to 13 cm off at its far corners: `pixi run campus` makes it again |
| A21 | ✅ 26 Dec | the car's lidar cloud is corrected for its own motion (the stock driver, through `odom`), not on stands. Left: the sweep's skew in Ravensim (with A55) |
| A26 | ✅ 26 Dec | the kerb memory forgets everything when the odometry jumps or pauses, and keeps nothing on old odometry |
| A49 | ✅ 26 Dec | `sim-check` and `measure controllers` run on measured noise, a new seed each launch, said and repeatable (`AAV_NOISE_SEED`); older scores: `AAV_SENSOR_NOISE=plain` |
| A51 | ✅ 26 Dec | a retried check says RETRIED and how many; gaps in the commands on every try are a FAIL, not "the computer's load" |
| A52 | ✅ 26 Dec | process tests for the stop zone, the navigator and the MPC, each with a silent or stale input (the CAN bridge had one) |
| A54 | ✅ 26 Dec | clearances to where the mover really is; "in the lane" by the body's corners; "reached" also by the truth (1.5 m) |
| 5b, 5e, 5f | ✅ 26 Dec | rclrs's spin was fixed at its source on 20 Dec; the obstacle check takes either stop; the results page has samply's hot functions (0.9 row 1, step 7) |
| A22 | 🔧 off | `split_gap` lets a person-sized piece out of a wall-sized group; off until it is tried on a real cloud |
| A24 | ✅ 26 Dec | a stop sign needs 3 pictures within 1.5 s |
| A27 | ✅ 26 Dec | a camera point read a little past its range (a bump) is kept, at the range's end |
| A29 | ✅ 26 Dec | a radar frame is cut by its own length and stamped when its first bytes came |
| A30 | ⏸ decided | no passing on the real car (`go_round:=false`) until it can tell how far it sees and can give a pass up ([stopping](docs/stopping.md)) |
| A31 | ✅ 26 Dec | the costmap keeps a low thing the lidar can no longer see under its lowest beam |
| A32 | ✅ 26 Dec | after its stop the car waits for a gap in the crossing traffic |
| A33 | ✅ 26 Dec | a pass is held when it isn't sure what is coming |
| A34 | ✅ 26 Dec | the smoothed path is checked with the car's whole outline |
| A35 | ✅ 26 Dec | a creeping car counts as traffic; a new thing shaped like a person is a person at once |
| A47 | ✅ 26 Dec | `AAV_HIDDEN_CAR=draw`: the simulator's car is not the one the stack was told about |
| A48 | ✅ 26 Dec | `sim-check --esp32 open` drives through the ESP32 stand-in in open mode |
| A55 | 🔧 part | `odometry:=car`: speed from the front wheels, as the car has it. Left: slopes, sensor delay |
| wheel check | ✅ 26 Dec | found by the measured noise: the wheels' 0.28 m/s steps latched DISAGREE in normal driving; now compared half window to half window |
| A50, A53, A56 | ⬜ | a simulator run in CI (needs a runner: Arsh), mutation tests, people in every sim run |
| A57 | ✅ 26 Dec | the held moves stop for an obstacle (the guard); one hold at a time, each press its own number, late beats refused (`holds.rs`) |
| A58 | ✅ 24 Dec | the page's E-STOP is pressed from the request itself and retried until seen, NOT SENT if never |
| A60 | ✅ 24 Dec | Unknown is the car for the parked rule; car-fit's jobs list behind it; the page starts not parked |

**The design call (A14, A16, A57): an obstacle check for the other programs.** The stop zone
judges only navigation's own command (it sits between the smoother and twist_mux). The
tests slot (60, RUN ALL), the scripted slot (50, the drive server) and the buttons slot
(45, the Hall's held moves) all sit above its lock, so nothing looks ahead for them. The
choices:

| Option | What | Cost |
|---|---|---|
| 1 | A second stop zone on twist_mux's output (`/control/cmd_vel`), with its own lock at priority 61: holds every program, never people | one more node; the lock must latch (a stop hold) so it doesn't flicker |
| 2 | Move RUN ALL, the drive server and the held moves to new slots under the stop zone (below 21) | the lock then holds them, but the stop zone still only judges navigation's command |
| 3 | Each program checks `/safety/stop_zone/state` itself and stops | three places to get right |

**Ben, 24 Dec: option 1.** Built: the guard (`program_stop_zone` + `program_stop_hold`, twist_mux's `programs_zone` at 61), off on stands; `test_mux_runtime.py` checks it with twist_mux.

### Before a program drives the car

| # | Work | Audit |
|---|---|---|
| A1 | The stop zone sees low things near the bumpers: the radar on, or a near sensor; measured with a 0.8 m box | 1.1, 9 pose 3 |
| A2 | After an **e-stop or a fault**, the car waits for a person before it moves again (navigation keeps its goal through a hold). After a normal stop (a stop sign, a person crossing, traffic) it carries on by itself, as now (Ben, 24 Dec) | 1.2 |
| A3 | The e-stop as a state: latched, owned by one node, cleared only by a person; every node starts stopped | 1.3 |
| A4 | The UART link's latch lets go only on a person's clear | 1.4 |
| A5 | The joystick in the watchdog, its nodes respawned | 1.5 |
| A6 | The MPC's things list carries an age: stale means hold (the behaviour planner and ego done) | 1.6 (c) |
| A7 | An unsolved MPC answer is never sent: a fallback stop, a solve budget | 1.7 |
| A8 | The I2C bus: a hang ends in the brake, with a way out | 1.8 |
| A9 | The gate's allow-list: who may publish each input | 1.9, 9 gate 1, 7 |
| A10 | `stands:=true` checks the wheels are up | 1.10 |
| A11 | One written time budget from stale to braking (the smoother's 1.0 s, the MPC's, the lidar's) | 1.11 |
| A12 | Ego and the CAN bridge on a steady clock (ego's step is now never negative) | 1.12 |
| A13 | The boot self-test gates the UART car too | 1.13 |
| A14 | The tests slot under the stop zone's lock | 1.14 |
| A15 | The gate's latch survives a restart | 9 gate 8 |
| A16 | The drive server on `--car`: an obstacle stop, a shorter reach; its real-car test can't be fooled | 9 gate 3, 10 |
| A17 | The scripted driver: a time limit, and odometry that moves | 9 gate 5 |
| A18 | A killed actuator test can't leave ego's steering rate high | 9 gate 6 |

### Pose, perception and planning

| # | Work | Audit |
|---|---|---|
| A19 | NDT checked against the GPS; NDT's car settings (`ground: lowest`, its floor) | 2.1, 2.3 |
| A20 | One map projection (UTM or true metres) | 2.2 |
| A21 | Deskew the live lidar cloud | 2.4 |
| A22 | A person beside a long thing is a thing | 2.5 |
| A23 | The detector on the CPU is a fault, not a log line | 2.6 |
| A24 | Stop signs over N of M frames, the lens from calibration | 2.7 |
| A25 | One stop-zone source per camera | 9 pose 1 |
| A26 | The kerb memory's `clear()` called on a jump or stale odometry | 9 pose 6 |
| A27 | The camera's range from the body's pitch; clamp, don't drop | 9 pose 7 |
| A28 | The camera stream restarts after 2 s with no frame | 9 pose 8 |
| A29 | The radar: its frame cut by length, stamped at the first byte; its near hole | 9 pose 3, 4 |
| A30 | The pass: the gap test sees far enough; an abort; pass states | 9 plan 1, 2 |
| A31 | Costmap clearing keeps low things; the blind cone | 9 plan 4 |
| A32 | Junctions: gap acceptance by the time to cross | 9 plan 5 |
| A33 | Oncoming on the road's heading; "unsure" means wait | 9 plan 6, 7 |
| A34 | Path rounding checked against the outline | 9 plan 8 |
| A35 | A queue that stopped isn't passed; an unnamed person gets its reach circle at once | 9 plan 9, 10 |
| A36 | No blind reverse while the stop zone says STOP (reversing stays: "We need reverse on the car becasue it has terrible turning", Ben) | 9 plan 11, 6 |
| A37 | The navigator's back-up line checked against the costmap | 6 |

### The firmware

| # | Work | Audit |
|---|---|---|
| A38 | Open mode brakes when slowing; a speed limit on the ESP32 | 9 fw 1, 2 |
| A39 | A wheel sensor's counter read: frozen means stop | 9 fw 3 |
| A40 | RC direct's failsafe seen on the bench (transmitter off once) | 9 fw 4 |
| A41 | The Jrks' latched errors cleared only by a person | 9 fw 5 |
| A42 | Full brake within `safe_max`, and its hold time | 9 fw 6 |
| A43 | The RC stick's middle: brake or not, the code and the page agree | 9 fw 7 |
| A44 | The 0.8 s dead time in the models; the hand-back from RC starts from a stop | 9 fw 8, 9 |
| A45 | The steering's limits measured (Q1, Q2) | 9 fw 10 |
| A46 | `boards/pico2`: its wheel size; spine-core's `IDLE_BRAKE` decided (TODO(Ben)) | 9 fw 11 |

### The simulator's evidence

| # | Work | Audit |
|---|---|---|
| A47 | A car model for the sim that isn't the MPC's own | 3.1 |
| A48 | The sim drives the car's speed chain (open loop) | 3.2 |
| A49 | Noise seeds per run; GPS drift and dropouts | 3.3 |
| A50 | Something behavioural in CI | 3.4 |
| A51 | A retried check says so; no "the computer's load" on a fail | 3.5 |
| A52 | Process tests for the stop zone's node, and stale inputs for the others | 3.6 |
| A53 | Mutation tests on the safety cores | 3.7 |
| A54 | Clearances to the true mover; "in the lane" by the body; the true end error | 9 sim 2, 3, 5 |
| A55 | The car's odometry in the sim (front-wheel mean, unsigned); slopes; sensor delay | 9 sim 6, 7, 8 |
| A56 | A people generator: height, speed, angle, an occluder, a seed logged | 9 sim 9 |

### The web page, the tools, getting onto the car

| # | Work | Audit |
|---|---|---|
| A57 | The Hall's held moves under the stop zone; the beat with an owner and an order | 9 web 1, 2 |
| A58 | The page's E-STOP retried, with "not sent" | 9 web 3 |
| A59 | File work off the command thread; REC's disk checked while it runs | 9 web 4, 5 |
| A60 | "Parked only" with no holes | 9 web 6 |
| A61 | A way back on car day: the installer keeps the old environment; the undo keeps the bags | 5.1, 5.2 |
| A62 | Two stacks at once refused | 5.3 |
| A63 | Recording on always, with the commit and launch arguments | 5.5 |
| A64 | The heartbeat off WiFi, or with priority | 5.6 |
| A65 | rclrs: the fork mirrored in the team's org | 5.7 |
| A66 | The design: less to review (fewer switches, smaller PRs); one "what runs where" table | 4 |

## At the end: give back and open source

Ben, 19 Dec: "Do we have any patches to go back to the ros2 rust implementation and do we have stuff to breakout as individual ros2 modules. Something we can open source".

| # | Work | Status |
|---|---|---|
| 1 | **A licence first**: the repo has none (public, but all rights reserved); the crates say `license = "TODO"`. The team, the supervisor and Carleton's rules decide; inherited code keeps its own (`PROVENANCE.md`) | ⬜ |
| 2 | **Back to ros2-rust (rclrs)**: `executor.spin` returning RCL_RET_TIMEOUT with no timeout asked (5b: an issue with a small test, then a fix); a parameter under both the node's name and `/**`: rclrs takes the node's, rclpy the later (an issue); 0.9's tracing hooks, offered as an rclrs feature | ⬜ |
| 3 | **Crates and packages to break out** (each no-ROS core its own crate, its node beside it): `lanelet-map` (Lanelet2 read in Rust), `car-fit` (Allan deviation, the car's fits; Betsi's method), `voxel-map-core`, `ndt-core`, `things-core` (the tracker), `lattice-planner`, `detector-core` (ONNX, Core ML), `spine-core` and the CAN contract, Ravensim and RavenBody, RavenTiles, 0.9's tracing crate. Each: its own README, docs, tests, examples, a version; crates.io | ⬜ |

## 0.7

### The order (Ben, 17 Dec)

All the work first, then one round of tests, then into the one pull request (#84).
Each step still runs its own unit tests as it goes.

| # | Work | Status |
|---|---|---|
| 1 | Perception: the things tracker's fixes (ghost pieces off parked cars, a car's box turned 90°, naming); then the Rust detector on the Orin (2a above) | 🔧 The tracker's fixes ✅ 17-19 Dec (rows 5a, 5f; [trials](docs/trials.md#the-things-tracker-after-the-fixes-22-dec)): `pixi run perception` 21-22 Dec, 3 runs: made up 0, turned boxes 0, cars named 95-100 %. Left: 0-1 moving static a run, car 3 listed 30 m out at 0.7-1.15 m/s for 3-4 looks (a guard test, no fix yet: needs its cubes recorded). 17 Dec: the Rust detector and streams are the car's, built and untested on the Orin; waits for the Jetson ONNX Runtime build |
| 3 | [RavenBody](docs/designs/2026-12-15_raven-body.md), with the [physics and sensor parts](docs/designs/2026-12-06_physics-and-sensor-parts.md) steps left | 🟡 17 Dec: steps 0-9 built on `next-07` ([what](docs/designs/2026-12-15_raven-body.md#built-17-dec)): gravity 9.81, the `Vehicle` enum, the lidar, radar, wheels and cameras as slots, `body:` and `physics:`, [join the world](docs/join-the-world.md), a URDF robot (`pixi run robot`), a drone (`pixi run drone`). Rapier removed 18 Dec (tag `save/rapier-2026-12-18`); the body on springs built (5b). Left: walls as colliders, people, pushed cones; a robot's sensor nodes and TF; PQ6 (a partner team) |
| 5d | [Places as the home](docs/designs/2026-12-18_places-home.md) (Ben, 18 Dec): the design only in 0.7; its build is 0.8 (below). The level body's Body tab (its step 7) moves into it | 🔧 18 Dec: drafted; PH1-PH3 decided by Ben |

### Designs to build

| Design | What | Status |
|---|---|---|
| [RavenBody](docs/designs/2026-12-15_raven-body.md) | the virtual vehicle's body kit, in this order: the physics plug-in wrapping today's car model; sensors as parts; vehicle files; a first drone last | 🟡 steps 0-9 built 17 Dec; Rapier removed 18 Dec; the body on springs built (5b) |
| [The map joiner](docs/designs/2026-12-15_map-joiner.md) | drives baked into the campus tiles | 🟡 steps 1-7 built 17-18 Dec ([how](docs/map-tiles.md#joining-a-driven-area-tile-join)), 9 (kerbs, [`kerb-bake`](docs/map-tiles.md#kerbs-from-drives-kerb-bake)) 22 Dec, its Ravensim check left; 8 (real drives) left |
| [The lane layer](docs/designs/2026-12-15_lane-layer-plan.md) | the lane layer in RavenTiles | steps 1-8b and 10 built 18 Dec; gate 2 passed 20 Dec (the joins bending least); 9 built 22 Dec (the default); 11 waits on the paint, views and stops (0.8 row 4b) |

### Profiling (down the road)

Goal (Ben): find the parts that are overdoing it, for a quality release.

| # | What | Status |
|---|---|---|
| P3 | Flame graphs of the heaviest Rust programs: samply (Mac and Linux), perf on the Orin, Apple Instruments on a Mac | 🟡 17 Dec: `pixi run benchmark --flame` on the Mac (samply, the five hot paths); a running node: `perf record -g -p PID` on Linux and the Orin, still to try (macOS won't let samply attach) |
| P5 | ros2_tracing (LTTng, Linux and the Orin only): every callback's and message's real timing | ➡ 0.9 row 2 |
| P6 | The Orin: tegrastats and jtop for CPU, GPU, memory and power during a drive; Nsight Systems for the detector on the GPU (TensorRT) | ⬜ |
| P7 | Perception quality: in the sim, precision and recall per kind of object against the truth; on the real car, a few hundred hand-labelled recorded frames | 🟡 17 Dec, the sim half: `pixi run perception`. First run: 2 of 2 cars, people and cones found, kept 99-100 %, 0.1-0.6 m off; cars named 51 % (one as a truck, the other from behind never); 3 made up (bits split off the parked cars, coasting 3 s). 22 Dec (`next-09`, the lane layer): kept 100 %, 0.09-0.27 m off; cars named 100 %, people 1 of 2, cones 0. The car's half (labelled frames) later |
| P8 | The car's own performance: step tests on stands (steering delay and rate, braking), then tracking error and stopping distance on the Lot | ⬜ |
