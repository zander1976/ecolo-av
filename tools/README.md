# tools

The team's scripts: tests and checks, the docs, the car and car day, the simulator,
the network, downloads, firmware helpers, analysis, the MCP server and Ben's mailer.
Most are run by a `pixi run` task (`pixi.toml`); README.md's "Every command" lists them
all. Each script's own header or docstring says how to use it.

## Overview

| Kind | Language | ROS? |
|---|---|---|
| a checker or runner (`*_check.py`, `*.sh`) | Python 3 or bash 3.2 | through `tools/ros.sh` |
| the maths behind one (`topic_load.py`, `stalls.py`, `drive_metrics.py`) | Python 3, standard library | no: tested in `tools/tests/` |
| the MCP server's parts (`mcp_parts.py`) | Python 3 and PyYAML | no: tested in `tools/tests/` |

`tools/ros.sh <command>` runs a command with the workspace sourced, on Cyclone DDS
(`AAV_RMW=fastdds` for Fast DDS). Cyclone reads `tools/cyclonedds.xml`, then this
computer's own `~/.config/aav/cyclonedds.xml` if it has one (later settings win). `tools/ros.sh --local` keeps ROS discovery on this
computer.

The Flutter HUD's scripts (`flutter.sh`, `get_flutter.sh`, `hud_test.sh`,
`hud_fake_backend.py`) went to `archive/2026-27-flutter-hud/tools/` on 25 Oct.

Folders: [screens/](./screens/README.md) (the car screens' systemd units),
[systemd/](./systemd/README.md) (our stack at boot, per car computer),
[udev/](./udev/README.md) (stable device names), `tests/` (the tools' own tests).

## Interface

The `Task` column is `pixi run <task>`. "-" means no task: run the script itself, as
`pixi run python3 tools/<script>.py` or `pixi run bash tools/<script>.sh`. "- (ros.sh)" needs
ROS: `pixi run tools/ros.sh python3 tools/<script>.py`; "- (ros.sh --local)" starts Ravensim,
so add `--local`: `pixi run tools/ros.sh --local python3 tools/<script>.py`.

### Tests and checks

| Script | Does | Task |
|---|---|---|
| `test.sh` | every test that needs no ROS: Python units, Rust (in one build folder, `target/tests`), interfaces.md, stand-ins stay local; each section's time in the log. Inside `pixi run test` the packages' Python tests are left to `colcon test` (`AAV_PYTEST_LOOP=1` runs them here too) | inside `test` |
| `colcon_test.sh` | `colcon test` several packages at a time, each pytest run on a ROS domain of its own (`pytest_plugins/aav_ros_domain.py`), then the few tools tests that need ROS (`test_atob_score.py`, `test_link_check.py`), then the results | inside `test` |
| `lint.sh` | ament_flake8 and ament_pep257 on our Python | `lint` |
| `rust_lint.sh` | Clippy (hints about likely mistakes) and rustfmt on every Rust program, the ROS nodes too | `rust-lint` |
| `benchmark.sh` | criterion on the hot paths (0.7, P4): `voxel-map-core` (one cloud), `ndt-core`, `costmap`, `lattice-planner`, `mpc-core` (a tick, a post beside it too); each run against the last, in `target/bench/criterion`; `benchmark mpc`: one; `--flame`: each one's benchmarks 10 s under samply, a flame graph into `~/aav-tests/flame/` (`samply load FILE`; 0.7, P3) | `benchmark` |
| `release_charts/` | the 0.4 guide's charts (`charts.py <out dir>`) and its screenshot crops (`crop.py`); run by hand with matplotlib and Pillow | by hand |
| `check_graph.py` | the running graph against `docs/interfaces.yaml`; then `/localization/health`'s line (warn only) | `check <profile>` |
| `bench_check.py` | starts bench mode, tests the whole graph: contract, drive, e-stops | `bench-check` |
| `sim_check.py` | Ravensim's road world headless, the whole graph, a drive (`--voxels`: the costmap on the lidar's cubes; `--tight-turn`: ego slows for a tight turn, T5.4; `--contract-only`: start-up and the contract, no drive, CI's per-PR check; every session ends with `nothing touched`: FAIL on any contact Ravensim reports, since 23 Dec; the dead brake's run alone has it off) | `sim-check` |
| `drop_in_check.py`, `drop_in.py` | is what's running a true drop-in: each stream's rate and frame against the contract's `drop_in` rules (`drop_in.py`: the logic, no ROS) | `drop-in` |
| `ci_annotate.py` | a failed test log into GitHub annotations | (CI) |
| `ci_docs_only.py` | does a pull request change the docs only (Markdown, `docs/img/`; `docs/html/` is built, never a doc)? Then CI skips the build and the tests | (CI) |

### Docs

| Script | Does | Task |
|---|---|---|
| `build_docs.py` | `docs/*.md` into HTML and the PDFs in `docs/html/` (not in git); `--site`: links to code go to GitHub, for the published site (CI's `docs` workflow publishes it from main to <https://aav-2025-2026.github.io/ecolo-av/>) | `docs` |
| `gen_interfaces_md.py` | `docs/interfaces.yaml` into `docs/interfaces.md`; `--check` | - (test.sh checks) |
| `codemap.py` | `docs/codemap.md`, the code map: one line per package; `--check` | - (test.sh checks) |
| `graph_picture.py` | the running graph as `docs/img/graph.svg` and `.png` | - (ros.sh) |
| `control_figures.py` | the figures of `docs/control-explained.md` (feedforward, PI, LQR, the MPC's horizon and tube, MPPI (taught only: removed 15 Dec), the Kalman filter) into `docs/img/control/`, on vehicle-model.md's guesses (matplotlib, scipy, no ROS) | - |
| `page_shot.swift` | a picture of one web page (the Orin's, the ESP32's), drawn by WebKit off screen, never the desktop: `swift tools/page_shot.swift URL OUT.png [W H [WAIT_S [JS]]]` (macOS) | - |
| `teach_figures.py` | the teaching guide's diagrams (AMCL, NDT, ICP, A*, MPPI...) into `docs/img/teach/` (matplotlib, no ROS) | - |

### The car and car day

| Script | Does | Task |
|---|---|---|
| `car_kit.sh` | makes `car-kit/`: our Jazzy for the ARM computers, offline, on a stick | `car-kit` |
| `car_install.sh` | installs from that kit on a car computer (`--dry-run`, `--screens`) | - (on the car) |
| `car_setup.sh` | one car computer, by role: backup, upgrade, install, services at boot, check. A dry run unless `--apply` and the role typed (`docs/car-setup.md`) | - (on the car) |
| `car_listen.sh` | read-only: which devices are here, could each driver open its own | - (on the car) |
| `car_screen.sh` | starts the HUD or the map full screen on its monitor | (screens/ units) |
| `car_screens_install.sh` | installs `screens/` into `~/.config` | - |
| `car_day_check.py` | is this laptop ready for car day? OK, MISSING, REMIND | `car-day-check` |
| `car_day_build.sh` | ESP32 firmware and QEMU check into `car-day/esp32/`; docs PDF into `docs/html/` | `car-day-build` |
| `machine_survey.sh` | read-only survey of one car computer, over ssh | - |
| `survey_car.sh` | runs that on every machine in a hosts file | - |
| `keychain_askpass.sh` | ssh's password helper: the login from the Mac's Keychain | (survey_car.sh) |
| `actuator_test.sh` | the actuator tests, stages 3-4 (`--sim`, `--stands`), and the preflight | `actuator-test` |
| `ladder.py`, `ladder/rungs.yaml` | the test ladder and its saved progress: the plan's ten rungs (each its question, graphs, pass mark, commands, report chapter; `built: false` = listed only) and the checks that move no car; `run <rung>` (in the simulator, recorded, its report page saved; `--only <test>`: one part, not recorded), `record`, `session <rung>` (the newest run and its answer), `report <rung> [--open]`, `all --sim` (every built rung in turn, in one simulator on screen: the open one or the dry run's; each car put at its start, `sim_place.py`; one report: `<time>-all-sim/ladder-all.html`, and `status.yaml` while it runs; `--headless`: each rung its own simulator; not built: skipped; `--car` refused), `live` (the session as it runs), `--json` for the tests screen. It never moves the car (`docs/proving-it.md`) | `ladder` |
| `ladder.sh` | `pixi run ladder`: alone, the tests window (`ladder_window`); `table`, or any other word, `ladder.py`'s text (26 Nov) | `ladder` |
| `rung_answer.py` | a rung's answer from one run's own files: the verdict line, the graphs with their numbers, the faults table, and the run's report page (one HTML file, graphs inline). Rung 1 here; rungs 2 to 5 and 7 through `rung_ground.py`; a number the files do not hold is "not measured" (no ROS, tested) | (`ladder session`, `ladder report`) |
| `step_response.py` | the maths under it: the steps in what was asked, and for each the delay, the 10 to 90 % time and how far off it ended; nothing fitted or smoothed (no ROS, no files, tested) | - |
| `rung_ground.py` | rungs 2 to 5 and 7's answers in rung 1's shape: the verdict on each pass mark, the graphs (the model over the car, the speed held, the drift, the path over the plan, metres off it; rung 5's path on the painted cells, the room to them), for the screen and the page (no ROS, tested) | (`ladder session`, `ladder report`) |
| `rung_measures.py` | the numbers under them, each pass mark fixed here: the car model fed a run's pedals (`hallway.replay`), each stop both ways; each hold's wander; the straight's drift; metres off the plan (`scorecard.off_plan`); rung 4's routes (no ROS, tested) | - |
| `rung_navigate.py` | rung 4 in the simulator: the open Ravensim if it has a route (the road, the campus from the EDC, the test lot), else its own test lot; one goal to the navigator; the true path and every plan into `<time>-navigate-sim/` (`drive.yaml`, `report.yaml`); `--sim` only | (`ladder run 4`; - (ros.sh --local)) |
| `rung_things.py` | rung 7 in the simulator: `sim_check.py --people-only` (a parked box, a walker beside the road, a walker crossing) into `<time>-things-sim/` (`people.json`, `report.yaml`); `--attach`: in the open proving ground, at its crosswalk (`sim_check --attach`), else its own road world; `--sim` only | (`ladder run 7`; - (ros.sh --local)) |
| `rung_painted.py` | rung 5 in the simulator: paints `ladder/painted.yaml`'s road into the costmap (`/drivers/nav/costmap/painted`), one goal round a car on the right then one on the left, the true path (with heading) and every plan into `<time>-painted-sim/` (`drive.yaml`, `report.yaml`), the painting taken away after; `--attach`: the open proving ground, else its own; `--show`: paint and hold until Ctrl-C, nothing drives; `--sim` only | (`ladder run 5`; - (ros.sh --local)) |
| `painted.py`, `ladder/painted.yaml` | rung 5's painted road: the description, its cells, the cars' and kerbs' shapes, the body's room to them, the judge and its pass marks, the picture (`--svg docs/img/rung5-painted.svg`) (no ROS, tested) | - |
| `quiet_machine.py` | is this computer quiet enough to judge the car: no other Ravensim on another ROS domain, the load under the cores; says what runs (`ladder all --sim` and `ladder run` refuse without `--anyway`; no ROS, tested) | (`ladder`) |
| `load_watch.py` | the same look every 5 s while a rung runs: the load's peak, another simulator that appeared; into the rung's record and `status.yaml`; a fail on a busy computer says "FAIL (under load: peak N): run it again on a quiet computer" (no ROS, tested) | (`ladder`) |
| `people_measures.py` | rung 7's numbers and pass marks: found how soon, metres off the truth, the 1 s prediction against its sigma, false stops, the crossing walker's clearance (no ROS, tested) | - |
| `ladder_report.py` | a session's report folder read for a screen: each step, its numbers, its `vehicle.yaml` lines, one graph (commanded against measured), a hallway's fits; a rung's single tests from `car-test`'s own lists (no ROS, tested) | (`ladder session`) |
| `clear.sh` | a person clears the e-stop or a safety latch; `--sim`: a simulator on this computer only (`tools/ros.sh --local`) | `clear <estop, gate, geofence, watchdog> [--sim]` |
| `drive_to_point.sh` | drive to one point and stop (`--sim`) | `drive-to-point` |
| `keyboard.sh` | teleop_twist_keyboard into `/drivers/keyboard/cmd_vel` (`--sim`, `--local`) | `keyboard` |
| `record.sh` | records a drive into `bags/` (MCAP): inputs, commands, and what the stack saw and decided (the front camera as JPEG, the locks, the road ahead); `--video` the cameras' H.264 beside it; what the Motor Pi wrote for `link_check.py`. Run it through pixi (`pixi run tools/record.sh`): pixi sets Cyclone's participant limit | - |
| `imu_still.sh` | the IMU standing still: `record.sh lab-imu-still` for `--minutes N` (10), stopped by Ctrl-C to it, then `car-fit allan --against imu_yahboom.yaml` (the verdict, `allan.svg`); `--no-record BAG` the fit only. Only listens | `imu-still` |
| `record_video.sh` | the front cameras' H.264 from the camera Pi, undecoded, into `<folder>/<camera>.ts` with its start time (`record.sh --video`); `--print` the streams. ffmpeg, through pixi | - |
| `record_drive.py` | a mapping drive (`record.sh --mapping`): every raw sensor at full rate, MCAP + zstd in split files; checks first (disk, rates, stamps, clocks, frames), a summary after; `--sim` in Ravensim, then its NDT map (`--sim-box X Y`: a parked car for that drive only) (`docs/recording.md`). The maths: `recording.py` (no ROS) | `record-drive` |
| `score_drive.py` | one scorecard for any recorded drive, sim or car: time, distance, top speed, time over the road ahead's limit, passes beyond its end, metres off the plan, holds, locks, a person driving (`--json`) | - (ros.sh) |
| `run_all.py` | RUN ALL on a virtual car with hidden numbers (Places as the home, 5b): Ravensim with its own actuators (`--hidden`) and springs (`--springs`: `body_springs:=` a copy of `vehicle.yaml`), the IMU measured, the wheels exact; the scripted driver's steering test and a springs' drive on `/drivers/tests/cmd_vel` (2.5 m/s, turns, stops) 3 times each, recorded (`record.sh`); `car-fit check --take` for steer, brake, pitch and roll into a copy of `vehicle.yaml` in the run's folder; hidden against found (a brake quicker than the stopping law: taken at the law's, the measured beside it). Straight through, as on the real car: every run planned inside the lot's area (`--area 60x36`, `--corner`, `--course`; `--plan-only`), shortened or skipped when it doesn't fit, the area painted as a fence, the car driving itself to each start (`nav_speed:=1`) and standing 3 s; the E-STOP, a lock, a person driving or leaving the area ends it. Its own process groups, its own domain (171); `--world lot` the lot world (a picture to watch), `--launch` more switches | `run-all` |
| `lab_session.py` | a whole Lab session in Ravensim through the web page (`/api/lab`, `/api/places`), as a person runs it on stands: the checklist's steps, STEERING STEPS ×3 against a hidden steering lag (`--hidden`), IMU STANDING STILL (`--minutes`, `sensor_noise:=measured`); `--launch NAME:=VALUE` more sim.launch.py switches (the showcase: `level_body:=true body_springs:=true`); prints the checklist, the IMU's verdict and found against hidden. Its own domain (172), port 8795, process group; the Lab's folder in `~/aav-tests/lab-sim/` | `lab-sim` |
| `showcase.py` | the showcase (0.8, 5i): nine scenes in Ravensim, each an existing tool run as it is (`controller_compare.py` on the lane layer, `sim_check.py`'s pass-or-wait cases and cross traffic, `hard_stop.py`, `run_all.py`, `lab_session.py`), each judged by its own result and captioned in the terminal, the developer window's title, its console (`/rosout`) and every web page a scene starts (`AAV_SHOWCASE`, the caption file: between scenes the pages say so calmly), each tool's step too; with windows the hard stop, RUN ALL (in the lot world) and the Lab with the chase camera (`cameras:=chase`); a scene fails if the car touched anything; with windows its own page, aav_web on 8796 for the whole tour (the Views tab when `pixi run web-views` built them; `showcase_scenes.web_command`); Enter = next, `p` = pause, Ctrl-C stops all; `--list`, `--scene N`, `--only N`, `--headless`. Domain 173, each tool in its own process groups; `~/aav-tests/showcase/`. The scenes and their judges: `showcase_scenes.py` (no ROS, tested) | `showcase` |
| `run_all_plan.py` | its plan: each test's sweep (the outline and the stopping law's room at each speed), fitted at every heading, shortened, skipped or placed nearest the last run's end; what ends RUN ALL (`Watch`) (no ROS, tested) | - |
| `hard_stop.py` | a hard stop in Ravensim (the level body, 18 Dec): springs and the level body on, up to `--speed`, held, then the e-stop; the level body's pitch against the body's true sway, and the voxel map's cubes on the empty road ahead (the false ground ring); each run its own noise seed (`--seed` to repeat one); `hard_stop.json`, `raw.json` (the inputs and the truth, for `level-core`'s `replay` example) and a verdict into `~/aav-tests/hard-stop/`. The verdict (20 Dec): each run replayed `--replays` (64) times with a fresh draw of the gyro's noise, judged on the **mean** within 10 %; beside it the live peak and the "model" error (no gyro noise); `--runs N` pools N live stops (`summary.json`). The maths and the replays: `hard_stop_score.py` (no ROS, tested; `python3 tools/hard_stop_score.py raw.json` re-judges a recording) | `hard-stop` |
| `nightly.py` | the nightly driving scores: s-course, s-course-walker and the parked car 3x each, one at a time on a quiet computer (load under 6), each in its own process group; a row a run into `~/aav-tests/nightly/scores.csv`, the graph `scores.png`; never fails a build ([nightly](../docs/nightly.md)) | `nightly` |
| `results.py` | the one store of every test run's results (0.9; [design](../docs/designs/2026-12-21_results-website.md)): a JSON Lines file a computer, `~/aav-tests/results/<computer>.jsonl`, only added to; `add()` at a tool's end never fails it (no ROS, tested) | - |
| `results_import.py` | each tool's own files into the store's records, the same functions the tools call; `criterion DIR --package P --since T` after `benchmark.sh`; `flame FILE --package P`: a flame graph's hot functions; no word: the backfill of every old run (no ROS, tested) | `results-import` |
| `run_noise.py` | a scored run's sensor noise: measured, a new seed each launch, said and repeatable (`AAV_NOISE_SEED`, `AAV_SENSOR_NOISE`); `sim_check.py` and `controller_compare.py` use it (no ROS, tested) | - |
| `drawn_people.py` | people drawn at random for `sim-check --people-drawn N`: height, speed, angle, side, some from behind a box, their seed said (`--people-seed`) (no ROS, tested) | - |
| `hidden_car.py` | a scored run on a car the stack was not told about (`AAV_HIDDEN_CAR=draw`, or a seed): Ravensim's own actuators, drawn round `vehicle.yaml`'s (`actuators:=`), its seed said; `sim_check.py` and `controller_compare.py` use it (no ROS, tested) | - |
| `nightly_scores.py` | its numbers: a course's `result.yaml` and the parked car's line read, the CSV, the nights, the graph (matplotlib; no ROS, tested) | - |
| `profile_run.py` | which programs are overdoing it: one test course (`course_run.py`, its own process group), every program's CPU seconds and memory each second (psutil); `profile.md` (the heaviest first), `samples.csv`, into `~/aav-tests/profile/` (0.7, P1) | `profile` |
| `profile_usage.py` | its numbers: a program's name from its command line, CPU % from CPU seconds, the table (no ROS, tested) | - |
| `latency_chain.py` | the latency chain (0.7, P2): one virtual car at the s-course's start (`course_run.car_on`), a post placed 8 m ahead on its plan once it rolls; when each stage first shows it: lidar, cubes, costmap, plan, steering, the car (sim time); `latency.md` into `~/aav-tests/latency/` | `latency` |
| `latency.py` | its numbers: the post in a cloud, in a grid, round a plan; each stage's time and the gaps (no ROS, tested) | - |
| `perception_score.py` | perception scored against the simulator's truth (0.7, P7): `course_run` drives `courses/perception.yaml` with the cameras, its `things.jsonl` against the course's `things:` and cones: found, kept, first at, off, named, made up (the maths no ROS, tested) | `perception` |
| `play.py` | plays a bag's measurements and refuses every topic that commands, stops or arms the car (`pixi run play`; this computer only) | - |
| `replay_commands.sh` | plays a bag's commands into `/drivers/replay/cmd_vel` (no flags, never local) | - |
| `cam_check.py` | the camera and the detector live (`lab.launch.py` with a camera, in its own process group): boxes and names on its own page, port 8791; the numbers by `cam_stats.py` (no ROS, tested). Saves no picture | `cam-check` |
| `cam_direct.py` | `cam_check.py --backend`: the camera and one model in this process, no ROS (ONNX Runtime on the CPU, Core ML or TensorRT; a `.mlpackage`; Ultralytics); ms, CPU, memory, the graph's share ([detector-test](../docs/detector-test.md)) | - (`pixi run -e ml python3 tools/cam_check.py --backend ...`) |
| `detector_test.sh` | the detector test: RF-DETR Nano, D-FINE N and S, YOLO11n, 30 s each on one camera; `mac` (Core ML) or `orin` (TensorRT FP16, tegrastats); one table | - |
| `calibrate_camera.py` | calibrate a streamed camera; print the board | `calibrate-camera` |
| `camera_calibration_cv5.py` | ROS's camera_calibration with OpenCV 5's corners | (calibrate_camera.py) |

### Sim and stand-ins

| Script | Does | Task |
|---|---|---|
| `ros.sh` | the workspace sourced; `--local` for stand-ins | (most tasks) |
| `dev_window.sh` | the developer window (Bevy): pretend data, `--live` beside a sim here (it asks `/simulator` its world and draws that world's NDT map, chunks and lanes), or `--watch`; `--map-only` first: the navigation view | `dev-window`, `nav-view` |
| `sim_cameras.sh` | our simulator's cameras (Bevy, offscreen): the timing check, `--bench`, `--save`; `--ros` publishes the camera topics, here only | `sim-cameras` |
| `screen.sh` | one of the four raylib screens, live or with pretend data (`--demo`) | `hud`, `map`, `debug-hud`, `hw-panel` |
| `screens.py` | the screens for whichever car runs (wrap-up step 5): the world view, the HUD and the map window, each in its own process group; `--sim` (every window `tools/ros.sh --local`), `--car` (listen only: no HUD, the map with `hardware:=false`), or it asks `/system/source` (`jacks.py`'s check); `--only`, `--print`. Ctrl-C or one window closing stops all (`dry_run.py`'s start and stop) | `screens` |
| `crowd.py` | a crowd on the world domain (the peer-to-peer world): a course file's `people:` (and `--cones`), or `--person X,Y`, as `aav_peer crowd`'s parameters (map frame, the campus's datum); `--print` shows them (`tests/test_crowd.py`) | `crowd` |
| `world_record.sh` | the world domain recorded (the peer-to-peer world, step 7): `/world/bodies` and `/world/peers` into `bags/world-<time>`, only listening; `--subnet` the network (the world domain only), `AAV_WORLD_DOMAIN` another domain | `world-record` |
| `virtual_cars.py` | virtual cars side by side (the digital twin, step 5): one `sim.launch.py setup:=car` per follower, each on a free domain in 61-80 (`free_domain`), its own car file (name, colour, follower, GPS seed 12 + n), web page 8780 + n, the ESP32 stand-in's page 8766 + n, real time, camera lockstep off, a 200 Hz clock, 5 m apart, each started once the one before is ready (its output mux OPEN); `--goal X,Y,YAW` the first car to the goal, each next 10 m on along YAW, once, when it is ready (`virtual_goal.py`); `--loop` (`--route A,B`) each car round a route of `campus_routes.yaml` until stopped, the routes in turn, each car at its own start, the senders' lines and each car's laps, goals and waits printed; each through `tools/ros.sh --local` in its own process group; Ctrl-C stops them all (`tests/test_virtual_cars.py`) | `virtualcars` |
| `twin_demo.sh` | the digital twin in one command: `virtual_cars.py --loop` with `--cars N` (2; up to 4) followers in turn (the MPC each) and `--no-cameras` (`--once`: a goal each, once); once every car is ready, the world sim on only their domains (`--hidden` with `AAV_NO_OPEN=1`: no window on the screen, the bodies still placed) and a second `aav_web` on car 1's domain joining the others watch only (`--domains`): one page, port 8790, with the car picker and the browser views (`--views`; `--maps DIR`: the chunks streamed); opens the pages; Ctrl-C stops each in its process group | `twin-demo` |
| `web_views.sh` | the views in a browser built twice (WebGPU with Bevy's Atmosphere, WebGL2 the fallback) into `ros/view/aav_web_views/dist/` (not in git): hashed folders, `manifest.json`, `.br` and `.gz`; the sizes; `--to-orin` | `web-views` |
| `map_cells.py` | the map's static cells, RavenTiles' `cells/` layer: the 1 m cubes holding NDT's points and the world's stop signs, for the views' blue cubes and their moving test (`docs/map-tiles.md`); `--points DIR` another NDT map's chunks, `--check`; `--out DIR --chunks 1_0,2_0`: a map joiner's folder, only its changed chunks (`tile-join` prints the line). Run by `campus_world.py` (tested) | - |
| `views_assets.py` | the campus files the browser views fetch, gzipped once beside themselves (missing or old `.gz` only), and every chunk file (`.gz`, and `.br` where the brotli program is: `pixi run -e webviews`): aav_web sends them as they are and lists their sizes (`/views/assets/sizes.json`) for the loading screen; `--check`. Run by `campus_world.py` and `twin_demo.sh` (tested) | - |
| `web_views_check.py` | the built views in headless Chromium (Playwright), or WebKit (`--browser webkit`, Safari's engine): which build the loader picks, its sky and fps, the console's errors; `--serve` or `--url`; `--no-webgpu`, `--broken-webgpu`; `--click-attach`: a click reaches the ATTACH panel (its verdict tested in `tests/`) | `web-views-check` |
| `views_components.py` | the Views tab's components measured (the screens in the browser, step 5): a running `aav_web --views` opened in headless Chromium twice, fresh, with `?layout=all` (one instance) and `?layout=components` (three, the console, the graph): each window's start, first picture, fps, wasm heap and bytes fetched; Chromium's memory (the GPU process's too) and the WebSocket's kB/s; then picks another car (did every window follow?) and, with `--shots DIR`, pictures of each window alone and the Car tab. Only reads | - (`pixi run -e webviews python3 tools/views_components.py`) |
| `tls.sh` | the team's HTTPS certificate (mkcert) into `~/.config/aav/tls/`, never in git; `--install`, `--to-orin`, `--show` | `tls` |
| `ravensim.sh` | watch the virtual car: the world view (`dev_window.sh --live`) on the one running here, no simulator of its own (26 Nov); a `name:=value` is refused (it goes to `virtualcar`) | `ravensim` |
| `barrier_watch.py` | the MPC's barriers (always on): one drive past a ghost in Ravensim with the barrier; our navigation view from above, one line of result, a CSV in `/tmp/aav-barrier-watch/`; `--headless` ([Barriers](../ros/control/aav_mpc/README.md#barriers)). The maths: `barrier_run.py` (no ROS, tested) | `barrier-watch` |
| `dry_run.py` | the dry run (TODO 273): Ravensim (`world:=proving_ground nav:=true faults:=true sim_speed:=3 esp32:=true esp32_loop:=pi start_x:=-180`), its picture (the developer window), the hardware panel and the test ladder's window, each in its own process group: the three screens; `--nav`, `--debug`, `--no-panel`, `--no-picture`; Ctrl-C stops them all. The ladder's runs attach to it; `ladder all --sim` opens its simulator and picture when none is open (`session_parts`, `open_parts`, `close`). Its notes go to `/tmp/aav-dry-run/domain-<id>/` | `dry-run` |
| `stands_check.py` | the virtual CUJ 4 (twin step 7): Ravensim's car on its stands plays the real one (`sim.launch.py stands_twin:=true`), this tool beats `/safety/stands` as `stands_beat`; checks the gate opens, the twin moves on the campus, near and far points merge, a post placed 3 m ahead is seen and the car stops, a silent heartbeat latches STOP; PASS or FAIL each, the exit code the fails | - (ros.sh --local) |
| `body_run.py` | a virtual vehicle that is not our car (RavenBody): `vehicle.launch.py` on a free domain in its own process group; `robot`: a square on `/control/sim/cmd_vel`; `drone`: its mission (up 3 m, hold, 15 m, land), its body on the world domain; PASS or FAIL from the truth; `--watch` (the world sim), `--hold`, `--car-file`, `--mission` (its plans and verdicts tested without ROS) | `robot`, `drone` |
| `sim_place.py` | the open Ravensim's car at a rung's start (`rungs.yaml` `start:`, by world), before the ladder runs it: the jacks, `set_entity_state`, the global EKF's pose, then the watchdog's and geofence's latches the move itself set; `--ready S` first waits for the gate OPEN; `--sim` only, SIM only (`jacks.py`'s rule) | (`ladder run`, `ladder all --sim`; - (ros.sh --local)) |
| `demo_all.sh` | Ravensim, the nav screen (ours, `nav-view`), the HUD and the map window in one go (`--debug`: the debug HUD too) | `demo` |
| `pick.py` | a plain-words menu of the sim's switches (route, follower, where-am-I, speed loop): prints, saves and runs the command (`docs/switches.md`) | `pick` |
| `sim_fault.sh` | make a simulated sensor fail on purpose, or mend it | `sim-fault` |
| `jacks.py` | Ravensim's car on stands or on the ground: `up`, `down`, `status`, always `--sim`; refuses unless `/system/source` says only SIM | `jacks` |
| `software_gl.sh` | Mesa's software renderer with no GPU: Vulkan (lavapipe) for Ravensim's cameras, which then run in lockstep (it exports `AAV_SOFTWARE_GL=1`); `--force` even beside a GPU, a Mac too | - (put in front) |
| `fake_vlp16.py` | pretends to be the VLP-16 lidar: its UDP packets | - |
| `straight_hold.py` | the follower alone on a held straight line (29 Nov): Ravensim's proving ground headless, one straight path sent to `/follow_path` (no planner, no replans), the truth against the follower's own cross-track, ego's steering against the wheels', its held map -> odom's gap; a CSV a run (`--speed`, `--runs`, `--launch name:=value`) | - (ros.sh --local) |
| `controller_compare.py` | the path follower (`mpc`) against the trial trackers, planners, AMCL, NDT and KISS-ICP (`--trackers`, `--planners`, `--runs`, `--amcl`, `--ndt` (`--ndt-map`: another map), `--ndt-ekf`, `--ndt-leads`, `--gps-off`, `--gps-fault` (stop, jump, drift), `--voxels`, `--kiss-icp`; reversing as the stack does, `--forward-only` the old way (no back-up: a car that doesn't fit where it stands stays stuck); `--tours straight`: the proving ground's straight road, scored by `straight_metrics.py`; `<tracker>+keep` (`replan_from:=path`, the default since 3 Dec), `<tracker>+car` (`replan_from:=car`), `<tracker>+flat` (`trajectory:=false reference:=path`), `<tracker>+line` (`map_correction:=slow`), `<tracker>+line+keep`, `<tracker>+snap` (`goal_snap:=line`); `--domain`: every run on one ROS domain), same routes | `measure controllers` |
| `lattice_primitives.py` | the State Lattice planner's primitives for our car, by Nav2's generator (`--check`: still right for `vehicle.yaml`?) | - (needs `pixi run get vendor`) |
| `heading_check.py` | the global EKF's heading (and place) against Ravensim's truth; `--stand 30`: after long waits | - (ros.sh --local) |
| `proving_ground.py` | the test ladder's world (29 Nov): one road, a station per rung, posts every 5 m, trees, parked cars, buildings, rung 5's painted cars and kerbs (for the cameras only, `painted.yaml`'s), into `aav_sim_models/worlds/proving_ground.sdf` and `worlds/proving_ground/` (kept in git; `--check`: current?); `STATIONS` holds each rung's start (no ROS, tested) | - |
| `road_world.py` | the road world (20 Dec): a two-way road, one lane each way, its lane map and lane layer, kerbs, lamps, trees and buildings, into `aav_sim_models/worlds/road.*` and `worlds/road/` (kept in git; `--check`: current?) (no ROS, tested) | - |
| `lot_world.py` | the lot world (20 Dec): an open lot round RUN ALL's area, for its picture, into `worlds/lot.sdf` and `worlds/lot/` (`--check`) (no ROS, tested) | - |
| `campus_world.py`, `campus_buildings.yaml` | Carleton from OpenStreetMap: a Ravensim world (SDF, a stop sign at each OSM stop; 49 buildings as photos show them: material, colour, storeys, roof, windows, from the facts file), its RavenTiles, one map of the whole campus (Nav2's PGM format), the lane map with its stop lines, the street lamps (`lamps.yaml` and the `lamps/` layer: OpenStreetMap's, drawn only by the views), and NDT's guessed map (tested without ROS) | `campus` |
| `map_current.py` | which campus tiles folder the car reads: lists `maps/campus/chunks-<n>/`, points the link `maps/campus/chunks` at an approved one, `--prune`, `--remove` (never the linked one), `--adopt` (the first move); the rules in `aav_description.tiles_link` (tested) | `map-current` |
| `campus_areas.py` | the campus in areas (each road between junctions, each lot) and which the recorded campus drives (`bags/*_campus*`, their GPS) have mapped; `--page` for the web page's Campus page, what each drive saw kept in `maps/campus/coverage.json`; each area's mark ✗ ◐ ⏳ ✓ (the map joiner); `--footprint AREA`, `--bake AREA` (slam env: `map-area`, then `tile-join` into a new folder) (its maths tested without ROS) | - (ros.sh: it reads the bags) |
| `ndt_map.py` | NDT's map of the test lot: drive the mapping route, or build from a bag, placed by a topic or a TUM file (`--poses-file`) (its maths without ROS) | `ndt-map` |
| `map_drive.py` | a map from a recorded drive, no ROS (the slam env): KISS-SLAM, the GPS fit, NDT's map, a 2D map, chunks, scores in Ravensim; `--merge` two drives or more, their 2D maps too (`docs/maps-from-drives.md`). The maths: `slam_map.py` | `map-drive` |
| `map_area.py` | one area's map from several drives, no ROS (the slam env): `map-drive` each, ICP onto the first, occupancy across passes (parked cars out, what one drive saw labelled `seen_in`), chunks, one report (TODO 259, 260). The maths: `passes.py` | `map-area` |
| `twin_world.py` | a Ravensim world from a labelled map (TODO 253): buildings, trees, poles, parked cars left out; `campus_world.py`'s meshes (its maths tested without ROS) | `twin-world` |
| `timing_test.py` | every topic's gaps and late messages, parked and driving | `measure timing` |
| `stream_check.py` | the camera stream (Rust, no model) end to end, without the car; CPU and memory of each program | `measure stream` |
| `sim_frames.py` | camera pictures of the sim's stop sign, for the detectors | - |
| `make_stop_sign.py` | the road world's stop-sign mesh and picture | - |
| `make_map.py` | a map (PGM + YAML, Nav2's format) from a short spec | - |

### Network

| Script | Does | Task |
|---|---|---|
| `doctor.py` | can this computer join the car's ROS network? OK, WARN, FIX | `doctor` |
| `net_map.sh`, `net_map.py` | every machine on this network, and the ROS domains heard | - |
| `bandwidth.py` | every topic's Hz, size and MB/s, biggest first | `measure bandwidth` |
| `cyclonedds.xml` | Cyclone DDS settings (`CYCLONEDDS_URI` in pixi.toml) | (every ROS task) |

### Downloads

Each lands outside git, checksum pinned where the script says.

| Script | Gets | Task |
|---|---|---|
| `get.sh` | picks one of the downloads below, or `all` | `get <what>` |
| `vendor.py` | ROS 2 and ros2-rust source into `vendor/` | `get vendor` |
| `get_models.sh` | RF-DETR Nano and YOLO11n into `models/` | `get models` |
| `get_mediamtx.sh` | MediaMTX into `vendor/mediamtx` | `get mediamtx` |
| `get_places.sh` | `ottawa.db` (places) into `maps/places/`, for the map window's search | `get places` |
| `get_street_map.sh` | Ottawa's vector tiles into `maps/streets/` | `get street-map` |
| `get_campus_osm.sh` | Carleton's OpenStreetMap data into `maps/osm/` | `get campus-osm` |
| `get_routes.sh` | Ottawa's OSM and Valhalla's graph into `maps/routes/` | `get routes` |
| `router.sh` | starts Valhalla on 127.0.0.1:8002 | `-e routes router` |

### Firmware helpers

| Script | Does | Task |
|---|---|---|
| `pico.sh` | our Rust Pico 2 boards: install probe-rs, build the UF2, flash through a probe | `pico <spine, wheel, sentinel> <tools, build, flash>` |
| `elf2uf2.py` | a Pico 2 program into a UF2 file | (pico.sh build) |
| `esp32.sh` | the ESP32 board's Rust: tools, build, flash, check, QEMU, the first check, the guided walk | `esp <tools, build, flash, first-check, walk, qemu-tools, qemu-check>` |
| `esp32_qemu.py` | the ESP32 firmware in QEMU: heartbeat, uplink, RC modes; `--idle` boots it and only records its log | (`esp qemu-check`, `esp first-check --qemu`) |
| `esp32_first_check.py` | after the first flash: reads the ESP32's log on the USB cable for 30 s (or `--file`), text or JSON, and prints PASS/FAIL per check, then SAFE TO GO ON or STOP. Only reads | `esp first-check [port]` |
| `esp32_walk.py` | walk me through it: the whole first flash (`docs/esp32-bench.md`), one step at a time, bold and spoken (`say`; `--quiet`): the copy of the C++, the build, the flash once `flash` is typed, the first check row by row, the checks on stands, the roll back; a record in `bench-logs/`. `--dry-run` runs nothing | `esp walk [port]` |
| `esp32_walk_steps.py` | its steps, answers and spoken sentences (no hardware: tested in `tests/`) | - |
| `legacy_firmware.sh` | today's C++ ESP32 firmware, with PlatformIO | `-e firmware legacy-esp32` |

### Data and analysis

| Script | Does | Task |
|---|---|---|
| `topic_load.py` | the numbers behind `measure bandwidth` (no ROS) | - |
| `stalls.py` | the numbers behind `measure timing` (no ROS) | - |
| `drive_metrics.py` | the numbers behind `measure controllers` (no ROS) | - |
| `frames_ready.py` | before `measure controllers` sends its first goal: `map -> odom -> base_link` and the local odometry heard and fresh, as a follower needs (no ROS); `CarReady`: those, the sensor watchdog's lock off and the navigator up, for 5 s (`virtual_goal.py`) | - |
| `virtual_goal.py` | one virtual car one goal, once, when `CarReady` says so; prints how it ended (`virtualcars --goal`); `--route NAME --start-at K`: round the route until stopped, each next goal when the last is reached, a failed one once more then skipped, STUCK after 60 s under 1 m (`virtualcars --loop`) | - (ros.sh --local) |
| `campus_routes.py`, `campus_routes.yaml` | the virtual cars' routes round the campus (ring: University Drive, the roundabout, Campus Avenue; north: lot P4 to the roundabout and back), each a loop of goals with its starts; the cars' routes in turn, the tour (retry once, skip, laps), stuck, each car's numbers from its logs (no ROS, tested) | - |
| `straight_metrics.py` | the straight tour's numbers: the start swing, the steady wander, the steering's rate, the recovery from 1 m off (no ROS) | - |
| `lane_score.py` | the numbers behind lane keeping (`measure lane` went with the lane followers, 19 Nov, TODO 264); run alone on `measure controllers`' `results.json`: did each run keep right, by the lane map (off centre, in the lane, over the left line and how often, past the kerb); `--lanemap <tiles>`: by the lane layer (`lanemap-json`) | - |
| `scorecard.py` | the numbers behind `score_drive.py` (no ROS) | - |
| `stand_stills.py` | the stand-stills in a sim-check drive, and which a stop line asked for: `--plan-around` counts a stop at the line only past its 2 s dwell (no ROS, tested) | - |
| `tight_turn.py` | the numbers behind `sim-check --tight-turn`: the turn's speed from ego's own `curve_speed` and the same files, the curvature the car drove, the verdict (no ROS) | - |
| `slam_map.py` | the numbers behind `map-drive`: poses flattened, the GPS fit, the 2D map, map errors, merging (no ROS) | - |
| `passes.py` | the numbers behind `map-area`: occupancy across passes, what is dynamic, what only one drive saw, the merged 2D map (numpy, no ROS) | - |
| `recording.py` | the numbers behind `record-drive`: what it records, GB an hour, the checks, the summary and its verdicts (no ROS) | - |
| `measure.sh` | picks one of the measurements below and runs it (the simulator ones `--local`) | `measure <controllers, timing, stream, atob, lane, bandwidth, onnx>` |
| `link_check.py` | did the Motor Pi's frames reach the ESP32? A bag (or the live topics) against the ESP32's status lines: PASS, FAIL, NOT TESTED (its maths without ROS) | `link-check` |
| `atob_score.py` | scores A-to-B runs (bag or CSV): speed up, hold, stop on B; EKF vs truth or tape | `measure atob` |
| `can_load.py` | the CAN bus load from `firmware/can/aav.dbc` | - |
| `compare_detectors.py` | YOLO11, YOLO26 and RF-DETR on the same pictures | - |
| `export_model.py` | a detector to Core ML (Mac) or ONNX (Orin, and the Rust detector) | - (`pixi run -e ml python3 tools/export_model.py --format coreml`) |
| `export_dfine.py` | D-FINE (official repo, COCO N or S) to ONNX, and the model alone to Core ML (`--coreml`) | - (`pixi run -e ml python3 tools/export_dfine.py`) |
| `onnx_measure.py` | every ONNX model in `models/` (the detector, the learned lane finder; their FP16 twins): Core ML against the CPU and PyTorch, its share of the graph, what fell back, ms; PASS/WARN/FAIL, `--json` ([ONNX](../docs/onnx.md)) | `measure onnx` |
| `lane_data.py` | the learned lane finder's pictures (Ravensim, `sim_cameras --poses`) and labels from the lane map (`--lanemap`: the worlds' lane layers), into `models/lane-data/` (its maths without ROS, tested) | - (`pixi run -e ml python3 tools/lane_data.py`) |
| `lane_train.py` | trains the learned lane finder on those (PyTorch, `mps`), scores it on held-out pictures, exports `models/lane-ufld.onnx` and its FP16 twin | - (`pixi run -e ml python3 tools/lane_train.py`) |
| `label_drive.py` | labels after a drive (TODO 252): OWLv2's boxes onto the lidar points, into `labels.yaml`; `--sim-drive` makes a drive from Ravensim; scored against its truth. The maths: `label_core.py` (no ROS, tested) | `label-drive` (ml env) |
| `label_train.py` | our small point segmenter from the reviewed labels: mps, held-out scores, ONNX on the CPU and Core ML | `label-train` (ml env) |
| `onnx_check.py` | the ONNX detector's boxes against PyTorch's, and each runtime's ms a picture (`--time`); `--write-fixtures` for `detector-core`'s tests ([ONNX](../docs/onnx.md)) | - (`pixi run -e ml python3 tools/onnx_check.py`) |
| `step_plots.py` | the actuator tests' runs as graphs, one per test: asked, ego, the car (speed, steering, pedals), the IMU (smoothed), the distance; several sessions drawn over each other, the sim's and the car's (car day 21 Nov) | - |
| `sim_moves.py` | two baseline moves against a running sim, logged as the actuator tests log: `pedal` (the stick through ego's pedal, to reverse) and `three` (3 m and stop, the scripted drive) | - (ros.sh --local) |
| `vehicle_model.py` | the car's linear model: poles, steps, margins | - |
| `state_space_demo.py` | the state-space teaching example | - |
| `measure_map.py` | the measuring map: tape route, pictures, readings into `vehicle.yaml`; `--check`: T6.1's done-test, two people's readings against `vehicle.yaml`, 2 cm and 2° (no ROS) | - |
| `ekf_views.py`, `ekf_views.yaml` | the saved views of both EKFs (T6.1): from a bag, the checks (yaw rate, speed, wheels, frames: PASS, FAIL, N/A) and an `.npz`; `ekf_views_rerun.py` (rerun env) draws it in Rerun with the saved layout. The maths: `ekf_views_core.py` (no ROS, tested) | - (ros.sh) |

### MCP server

| Script | Does | Task |
|---|---|---|
| `mcp_server.py` | the read-only MCP server: docs, contract, live graph (`docs/mcp.md`) | `-e mcp mcp` |
| `mcp_parts.py` | its parts that need neither ROS nor MCP | - |

### Mailer

| Script | Does | Task |
|---|---|---|
| `progress_mail.py` | emails Ben a progress page. **Ben's own sessions only** | - |

## Invariants

- **Stand-ins stay local.** turtle, sim, virtualcar, virtualcars, bench, view, demo, ravensim, dry-run, jacks, barrier-watch, nightly, run-all, hard-stop, showcase, profile, latency, perception, robot, drone and their checks run through
  `tools/ros.sh --local`; so do `hw-panel`, `sim-cameras --ros` and the simulator measurements, inside `screen.sh`
  and `measure.sh`. `test.sh` checks the list; give any new stand-in task the same.
  **Named exceptions:** `crowd --world SUBNET` and `world-record --subnet` reach the network, but only the world
  domain 101 (bodies and peer notes), never a car's own domain; without it, each stays
  on this computer like the rest.
- **A family's script lists its choices** when run with no word or a wrong one, and
  exits 2 (`clear.sh`, `get.sh`, `measure.sh`, `pico.sh`, `screen.sh`, `esp32.sh`).
- `actuator_test.sh`, `drive_to_point.sh`: only `--sim` stays local. On the car they ask you to
  type a word first. `actuator_test` caps its own speed (1 m/s; 0.3 m/s on `--stands`);
  `drive_to_point.sh` has no cap of its own and relies on ego's `max_speed` (1 m/s by default).
- **Portable for Macs**: bash 3.2, no GNU-only flags, no Linux-only serial speeds.
- **Our ROS packages from source.** A tool that imports one (`aav_description`...) with
  no build imports `_source_tree` first (`from _source_tree import ROOT`): its list says
  which packages. A tool needs no path line for its neighbours in `tools/`, and a test
  none at all: `tests/conftest.py` sets the path once.
- **Logic without ROS** (`topic_load.py`, `stalls.py`, `drive_metrics.py`, `scorecard.py`, `mcp_parts.py`)
  has its own tests in `tools/tests/`.
- **`mcp_server.py` only reads**: no call that writes to ROS, no file outside git
  (`tests/test_mcp_parts.py`).
- **`progress_mail.py` is Ben's**: only Ben sends email. Helping anyone else, don't
  send, set up or queue mail; write the update in the repo.
- **No secrets in git.** Car logins live in the Mac's Keychain (`keychain_askpass.sh`);
  mail settings in `~/.config/aav/mail.env`; the legacy firmware's WiFi in its untracked
  `secrets.h`.
- Surveys and checks change nothing: `car_listen.sh` never opens a port (that can reset
  an ESP32), `machine_survey.sh`, `net_map.py`, `doctor.py`, `car_day_check.py` only read.
- Each test run on a shared machine: its own `ROS_DOMAIN_ID` (at most 232), and stop it
  by process group, never `pkill` by node name.
- A new `pixi run` task gets a row in README.md's "Every command".

## Side Effects

| Scripts | Touch |
|---|---|
| checks, sim, stand-ins | start ROS and Ravensim processes on this computer |
| `actuator_test.sh`, `drive_to_point.sh` without `--sim`; `keyboard.sh` without `--sim` or `--local` | **move the real car** |
| `replay_commands.sh` (always: it has no `--sim`) | **moves whatever shares the ROS domain**: on the car's network, the car |
| `get.sh`, `get_*.sh`, `vendor.py`, `car_kit.sh` | download into `vendor/` (`car_kit.sh` caches in `vendor/car-kit-cache`), `models/`, `maps/`, `car-kit/` |
| `car_day_build.sh` | writes `car-day/esp32/` and `docs/html/` |
| `build_docs.py`, `graph_picture.py`, `teach_figures.py`, `control_figures.py`, `vehicle_model.py`, `state_space_demo.py`, `measure_map.py` | write `docs/html/` (not in git), `docs/img/` (`measure_map.py` also its table in `docs/measure-the-car.md`) |
| `make_stop_sign.py`, `make_map.py` | write the stop sign's files in `ros/sim/aav_sim_models/models/`; a map's PGM and YAML |
| `map_drive.py` | writes `<drive>/map/` (or `--out`); runs `cargo` for the chunks |
| `map_area.py` | writes `maps/<area>/` (or `--out`), each drive's map in its `drives/`; runs `cargo` for the chunks |
| `label_drive.py`, `label_train.py`, `twin_world.py` | write `<drive>/labels/` and the map folder's `labels.yaml` (`--sim-drive`: a whole drive folder, running `sim_cameras` and `cargo` for `scan_poses`); `models/label-seg.*`; `maps/twins/<name>/` |
| `record.sh`, `record_drive.py` | write `bags/`; `record_drive.py` also runs `chronyc` over ssh (keys only) and, with `--sim`, Ravensim on this computer |
| `esp32.sh flash`, `esp32.sh walk` (once `flash` is typed), `pico.sh <board> flash`, `legacy_firmware.sh -t upload` | write a board's flash (bench only) |
| `esp32_walk.py` | writes `bench-logs/`: the record, the first check's log, the copy of the C++ (a secret inside) |
| `legacy_firmware.sh` | with no `src/secrets.h`, copies `secrets.h.example` there (placeholders, untracked) |
| `car_install.sh`, `car_screens_install.sh` | write `~/aav-jazzy`, `~/.config` on a car computer |
| `car_setup.sh --apply` | sudo: apt upgrades, chrony, udev, netplan, linger; `~/aav-backup`, `~/.config` on a car computer |
| `net_map.py`, `doctor.py`, surveys | ping, ssh, listen on the network; read only |
| `progress_mail.py` | sends email over SMTP |

## Verification

```sh
python3 -m pytest -q -p no:cacheprovider tools/tests   # the tools' own tests
tools/test.sh                                          # those, and everything else without ROS
pixi run test                                          # all of it, colcon tests too
```
