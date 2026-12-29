# ecolo-av: the AAV 2026–27 autonomy stack

Single code base for the Ecolo autonomous vehicle (SYSC 4907, Carleton University).
Goal for Gate 4 (26 Feb 2027): drive from GPS point A to B at 1 m/s and stop within 1 m.

**One stack, real or virtual:** the same software drives the real car and virtual cars in
a twin of Carleton's campus. ROS 2 Jazzy on the car's computers (the Jetson AGX Orin and
the Raspberry Pis); Pixi on Macs and other Linux machines. The current release is
[0.9](docs/release-0.9.md), the candidate for car day.

**New here? Start with [docs/first-day.md](docs/first-day.md).**
**Making a change? Read [CONTRIBUTING.md](CONTRIBUTING.md): fork, branch, pull request, merge queue.**

## The commands you want

Each is `pixi run <command>`, from this folder. Install first: [Your first day](#your-first-day).

| To | Command |
|---|---|
| build our code, then run every test | `pixi run build`, `pixi run test` |
| start a virtual car: the whole car on the campus, no windows | `pixi run virtualcar` |
| watch it: the 3D world, the lidar, the map | `pixi run ravensim` |
| the HUD and the map window, for whichever car runs | `pixi run screens` |
| several virtual cars, the world sim and one web page for all | `pixi run twin-demo` |
| the tests: the ladder, in a window or a browser | `pixi run ladder`, `pixi run tests-page` |
| the real car, one computer at a time | `pixi run car orin` (or `motor_pi`, `laptop`, `all`) |
| is this laptop ready for car day? | `pixi run car-day-check` |
| the docs, offline | `pixi run docs`, then open `docs/html/index.html` |

Every command, grouped: [Every command](#every-command), below.

## How it works

Everything flows one way, and each box talks to the next only through ROS topics, so any
box can be swapped for another that makes the same topics (a real sensor, a virtual one, a
new algorithm).

```text
 sensors ──▶ where am I ──▶ drivers propose ──▶ the mux picks one ──▶ ego ──▶ one backend
 lidar, GPS,  IMU, wheels,   navigation (ours,   locks: e-stop,        the car's   the real car (ESP32)
 IMU, wheels, GPS, NDT,      Rust), joystick,    watchdog, geofence    limits,     or Ravensim,
 cameras      two EKFs       RC, keyboard...                           Ackermann   a turtle
```

The parts by name (Ben, 9 Dec): seven on the car, two around it. Each has its own page.
New here? Read [How it fits](docs/how-it-fits.md), then the parts, then [Status](docs/status.md).

| Part | What it does |
|---|---|
| [RavenPerception](docs/arch-perception.md) | what's around the car: lidar, cameras, radar, lanes, the things tracker |
| [RavenPose](docs/arch-pose.md) | where the car is: IMU, wheels, GPS, NDT, the two EKFs |
| [RavenWorld](docs/arch-world.md) | the map: tiles (RavenTiles), lanes, maps from drives |
| [RavenPlan](docs/arch-plan.md) | what to do: the route, the rules (stop, yield, pass), the path and speed near the car |
| [RavenControl](docs/arch-control.md) | how to move: the MPC, then `ego`, the command point, turns it into steering, throttle and brake |
| [RavenSafety](docs/arch-safety.md) | keeps it safe, never swapped: the command mux and its locks, the sensor and output muxes, the watchdog, the stop zone |
| [RavenSpine](docs/arch-spine.md) | the hardware: the ESP32 firmware, the spine bridge, `aav.dbc` |
| [RavenBody](docs/arch-virtual.md) *(around the car)* | a virtual car's body kit: physics, virtual sensors (the program: Ravensim) |
| [RavenView](docs/arch-view.md) *(around the car)* | every screen: the web page, the HUD, the map |

The real car is ego + RavenSpine; a virtual car is ego + RavenBody, with the same stack
above ([The real car = the virtual car](docs/arch-real-and-virtual.md)). Many cars can
share one world, real and virtual, each on its own ROS network: a car sees the others only
through its own sensors ([One world: peers and maps](docs/arch-one-world.md)). The ideas
behind it: [How self-driving works](docs/how-self-driving-works.md).

## The pages people ask for

Every page is in [`docs/`](docs/). The ones people ask for most:

| Page | What it's for |
|---|---|
| [Team tasks](docs/team-tasks.md) | tracks to own and task cards for everyone: what hasn't been tested yet, how to test it, the exact steps |
| [Release 0.9](docs/release-0.9.md) | the current release, the candidate for car day: what's new since 0.5, the tests, what's left ([0.5](docs/release-0.5.md), the last one) |
| [Status](docs/status.md) | what works, where and when it last ran, and what's next |
| [The plan](docs/plan.md) | what's left to build, in order, by the gates |
| [Features](docs/features.md) | what the software does, why, and who built it |
| [Git](docs/git.md) | worktrees, conflicts during a rebase, handy commands; the flow is in [CONTRIBUTING.md](CONTRIBUTING.md) |
| [Car day](docs/car-day.md) | the runbook at the car: `pixi run car-day-build`, then `pixi run car-day-check` until it says 0 missing |
| [Every test](docs/tests.md) | every test, in order: simulator, bench, stands, lot, the whole drive |
| [Measure the car](docs/measure-the-car.md) | the sheet for whoever measures the car |
| [Bottom-up](docs/start-up.md) | each layer from the device up, start-up, and testing each layer |
| [Sim and the car](docs/history/sim-and-car.md), [Full simulation](docs/history/full-simulation.md) | what's simulated, what's real, and what's missing |
| [Maps and position](docs/maps-and-position.md), [A to B](docs/a-to-b.md) | the EKFs and OpenStreetMap; driving from A to B |
| [Perception options](docs/history/perception-and-hud-map.md) | which model for which job, the lidar, a map on the HUD |

## Read the docs

Read the docs at **<https://aav-2025-2026.github.io/ecolo-av/>**: short pages with pictures, built from
`main` on every push.

| To share | Page | PDF |
|---|---|---|
| What we built, on one page | [What we built](docs/what-we-built.md) | [aav-what-we-built.pdf](https://aav-2025-2026.github.io/ecolo-av/html/aav-what-we-built.pdf) |
| Testing and using the car: every address, the ladder from a Mac to the road, hardware in the loop, debugging | [Try the car](docs/try-the-car.md) | [aav-try-the-car.pdf](https://aav-2025-2026.github.io/ecolo-av/html/aav-try-the-car.pdf) |
| Every page in one | [Start here](docs/index.md) | [aav-docs.pdf](https://aav-2025-2026.github.io/ecolo-av/html/aav-docs.pdf) |

Offline (car day, no network): run `pixi run docs`, then open **`docs/html/index.html`**
in a browser; the PDFs land beside it. Nothing in `docs/html/` is in git: edit the
Markdown in `docs/` only ([how the site is built](docs/infrastructure.md#the-docs-pages-and-pdfs)).

## Your first day

New to the team? Do these in order, on a Mac or on Linux.
[Your first day](docs/first-day.md) walks through each step, with what you should see.

| # | Do this | How long |
|---|---|---|
| 1 | Mac only: `xcode-select --install` | a few minutes, once |
| 2 | Install Pixi: the `curl` line below, then open a new terminal | under a minute, once |
| 3 | Get the code: fork `AAV-2025-2026/ecolo-av` on GitHub, then clone your fork ([CONTRIBUTING.md](CONTRIBUTING.md)) | a minute |
| 4 | `pixi install` | the first time, a few minutes: about 7 GB |
| 5 | `pixi run build`, then `pixi run test` | a few minutes the first time |
| 6 | `pixi run turtle`, or `pixi run virtualcar` | ready |

The same steps, as commands:

```bash
xcode-select --install                        # 1. Mac only: Apple's git and compiler
curl -fsSL https://pixi.sh/install.sh | sh    # 2. Pixi; then open a new terminal
git clone git@github.com:<you>/ecolo-av.git ~/ecolo-av && cd ~/ecolo-av   # 3. your fork
git remote add upstream git@github.com:AAV-2025-2026/ecolo-av.git       #    the team's repo
pixi install                                  # 4. ROS 2 Jazzy and every dependency
pixi run build && pixi run test               # 5. our packages, then every test
pixi run turtle                               # 6. terminal 1: a turtle that steers like the car
pixi run keyboard --local                     #    terminal 2: hold i to drive, u or o to turn
```

When something fails: [Your first day](docs/first-day.md#when-something-doesnt-work).

Then pick a track and a card: [Team tasks](docs/team-tasks.md).

## Set things up (once)

After [Your first day](#your-first-day), add only the parts you need:

| To use | Run once | More |
|---|---|---|
| The object detector (RF-DETR, YOLO) | `pixi run get models` | [Perception](docs/perception.md) |
| The map window's street map and place search | `pixi run get street-map`, `pixi run get places` | [HUD](docs/hud.md) |
| Street routes (Valhalla) | `pixi run get routes` | [Street routes](docs/routes.md) |
| Maps from recorded drives (KISS-SLAM, `map-drive`, `map-area`) | `pixi install --locked -e slam` (x86_64 Linux, Apple-silicon Macs: not the car) | [Maps from drives](docs/maps-from-drives.md) |
| The camera stream check | `pixi run get mediamtx` | [Camera pipeline](docs/camera-pipeline.md) |
| The campus world, from OpenStreetMap | `pixi run get campus-osm` | [Campus](docs/campus.md) |
| Flashing a Pico 2 with a debug probe | `pixi run pico spine tools` | [Rust firmware](docs/rust-firmware.md) |
| The Rust ESP32 firmware | `pixi run esp tools`, and `pixi run esp qemu-tools` for the QEMU check | [ESP32 first flash](docs/esp32-bench.md) |
| ROS 2 and rclrs source, to look things up | `pixi run get vendor` (560 MB) | `vendor/README.md` |
| A Mac on the car's network | `pixi run doctor`, then do what it says | [Your Mac](docs/mac.md) |
| The views' pretty sky (WebGPU) from the Orin over HTTPS | `pixi run tls --install` (with the team's `rootCA.pem` in `~/.config/aav/tls/`) | [Try the car](docs/try-the-car.md#the-views-pretty-sky-https) |
| The views' browser check | `pixi run -e webviews playwright install chromium` | [aav_web_views](ros/view/aav_web_views/README.md) |
| The car's computers (offline, no sudo) | `pixi run car-kit`, copy `car-kit/` to a USB stick | [From a USB stick](docs/car-install.md) |
| Claude Code | start it in this folder: `CLAUDE.md` and the read-only MCP server (`.mcp.json`) load by themselves | [AI apps](docs/mcp.md) |
| Designs with the Elephant-Goldfish plugin | `claude plugin marketplace add google/elephant-goldfish-model && claude plugin install egm@egm` | `CLAUDE.md`, "Elephant-Goldfish" |

## Every command

New here? [Team tasks](docs/team-tasks.md) walks you through the commands a job needs.
Each one is `pixi run <command>`, from this folder. "This computer only" means it never
reaches a real car on the same network. A family is one command and a word after it
(`pixi run get models`): run it with no word and it lists its choices. The full list:
`pixi task list`.

### The four commands

For every day (Ben, 25 and 26 Nov; [the plan](docs/wrap-up.md#3-the-commands-71-today-four-for-every-day)).
The rest are below, grouped by which of these they belong to.

```text
pixi run virtualcar  ──▶  everything the car provides, no windows (Carleton's campus)
   pixi run ravensim      the world view: watch it          ┐
   pixi run screens       the HUD and the map (F2: hardware) ├ all on the same map
   pixi run ladder        the tests window                  ┘
```

| Want to | Command | What it does |
|---|---|---|
| Start a virtual car | `virtualcar` | **Run it again, in another terminal, for another car** (four at most): its own room, name and web page, in the same world, and they see each other. **The Garage** opens in the browser (<http://127.0.0.1:8770>): each car's world and sensors in dropdowns. Everything the car provides, and no windows: Ravensim's physics and sensors on Carleton's campus (`setup:=car`: `world:=campus`, the street map's own place), the ESP32 stand-in, the Motor Pi's bridge, the Orin's whole stack (localization, the stop-sign detector, planning, behaviour), the battery. Every topic the car has (`pixi run check virtual`), driven by our own stack. A switch by hand wins: `virtualcar world:=road`, `virtualcar perception:=false`, `stack:=best`. With no GPU: `tools/software_gl.sh pixi run virtualcar`. Its cameras draw pretty on a GPU (grass blades) and, from 25 Nov to 6 Jan, Christmas: `season:=none` or `graphics:=simple` turn them off; every test pins both ([defaults](docs/own-simulator.md#what-the-defaults-are-and-what-tests-pin-29-nov)). This computer only |
| See the digital twin, all at once | `twin-demo` | virtual cars (the MPC in each) drive round the campus's routes until stopped, meeting at the junctions; the world sim watches them; the browser opens one page for every car (`127.0.0.1:8790/#views`: pick a car at the top, the views and every tab follow it) and each car's own page (`:8781`...). `--cars N` (2; up to 4), `--once` (each to its goal spot once), `--cameras`, other followers by name. Builds the browser views the first time. This computer only |
| Start virtual cars side by side | `virtualcars` | `virtualcars mpc mpc`: one whole car per follower (the digital twin, step 5), each on its own free ROS domain in 61-80 with its own car file, colour and web page (`127.0.0.1:8780 + n`), at real time, 5 m apart on the campus, each started once the one before is ready; `--goal X,Y,YAW` (a spot each, once); `--loop` (round `tools/campus_routes.yaml`'s routes until stopped, each car at its own start; `--route ring,north`); `--no-cameras` (lighter), `--world`, `--gap`; a `name:=value` goes to every car. Each car shares its body on the world domain and places the others in its own Ravensim (`world_peer:=true`), so they see and brake for each other; `pixi run world` only watches. At most 4. This computer only |
| A crowd for the virtual cars | `crowd` | `crowd s-course-walker`: a course's `people:` walk on the world domain (the peer-to-peer world; `--cones` its cones too), or `crowd --person X,Y` one person standing on the map. Cars with `world_peer:=true` see them; one with `virtual_things:=true` stops for them. This computer only, unless `--world SUBNET` (the world domain only) |
| Record the world domain | `world-record` | every peer's bodies and notes (`/world/bodies`, `/world/peers`) into `bags/world-<time>`; only listens. This computer only, unless `--subnet` (the world domain only) |
| Drive a test course | `course` | `course s-course`: one virtual car drives an S of cones laid on parking lot P5 (`tools/courses/`), one gate at a time, and is scored: every gate in order, no cone touched, inside the area, stopped at the end. `--follower mpc`, `--in-the-way` (an extra cone to go round), `--blocked` (must not pass). Alone: the courses there are. This computer only; never the real car |
| RUN ALL on a virtual car with hidden numbers | `run-all` | Ravensim plays the real car with its own actuators (`--hidden`) and springs (`--springs`); the steering test and the springs' drive 3 times each, recorded; `car-fit check` must find the steering's and the brake's lags and the body's pitch and roll, taken into a copy of `vehicle.yaml` in the run's folder; hidden against found printed. Straight through in a lot's area (`--area 60x36`, `--course`, `--plan-only`): each test planned to fit with room to stop, shortened or skipped, the car driving itself to each start. This computer only |
| Watch what 0.8 can do | `showcase` | a guided tour in Ravensim, one scene after another, each with its caption and its result: the car in its lane on University Drive, round a box, waiting behind a car that stops, waiting for cross traffic, a person in the lane (waits, then passes slowly and wide), parked cars with one coming (waits for the gap), a hard stop with the level body, RUN ALL in a lot, the Lab's checklist. The developer window on each scene; the Lab's page in the browser. Enter = next scene, `p` = pause, Ctrl-C stops everything; `--list`, `--scene 5`, `--only 2 3`, `--headless` (PASS or FAIL a scene). About 17 min for all nine (1-4 min a scene). This computer only |
| Driving scores, every night | `nightly` | s-course, s-course-walker and the parked car, 3 runs each, one at a time on a quiet computer (load under 6); one row a run into `~/aav-tests/nightly/scores.csv` and the graph `scores.png`. Scores, not gates: never fails. `--runs 1`, `--tests parked-car`, `--graph`. Every night on a Mac: [docs/nightly.md](docs/nightly.md). This computer only |
| Find the heavy programs | `profile` | one test course in the simulator (`profile s-course-walker`: another; `--launch watch:=true`: a switch for the run), every program's CPU % and memory each second; the table, the heaviest first, into `~/aav-tests/profile/<time>-<course>/profile.md`, the top 3 printed. One at a time on a quiet computer. This computer only |
| Find where the delay builds up | `latency` | a post appears 8 m ahead of the rolling virtual car: when the lidar, the cubes, the local costmap, the plan, ego's steering and the car first show it (sim time); the table into `~/aav-tests/latency/`. `--runs 3`: the medians; `--ahead 6`. This computer only |
| Score what the car sees | `perception` | the car drives past parked cars, people and cones in the simulator, cameras on (`tools/courses/perception.yaml`); for each kind: found, kept, first seen at, metres off, named right; and the things made up. `--runs 3`; `--score DIR` again without a drive. This computer only |
| Every old run into the results store | `results-import` | the test tools' old folders under `~/aav-tests` (nightly, profile, latency, perception, hard stop, the ladder), RUN ALL's and criterion's last run into `~/aav-tests/results/<computer>.jsonl`, the one store the Tests tab reads; each tool now adds its own run there itself. `--dry-run` prints. No ROS |
| Time the hot paths | `benchmark` | criterion on one voxel-map cloud, an NDT match, the costmap's updates, the planner's legs and an MPC tick (a post beside it too); each run compared with the last ("regressed", "improved"). `benchmark mpc`: one; `benchmark --flame`: each one's flame graph instead (samply, into `~/aav-tests/flame/`; `samply load FILE` opens it). On a quiet computer, alone. No ROS |
| Watch it | `ravensim` | the world view (Bevy), live on the virtual car running here, on its world's own maps: the scene, the lidar, the map, the console. It starts no simulator. A click sends a goal, only while every sensor says SIM; `--screenshot FILE` |
| Start the real car | `car` | `car orin` (or `motor_pi`, `laptop`, `all`) |
| Open the screens | `screens` | the HUD and the map window (F2: its hardware page; its LADDER tab is the test bench), for whichever car runs: it asks `/system/source`, or say `--sim` or `--car`. For the real car the world view too, listen only (no HUD: its heartbeat is the car screen's); the virtual car's world view is `ravensim`. `--only world`, `hud` or `map`; `--print`; Ctrl-C stops them all |
| Run the tests | `ladder` | the tests window: the ten rungs, the simulator and the car side by side, a rung's **Run** and **Stop**, its answer (`--pretend`: sample data). With a word after it, the text tool: `ladder table`, `ladder all --sim` (the full suite on the virtual car, one report), `ladder next`, `ladder run 1`, `ladder report 1 --open`, `ladder run code`, `ladder record 1 pass --car`. It never moves the car ([Proving it](docs/proving-it.md)) |

### Build and keep the code right

| Command | What it does |
|---|---|
| `build` | compiles our ROS packages |
| `test` | every test and the style check, on this computer only |
| `lint` | checks our Python against ROS's style rules |
| `hard-stop` | A hard stop in Ravensim, scored: does the level body follow the body's real sway, and does the voxel map put cubes on the empty road while the car pitches? Springs and the level body on; each live stop replayed 64 times with fresh gyro noise, judged on the mean of the stops' means with its uncertainty (`--runs N`, 3 by default); a verdict line and `hard_stop.json` in `~/aav-tests/hard-stop/`. This computer only |
| `like-ci` | `tools/test.sh` as GitHub's CI sees the repo: a clean checkout of the last commit, no `models/` or `maps/`, so a test that needs a file git doesn't have fails here first. Commit first; about half an hour the first time |
| `rust-lint` | Clippy, Rust's linter, on every Rust program, the ROS nodes and windows too; after `build`. Half an hour the first time, then about a minute |
| `docs` | builds the web pages and the PDFs into `docs/html/` (not in git), for reading offline; the published copy is <https://aav-2025-2026.github.io/ecolo-av/> |

### Start the virtual car: the others (this computer only)

"Old name" means it still works for a while, then goes: use the new one.

| Command | What it does |
|---|---|
| `demo` | old name: use `sim` and `screens`. The simulator in the test lot, the nav screen, the HUD and the map window; `--debug`, `--fullscreen` |
| `dry-run` | old name: use `sim`, `screens` and `ladder`. Ravensim, its picture and the test ladder's window attached to it; `--panel`, `--debug`. Ctrl-C stops everything ([Proving it](docs/proving-it.md#the-dry-run-pixi-run-dry-run)) |
| `sim-cameras` | Ravensim's cameras (Bevy, offscreen) on their own: the timing check; `--ros` publishes the car's camera topics. `sim` starts them itself |
| `turtle` | turtlesim plays the car |
| `bench` | the real car's software, with stand-ins for the hardware |
| `cam-check` | the camera and the detector live: boxes, names, pictures a second and ms on <http://localhost:8791>; `--camera 1` a USB camera; the camera closes when it stops ([The Lab on the Mac](docs/lab-on-the-mac.md#the-camera-alone-pixi-run-cam-check)) |
| `lab-mac` | the Lab on a Mac, no Orin: the real lidar on the Ethernet, a USB camera (`camera:=1`), the Lab page (record, bake, Monitor) and the Bench on <http://localhost:8780>; nothing drives ([The Lab on the Mac](docs/lab-on-the-mac.md)) |
| `rc-pad` | the RC's rules without the car: a PS4 gamepad as the FS-i6X (left stick the pedal, right stick stop, give and steering, R1 the mode switch, L1 held the radio lost), through the firmware's own RC logic, driving `spine_sim`'s model car. `mode_start:=low` starts in normal |
| `pick` | a menu of the sim's switches (who steers, where-am-I, speed loop): prints the command, saves it, runs it; `pick last` runs it again ([Switches](docs/switches.md)) |
| `keyboard` | drive from the keyboard, in a second terminal: `keyboard --local` with `turtle` or `bench`, `keyboard --sim` with `sim`. With no flag it drives whatever shares the ROS domain: on the car's network, the car |
| `drive-to-point` | drive to one point and stop smoothly: `drive-to-point --sim --ahead 20` |
| `ghost` | a pretend person only navigation sees, to test stopping: `ghost ahead 10`, `ghost off` ([Ghost obstacles](docs/ghost-obstacles.md)) |
| `sim-fault` | make a simulated sensor fail on purpose: `sim-fault gps stop`, then `sim-fault gps ok` |
| `jacks` | put Ravensim's car on stands or back on the ground, next to `pixi run virtualcar`: `jacks up --sim`, `jacks down --sim` (refused while the wheels spin), `jacks status --sim` ([docs](docs/actuator-tests.md#the-simulated-car-on-stands-pixi-run-jacks)) |
| `drone` | RavenBody's sample drone (a URDF quad) alone in Ravensim from its vehicle file: takes off to 3 m, holds, flies 15 m, lands, PASS or FAIL; its body on the world domain; `--watch` opens the world sim to see it fly; `--land`: it finds a printed marker with its own camera and lands on it (`--wind 4,0,0 --gusts 1`: in wind); `--mission 'takeoff 5; goto 10 10; land'`; `--hold` ([join the world](docs/join-the-world.md)) |
| `robot` | RavenBody's sample robot (a URDF, a differential drive) alone in Ravensim from its vehicle file: drives a square, PASS or FAIL; `--hold` then drive it yourself on `/control/sim/cmd_vel`; `--car-file F` another vehicle file ([join the world](docs/join-the-world.md)) |
| `barrier-watch` | watch the MPC's barriers in Ravensim: one drive past a ghost with the barrier; `--speed 3`, `--offset 0.4`, `--headless` ([Barriers](ros/control/aav_mpc/README.md#barriers)) |

### Open the screens: one at a time

Add `--demo` to `hud`, `map`, `debug-hud` or `hw-panel` for pretend data: no ROS, no car, no build.

| Command | What it does |
|---|---|
| `hud` | the in-car screen (`fullscreen:=true`); `screens` opens it |
| `map` | the big screen's map window, with its hardware page (F2); `screens` opens it |
| `dev-window` | the world view (Bevy): pretend data; `--live` beside `sim`; `--watch` listens only; `screens` opens it |
| `debug-hud` | old name: use `screens` (the world view has its pages). The debug screen: the lidar's cubes, the localizers, every sensor |
| `hw-panel` | old name: use `map` (F2, the hardware page). The hardware panel: every sensor's number, and simple buttons (hold Space to drive) for Ravensim or the bench (this computer only) |
| `nav-view` | old name: use `screens --only world`. The world view's map panel alone in a small window ([what replaced RViz](docs/hud.md#rviz-and-ours)) |
| `world` | the world sim (Bevy, the digital twin): every car on one campus, each in its colour with its name and domain; attach to one for its lidar, voxels and follow camera. Watches the real car (42, no publishers), virtual cars (61-80, this computer only) and the world domain (101: people, cones, peers' cars; it places nothing); `--domains 61,62`, `--world off`, `--attach NAME`, `--pretend` (no ROS) |
| `web-views` | the views in a browser (the digital twin, step 8; screens in the browser, step 1): builds the Bevy app twice, WebGPU (Bevy's Atmosphere) and WebGL2 (the fallback), into `ros/view/aav_web_views/dist/` (not in git: the loader, `manifest.json`, hashed folders, `.br` and `.gz`), which `aav_web --views` serves as the web page's Views tab; `--gpu webgl2` only the fallback; `--to-orin [HOST]` copies it to the Orin's `~/aav/web-views/` (Bevy is never compiled on the car). Its own environment (`webviews`: Rust's wasm32 target, wasm-bindgen, wasm-opt, brotli, mkcert, Playwright) installs on first use |
| `web-views-check` | opens the built views in headless Chromium (Playwright): which build the loader picks, its sky and frame rate, the console's errors; PASS or FAIL. `--serve` (dist/ on localhost) or `--url` a running `aav_web`; `--no-webgpu`, `--broken-webgpu`, `--expect webgl2`. Its Chromium once: `pixi run -e webviews playwright install chromium` |
| `tls` | the team's HTTPS certificate with mkcert, for `aav_web --tls-cert` (browsers give the views WebGPU only over HTTPS or on localhost): into `~/.config/aav/tls/` (never in git); `--install` trusts the team root on this Mac, `--to-orin [HOST]` copies it to the Orin, `--show` |
| `tests-page` | the test ladder in a browser, <http://127.0.0.1:8783/#tests>: the ten rungs, a rung's answer with its graphs, its **Run** and **Stop** in the simulator on this computer. `twin-demo`'s page shows the same tab, read only ([Proving it](docs/proving-it.md#the-same-in-a-browser-the-tests-tab)) |
| `ladder-window` | old name: use `ladder` (the same window) or `map`'s LADDER tab (the test bench). The tests screen (Bevy, no ROS): the ten rungs, a rung's **Run**, its answer; `--pretend` ([Proving it](docs/proving-it.md#the-tests-screen-pixi-run-ladder-window)) |
| `graph` | a live picture of the nodes and topics |

### Run the tests: what a rung runs, and the checks

| Command | What it does |
|---|---|
| `car-test` | rung 1's runner: phase A on stands, one command and one report: `car-test --stands` runs the preflight, every sensor, the steering, throttle on free wheels and the faults on purpose; `--sim` against its own Ravensim, `--sim --attach` against the one already running here, `--no-manual`, `--only` ([docs](docs/actuator-tests.md#car-test-the-whole-stands-test)). Phase B in a measured hallway: `car-test --hallway` (`--sim` a pretend hallway; `--analyse <session>`) ([docs](docs/actuator-tests.md#car-test-hallway-the-transfer-functions)) |
| `actuator-test` | the actuator tests, on stands and in a lot: `actuator-test --list`. The preflight on stands, every sensor checked: `actuator-test preflight --stands` |
| `check` | the running graph against the contract (a stand-in on this computer; `car` on the network): `check virtual` beside `virtualcar` (or `turtle`, `sim`, `road`, `spine`, `car`, `replay`, `bench`) |
| `drop-in` | is what's running a true drop-in? Each stream's rate and frame against the contract; only listens |
| `real-sensors` | a real lidar and camera on a virtual car: stand in front of them and it stops ([how](docs/real-sensors.md)); `real_lidar_height:=1.0`, `real_camera:=0` |
| `real-sensors-check` | the same without the sensors: a pretend Velodyne and a picture (`--person`, `--sign`) |
| `sim-check` | starts the road world headless and tests the whole graph in it, on our own stack (2 min); `--stack best` for the champions; with no GPU, `tools/software_gl.sh` in front |
| `bench-check` | starts bench mode and tests the whole graph: contract, drive, e-stops (2 min) |
| `measure` | `measure controllers`: the path followers on the same routes; `measure timing`: are messages on time?; `measure stream`: the camera stream end to end; `measure would <bag>`: where you and the computer differed, driven with ONLY TALKS on; `measure atob <bag>`: scores an A-to-B run; `measure where <bag> --marks <csv>`: how far off the wheels, GPS, the lidar's map and the mix are, against tape marks; `measure bandwidth`: every topic's MB/s; `measure onnx`: every ONNX model on the CPU and Core ML, PASS/WARN/FAIL (`--json`) |
| `allan` | the IMU's noise from a still recording (Betsi's tool, in Rust: `car-fit allan`): `allan <bag or .npz>` draws the six axes' Allan deviation and writes the white noise, bias instability and bias walk, and the recording's health (repeats counted, never dropped) ([docs](docs/imu-noise.md)) |
| `imu-still` | the IMU standing still (10 min, `--minutes N`), then its noise against Betsi's: same, noisier or quieter, and the Allan picture in the recording's `fit/allan/` (the Lab's IMU STANDING STILL from a terminal; [the Lab](docs/car-day.md#lab-the-lab-page-on-stands)) |
| `lab-sim` | a whole Lab session in Ravensim through the web page, on stands: the checklist top to bottom, the steering's hidden lag found, the IMU against Betsi's (`--minutes`, `--hidden`); this computer only ([the Lab](docs/car-day.md#lab-the-lab-page-on-stands)) |
| `link-check` | did the Motor Pi's frames reach the ESP32? `link-check <bag> --esp32 <file>`: PASS, FAIL or NOT TESTED; a parked car is never a PASS ([docs](docs/hardware-debug.md)) |

### At the car

| Command | What it does |
|---|---|
| `estop` | block every driver (the car brakes) |
| `arm` | a person lets the car drive: it starts not armed, and every frame to the pedals is a stop until then. `arm off` disarms. An e-stop, or the commands stopping, disarms too; `--sim`: a simulator on this computer only |
| `clear` | a person clears a latch: `clear estop`, `clear hand` (the car back to the computer after a person took the joystick), `clear gate` (the output mux's STOP), `clear geofence` (car back inside), `clear watchdog` (the sensor watchdog's faults); `--sim` after any of them: a simulator on this computer only |
| `calibrate-camera` | calibrate a streamed camera: `calibrate-camera board` prints the checkerboard |
| `doctor` | can this computer join the car's ROS network? Says what to fix |

### Maps and learning

| Command | What it does |
|---|---|
| `campus` | Carleton for the simulators, navigation and NDT, from OpenStreetMap, into `maps/campus/`, with a stop sign at each of OpenStreetMap's: the virtual car's world ([docs](docs/campus.md)) |
| `map-current` | which campus tiles folder the car reads: list `maps/campus/chunks-<n>/`, point the link at an approved one (undo a join), `--prune N`, `--remove` ([docs](docs/map-tiles.md#the-link-and-map-current)) |
| `campus-route` | directions on the campus, without ROS: `campus-route "Mackenzie Building"` (from P4), `--from`, `--waypoints`, `--list` ([docs](docs/routes.md#on-the-campus)) |
| `ndt-map` | NDT's map of the simulator's test lot: `drive` the mapping route headless, or `build` from a bag; into `maps/ndt/` |
| `play` | play a recorded drive's measurements, never its commands or its e-stop, on this computer only (`--also /perception`, `--list`) ([docs](docs/simulation.md#replay-a-recorded-drive)) |
| `record-drive` | record a mapping drive: every raw sensor at full rate, checked before, summarised after; `--sim` tests it in Ravensim ([docs](docs/recording.md)) |
| `map-drive` | a map from a recorded drive, no ROS: KISS-SLAM's path with its loop closures, NDT's map and a 2D map, in 64 m chunks, placed by the GPS; `--merge` two or more drives ([docs](docs/maps-from-drives.md)) |
| `map-area` | one area's map from several drives, offline: parked cars removed, what only one drive saw labelled `seen_in`; one `report.md` in `maps/<area>/` ([docs](docs/maps-from-drives.md#many-drives-of-one-area)) |
| `map-edit` | the map editor (Bevy, no ROS): line up, delete parked cars in a box, label, approve and save as a new folder; or look at map tiles: `pixi run map-edit maps/campus/chunks` ([docs](docs/map-editor.md), [tiles](docs/map-tiles.md)) |
| `label-drive` | (ml env) label what's around after a drive: OWLv2's boxes onto the lidar points, into `labels.yaml`; `--sim-drive` from Ravensim alone ([docs](docs/labelling.md)) |
| `label-train` | (ml env) our small point segmenter from the reviewed `labels.yaml` ([docs](docs/labelling.md)) |
| `twin-world` | a Ravensim world from a labelled map: then `pixi run virtualcar world:=maps/twins/<name>/twin.sdf` ([docs](docs/labelling.md#the-twin-todo-253)) |

### Before car day

| Command | What it does |
|---|---|
| `car-day-check` | is this laptop ready? Run it until it says 0 missing |
| `car-day-build` | builds what the laptop takes to the car (the ESP32 firmware, the C++ way back...) |
| `car-kit` | makes `car-kit/`, to install our Jazzy on the car's computers from a USB stick |
| `get` | downloads what git doesn't keep: `get vendor`, `models`, `mediamtx`, `places`, `street-map`, `campus-osm`, `routes`, or `all` |

### Firmware

Flashing writes a board: on the bench only.

| Command | What it does |
|---|---|
| `pico` | our Rust Pico 2 boards: `pico <spine, wheel or sentinel> <tools, build or flash>`. `build` makes the UF2 file to drag on; `flash` goes through a debug probe (`tools` installs probe-rs once) |
| `esp` | the Rust firmware for today's ESP32 board: `esp tools` (once), `esp build`, `esp flash`, `esp qemu-tools` (once), `esp qemu-check` (does it brake within 0.2 s when the heartbeat stops?), `esp first-check [port]` (right after a flash: SAFE TO GO ON or STOP; `--qemu` on the QEMU build), `esp walk [port]` (walks you through the whole first flash, one step at a time, shown and spoken; `--dry-run` runs nothing) |
| `espflash` | Espressif's flashing tool, as `esp tools` installed it: `espflash list-ports` (does this computer see a board?), `espflash board-info`, `espflash read-flash`, `espflash flash`. No port listed means the cable or adapter carries no data: nothing can flash until one shows |
| `-e firmware esptool` | Espressif's `esptool.py`, PlatformIO's copy: `-e firmware esptool --chip esp32 chip_id` |
| `-e firmware legacy-esp32` | builds today's C++ ESP32 firmware with PlatformIO (`-t upload` flashes it) |

### Perception, AI and maps

| Command | What it does |
|---|---|
| `detect` | the object detector on a picture or the cameras: `detect picture:=<file>` |
| `laptop-bench` | your laptop's own detector against bench mode |
| `talk` | tell the car what to do in plain English; a local model plans it (turtle, sim or bench only) |
| `-e mcp mcp`, `-e mcp drive-server` | the MCP servers for Claude: read-only, and the drive tools. Claude starts them |
| `-e routes router` | the street router on 127.0.0.1:8002 (needs `get routes`) |
| `-e rerun view-bag` | a recording in Rerun, a trial viewer for recordings: `view-bag bags/<drive>/<drive>_0.mcap` (TODO 197) |

### Without a task

Rare jobs and teaching tools are scripts you run yourself, such as
`pixi run python3 tools/vehicle_model.py`. [tools/README.md](tools/README.md) lists every
script and how to run it. Some you may want:

| Command | What it does |
|---|---|
| `pixi run python3 tools/vehicle_model.py` | the car as a linear model: poles, step responses, Bode margins |
| `pixi run python3 tools/state_space_demo.py` | the state-space primer's simulator |
| `pixi run python3 tools/ndt_demo.py` | NDT and ICP from above: the pictures in Learn: localization |
| `pixi run python3 tools/measure_map.py` | the measuring map: the tape route round the car, readings into `vehicle.yaml` |
| `pixi run python3 tools/lattice_primitives.py` | the State Lattice planner's moves for our car (`--check`: still right for `vehicle.yaml`?) |
| `pixi run tools/ros.sh --local python3 tools/heading_check.py` | the global EKF's heading against Ravensim's truth (this computer only) |
| `pixi run python3 tools/can_load.py` | how busy the CAN bus is, frame by frame |
| `pixi run bash tools/net_map.sh` | maps the network you're on: machines, ports, ROS domains. Read-only |
| `pixi run fastdds shm clean` | removes Fast DDS files left by ROS programs that died |

## What's where

| Folder | What's in it |
|---|---|
| [`ros/`](ros/README.md) | ROS 2 packages, one folder per part of the car: sensors, perception, pose, plan, control, safety, spine (the real car), inputs (people and scripts), sim, hud (the car's screens), view (screens from outside); bringup has the launch profiles and the car description; interfaces has the team's own message and action types |
| [`firmware/`](firmware/README.md) | the CAN contract (`can/aav.dbc`), the wheel encoder's UDP packet vectors (`udp/`), the spine's Rust logic and device drivers (`spine/`), and the inherited C++ firmware (`legacy/`) |
| [`tools/`](tools/README.md) | tests, keyboard, graph check, the network doctor, recording, the docs builder, the progress mailer, the MCP server for AI apps |
| `docs/` | the docs (markdown sources; `pixi run docs` builds the HTML into `docs/html/`, not in git), the topic contract, and the history |
| [`models/`](models/README.md) | the detector models: RF-DETR Nano (the default) and YOLO11n, downloaded by `pixi run get models`, and their exports (`.onnx`, `.mlpackage`). Not in git |
| [`vendor/`](vendor/README.md) | the ROS 2 and ros2-rust source, for looking things up (`pixi run get vendor`); also the downloaded tools: MediaMTX, PlatformIO, QEMU, `cargo-tools`, `esp`, `car-kit-cache`. Not ours, and not in git |
| `archive/` | the 2025-26 and 2024-25 teams' repos, as they were (in git), and our port of their Flutter HUD (`2026-27-flutter-hud/`, put away 25 Oct). Reference only: never build or fix them (`docs/older-code.md`) |
| `.github/` | the CI workflow (`workflows/test.yml`) and the pull request template |

Each folder's README follows the same shape (Overview, Interface, Invariants, Side
Effects, Verification), and links down to the next level.

## Global invariants

The rules every part keeps. The full list is in [CLAUDE.md](CLAUDE.md).

| Rule | What it means |
|---|---|
| Contracts first | topics: `docs/interfaces.yaml`; CAN: `firmware/can/aav.dbc`; car measurements: `vehicle.yaml`. Change the contract, then the code |
| One command path | drivers → twist_mux → ego → output mux → **exactly one** backend |
| Units and frames | REP-103 and REP-105: metres, radians, seconds; x forward, y left; positive steering = left |
| Topic names | `/<area>/<device or node>/<thing>` |
| Maths out of ROS | logic modules have no ROS imports and their own tests |
| Safety | the red button always stops the car; stale commands stop it; nothing clears an e-stop on its own; a person outranks the computer |
| Firmware owns the hardware | pins, I2C addresses and calibration stay in firmware; ROS never sees a pin |
| No secrets in git | write down where a secret is and its type, never its value |

## Global side effects

- **On the car**: moves the actuators (steering, brake, throttle) through CAN or the
  ESP32's UART; opens the sensors' serial, USB, UDP and RTSP ports.
- **Stand-ins** (turtle, sim, bench): stay on this computer (`tools/ros.sh --local`).
- **Downloads** go into `vendor/`, `models/`, `maps/` and `car-kit/`, all outside git, except `maps/osm/`: the campus's OpenStreetMap data, kept in git (19 Dec).

## System verification

- Run: `tools/test.sh` before every commit (no ROS needed).
- Run: `pixi run test` before every push (adds the build, `colcon test` and the style check).
- Run: `pixi run check <turtle|sim|road|spine|car|replay|bench>` against a running system.

## Status

Everything builds on Jazzy, on Linux and on Macs. The turtle, Ravensim (our own simulator;
Gazebo until 16 Nov) and bench mode (the whole car's software, with stand-ins for the hardware) all run.
Release 0.2 was 3 Nov; 0.3 (Ravensim, our own simulator, and our own costmap, planner, navigator
and smoother beside Nav2; ours since Nav2 went on 17 Nov) merged on 9 Nov. The car drove on 13 Nov with only the
localization update installed: the full suite isn't on the car yet. What works, what's
untested and what's next: [docs/status.md](docs/status.md).

Decisions and open questions (**Q1–Q34**) are in the team design doc, *AAV 2026–27
Autonomy Stack — Architecture & Plan* (a Claude Doc). Conventions are in
[CLAUDE.md](CLAUDE.md).

## Credits

| Who | What |
|---|---|
| The 2026-27 AAV capstone team | this design, the new code, and every decision: see [Decisions](docs/decisions.md) |
| The 2025-26 team (GitHub org `AAV-2025-2026`) | the ESP32 actuator firmware, the Pico 2 wheel encoder, the IMU driver, the radar driver and its clustering, lane keeping, the HUD app, and the steering geometry |
| The 2024-25 team (`Carleton-AAV-Capstone`) | the battery monitor, the camera calibrations, and the first YOLO stop-sign detector |
| Betsi | the IMU's noise by Allan deviation (T6.5): the method and the first tool (her Python until 19 Dec: `allan.py`, at the git tag `save/allan-python-2026-12-19`); ported to Rust in `car-fit`, which `pixi run allan` runs |
| Open-source projects | ROS 2 Jazzy, Nav2, robot_localization, twist_mux, imu_tools, Gazebo (until 16 Nov), RoboStack and Pixi, rclrs (ros2-rust), Bevy and raylib (the screens and Ravensim's cameras), KISS-ICP, Roboflow's RF-DETR (the car's object detector), Ultralytics YOLO, NVIDIA TensorRT, Apple's Core ML Tools, and Rust's embedded-hal, Catppuccin's colour palettes (the screens' themes, MIT) |

Everything we copied, ported or took an idea from (projects, papers, maps, tools), with its
licence: [Acknowledgements](docs/acknowledgements.md).

## Where the code came from

New code was written for this design. Code reused from the 2025-26 team (GitHub org
`AAV-2025-2026`) and the 2024-25 team (`Carleton-AAV-Capstone`) carries a
`PROVENANCE.md`: the source repository, branch and commit, plus every change since.
Credentials committed to those public repositories were not copied. They still need to
be rotated (Q34).
