# ecolo-av: the AAV 2026–27 autonomy stack

Single code base for the Ecolo autonomous vehicle (SYSC 4907, Carleton University).
Goal for Gate 4 (26 Feb 2027): drive from GPS point A to B at 1 m/s and stop within 1 m.

**One stack, real or virtual:** the same software drives the real car and virtual cars in
a twin of Carleton's campus. ROS 2 Jazzy on the car's computers (the Jetson AGX Orin and
the Raspberry Pis); Pixi on Macs and other Linux machines. The current release is
[0.5](docs/release-0.5.md).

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
 cameras      two EKFs       RC, keyboard...                           Ackermann   CARLA, a turtle
```

The parts by name (Ben, 9 Dec): seven on the car, two around it.

| Part | What it does |
|---|---|
| RavenPerception | what's around the car: lidar, cameras, radar, lanes, the things tracker |
| RavenPose | where the car is: IMU, wheels, GPS, NDT, the two EKFs |
| RavenWorld | the map: tiles, lanes, mapping |
| RavenPlan | what to do: the route, the rules (stop, yield, pass), the path and speed near the car |
| RavenControl | how to move: the MPC, then `ego` turns it into steering, throttle and brake |
| RavenSafety | keeps it safe, never swapped: the command mux, the safety filter, the locks, the watchdogs |
| RavenSpine | the hardware: the ESP32 firmware, the boards, CAN |
| RavenSim *(around the car)* | the truth for virtual cars: physics, virtual sensors |
| RavenView *(around the car)* | every screen: the web page, the HUD, the map |

Many cars can share one world, real and virtual, each on its own ROS network: a car sees
the others only through its own sensors. Each box in detail: [How it fits](docs/how-it-fits.md);
the ideas behind it: [How self-driving works](docs/how-self-driving-works.md).

## The pages people ask for

Every page is in [`docs/`](docs/). The ones people ask for most:

| Page | What it's for |
|---|---|
| [Release 0.5](docs/release-0.5.md) | the current release: what's new since 0.4-rc1, how to run it, what has run on the car, what's left ([0.4-rc1](docs/history/release-0.4-rc1.md), the last one) |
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

## Set things up (once)

After [Your first day](#your-first-day), add only the parts you need:

| To use | Run once | More |
|---|---|---|
| The object detector (RF-DETR, YOLO) | `pixi run get models` | [Perception](docs/perception.md) |
| The map window's street map and place search | `pixi run get street-map`, `pixi run get places` | [HUD](docs/hud.md) |
| Street routes (Valhalla) | `pixi run get routes` | [Street routes](docs/routes.md) |
| KISS-ICP lidar odometry (a trial, `kiss_icp:=true`) | `pixi install --locked -e kiss` (Linux, Apple-silicon Macs) | [Trials](docs/trials.md) |
| Maps from recorded drives (KISS-SLAM, `map-drive`, `map-area`) | `pixi install --locked -e slam` (x86_64 Linux, Apple-silicon Macs: not the car) | [Maps from drives](docs/maps-from-drives.md) |
| The camera stream check | `pixi run get mediamtx` | [Camera pipeline](docs/camera-pipeline.md) |
| CARLA on Carleton's streets | `pixi run get carla-osm` | [CARLA](docs/carla.md) |
| Flashing a Pico 2 with a debug probe | `pixi run pico spine tools` | [Rust firmware](docs/rust-firmware.md) |
| The Rust ESP32 firmware | `pixi run esp tools`, and `pixi run esp qemu-tools` for the QEMU check | [ESP32 first flash](docs/esp32-bench.md) |
| ROS 2 and rclrs source, to look things up | `pixi run get vendor` (560 MB) | `vendor/README.md` |
| A Mac on the car's network | `pixi run doctor`, then do what it says | [Your Mac](docs/mac.md) |
| The views' pretty sky (WebGPU) from the Orin over HTTPS | `pixi run tls --install` (with the team's `rootCA.pem` in `~/.config/aav/tls/`) | [Try the car](docs/try-the-car.md#the-views-pretty-sky-https) |
| The views' browser check | `pixi run -e webviews playwright install chromium` | [aav_web_views](ros/hud/aav_web_views/README.md) |
| The car's computers (offline, no sudo) | `pixi run car-kit`, copy `car-kit/` to a USB stick | [From a USB stick](docs/car-install.md) |
| Claude Code | start it in this folder: `CLAUDE.md` and the read-only MCP server (`.mcp.json`) load by themselves | [AI apps](docs/mcp.md) |
| Designs with the Elephant-Goldfish plugin | `claude plugin marketplace add google/elephant-goldfish-model && claude plugin install egm@egm` | `CLAUDE.md`, "Elephant-Goldfish" |

## Every command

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
| Start the virtual car | `virtualcar` | everything the car provides, and no windows: Ravensim's physics and sensors on Carleton's campus (`setup:=car`: `world:=campus`, the street map's own place), the ESP32 stand-in, the Motor Pi's bridge, the Orin's whole stack (localization, the stop-sign detector, planning, behaviour), the battery. Every topic the car has (`pixi run check virtual`), driven by our own stack. A switch by hand wins: `virtualcar world:=road`, `virtualcar perception:=false`, `stack:=best`. With no GPU: `tools/software_gl.sh pixi run virtualcar`. Its cameras draw pretty on a GPU (grass blades) and, from 25 Nov to 6 Jan, Christmas: `season:=none` or `graphics:=simple` turn them off; every test pins both ([defaults](docs/own-simulator.md#what-the-defaults-are-and-what-tests-pin-29-nov)). `sim` is its old name. This computer only |
| See the digital twin, all at once | `twin-demo` | virtual cars (MPPI and the MPC in turn) drive round the campus's routes until stopped, meeting at the junctions; the world sim watches them; the browser opens one page for every car (`127.0.0.1:8790/#views`: pick a car at the top, the views and every tab follow it) and each car's own page (`:8781`...). `--cars N` (2; up to 4), `--once` (each to its goal spot once), `--cameras`, other followers by name. Builds the browser views the first time. This computer only |
| Start virtual cars side by side | `virtualcars` | `virtualcars mppi_lag mpc_lag_rs`: one whole car per follower (the digital twin, step 5), each on its own free ROS domain in 61-80 with its own car file, colour and web page (`127.0.0.1:8780 + n`), at real time, 5 m apart on the campus, each started once the one before is ready; `--goal X,Y,YAW` (a spot each, once); `--loop` (round `tools/campus_routes.yaml`'s routes until stopped, each car at its own start; `--route ring,north`); `--no-cameras` (lighter), `--world`, `--gap`; a `name:=value` goes to every car. `pixi run world` watches them and puts each car's body into the others' Ravensim, so they see and brake for each other. At most 4. This computer only |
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
| `rust-lint` | Clippy, Rust's linter, on every Rust program, the ROS nodes and windows too; after `build`. Half an hour the first time, then about a minute |
| `docs` | builds the web pages and the PDFs into `docs/html/` (not in git), for reading offline; the published copy is <https://aav-2025-2026.github.io/ecolo-av/> |

### Start the virtual car: the others (this computer only)

"Old name" means it still works for a while, then goes: use the new one.

| Command | What it does |
|---|---|
| `sim` | old name: use `virtualcar`, the same command |
| `demo` | old name: use `sim` and `screens`. The simulator in the test lot, the nav screen, the HUD and the map window; `--debug`, `--fullscreen` |
| `dry-run` | old name: use `sim`, `screens` and `ladder`. Ravensim, its picture and the test ladder's window attached to it; `--panel`, `--debug`. Ctrl-C stops everything ([Proving it](docs/proving-it.md#the-dry-run-pixi-run-dry-run)) |
| `sim-cameras` | Ravensim's cameras (Bevy, offscreen) on their own: the timing check; `--ros` publishes the car's camera topics. `sim` starts them itself |
| `turtle` | turtlesim plays the car |
| `bench` | the real car's software, with stand-ins for the hardware |
| `carla-car` | CARLA plays the car: `carla-car host:=<the CARLA computer>` |
| `rc-pad` | the RC's rules without the car: a PS4 gamepad as the FS-i6X (left stick the pedal, right stick stop, give and steering, R1 the mode switch, L1 held the radio lost), through the firmware's own RC logic, driving `spine_sim`'s model car. `mode_start:=low` starts in normal |
| `pick` | a menu of the sim's switches (who steers, where-am-I, speed loop): prints the command, saves it, runs it; `pick last` runs it again ([Switches](docs/switches.md)) |
| `keyboard` | drive from the keyboard, in a second terminal: `keyboard --local` with `turtle` or `bench`, `keyboard --sim` with `sim`. With no flag it drives whatever shares the ROS domain: on the car's network, the car |
| `drive-to-point` | drive to one point and stop smoothly: `drive-to-point --sim --ahead 20` |
| `ghost` | a pretend person only navigation sees, to test stopping: `ghost ahead 10` |
| `sim-fault` | make a simulated sensor fail on purpose: `sim-fault gps stop`, then `sim-fault gps ok` |
| `jacks` | put Ravensim's car on stands or back on the ground, next to `pixi run sim`: `jacks up --sim`, `jacks down --sim` (refused while the wheels spin), `jacks status --sim` ([docs](docs/actuator-tests.md#the-simulated-car-on-stands-pixi-run-jacks)) |
| `barrier-watch` | watch the MPC's barriers in Ravensim: one drive past a ghost, `mppi` (no barrier) or `barrier`; `--speed 3`, `--offset 0.4`, `--side-by-side`, `--headless` ([Barriers](ros/drivers/aav_mpc_lag/README.md#barriers)) |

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
| `world` | the world sim (Bevy, the digital twin): every car on one campus, each in its colour with its name and domain; attach to one for its lidar, voxels and follow camera. Watches the real car (42, no publishers) and virtual cars (61-80, this computer only), and places each virtual car's body in the others' Ravensim (`virtualcars`); `--domains 61,62`, `--attach NAME`, `--pretend` (no ROS) |
| `web-views` | the views in a browser (the digital twin, step 8; screens in the browser, step 1): builds the Bevy app twice, WebGPU (Bevy's Atmosphere) and WebGL2 (the fallback), into `ros/hud/aav_web_views/dist/` (not in git: the loader, `manifest.json`, hashed folders, `.br` and `.gz`), which `aav_web --views` serves as the web page's Views tab; `--gpu webgl2` only the fallback; `--to-orin [HOST]` copies it to the Orin's `~/aav/web-views/` (Bevy is never compiled on the car). Its own environment (`webviews`: Rust's wasm32 target, wasm-bindgen, wasm-opt, brotli, mkcert, Playwright) installs on first use |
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
| `check` | the running graph against the contract: `check virtual` beside `virtualcar` (or `turtle`, `sim`, `road`, `spine`, `car`, `replay`, `bench`) |
| `drop-in` | is what's running a true drop-in? Each stream's rate and frame against the contract; only listens |
| `sim-check` | starts the road world headless and tests the whole graph in it, on our own stack (2 min); `--stack best` for the champions; with no GPU, `tools/software_gl.sh` in front |
| `bench-check` | starts bench mode and tests the whole graph: contract, drive, e-stops (2 min) |
| `measure` | `measure controllers`: the path followers on the same routes; `measure timing`: are messages on time?; `measure stream`: the camera stream end to end; `measure atob <bag>`: scores an A-to-B run; `measure bandwidth`: every topic's MB/s; `measure diffusion`: the diffusion planner's time a plan (for the Orin); `measure onnx`: every ONNX model on the CPU and Core ML, PASS/WARN/FAIL (`--json`) |
| `link-check` | did the Motor Pi's frames reach the ESP32? `link-check <bag> --esp32 <file>`: PASS, FAIL or NOT TESTED; a parked car is never a PASS ([docs](docs/hardware-debug.md)) |

### At the car

| Command | What it does |
|---|---|
| `estop` | block every driver (the car brakes) |
| `clear` | a person clears a latch: `clear estop`, `clear gate` (the output mux's STOP), `clear geofence` (car back inside), `clear watchdog` (the sensor watchdog's faults); `--sim` after any of them: a simulator on this computer only |
| `calibrate-camera` | calibrate a streamed camera: `calibrate-camera board` prints the checkerboard |
| `doctor` | can this computer join the car's ROS network? Says what to fix |

### Maps and learning

| Command | What it does |
|---|---|
| `diffusion` | the diffusion planner trial (`planner:=diffusion`): `diffusion data` (the lattice's and Hybrid-A*'s paths on random maps, no simulator), `diffusion train` (into `models/diffusion/planner.onnx`; `pixi install --locked -e learn` first), `diffusion score`, `diffusion replay <folder>`, `diffusion export --fp16` |
| `campus` | Carleton for the simulators, navigation and NDT, from OpenStreetMap, into `maps/campus/`, with a stop sign at each of OpenStreetMap's: the virtual car's world ([docs](docs/campus.md)) |
| `campus-route` | directions on the campus, without ROS: `campus-route "Mackenzie Building"` (from P4), `--from`, `--waypoints`, `--list` ([docs](docs/routes.md#on-the-campus)) |
| `ndt-map` | NDT's map of the simulator's test lot: `drive` the mapping route headless, or `build` from a bag; into `maps/ndt/` |
| `record-drive` | record a mapping drive: every raw sensor at full rate, checked before, summarised after; `--sim` tests it in Ravensim ([docs](docs/recording.md)) |
| `map-drive` | a map from a recorded drive, no ROS: KISS-SLAM's path with its loop closures, NDT's map and a 2D map, in 64 m chunks, placed by the GPS; `--merge` two or more drives ([docs](docs/maps-from-drives.md)) |
| `map-area` | one area's map from several drives, offline: parked cars removed, what only one drive saw labelled `seen_in`; one `report.md` in `maps/<area>/` ([docs](docs/maps-from-drives.md#many-drives-of-one-area)) |
| `map-edit` | the map editor (Bevy, no ROS): line up, delete parked cars in a box, label, approve and save as a new folder; or look at map tiles: `pixi run map-edit maps/campus/chunks` ([docs](docs/map-editor.md), [tiles](docs/map-tiles.md)) |
| `label-drive` | (ml env) label what's around after a drive: OWLv2's boxes onto the lidar points, into `labels.yaml`; `--sim-drive` from Ravensim alone ([docs](docs/labelling.md)) |
| `label-train` | (ml env) our small point segmenter from the reviewed `labels.yaml` ([docs](docs/labelling.md)) |
| `twin-world` | a Ravensim world from a labelled map: then `pixi run sim world:=maps/twins/<name>/twin.sdf` ([docs](docs/labelling.md#the-twin-todo-253)) |

### Before car day

| Command | What it does |
|---|---|
| `car-day-check` | is this laptop ready? Run it until it says 0 missing |
| `car-day-build` | builds what the laptop takes to the car (the ESP32 firmware, the C++ way back...) |
| `car-kit` | makes `car-kit/`, to install our Jazzy on the car's computers from a USB stick |
| `get` | downloads what git doesn't keep: `get vendor`, `models`, `mediamtx`, `places`, `street-map`, `carla-osm`, `routes`, or `all` |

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
| [`ros/`](ros/README.md) | ROS 2 packages, one folder per area: sources (sensors), localization, perception, drivers, command_mux, io_mux, ego, can_bridge (the real car), sim, safety, hud; bringup has the launch profiles and the car description; ecolo_msgs has the team's own message and action types |
| [`firmware/`](firmware/README.md) | the CAN contract (`can/aav.dbc`), the wheel encoder's UDP packet vectors (`udp/`), the spine's Rust logic and device drivers (`spine/`), and the inherited C++ firmware (`legacy/`) |
| [`tools/`](tools/README.md) | tests, keyboard, graph check, the network doctor, recording, the docs builder, the progress mailer, the MCP server for AI apps |
| `docs/` | the docs (markdown sources; `pixi run docs` builds the HTML into `docs/html/`, not in git), the topic contract, and the history |
| [`models/`](models/README.md) | the detector models: RF-DETR Nano (the default) and YOLO11n, downloaded by `pixi run get models`, and their exports (`.onnx`, `.mlpackage`); the diffusion planner's model (`pixi run diffusion train`). Not in git |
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
- **Downloads** go into `vendor/`, `models/`, `maps/` and `car-kit/`, all outside git.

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
| Open-source projects | ROS 2 Jazzy, Nav2, robot_localization, twist_mux, imu_tools, Gazebo (until 16 Nov), RoboStack and Pixi, rclrs (ros2-rust), Bevy and raylib (the screens and Ravensim's cameras), KISS-ICP, Roboflow's RF-DETR (the car's object detector), Ultralytics YOLO, NVIDIA TensorRT, Apple's Core ML Tools, and Rust's embedded-hal, Catppuccin's colour palettes (the screens' themes, MIT) |

Everything we copied, ported or took an idea from (projects, papers, maps, tools), with its
licence: [Acknowledgements](docs/acknowledgements.md).

## Where the code came from

New code was written for this design. Code reused from the 2025-26 team (GitHub org
`AAV-2025-2026`) and the 2024-25 team (`Carleton-AAV-Capstone`) carries a
`PROVENANCE.md`: the source repository, branch and commit, plus every change since.
Credentials committed to those public repositories were not copied. They still need to
be rotated (Q34).
