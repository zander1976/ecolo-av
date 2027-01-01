# Every command

Each one is `pixi run <command>`, typed in the repository's folder. You need very few.

```text
pixi run virtualcar  ──▶  a virtual car, and the Garage in your browser
                          (worlds, sensors, drivers, tests: all buttons from there)
```

| Marked | Means |
|---|---|
| **here** | this computer only: it can never reach a real car on the same network |
| *old name* | still works, will go: use the new one |
| a word after it (`get models`) | run it with no word and it lists its choices |

The raw list, straight from the file: `pixi task list`. A command's own options: add `--help`.

## Every day

| Command | What it does |
|---|---|
| `virtualcar` | **here.** A virtual car on Carleton's campus. Run it again for another (four at most): each its own room, name and web page, in one world. **The Garage** opens: <http://127.0.0.1:8770>. A switch goes after it: `virtualcar world:=road` |
| `ravensim` | the world view, live on the virtual car running here: the scene, the lidar, the map. A click sends a goal, only while every sensor says SIM. `--screenshot FILE` |
| `screens` | the HUD and the map window for whichever car runs (F2: the hardware page). `--sim`, `--car`, `--only hud`. For the real car it only listens |
| `ladder` | the tests window: ten rungs, the simulator and the car side by side. `ladder table`, `ladder run 1`, `ladder all --sim`. It never moves the real car ([Proving it](proving-it.md)) |
| `car` | **the real car**, one computer at a time: `car orin` (or `motor_pi`, `laptop`, `all`) |

## Build it, and keep it right

| Command | What it does |
|---|---|
| `build` | compiles our ROS packages |
| `test` | **here.** Every test, and the style check |
| `lint`, `rust-lint` | our Python's style; every Rust program through Clippy (after `build`; half an hour the first time) |
| `like-ci` | the quick tests as GitHub sees the repo: a clean copy of the last commit, no `models/` or `maps/`. Commit first |
| `docs` | these pages and the PDFs into `docs/html/`, to read offline |

## At the car

| Command | What it does |
|---|---|
| `estop` | stop: every driver blocked, the car brakes |
| `arm` | a person lets the car drive. Until then every frame to the pedals is a stop. `arm off`; `--sim` for a simulator here |
| `clear` | a person clears a stop: `clear estop`, `clear hand` (the car back to the computer, after a person took the joystick), `clear gate` (the output mux), `clear geofence` (the car is back inside), `clear watchdog` (a sensor's fault). `--sim` for a simulator here |
| `doctor` | can this computer join the car's network? Says what to fix |
| `car-test` | the stands test, one command and one report: `car-test --stands`. The hall's speed tests: `car-test --hallway`. Both have buttons on the car's page (Tests). `--sim` rehearses it ([how](actuator-tests.md#car-test-the-whole-stands-test)) |
| `actuator-test` | one test at a time: `actuator-test --list`; the preflight: `actuator-test preflight --stands` |
| `calibrate-camera` | a camera's lens: `calibrate-camera board` prints the board ([how](camera-calibration.md)) |
| `imu-still` | the IMU lying still for 10 minutes, then its noise against Betsi's: same, noisier or quieter |
| `link-check` | did the Motor Pi's frames reach the ESP32? `link-check <bag> --esp32 <file>`. A parked car is never a PASS ([how](hardware-debug.md)) |

## Before car day

| Command | What it does |
|---|---|
| `car-day-check` | is this laptop ready? Run it until it says 0 missing |
| `car-day-build` | builds what the laptop takes along: the ESP32's firmware, the C++ way back |
| `car-kit` | makes `car-kit/`: our software for the car's computers, from a USB stick, with no internet ([how](car-install.md)) |
| `get` | what git doesn't keep: `get models`, `vendor`, `mediamtx`, `places`, `street-map`, `campus-osm`, `routes`, or `all` |

## Record, replay, measure

| Command | What it does |
|---|---|
| `record-drive` | a mapping drive: every raw sensor at full rate, checked before, summed up after. `--sim` rehearses it ([how](recording.md)) |
| `play` | **here.** A recording's sensors, never its commands or its e-stop: `play bags/<drive>`. `--also /perception`, `--list` |
| `measure` | how well something works (below) |
| `allan` | the IMU's noise from a still recording: `allan <bag or .npz>` draws it ([the noise](imu-noise.md)) |
| `-e rerun view-bag` | a recording in Rerun's viewer: `view-bag bags/<drive>/<drive>_0.mcap` |

| `measure` … | Answers |
|---|---|
| `measure where <bag> --marks <csv>` | how far off are the wheels, the GPS, the lidar's map and the mix, against tape marks? |
| `measure would <bag>` | where did you and the computer differ, driven with ONLY TALKS on? |
| `measure atob <bag>` | how well did a drive from A to B go? |
| `measure controllers` | **here.** the path follower over the same routes, scored |
| `measure timing`, `measure stream` | **here.** are messages on time? how late are the cameras' pictures? |
| `measure bandwidth` | every topic's megabytes a second, on whatever runs |
| `measure onnx` | every detector model on the CPU and Core ML: PASS, WARN or FAIL (`--json`) |

## Maps

| Command | What it does |
|---|---|
| `campus` | Carleton's world, from OpenStreetMap, into `maps/campus/` ([the campus](campus.md)) |
| `map-drive` | a map from one recorded drive, in 64 m tiles, placed by the GPS. `--merge` two drives ([how](maps-from-drives.md)) |
| `map-area` | one area's map from several drives: parked cars out, what only one drive saw labelled |
| `map-edit` | the map editor's window; in the browser: the Garage's **Edit a map** ([how](map-editor.md)) |
| `map-current` | which campus tiles the car reads; point it back to undo a join. `--prune N`, `--remove` |
| `ndt-map` | the simulator's test-lot map for NDT: `ndt-map drive`, or `build` from a bag |
| `campus-route` | directions on the campus, with no ROS: `campus-route "Mackenzie Building"`. `--from`, `--waypoints`, `--list` |
| `twin-world` | a simulator world from a labelled map; then `virtualcar world:=maps/twins/<name>/twin.sdf` |
| `label-drive`, `label-train` | after a drive: name what the lidar saw, then train our small model on it ([how](labelling.md)) |
| `-e routes router` | the street router on 127.0.0.1:8002 (needs `get routes`) |

## Real sensors, no car

| Command | What it does |
|---|---|
| `real-sensors` | a real lidar and camera on a virtual car: step in front, it stops ([how](real-sensors.md)) |
| `real-sensors-check` | the same with pretend sensors: `--person`, `--alone` (the person to the camera only), `--approach 12` (they stand 12 m away, to the camera only), `--sign` |
| `lab-mac` | the Lab on a Mac: the real lidar, a USB camera (`camera:=1`), the Lab page. Nothing drives ([how](lab-on-the-mac.md)) |
| `cam-check` | the camera and the detector live, on <http://localhost:8791>. `--camera 1`: a USB one. The camera closes when it stops |
| `detect` | the detector on one picture: `detect picture:=<file>` |
| `rc-pad` | the remote's rules with a PS4 gamepad, through the firmware's own code, on a model car |

## Virtual cars: more of them, and scenes

All **here** (a `--world SUBNET` or `--subnet` reaches the world domain, never a car's own).

| Command | What it does |
|---|---|
| `twin-demo` | two to four cars drive round the campus until stopped; one web page for all. `--cars N`, `--once`, `--cameras` |
| `virtualcars` | several at once from one line: `virtualcars mpc mpc`. `--goal X,Y,YAW`, `--loop`, `--no-cameras` |
| `world` | the world sim: every car on one campus; attach to one for its lidar and camera. It also watches the real car, and only listens. `--pretend`: no ROS |
| `crowd` | virtual people and cones: `crowd s-course-walker`, or `crowd --person X,Y`. A car with `virtual_things:=true` stops for them |
| `ghost` | a pretend person only navigation sees: `ghost ahead 10`, `ghost off` ([how](ghost-obstacles.md)) |
| `course` | a course of cones, driven and scored: `course s-course`. `--in-the-way`, `--blocked`. Never the real car |
| `showcase` | a guided tour, nine scenes with captions, about 17 minutes. `--list`, `--scene 5` |
| `drive-to-point` | to one point, and stop: `drive-to-point --sim --ahead 20`. Without `--sim` it is the real car's ([A to B](a-to-b.md)) |
| `keyboard` | drive by keyboard: `keyboard --local` with `turtle` or `bench`, `keyboard --sim` with a virtual car. **With no flag it drives whatever shares the network: at the car, the car** |
| `jacks` | the virtual car on stands: `jacks up --sim`, `jacks down --sim` |
| `sim-fault` | break a virtual sensor: `sim-fault gps stop`, then `sim-fault gps ok` |
| `turtle` | a turtle on the screen that steers like the car |
| `bench` | the car's own software, with stand-ins for the hardware ([how](bench.md)) |
| `pick` | a menu of the simulator's switches; `pick last` runs the same again ([Switches](switches.md)) |
| `drone`, `robot` | the sample drone and the sample robot, each alone: they fly or drive a set round, PASS or FAIL. `drone --land`: it finds a printed marker with its own camera and lands on it (`--wind 4,0,0 --gusts 1`: in wind); `--watch` opens the world to see it ([join the world](join-the-world.md)) |
| `barrier-watch` | watch the car keep its distance from a ghost: `--speed 3`, `--offset 0.4` |
| `world-record` | records everybody's place in the shared world |

## Check a running system, and score it

| Command | What it does |
|---|---|
| `check` | is every message there? `check virtual`, `turtle`, `sim`, `road`, `spine`, `car`, `replay` or `bench`, beside the one that runs |
| `drop-in` | is each sensor as fast as we promised? Only listens |
| `sim-check`, `bench-check` | **here.** starts the simulator (or the bench), tests all of it, about 2 minutes |
| `hidden-person` | **here.** somebody behind a truck: another car sees them, this one can't. How many seconds sooner is it warned? With `-e ml`; `--watch` to see it, `--no-hints` for the same drive without. `--van-off 2`, `--late 3`, `--false-one`: the other car is wrong, and it measures. Add `--launch truth_pose:=true` and both know where they are: then a wrong warning fades |
| `run-all` | **here.** every measuring test on a virtual car with hidden numbers: does it find them? |
| `lab-sim` | **here.** a whole Lab session on virtual stands ([the Lab](car-day.md#lab-the-lab-page-on-stands)) |
| `hard-stop` | **here.** does the car invent obstacles while it dips? Scored |
| `perception` | **here.** what it sees of parked cars, people and cones: found, kept, how far off, named right |
| `nightly` | **here.** three courses, three runs each, a graph. Scores, not gates ([how](nightly.md)) |
| `profile`, `latency`, `benchmark` | **here.** which program is heavy; where the delay builds up; the slow parts timed. One at a time, on a quiet computer |
| `results-import` | old runs into the one store the Tests tab reads |

## One screen at a time

`--demo` on `hud` or `map` shows pretend data: no ROS, no car, no build.

| Command | What it does |
|---|---|
| `hud`, `map` | the in-car screen; the map window. `screens` opens both |
| `dev-window` | the world view, with pretend data. `--live` beside a simulator, `--watch` only listens |
| `tests-page` | the test ladder in a browser: <http://127.0.0.1:8783/#tests> |
| `graph` | a live picture of the programs and their messages |
| `sim-cameras` | the simulator's cameras alone: the timing check |
| `web-views` | builds the 3D views for the browser. `--to-orin` copies them: never built on the car |
| `web-views-check` | opens them in a browser with no window: PASS or FAIL |
| `tls` | the team's HTTPS certificate, for the views' pretty sky. `--install`, `--to-orin`, `--show` |

## Boards

**Flashing writes a board: on the bench only.**

| Command | What it does |
|---|---|
| `esp` | the ESP32's Rust firmware: `esp tools` (once), `esp build`, `esp flash`, `esp walk` (the first flash, step by step), `esp first-check` (right after: SAFE TO GO ON or STOP), `esp qemu-tools` and `esp qemu-check` (on a pretend board) |
| `espflash` | Espressif's tool: `espflash list-ports`. No port listed: the cable carries no data |
| `pico` | our Pico 2 boards: `pico <spine, wheel or sentinel> <tools, build or flash>` |
| `-e firmware legacy-esp32`, `-e firmware esptool` | the 2025-26 C++ firmware, the way back; Espressif's older tool |

## AI helpers

| Command | What it does |
|---|---|
| `talk` | tell a virtual car what to do in plain English; a local model plans it ([how](plain-english.md)) |
| `-e mcp mcp`, `-e mcp drive-server` | the servers Claude reads the project through, and drives a stand-in with. Claude starts them ([how](mcp.md)) |
| `laptop-bench` | your laptop's detector against the bench |

## Old names

| Old | Use |
|---|---|
| `demo`, `dry-run` | `virtualcar`, then `screens` and `ladder` |
| `debug-hud` | `screens`: the world view has its pages |
| `hw-panel` | `map`, then F2 |
| `nav-view` | `screens --only world` |
| `ladder-window` | `ladder` |

## With no command of its own

Rare jobs are scripts: `pixi run python3 tools/<name>.py`. [tools/README.md](../tools/README.md) lists them all.

| Script | What it does |
|---|---|
| `pixi run bash tools/net_map.sh` | who is on this network: machines, ports, ROS domains. Only looks |
| `pixi run python3 tools/measure_map.py` | the tape's route round the car, and your readings into numbers |
| `pixi run python3 tools/vehicle_model.py` | the car as a linear model: poles, step responses |
| `pixi run python3 tools/state_space_demo.py`, `tools/ndt_demo.py` | the teaching pages' own simulators |
| `pixi run python3 tools/lattice_primitives.py --check` | are the planner's moves still right for `vehicle.yaml`? |
| `pixi run python3 tools/can_load.py` | how busy the CAN bus is |
| `pixi run fastdds shm clean` | removes files left by ROS programs that died |

## Set things up (once)

After [Your first day](first-day.md), add only the parts you need:

| To use | Run once | More |
|---|---|---|
| The object detector (RF-DETR, YOLO) | `pixi run get models` | [Perception](perception.md) |
| The map window's street map and place search | `pixi run get street-map`, `pixi run get places` | [HUD](hud.md) |
| Street routes (Valhalla) | `pixi run get routes` | [Street routes](routes.md) |
| Maps from recorded drives (KISS-SLAM, `map-drive`, `map-area`) | `pixi install --locked -e slam` (x86_64 Linux, Apple-silicon Macs: not the car) | [Maps from drives](maps-from-drives.md) |
| The camera stream check | `pixi run get mediamtx` | [Camera pipeline](camera-pipeline.md) |
| The campus world, from OpenStreetMap | `pixi run get campus-osm` | [Campus](campus.md) |
| Flashing a Pico 2 with a debug probe | `pixi run pico spine tools` | [Rust firmware](rust-firmware.md) |
| The Rust ESP32 firmware | `pixi run esp tools`, and `pixi run esp qemu-tools` for the QEMU check | [ESP32 first flash](esp32-bench.md) |
| ROS 2 and rclrs source, to look things up | `pixi run get vendor` (560 MB) | `vendor/README.md` |
| A Mac on the car's network | `pixi run doctor`, then do what it says | [Your Mac](mac.md) |
| The views' pretty sky (WebGPU) from the Orin over HTTPS | `pixi run tls --install` (with the team's `rootCA.pem` in `~/.config/aav/tls/`) | [Try the car](try-the-car.md#the-views-pretty-sky-https) |
| The views' browser check | `pixi run -e webviews playwright install chromium` | [aav_web_views](../ros/view/aav_web_views/README.md) |
| The car's computers (offline, no sudo) | `pixi run car-kit`, copy `car-kit/` to a USB stick | [From a USB stick](car-install.md) |
| Claude Code | start it in this folder: `CLAUDE.md` and the read-only MCP server (`.mcp.json`) load by themselves | [AI apps](mcp.md) |
| Designs with the Elephant-Goldfish plugin | `claude plugin marketplace add google/elephant-goldfish-model && claude plugin install egm@egm` | `CLAUDE.md`, "Elephant-Goldfish" |
