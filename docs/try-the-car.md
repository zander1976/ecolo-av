# Try the car

How to test and use the car, from a Mac alone up to the real car on the road, with
hardware in the loop between. Every step runs the same software; only what plays the car
changes. Written 2 Dec 2026 for Arsh; rewritten 5 Dec as one guide (Ben: "how to test and
use things and the hardware in the loop").

> **Where we are (3 Dec).** The car drove on the joystick and the RC: the hardware works.
> Not yet: the Orin on JetPack 7.2 with our stack, the speed control, the GPS. Nothing
> below has run whole on the car: "passes" means it passes in Ravensim.

| Part | For |
|---|---|
| [1. Where things run](#1-where-things-run-and-their-addresses) | every computer, its address, its web page, how to log in |
| [2. The ladder](#2-the-ladder-from-a-mac-to-the-road) | five steps, from a virtual car to the road, and the gate between them |
| [3. How a car is built](#3-how-a-car-is-built-slots-and-parts) | a car = a ROS domain + a car file; slots and parts; the world sim |
| [4. Debugging](#4-debugging) | the screens, every debug link, NEVER, the GPS and lidar, recording |
| [5. Upgrade the car's computers](#5-upgrade-the-cars-computers) | the car kit, one computer at a time |

**Commands.** Every command is `pixi run <command>` from the repository's folder, unless it
says `~/aav-jazzy/aav.sh` (on a car computer, from the car kit). The full list: README's
[Every command](../README.md#every-command). Set up a Mac first: [Your Mac](mac.md).

---

## 1. Where things run, and their addresses

```text
   your Mac (localhost)                       the car's network, 192.168.1.x, ROS domain 42
 ┌──────────────────────────┐     WiFi      ┌───────────────────────────────────────────────┐
 │ virtual cars (61-80)     │ ◀───────────▶ │ Orin .140 ── lidar .201                       │
 │ the world sim, screens   │               │ Motor Pi .145 ── UART ── ESP32 ── actuators   │
 │ a browser                │               │ localization Pi .113 (IMU, GPS)               │
 └──────────────────────────┘               │ dash Pi .196 · camera Pis .108, .118          │
                                            └───────────────────────────────────────────────┘
```

Addresses are as [Car day](car-day.md#the-machines) found them (21 Oct, 6 Nov and 21 Nov
audits). The router hands them out by DHCP, so one can move.
**Find them again:** `pixi run bash tools/net_map.sh` (every machine on the WiFi, its open
ports and the ROS domains heard; read only).

| Computer | Address | Runs (our stack) | Its page, its ports | Log in |
|---|---|---|---|---|
| **This laptop** | `localhost` (127.0.0.1) | the virtual car(s), bench mode, the world sim, the screens | the virtual car's Orin page <http://localhost:8780>; virtual car *n*: port 8780 + *n*; the ESP32 stand-in <http://127.0.0.1:8766/bench> (its log `ws://127.0.0.1:8766/ws`) | - |
| **The Orin** (JETSON, AGX Orin) | **192.168.1.140** | localization, planning, the lidar, the web page, recording | <http://192.168.1.140:8780> (tabs below; the views at `/views/`); USB cable: 192.168.55.1 | `aav-jetson` |
| **The Motor Pi** (CORTEX, Pi 4) | 192.168.1.145 (seen 21 Nov, on WiFi; .120 before) | the ESP32's bridge (UART), the joystick, the RC | - | `aav-cortex` |
| **The localization Pi** (Pi 4) | 192.168.1.113 | the IMU and GPS drivers | - | `aav-localization` |
| **The dash Pi** (aav-desktop, Pi 4) | 192.168.1.196 (WiFi), .195 (cable) | the HUD and the map | its two screens | `aav-desktop` |
| **The front cameras' Pi** (CAM1-PI, Pi 5) | 192.168.1.108 (also seen at .102) | MediaMTX | RTSP `rtsp://192.168.1.108:8554/front_left`; WebRTC <http://192.168.1.108:8889/front_left> | `aav-cam1` |
| **The second camera Pi** (CAM2-PI, Pi 5) | 192.168.1.118 | MediaMTX, a USB camera | RTSP on 8554 | `aav-cam2` |
| **The ESP32** (the actuator board) | **TODO Ben: ESP32 address** (by DHCP: .132 on 6 Nov) | the 2025-26 C++ firmware today; ours in Rust later | `http://<its IP>/`, its log `ws://<its IP>:81/` (pages below) | none |
| **The lidar** (Velodyne VLP-16) | 192.168.1.201 | sends UDP 2368 to the Orin | - | none |

Notes on the table:

- **The ESP32's address:** it joins the car's WiFi by DHCP and prints its IP on its USB
  serial at boot (`pixi run esp first-check` reads it). A fixed address on the router is
  the hardware lead's (TODO 5.3). `ws://192.168.4.1:81/` in the [HUD page](hud.md) is an
  ESP32's own-hotspot address; neither firmware in the repo starts a hotspot today.
- **The Motor Pi's old address:** the 2025-26 wheel encoder sends to 192.168.1.193 (UDP
  10111), where the Motor Pi once was. Nothing answered there in the October audits.
- **A Pi at .211** (the voltage meter's?) runs one ROS program in domain 0: ask the
  hardware lead before touching it.

### Logging in

| What | Where it is |
|---|---|
| The user name | `~/aav-audit/hosts.txt` on your Mac, not in git: `<label> <user>@<address> <Keychain entry>` |
| The password | the macOS Keychain, under the entry in the table (`aav-jetson`...). Today only on Ben's Mac; the team's shared vault is still to choose ([Logins](car-day.md#logins)). Type it; never write it down |
| Without typing it | `tools/keychain_askpass.sh` hands it to `ssh` from the Keychain (`survey_car.sh` uses it) |

```text
ssh <user>@192.168.1.140        the Orin (the user from hosts.txt)
```

### The web pages

A browser is enough: no ROS on your laptop.

| Page | Virtual car | Real car |
|---|---|---|
| The Orin's page | <http://localhost:8780> | <http://192.168.1.140:8780> |
| One of several virtual cars | `http://127.0.0.1:<8780 + n>` | - |
| The views (3D, lidar, map) in a browser | the **Views** tab (`/#views`), served with `aav_web --views`: localhost is a secure page, so WebGPU and its sky | <https://aav-orin:8781/#views> (WebGPU, [the team certificate](#the-views-pretty-sky-https)); plain <http://192.168.1.140:8780/#views> gets WebGL2. Once `web-views --to-orin` copied them: `car.launch.py` serves them |
| The ESP32's page | <http://127.0.0.1:8766/bench> | `http://<the ESP32's IP>/` |
| The front cameras (WebRTC) | - | <http://192.168.1.108:8889/front_left> |

### The views' pretty sky: HTTPS

Browsers give a page WebGPU (Bevy's Atmosphere, the sun over Carleton) only over HTTPS or
on `localhost`. Over plain `http://` from another computer the views fall back to WebGL2
(a plainer sky; everything else the same).

| Step | Command | Where |
|---|---|---|
| 1. Make the team certificate (once, one laptop) | `pixi run tls` (add `--ip <the Orin's address>`) | `~/.config/aav/tls/` (never in git) |
| 2. Trust it on this Mac (asks for your password) | `pixi run tls --install` | Safari and Chrome use the Mac's keychain |
| 3. Another MacBook | copy `rootCA.pem` only into its `~/.config/aav/tls/`, then `pixi run tls --install` | the root's key never leaves step 1's laptop |
| 4. Give it to the Orin | `pixi run tls --to-orin` | `car.launch.py` then serves <https://aav-orin:8781/> |

**The Orin's page, tab by tab** ([Your Mac](mac.md#watch-without-ros-a-browser)):

| Tab | Shows | On the real car |
|---|---|---|
| **CAR** | each sensor OK, STALE or NEVER | always |
| **HOPS** | what ROS asked, what the Motor Pi wrote, what the ESP32 got | always |
| **Nodes** (`/#nodes`) | every node running: first those the contract expects (a red line opens the likely cause and the command to run), then all the others and what they publish. A car started without cameras isn't asked for any | always |
| **ROS** | every topic against the contract | always |
| **Parts** (`/#parts`) | which algorithm does each job (planner, path follower, filters...), then the parts that can be swapped, each in plain words: its data SIM or REAL, LIVE / SWAPPING / FAILED ([part 3](#3-how-a-car-is-built-slots-and-parts)) | read only |
| **Views** (`/#views`) | the world, the lidar (grey still, orange moving), the map; the bottom line says WebGPU or WebGL2, and why | when `~/aav/web-views` is on the Orin |
| **Drive** | the hardware panel's buttons | **off** unless `drive:=true` |

**The ESP32's pages:**

| Firmware | Pages |
|---|---|
| Today's C++ (the 2025-26 team's) | `http://<IP>/`, `/status`, `/scan`, `/update`; the live log `ws://<IP>:81/` |
| Ours, in Rust (`wifi-status`) | port 80: `/`, `/status`, `/status.json`, `/health`, `/config`, `/scan`, WebSockets `/ws` and `/log`; `/update` on port 8080 with `wifi-update` ([the board](../firmware/spine/boards/esp32-umod/README.md)) |

---

## 2. The ladder: from a Mac to the road

```text
 Step 1          Step 2             Step 3        Step 4                  Step 5
 a virtual car ▶ many virtual cars ▶ bench mode ▶ the car on stands     ▶ the car on
 on a Mac        + the world sim    (stand-ins)   (hardware in the loop)   the ground
 └──────────── nothing real, your Mac only ─────┘ └─ real parts, wheels ─┘ └── real ──┘
                                                       in the air
```

**Never skip a gate.** A step that fails is written down (`pixi run ladder record ...`),
not retried until it passes. "Rung" below means a rung of the test ladder (`pixi run
ladder`, [Proving it](proving-it.md)); the rungs are [Wrap-up's](wrap-up.md#1-the-rungs),
the car-day steps (A6-A11) [Car day's](car-day.md#the-order).

### Step 1: a virtual car on a Mac

| Do | Command | You should see |
|---|---|---|
| Start it (terminal 1) | `pixi run virtualcar` | no windows: Ravensim, the ESP32 stand-in, the Motor Pi's bridge, the Orin's stack, on campus |
| Check it (terminal 2) | `pixi run check virtual` | `0 failed` |
| Watch it | `pixi run ravensim` | the world view; a click sends a goal |
| The screens | `pixi run screens --sim` | the HUD and the map window |
| Drive it | `pixi run keyboard --sim` | hold `i` to go, `u` or `o` to turn |
| Break a sensor | `pixi run sim-fault gps stop`, then `sim-fault gps ok` | the watchdog says STALE, the car stops |
| Every test | `pixi run ladder all --sim` | one report |

It never reaches a real car on the same WiFi. Its ESP32 is the Rust firmware's own logic
(the C++ stand-in went on 17 Dec). No GPU: `tools/software_gl.sh pixi run virtualcar`.

| Proves | Gate to step 2 | Watch |
|---|---|---|
| the whole stack runs and drives | `check virtual` `0 failed`; `ladder all --sim` rungs 1-5 and 7 PASS | <http://localhost:8780>, `ravensim`, `screens --sim` |

### Step 2: several virtual cars and the world sim (the digital twin)

| To | Run | You see |
|---|---|---|
| **All of it, in one command** | `pixi run twin-demo` | two cars (each the MPC) driving round the campus until stopped, the world sim, and one page for every car at <http://127.0.0.1:8790/#views> (pick a car at the top: the browser views and every tab follow it) beside each car's own page (:8781, :8782). Ctrl-C stops all |
| **Cars round the campus** | `pixi run twin-demo --cars 4` | four cars, started one at a time (about a minute each): two round the ring (University Drive, the roundabout, Campus Avenue), two between lot P4 and the roundabout. They meet on University Drive and wait for each other. Each car's laps and goals in the terminal |
| One goal each, once | `pixi run twin-demo --once` | as before 5 Dec: two cars from lot P4 to their spots (one waits for the other) |
| Two cars side by side | `pixi run virtualcars mpc mpc --goal X,Y,YAW` | two whole cars, each on its own domain (61, 62...), at most 4; `--loop` round the routes (`tools/campus_routes.yaml`) |
| Watch every car | `pixi run world` | each car in its colour, name and domain; **Attach** lights up its lidar, voxels and follow camera |
| Swap a virtual car's part | its page (`:8780 + n`), **Parts** tab; or `/system/swap_part` | `gps: real → world`: the car pauses about 2 s, then goes on |
| The views in a browser | `pixi run web-views`, then `aav_web --views` serves them ([aav_web_views](../ros/view/aav_web_views/README.md)) | the page's **Views** tab: the world, the lidar, the map |
| A real sky | `sun_time:=2026-12-21T15:30` with `graphics:=pretty` | the sun where it really is over Carleton then |

| Cost of one virtual car (M4 Max, standing) | CPU | Memory |
|---|---|---|
| with cameras | 2.8 cores | 3.5 GB |
| `--no-cameras` | 1.5 cores | 2.3 GB |
| `--no-cameras`, driving round the campus (four at once, 5 Dec) | 1.6 cores each | 2.6 GB each |
| four cars, the world sim and the views (`twin-demo --cars 4`) | 8.7 cores (9.5 at most) | 11.1 GB |

| Proves | Gate to step 3 | Watch |
|---|---|---|
| each car sees and brakes for the others; a swap pauses and recovers | every car reaches its goal; a swap ends LIVE, never FAILED | `pixi run world`; each car's page |

### Step 3: bench mode

The real car's software, with stand-ins for the hardware, on this computer
([Bench mode](bench.md)). The ESP32's firmware runs in an emulator.

| Do | Command |
|---|---|
| Start it | `pixi run bench` |
| Drive it | `pixi run keyboard --local` |
| Test the whole graph (2 min) | `pixi run bench-check` |
| The ESP32's firmware, in QEMU | `pixi run esp qemu-check` |
| The RC's rules, with a PS4 pad | `pixi run rc-pad` |

| Proves | Gate to step 4 | Watch |
|---|---|---|
| the car's own launch and the firmware's rules | `bench-check` PASS; the ESP32 brakes within 0.2 s of a lost heartbeat | `pixi run hw-panel` (GRAPHS) |

### Step 4: the car on stands (hardware in the loop)

Wheels in the air, real parts, the rest pretend. First, on the parked car:
[After the install](after-install.md) parts 2 and 3 (every topic at its rate, the e-stop
seen). Stands rules and the session order: [Car day A6-A9](car-day.md#a9b-the-joystick-on-stands).

**What can be real, and what pretend:**

| Part | Real | Pretend |
|---|---|---|
| The car's body | on stands | `spine_sim`'s model car (`bench`), Ravensim (`virtualcar`), `jacks up --sim` |
| The ESP32 | the board, on its USB | `sim_esp32` (the Rust firmware's logic); QEMU (`esp qemu-check`) |
| The RC | the FS-i6X | a PS4 pad (`rc-pad`) |
| Sensors | the drivers | Ravensim; `sim-fault` breaks one |
| A drive | a bag (replay) | Ravensim |

**The tests, in order:**

| Test | How | Passes when |
|---|---|---|
| Every sensor, car parked | `check car`; `record-drive --check`; `car-test --stands --only sensors gps imu camera lidar`; on the Orin `record.sh --lidar parked` (5 min) | each sensor at its rate; **still when the car is still**; the GPS [as below](#when-the-gps-or-the-lidar-isnt-working) |
| Real sensors, real stack, no motion | the car parked, our stack on the Orin, the motor power off | `check car` all live; the world view shows the room |
| Pushed by hand, indoors | motor off; on the Orin `record.sh --mapping --name hallway`; at home `map-drive` | walls straight in the map; a walker shows on WHAT IT SEES |
| The wire, Pi to ESP32 | the joystick; the Orin's HOPS tab; `pixi run link-check <bag> --esp32 <file>` | every hop OK; frames lost 0 |
| The heartbeat | unplug the Motor Pi's UART | the ESP32 brakes within 0.1 s ([ESP32 bench](esp32-bench.md), [ESP32 safety](esp32-safety.md)) |
| Rung 1: steer, throttle, brake | `car-test --stands` ([Actuator tests](actuator-tests.md#car-test-the-whole-stands-test)) | steering follows, positive = left; the joystick-off test |
| Faults on purpose | `car-test --stands`'s fault steps (GPS, lidar unplugged); first in Ravensim with `sim-fault` | the watchdog stops the car within 1 s, both worlds |
| The same test, both worlds | `car-test --sim --attach`, then `car-test --stands` | the two reports agree ([Proving it](proving-it.md#the-same-test-on-the-car-and-in-the-simulator)) |

**Mixed real and virtual: the car on stands, thinking it's on the campus**
(`car.launch.py stands_twin:=true`, `target:=stands`). Real camera, lidar (within 4 m) and
motors; position, IMU and GPS from a model of the car on the campus, run on the Orin.
Checked in the simulator only: the gate waits for the stands switch on `/safety/stands`,
which the hardware lead chooses. Until then it never opens.

| Proves | Gate to step 5 | Watch |
|---|---|---|
| the real wire, real sensors, every stop | every test above passes; every fault on purpose stops it | the Orin's CAR and HOPS tabs; `screens --car`; the HUD |

### Step 5: the car on the ground

| Test | Where | Run | Record | Passes when |
|---|---|---|---|---|
| **A10**, walking pace | an empty lot | the joystick, with `max_speed:=0.3` | `record.sh --lidar ground` | let go: it stops; the Kar-Tech stop's distance written down |
| **Rungs 2, 3**, speed and straight | the lot | `actuator-test speed-up`, `brake`, `hold`, `straight` (the Orin at `max_speed:=1.0`) | `ladder record 2 pass --car` | each rung's pass mark ([Proving it](proving-it.md)) |
| **Mapping drive** | the lot, by hand | on the Orin: `record.sh --mapping --name lot` | the bag | its summary: NDT map and SLAM **good** |
| **Rung 4 and up**: our stack drives | the lot, **another day** | a goal from the map window | `record.sh --lidar rung4`, then `score_drive.py` | reaches the goal; under 0.3 m off the plan |

#### Before the computer drives (rung 4)

| Rule | How |
|---|---|
| A person always outranks the computer | joystick (100), RC (95), keyboard (90) beat every program (60 or less) in the mux; the safety driver holds one |
| Two stops | the **Kar-Tech stop** in a hand (hardware); `pixi run estop` (software); `pixi run clear estop` after |
| A speed cap | `~/aav-jazzy/aav.sh car orin -- max_speed:=0.3`; walking pace first |
| A fence | a 30 m circle round the start (`geofence_radius:=`); outside, every program is held ([Geofence](geofence.md)). It holds programs until `vehicle.yaml` has the measured stop (rung 2's `brake`) |
| The stop zone | stops for anything the lidar sees in the lane ([Stopping](stopping.md)) |
| No reversing yet | `reversing:=false` until test 3.2b passes; 6 m clear behind the car when it may back up |
| READY | the HUD's boot self-test says READY; NOT READY says why |
| Known bug first | the coasting bug (TODO 1.1): asked ~0 m/s, the car rolled on. Fixed and tested before rung 4 |

#### At the car

| Do | Command | Runs on |
|---|---|---|
| Is this laptop ready? | `pixi run car-day-check` | laptop |
| Can this laptop join the car? | `pixi run doctor` | laptop |
| Every machine, and the ROS domains heard | `pixi run bash tools/net_map.sh` | laptop |
| Start our stack | `~/aav-jazzy/aav.sh car orin` (or `motor_pi`, `localization`) | that computer |
| Where the ladder stands | `pixi run ladder table` | laptop |
| Write down a car result | `pixi run ladder record <rung> pass --car` | laptop |
| Stop every driver | `pixi run estop` | laptop |

Read before a car day: [Before the car](before-the-car.md), the runbook [Car day](car-day.md),
one part at a time [Hardware debug](hardware-debug.md), every test [Tests](tests.md).

---

## 3. How a car is built: slots and parts

```text
            the world sim (pixi run world, on a laptop): every car on one campus
           /  watch only        |                     \
   domain 42                domain 61               domain 62
   the real car "orin"      virtual car "twin-1"    virtual car 2
   car file real.yaml       car file virtual.yaml   its own car file
   ┌──────────────────┐     ┌──────────────────┐
   │ slots → parts    │     │ slots → parts    │◀── swap live: /system/swap_part
   │ follower mpc │     │ follower mpc │
   │ localization auto│     │ gps      real    │
   │ imu, gps, lidar  │     │ localization auto│
   │ safety locks     │     │ safety locks     │
   └──────────────────┘     └──────────────────┘
```

| Idea | What it means |
|---|---|
| **A car** | one stack in its own ROS domain: the real car on **42**, virtual cars on **61-80**. A wrong domain, or a domain that already has a car, refuses to start |
| **Who's who** | each car says its name, colour, kind and domain on `/system/car`, from its car file |
| **The car file** | `ros/bringup/aav_description/config/cars/real.yaml` or `virtual.yaml`: a list of **slots** |
| **A slot and its part** | a slot is a job; a part is the nodes doing it. Real car: follower, localization, imu, gps, lidar. Virtual car: follower, gps, localization |
| **A swap** | virtual cars only: follower and gps swap live (the Parts tab, or `/system/swap_part`); the sensor watchdog holds the car meanwhile. The real car changes a part only at its next start |
| **Safety locks** | sensor_mux, output_mux, watchdog, estop, spine_bridge: **never** slots, never swapped |
| **The world sim** (`aav_world`) | joins every car's domain, draws each car, and puts each virtual car's body into the others' Ravensim. Domain 42 is **watch only**: it publishes nothing there |

**What it is not, yet:**

| Not yet | So |
|---|---|
| Every node a slot | the drivers (joystick, RC, navigation), the planners and perception are still chosen by launch switches ([Switches](switches.md)) |
| Localization swapped live | restart the virtual car to change it |
| Real car parts swapped live | restart with another car file |
| The stands model on the car | checked in the simulator only (step 4) |

More: [the design](designs/2026-12-03_digital-twin.md),
[aav_parts](../ros/bringup/aav_parts/README.md).

---

## 4. Debugging

### The debugging screens

| Screen | Command | For | More |
|---|---|---|---|
| The world view (Bevy) | virtual: `pixi run ravensim`; the real car: `pixi run screens --car` (listen only) | 3D, the lidar, the map; pages SENSORS, WHERE AM I, WHAT IT SEES, PLAN | [aav_dev_window](../ros/view/aav_dev_window/README.md) |
| The HUD (raylib) | `pixi run hud` | speed, who drives, READY / NOT READY | [HUD](hud.md#the-hud-in-rust-raylib) |
| The map window | `pixi run map` | the street map; F2 the hardware page; D who is driving | [map window](hud.md#the-map-window-big-screen) |
| The hardware panel | `pixi run hw-panel` | every sensor's number; GRAPHS: the hops (this computer only) | [hardware panel](hud.md#the-graphs-page) |
| The tests window | `pixi run ladder` | the rungs, Run and Stop, each answer | [Proving it](proving-it.md) |
| The world sim | `pixi run world` | every car; attach to one | [part 3](#3-how-a-car-is-built-slots-and-parts) |

Add `--demo` to `hud`, `map` or `hw-panel` for pretend data. On the dash: [Car screens](car-screens.md).

### Every debug link

| What | Real car | Virtual car |
|---|---|---|
| The Orin's page (CAR, HOPS, Nodes, ROS) | <http://192.168.1.140:8780> | <http://localhost:8780> |
| The ESP32's page | `http://<its IP>/` (Rust: `/status.json`, `/ws`, `/log`) | <http://127.0.0.1:8766/bench> |
| The ESP32's log | USB: `pixi run esp first-check [port]`; C++: `ws://<IP>:81/` | `ws://127.0.0.1:8766/ws` |
| The hops as graphs | the Orin's HOPS tab | `pixi run hw-panel` (GRAPHS), or HOPS |
| The world view | `pixi run screens --car` (listen only) | `pixi run ravensim` |
| The HUD and the map | the dash Pi's screens | `pixi run screens --sim` |
| Every topic against the contract | `pixi run check car` | `pixi run check virtual` |
| Each stream's rate and frame | `pixi run drop-in` | `pixi run drop-in` |
| This laptop on the network | `pixi run doctor` | - |

### Debugging with or without hardware

| Problem | No hardware | On the bench | On the car |
|---|---|---|---|
| A topic missing | `virtualcar`, `check virtual` | `bench`, `bench-check` | `check car`; the CAR tab |
| The car won't move | `screens --sim`, map window D: who drives, which lock | `bench`, `keyboard --local` | the HUD's NOT READY line; HOPS |
| Steering or throttle wrong | `ladder run 1` | `rc-pad`; `esp qemu-check` | `car-test --stands`; HOPS |
| A sensor drops out | `sim-fault <sensor> stop` | the stand-ins in `bench` | `car_listen.sh`; [below](#when-the-gps-or-the-lidar-isnt-working) |
| Position wrong | `sim-fault gps drift`; replay a bag | - | `/localization/health`; record and replay |
| Speed overshoots | `actuator-test hold --sim` | `bench speed_loop:=...` | rung 3's `hold` |
| A stop too late | `sim-check --ghost` | `bench-check --geofence` | rung 2's `brake`; the Kar-Tech stop |

### When a screen says NEVER

NEVER: the topic has not arrived once since the screen opened.

| The screen says | Check |
|---|---|
| Street map **NO MAP YET**; `/map` and the EKFs NEVER | the Orin needs JetPack 7.2 and our stack first (TODO 5.1) |
| GPS STALE or NEVER | [the GPS table](#when-the-gps-or-the-lidar-isnt-working) |
| the ESP32's page won't open | its IP on the USB serial at boot |
| one sensor NEVER, the rest OK | the CAR tab on the Orin's page; then [Hardware debug](hardware-debug.md) |
| a node missing, or you don't know which | the **Nodes** tab (`/#nodes`): open a red line for the likely cause and the command to run |
| everything NEVER | this laptop isn't on the car's ROS network: `pixi run doctor` |

### When the GPS or the lidar isn't working

Run these from a laptop on the car's WiFi (`pixi run tools/ros.sh ros2 ...`), or on the
car (`~/aav-jazzy/aav.sh ros2 ...`).

**The GPS:** the u-blox on the localization Pi (`ublox_gps`, `machines/localization.yaml`)
→ `/sensors/gps/fix`, frame `gps_link`.

| Symptom | Command | Read it | Likely cause |
|---|---|---|---|
| No `/sensors/gps/fix` at all | `ros2 topic list \| grep gps`; `pixi run bash tools/net_map.sh` | `/aav/gps/fix` in domain 0 instead | the 2025-26 driver (Humble) runs, not ours in domain 42: on the Pi, `systemctl --user status aav-car` |
| Still none | on the Pi: `~/aav-jazzy/aav.sh tools/car_listen.sh` | `/dev/aav/gps` missing, or held | the cable, the udev rule, or another driver has the port |
| Messages, but `status: -1` | `ros2 topic echo --once /sensors/gps/fix` | `status.status` -1 = no fix | indoors, no sky, the antenna; a cold start outside can take minutes |
| A fix that jumps metres | `ros2 topic echo /sensors/gps/fix` for 2 min, parked | lat/lon wander; `position_covariance` big or 0 | buildings (multipath), a bad antenna place; covariance 0 = unknown |
| Topic there, nothing uses it | `ros2 topic info -v /sensors/gps/fix`; `ros2 topic hz /sensors/gps/fix` | QoS, publishers; about 10 Hz (the receiver's saved rate) | a wrong name or QoS mismatch |
| The Nodes tab shows the GPS amber | `ros2 topic hz /sensors/gps/fix` | under 4.5 Hz, the contract's | a new or reset receiver starts at 1 Hz: save `CFG-RATE-MEAS = 100` on it ([Learn: GPS](learn-gps.md)) |
| The health check warns | `ros2 topic echo /localization/health` | `gps_quality`, `timestamps`, `frames` | no fix, a bad sigma, a clock off (`chronyc sources`) |
| navsat_transform: "more than 20d from N pole" | `ros2 topic echo --once /sensors/gps/fix` | lat/lon 0 or NaN | a fix with no position, or a wrong datum in `navsat.yaml` (a placeholder on campus today) |
| The geofence holds every program | `ros2 topic echo /safety/geofence/state` | no fix, OUTSIDE or JUMP | wait for a fix; `pixi run clear geofence` once back inside |

Not built yet: a parked GPS report (fix rate, status, spread over 2 min, one verdict) (TODO.md, section 8).

**The lidar:** the Velodyne (.201) sends UDP 2368 to the Orin → `/sensors/lidar/packets`
→ `/sensors/lidar/points` (10 Hz, `lidar_link`).

| Symptom | Command | Likely cause |
|---|---|---|
| No `packets` | on the Orin: `~/aav-jazzy/aav.sh tools/car_listen.sh` | the 2025-26 driver still holds port 2368; the cable; the lidar's power |
| `packets` but no `points` | `ros2 topic hz /sensors/lidar/points` | the cloud node not running: our stack's log |
| Points, but no screen shows them | `ros2 run tf2_ros tf2_echo base_link lidar_link` | `lidar_link` missing: the description isn't running |
| Under 10 Hz | `pixi run drop-in` | the network, or the Orin busy (`tegrastats`) |

### When a screen says NO CAMERA

The camera is optional: the car still drives, but **no stop sign is seen**. The HUD
shows NO CAMERA in red, and the web page's Nodes tab a NO CAMERA row (12 Dec).

| Words after NO CAMERA | Likely cause | Fix |
|---|---|---|
| `... is missing. Make it with ...` | the model file isn't there | export it on a laptop (`pixi run -e ml python3 tools/export_model.py --format onnx`) and copy it to `models/` (docs/perception.md) |
| `no ONNX Runtime library` | the car kit's Jetson ONNX Runtime isn't installed | `car_install.sh` with the kit's `onnxruntime/` (docs/onnx.md) |
| `decoder:=... which this computer lacks` | no decoder program | the Orin's JetPack GStreamer, or `decoder: auto` |
| `detector: none` | the machine file turns it off on purpose | `detector: rfdetr` in `camera_stream` |

Read it whole: `ros2 topic echo --once --qos-durability transient_local /perception/camera/status`.

### Recording, and the work at home

Record on **the Orin**, beside the lidar: a laptop on WiFi drops the lidar and cameras
(up to 87 GB an hour). Bags go in `bags/<date>_<name>/`; they stay out of git.

| Command | Where | Records | Good |
|---|---|---|---|
| `~/aav-jazzy/aav.sh tools/record.sh --lidar <session>` | Orin | every session: inputs, commands, what the stack decided, the lidar | a folder in `bags/` |
| `... tools/record.sh --video <session>` | Orin | the cameras' H.264 too | `video/*.ts` play |
| `~/aav-jazzy/aav.sh tools/record.sh --mapping --name lot` | Orin | a mapping drive: every raw sensor, checked first | `summary.md`: **good** for NDT, SLAM |
| `pixi run record-drive --check` | laptop | only the checks: disk, rates, clocks, frames | every check OK |
| `rsync -a <user>@192.168.1.140:aav/bags/ ~/aav-bags/jetson/` | Mac | copy home | the folders |

At home, no car ([Recording](recording.md), [Maps from drives](maps-from-drives.md)):

| Command | Does |
|---|---|
| `pixi run record-drive --summary bags/<folder>` | the summary again |
| `pixi run map-drive bags/<folder>` | KISS-SLAM's path, NDT's map and a 2D map |
| `pixi run ndt-map --out maps/ndt/<place> build bags/<folder>/bag --poses /localization/odom/global` | NDT's map from the EKF's poses (blurrier) |
| `pixi run map-edit bags/<folder>/map` | look at the map, fix it |
| `pixi run tools/ros.sh python3 tools/score_drive.py bags/<folder>` | one scorecard for the drive |
| `pixi run -e rerun view-bag bags/<folder>/bag/<file>.mcap` | the recording in Rerun |
| Replay: `pixi run tools/ros.sh --local ros2 launch aav_bringup replay.launch.py`, then `ros2 bag play <bag> --clock` (topics: the launch file's top) | the car's own EKFs on yesterday's drive; `pixi run check replay` |
| `pixi run replay <bag>`: one command | **not built yet** (TODO.md, section 2) |

---

## 5. Upgrade the car's computers

Order and sign-offs: [Car day, Day B](car-day.md#day-b-upgrades-and-the-reflash), after a
backup and a proven restore. Each computer: [Car setup](car-setup.md). Addresses and
logins: [part 1](#1-where-things-run-and-their-addresses).

| Computer | For the full test |
|---|---|
| The Orin | **reflash to JetPack 7.2** ([step 6](car-setup.md#step-6-the-orin-to-jetpack-72)), then our kit; the TensorRT engine again |
| The Motor Pi | already ours at boot (`motor_pi_alone`); 24.04 after the Rust ESP32 |
| The localization Pi | 24.04, ours; check its service runs |
| The dash Pi | 24.04 Desktop |
| The camera Pis | `apt full-upgrade`, our `mediamtx.yml` |

| Command | Where | Does | Good |
|---|---|---|---|
| `pixi run car-kit`, then `scp -r car-kit <user>@<address>:~/` | Mac | the offline installer | `car-kit/`, about 2.3 GB |
| `bash ~/car-kit/car_setup.sh <role>` | that computer | a dry run: prints every step | no STOP line |
| `bash ~/car-kit/car_setup.sh <role> install --apply`, then `services --apply` | that computer | our code, then our stack at boot | `done` |
| `bash ~/car-kit/car_setup.sh <role> check` | that computer | read-only check | Ubuntu 24.04 (JetPack 7.2), no STOP |
| `systemctl --user status aav-car`; `journalctl --user -u aav-car -f` | that computer | is our stack running; its log | `active (running)`, no restart loop |
| `~/aav-jazzy/aav.sh tools/car_listen.sh` | that computer | the devices, and who holds each | each found; held by ours, not the 2025-26 code |

Then [After the install](after-install.md), all of it.
