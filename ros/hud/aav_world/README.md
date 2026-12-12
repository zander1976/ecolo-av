# aav_world

## Overview

**The world sim** (the digital twin, step 4,
[the design](../../../docs/designs/2026-12-03_digital-twin.md#6-the-world-sim)): one window
on a laptop that shows **every car** on the campus, real and virtual, each in its own ROS
domain. It watches; the only thing it sends is the virtual cars' bodies and, with `--sky`,
one sky for their GPS (never anything to the real car).

```text
                 aav_world (laptop): one rclrs context per domain
       /  watch only, SUBNET   |  LOCALHOST       \  LOCALHOST
   domain 42               domain 61            domain 62 ...
   the real car            virtual car 1        virtual car 2
```

| You see | From |
|---|---|
| each car as a car (one `bsn!` car scene: body, wheels, seat, sensor mast) in its colour, its name and domain over it | `/system/car` (who), `/localization/odom/global` (where) |
| a red outline round a car with a part on anything but real data | `/system/parts` |
| the CARS window: each car, Attach / Detach | |
| once attached: its voxels (the scene's cubes), its lidar (white dots), a follow camera; the developer window's panels | `/perception/voxels/cubes`, `/sensors/lidar/points` |

![The world sim, pretend data: three cars, mppi-1 attached](../../../docs/img/world-sim-pretend.png)

## Subdirectories & Boundaries

| Path | What it is |
|---|---|
| [`crates/world-core`](./crates/world-core/README.md) | the logic, no ROS, no Bevy: the car registry, the colours, the guard, pose extrapolation. Tested by `tools/test.sh` |
| [`crates/world-ros`](./crates/world-ros/README.md) | a ROS context per domain from its `Plan` (no Bevy, no messages): `open_context`, `plan_node`, `qos`; shared with `aav_web --domains` |
| [`crates/world-app`](./crates/world-app/README.md) | the Bevy window (binary `aav_world`); its `ros` feature joins the domains (`src/ros.rs`) |
| `../aav_dev_window/crates/world-view` | the scene and the panels it draws with, shared with the developer window |

## Interface

```sh
pixi run world                       # 42 and 61-80; needs pixi run build first
pixi run world --domains 61,62       # only these
pixi run world --attach mppi-1       # attached as soon as that car is heard
pixi run world --pretend             # three pretend cars: no ROS, no build
pixi run world --pretend --attach mppi-1 --seconds 6 --screenshot /tmp/world.png
pixi run world --domains 61,62 --chunks maps/campus/chunks   # the map's cubes and stop signs too
pixi run world --domains 61,62 --hidden   # no window on the screen (twin-demo with AAV_NO_OPEN)
pixi run world --domains 61,62 --sky      # one sky for the virtual cars' GPS (W2)
```

`--hidden` (6 Dec): the window is never shown, but the world sim still runs: it still puts
each virtual car's body into the others' Ravensim, which every car waits for before it
drives (`virtual_goal.py --others`). Without it, a test's twin-demo either opened a window
on Ben's screen or left its cars parked.

`--chunks DIR` (`twin-demo` gives it): the map's static cells (RavenTiles' `cells/`) blue
round the attached car, lighter the higher, and the stop signs of `DIR/../campus.sdf` as a
post and a red octagon (key Y). The raw lidar dots and the 3D view's words only with key I.

A car appears only once it says who it is: start it with a car file
(`pixi run virtualcar car_file:=...`, `ROS_DOMAIN_ID` in 61-80).

**Per domain** (node `aav_world`; `src/ros.rs` lists them):

| | the real car (42) | a virtual car (61-80) |
|---|---|---|
| discovery | SUBNET | LOCALHOST |
| publishers | none | with `--sky` only: `/vehicle/sim/sky` (latched, once) |
| services | none | none |
| service clients | none | `spawn_entity` (each other car's body, `model://car`, once), `set_entity_state` (it, at that car's truth, 10 Hz) |
| `/vehicle/sim/truth` | not read | best-effort: where this car's body goes in the others |
| rosout, parameter services | off | off |
| `/system/car`, `/system/parts` | best-effort | reliable, transient local |
| `/localization/odom/global` | best-effort | best-effort |
| lidar, voxels | best-effort, attached only | best-effort, attached only |

## DQ5: one process, both ranges (measured 3 Dec)

| Question | Answer |
|---|---|
| Can one process keep 61-80 on this computer and reach 42 over the network? | **Yes.** rcl reads `ROS_AUTOMATIC_DISCOVERY_RANGE` when each context starts, and Cyclone DDS makes one DDS domain per domain id with that range. Cyclone's own log: domain 61 `AllowMulticast false`, `Peer localhost`; domain 62 `AllowMulticast default`. Only 62 opened the multicast ports (22900, 22901). No link process needed |
| Does a best-effort reader get a latched `/system/car`? | **No**, only a reliable one does. So `car_announcer` says it again every 2 s |
| Was SUBNET heard between two processes on this Mac? | No: this WiFi blocks multicast (two plain `ros2` processes failed too; `docs/mac.md`). Not checked on the real car |

`cargo run --release --features ros --example dq5 -- 12 61:LOCALHOST 62:SUBNET` repeats it.

## The other cars' bodies (step 5)

With two or more virtual cars (`pixi run virtualcars mppi_lag mpc_lag_rs`), the world sim
puts each car's body into every other car's Ravensim, so each car's lidar and cameras see
the others and its stack brakes for them (world-core `others`):

```text
  mppi_lag-1 (61): /vehicle/sim/truth ──> aav_world ──> spawn_entity once, then
                                                        set_entity_state at 10 Hz ──> Ravensim on 62
```

The body is `aav_sim_models/models/car`: its rays meet the measured box. A car that stops
talking keeps its body where it was. Never into the real car's domain, and the real car's
body is never put anywhere.

**CUJ 2, by hand (3 Dec, M4 Max):** `pixi run virtualcars mppi_lag mpc_lag_rs --no-cameras
spot:=p4` (domains 61, 62; 5 m apart in lot P4), `pixi run world --domains 61,62`, then the
University tour's first goal (87.7, -72.6) to both:

| Seen | |
|---|---|
| each Ravensim got the other's body (`sim_cameras: placed models: [mpc_lag_rs-2]`) | both cars' logs |
| each lidar hit the other's body: about 990 points a scan at 5 m at the start, 10-30 at 35 m | a listener on each domain: lidar points inside the other body's box |
| the MPC car reached the goal first and stood there; MPPI came after it at 2.4 m/s, its kept path "blocked", and stopped 3 m from it (closest 1.7 m between the two `base_link`s, side by side, no touch) | the truth on each domain |
| the MPC car, standing, saw MPPI come: `WAIT: moving`; at the start its stop zone held it for MPPI's body beside it | its behaviour and command mux |

With cameras on, two cars and the world sim were too much for this Mac then: MPPI's first
plan timed out (`no path (Timeout)`) and it never left.

**CUJ 2 again, with cameras (4 Dec):** `pixi run virtualcars mppi_lag mpc_lag_rs spot:=p4
--goal 87.7,-72.6,-1.1764`, then, once both print "started", `pixi run world --domains
61,62 --attach mppi_lag-1 --seconds 170 --screenshot ...`:

| Seen | |
|---|---|
| each goal sent once, when the car was ready and the other's body placed in its Ravensim | `<car>-goal.log` |
| the MPC car reached its spot (10 m on) in 42 s; MPPI waited twice for it (`WAIT: moving`) and reached the goal in 59 s | the same, and each behaviour's log |
| no stop-zone stop in either car; one CPU each way: 3.4 and 3.7 cores driving, the world sim 1.2 | the logs; `ps` |
| the picture: both cars, MPPI behind the MPC car on University Drive, with the panels and labels | `~/aav-tests/2026-12-twin-fix/cuj2-cameras.png` |

What went wrong on the way, and the fix:

| Run | What | Fix |
|---|---|---|
| goal senders started beside the launches | both cars refused their domains (`already has car 'a stack with no car file'`): the sender's node was there first | each sender starts once its car's nodes start |
| the world sim started late | both cars reached the goal before the bodies came: no CUJ | the sender waits for the others' bodies too |
| one goal for both | the second planned to the first's parked spot, `no path (207)` | a spot each, 10 m apart along the goal's heading |
| the MPC car held for MPPI crossing (3 runs) | it never moved again (`moved under 0.5 m in 10 s` until aborted) | `mpc_lag_rs` waits out the hold and restarts its estimate (not yet seen on a held car) |
| a second good run | the MPC car reached its spot; MPPI's first plan failed at once, `map -> odom -> base_link is 1.6 s old` | none: a moment of load; the goal stands as sent once |

## Invariants

- **One sky** (`--sky`, [W2](../../../docs/designs/2026-12-12_world-systems.md#2-w2-one-sky)):
  `aav_description`'s `config/sensors/sky.yaml` (seed, sigma 0.49 m, tau 300 s, 70 % shared;
  compiled in, world-core `sky.rs`), with this run's start as the epoch, sent once, latched,
  on `/vehicle/sim/sky` in each virtual car's domain. Each car's Ravensim takes it only
  before its first fix, so a car started before the world sim keeps its own drift.
- **Nothing written into domain 42**: every context, node, subscription and client is made
  from world-core's `Plan`, and `Plan::check` refuses a publisher, a service client, rosout,
  parameter services or a reliable subscription there. `tests/real_car_guard.rs` counts them in ROS itself.
- Its own Cargo workspace, no `package.xml`: colcon and the car never build Bevy. It runs
  on laptops, never the Orin.
- A car is found only by its `/system/car`.

## Verification

```sh
cd ros/hud/aav_world && cargo test -p world-core            # tools/test.sh runs it
ROS_DOMAIN_ID=140 tools/ros.sh --local bash -c 'cd ros/hud/aav_world && cargo test --release --features ros --test real_car_guard'
```

Tested 3 Dec on Ben's MacBook: world-core's tests, the guard test on domain 140, DQ5
above, `--pretend` (the picture). Not checked on the real car (CUJ 1).

**The hand check** (3 Dec): a virtual car (`sim.launch.py setup:=car car_file:=virtual.yaml
cameras:=false`, domain 61, LOCALHOST), then `pixi run world --domains 61 --attach mppi-1
--seconds 40`, then `drive-to-point --sim --ahead 20`:

| Seen | |
|---|---|
| found by its `/system/car`, attached; its lidar, its voxels, the follow camera; the red SIM outline | the picture |
| it moved on screen while it drove: start x -196.00 y -91.00, at the picture x -200.45 y -86.12 (6.6 m) | `--seconds` prints each car's pose |

`--screenshot` is taken from an off-screen picture of the scene (a second camera that
follows the scene's), so it is never black when the window is hidden or behind another
(macOS draws no hidden window). The panels, the CARS window and the labels (egui) are in
it since 4 Dec: for the last second egui draws into a transparent picture of its own, the
window's size in points, laid over the scene's on the CPU (`src/glass.rs`); the window
shows no panels for that second. egui on the scene's own picture is refused by Bevy 0.20
(the window's colour paired with the picture's depth, a validation error).
