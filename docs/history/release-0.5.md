# 0.5: the release before 0.9

<p class="release-line">The AAV 2026–27 autonomy stack · 12 December 2026</p>

> **The newest is [0.9](../release-0.9.md)** (23 Dec).
>
> **0.5 is a phase, not a tag** (Ben, 17 Nov: the numbers are "just for me to make sense of
> the phases"). It began when [0.4-rc1](release-0.4-rc1.md) went to the car on
> 18 Nov. What is true right now: [Status](../status.md) and [Features](../features.md).

<div class="pitch"><p><b>One stack, a twin of the campus, screens in a browser.</b> The car
drives on our Rust ESP32 with the RC's new sticks; the simulator became a digital twin with
virtual cars that swap parts as they drive; the screens moved into a web page; and the
driving became one MPC on one trajectory. Next: Gate 3, and the browser taking over the
last local windows.</p></div>

<div class="tiles">
<div class="tile"><b>2,374</b><span>tests, 0 failures (12 Dec, the fork's checks branch)</span></div>
<div class="tile"><b>38</b><span>pull requests merged since 18 Nov</span></div>
<div class="tile"><b>28 Nov</b><span>the Rust ESP32 drives the real car</span></div>
<div class="tile"><b>1</b><span>MPC, on one trajectory (was five trackers)</span></div>
</div>

## What's new since 0.4-rc1

### On the car

| What | Who | PR |
|---|---|---|
| The **Rust ESP32** drives the car, replacing the 2025-26 C++ (start at 475/525, steer at 2.2 rad/s) | Arsh | #52 |
| The **RC reworked**: the right stick takes the car and gives it back; the left stick is one pedal with a brake band; the RC outranks the computer on the ESP32; failsafe 1000 | Arsh | #35, #36, #38 |
| **Eco and Sport** drive modes on the RC's SwB (open loop: 0.9 m/s at full throttle, Eco 600, Sport 700) | Senura, Arsh | #60, #65 |
| The open-loop throttle starts where the wheels turn; no creep below it | Arsh | #49, #55 |
| A **machine file for every Pi**; each Motor Pi's own serial port and frame version from its `car.env` | Ben, Senura | #37, #59 |
| The dash's Pi 4 runs the screens (Mesa reports OpenGL 3.3) | Senura | #58 |
| **`vehicle.yaml`: 18 measured values** (T5.5), and a tag on every other number | Arsh | #69 |
| The **GPS is now a NEO-M9N**: the ZED-F9R's antenna input failed; no RTK, no built-in IMU ([the GPS guide](../learn-gps.md#3-our-receiver-u-blox-neo-m9n)) | Senura | #80 |
| The real gyro's bias, and the localization checked in the simulator (T6.1, T6.3) | Betsi | #70, #76 |
| A **test card** for every car session, and Gate 2's state ([test card](../test-card.md)) | Nitish | #72 |

### Driving

| What | PR |
|---|---|
| **One MPC** (`mpc`): calm, the barriers, the trajectory's speed, the steering's lag; the Python trackers removed ([design](../designs/2026-12-03_one-mpc.md)) | #64, #67 |
| **The trajectory** the default: one speed plan the HUD, ego and the follower share ([trajectories](../designs/2026-11-30_trajectories.md)) | #63, #67 |
| The **smooth lane join**, NDT by default, the stop-line and coasting fixes | #64, #67 |
| The tight-turn check back, in Ravensim (T5.4) | Nitish, #75 |
| A held car backs up and looks; frame version 4 (wheel speed); the car command as a challenger ("Ackermann all the way down") | #63 |
| The lane map ours, from OpenStreetMap; RavenTiles map tiles ([map tiles](../map-tiles.md)) | #64 |

### The simulator and the digital twin

| What | PR |
|---|---|
| **The digital twin**: car files, slots and parts; `parts_keeper` swaps a virtual car's part while it drives ([design](../designs/2026-12-03_digital-twin.md)) | #73 |
| **Virtual cars side by side** on the campus (`pixi run virtualcars`, `pixi run twin-demo`), and the **world sim** (`pixi run world`) showing every car, real and virtual | #73 |
| The virtual car starts outside the EDC, with the Rust virtual ESP32 | #54 |
| **Sensor noise and gravity** as components (`sensor_noise:=measured`): IMU bias and walk; GPS drift, multipath and dropouts from the buildings ([design](../designs/2026-12-06_physics-and-sensor-parts.md)) | #73 |
| Ravensim as the car: eight screens became four | #48 |

### Screens

| What | PR |
|---|---|
| **The web page** (`aav_web`): CAR, HOPS, NODES (with "why" for each trouble), ROS, DRIVE (GO held), PARTS, VIEWS (WebGPU, WebGL2 fallback) and the car picker | #73 |
| **The Tests tab**: the test ladder in a browser (`pixi run tests-page`) | #74 |
| The HUD's **campus face** and the map's extras | #74 |
| RViz, Foxglove and Lichtblick removed; their views live in the developer window | #54 |

### Tests and CI

| What | Who | PR |
|---|---|---|
| The **test ladder**, the dry run, the jacks | Ben | #47 |
| The merge queue; merge commits, not squash; Rust caches shared; docs-only PRs skip the build; Python tests once each | Arsh | #32, #39, #42, #43, #45, #71 |
| A PS4 pad as the FS-i6X on a laptop | Arsh | #44 |

### Waiting as pull requests (on Ben's fork)

| Branch | What |
|---|---|
| #79 `fix-scripted-start` | the simulator and car start again: the scripted driver's top speed has its own name |
| `checks` | the code audit's fixes; NaN-safe commands and safety filter; the simulated IMU announces itself; the YAML reader replaced (pure Rust, no `unsafe`); safe raylib wrappers; tests for the locks |
| `imports` | the Python import paths, one helper instead of 245 skipped lint lines |
| `night-fixes` | the watchdog on speed and steering, the Pi bridge's clock, the goal leash, `/system/source`'s queue, frame version 2 by default, NO CAMERA shown loudly |

---

## Run it

| To | Command |
|---|---|
| a virtual car (Ravensim, the whole stack, the web page on 8780) | `pixi run virtualcar` |
| watch it (the world view on the one running) | `pixi run ravensim` |
| several virtual cars, the world sim and the browser views | `pixi run twin-demo` |
| every screen for whichever car runs | `pixi run screens` |
| the tests in a browser | `pixi run tests-page` |
| the real car, one computer | `pixi run car <machine>` ([Try the car](../try-the-car.md)) |
| is this laptop ready for car day? | `pixi run car-day-check` |

---

## On the real car

| Has run on the car | When |
|---|---|
| Driven by RC on the Rust ESP32, Eco and Sport | since 28 Nov |
| A 22-minute RC drive with the NEO-M9N: a 3D fix in every epoch | 4 Dec |
| 18 measured values into `vehicle.yaml` | T5.5, 8 Dec |

**Untested on the car:** the stack driving itself (navigation, the one MPC, NDT on the
campus), the camera's stop signs, the web page's DRIVE tab, the joystick (T5.6), and
Gate 2's timeout timed on the car ([Gate 2 today](../test-card.md#gate-2-today)).

## Known issues

| Issue | Where it stands |
|---|---|
| The GPS drifts, and `ekf_global` follows it (1.4-1.8 m off for 100 s in the simulator, 6 Dec) | a league run under the NEO-M9N's numbers: [world systems](../designs/2026-12-12_world-systems.md), step 1 |
| A missing camera model is only a log line | `night-fixes`: NO CAMERA on the HUD and the web page |
| The watchdog doesn't watch speed and steering | `night-fixes` |
| The ESP32 link sends frame version 1, with no heartbeat counter | `night-fixes`: version 2 by default, for the hardware lead to confirm on the bench |
| The camera isn't proven on the car | it stays optional until it is |
| `panel-feed`'s web-driver timing test fails in a debug build | passes in the full test (release) |

## Before 0.5 is done

Ben's list (10 Dec); the order is proposed:

| # | What | State |
|---|---|---|
| 1 | #73 and #74 merged | ✅ 12 Dec |
| 2 | #79, then `checks`, `imports`, `night-fixes` | open |
| 3 | Gate 3, closed loop (18 Dec): steering, wheel speed and brake read back | ⬜ the sensors aren't fitted |
| 4 | The browser's jobs: commands, the world screen, the editor, the relay | 🔧 |
| 5 | Each local window deleted once its browser twin works | ⬜ |
| 6 | The Python fall-backs trimmed; the `_rs` names dropped; old docs to history | 🔧 |
| 7 | The GPS retune (world systems, step 1) | ⬜ designed 12 Dec |

## Older releases

[0.4-rc1 on the car](release-0.4-rc1.md) (18 Nov) · [0.4](release-0.4.md) ·
[the 0.4 guide](release-0.4-guide.md) · [0.2 and 0.3](release-0.2.md)
