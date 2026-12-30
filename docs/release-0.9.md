# 0.9: the release candidate for car day

<p class="release-line">The AAV 2026–27 autonomy stack · 26 December 2026, with what came after</p>

> **0.9 is a phase, not a tag** (Ben, 17 Nov: the numbers are "just for me to make sense of
> the phases"). It is 0.6 to 0.9 together, in pull request [#88](https://github.com/AAV-2025-2026/ecolo-av/pull/88), waiting for the
> team to review (winter break). What is true right now: [Status](status.md) and
> [Features](features.md).

<div class="pitch"><p><b>Nothing new: finished, tested, ready for the car.</b> Rust on
every computer of the car; the lane layer is the map's lanes; rclrs carries the upstream
fixes we need. The simulator's checks found three behaviour bugs that 2,196 unit tests
missed; all three are fixed. Next: the car, on stands first.</p></div>

<div class="tiles">
<div class="tile"><b>2,233</b><span>tests, 0 failures (`pixi run test`)</span></div>
<div class="tile"><b>0</b><span>Python programs on the car</span></div>
<div class="tile"><b>8</b><span>upstream rclrs fixes we build (#753 ours)</span></div>
<div class="tile"><b>0</b><span>runs of the stack on the real car since 0.5</span></div>
</div>

## What's new since 0.5

Each row's details are in [Features](features.md), under its date.

| Phase | What |
|---|---|
| **0.6** (15-17 Dec) | Python off the car: every node the car starts is Rust (ego, behaviour, the watchdogs, the muxes, the radar, the battery, the camera stream, the scripted driver, the UART bridge, the RC); the detector (RF-DETR Nano) in Rust through ONNX; MPPI removed, the one MPC the only follower; the timing fixes |
| **0.7** (17-18 Dec) | profiling (`pixi run profile`, `benchmark`, `latency`); the map joiner's steps 1-7; the lane layer in the map tiles; RavenBody's steps 0-9 |
| **0.8** (18-21 Dec) | Places as the home, RUN ALL, the Lab page and the Monitor; pass or wait behind what stands in the lane; the people stop's cross traffic; the rclrs `is_ready` fix; Rust 1.100 |
| **0.9** (21-23 Dec) | the lane layer the default (`lane_graph:=lanemap`); the ghost obstacle in Rust; kerbs baked into the tiles (`kerb-bake`); the level body's speed from the wheels, and a hard-stop verdict with its uncertainty; the ROS watcher in every Rust node, on by default (`watch:=false` turns it off; `trace:=`); the results and Health pages; rclrs from `aav/0.8-fixes`; a panic ends a program loudly (`panic = "abort"`) |

### Found and fixed on 22 Dec

The lane layer became the default, and the simulator's checks found what the unit tests
could not:

| Bug | What it did | Found by |
|---|---|---|
| The lane line was smoothed off every road | in a lot, the road ahead ended 1.5 m short of the goal: the car stopped short | `course s-course` |
| A lot read as "out of the lane" | the car went round a walker instead of waiting; the walker walked into its side | `course s-course-walker` (2 of 3) |
| The oncoming lane was never found | `pass_stretch` asked lanes.yaml's road list, empty with the layer: the car pulled out with a car coming | `sim-check --pass-wait` long-blocked (0 of 3) |

## Tested on 22-23 Dec

On Ben's MacBook (M4 Max), Ravensim, `next-09`. Each run waited for a quiet computer (load
under 6).

### The checks

| Check | Result |
|---|---|
| `pixi run test` | 23 Dec: 2,195 tests, 0 failures, 5 skipped (22 Dec's 2,214 counted a removed package's old results) |
| `ladder all --sim`, `lab-sim`, `run-all`, `showcase` | pass; showcase 9 of 9 |
| `sim-check` (the road world) | 9 of 9 |
| pass or wait (`--pass-wait`, 6 cases × 3 runs) | 22 Dec: 18 of 18; long-blocked off the lane 0.20 m at most |
| the same, 23 Dec (rclrs with #652, `panic = "abort"`) | 16 of 18; the two that failed (traffic, person), run again 5 times each: 5 of 5 and 5 of 5 (Known issues) |
| the oncoming lane, movers, people, faults, ghost | pass |
| `course s-course`, `s-course-walker`, `parked-car` (`nightly`) | 3 of 3 each |
| after the audit fixes (23 Dec, night): `pixi run test` | 2,196 tests, 0 failures, 5 skipped |
| the same: `sim-check`; `--pass-wait` (6 cases × 1 run); `--parked-car`; `--faults`; `--movers` | 10 of 10; 6 of 6, the person 0.71 m clear; pass; 28 of 28; 22 of 22. Every session's new "nothing touched": pass |
| the same: `course s-course`, `s-course-walker` (once each; a wall contact now fails a course) | passed, passed |
| **26 Dec, the final version**: `pixi run test`; `rust-lint` | 2,233 tests, 0 failures, 5 skipped; clean |
| **26 Dec, on the honest car**, the final build: `sim-check --pass-wait`; `--pass-oncoming-only`; `--behaviour-only`; `course s-course`, `s-course-walker` | 6 of 6; pass; pass; passed, passed |
| the same: the parked car and plan-around, 6 runs each | 12 of 12 (before the last fix: 6 of 8) |
| 26 Dec, before the passing fixes (nothing else changed after): kerb, movers, faults, the obstacles in front and behind, the base run, a hidden car | pass |
| the same: 10 people drawn at random (`--people-seed 3109`, `54185`) | 10 of 10, 0.40 m clear at the closest. Two walked into the car once it stood: the simulator's walkers are blind |
| `hard-stop --runs 6` | the level body +6.7 % (±2.2) at the peak: good |
| perception | every thing kept; 0.09-0.27 m off; cars named 100 %, people 1 of 2, cones 0 |
| the drone and the robot | pass |
| `rust-lint`, the docs build | clean, pass |

### Tested again on 30 December

The version of the pull request, on the same Mac. One run each unless it says more.

| Check | Result |
|---|---|
| `sim-check`; `--faults`; `--movers`; `--people-only` | all pass |
| `--pass-wait`, 6 cases | 5 of 6: the traffic drove off before our car had stood long enough to count. The check now waits for our car; 3 of 3 since |
| **`--actuator-faults`** | **found a real fault**: with the car's own coarse wheels, a dead brake was never said ([safety case](safety-case.md)). Fixed; said in 2 of 2 since |
| `lab-sim`; `course s-course` (twice), `s-course-walker`; the parked car | all pass |
| The tours: the lot, University Drive, the campus | 10 of 10 legs; sway 0.019, 0.035, 0.082 (13 Dec: 0.021, 0.038, 0.093) |
| **The tours again** | the lot and University Drive 7 of 7; **the campus 1 of 3: a false stop**. Setting off, the wheels' count runs up to 0.25 s late, and the GPS check took that for a wrong wheel. Fixed: it now allows for the lateness, as the IMU check already did. Since then: the campus 9 of 9 legs in 3 tours, the lot and University Drive 7 of 7 |

### Latency (medians, from the lidar's picture)

| Lidar | Cubes | Costmap | Plan | Steering | The car moves |
|---|---|---|---|---|---|
| 0.07 s | 0.11 s | 0.27 s | 0.47 s | 0.78 s | 1.32 s |

### CPU (the whole stack, share of one core)

| Run | Mean of 3 |
|---|---|
| `/clock` 1000 Hz (the default), watcher off | 130.0 % |
| `/clock` 1000 Hz, watcher on (`watch:=true`) | 132.3 % (+2.3: the watcher's cost) |
| `/clock` 100 Hz, watcher off (2 runs) | 119 % (75 % without the simulator) |

`/clock` costs about 11 points: the car has none. Compare runs only at the same load: the
same code measured 18 % higher on a busy evening.

## Audit fixes, 23 Dec

[The audit](history/audit-2026-12-23-code-and-design.md) (Ben, 23 Dec). The small,
confirmed fixes came the same day (below), the larger ones on 24-26 Dec ([next](#audit-fixes-24-26-dec)).

| Fix | Audit |
|---|---|
| The behaviour planner holds when the things go silent ("things silent"), no longer reading it as "nothing there" | 1.6 (a) |
| Ego's road-ahead strip has an age: a stale one allows 0 m/s | 1.6 (b) |
| Ego's time step is never negative (a clock stepped back) | 1.12, part |
| The real car waits behind a thing standing in its lane (`go_round:=false`; Ben's pick); the sim keeps passing | 9 plan 1-2, part |
| The lattice planner: a lethal cell blocks even beside an unknown one | 9 plan 3 |
| The MPC's "reached" check resets for a new goal | 6 |
| The spine's timeout test fails if the brake comes late | 6 |
| `boards/pico2` holds the brake while idle | 9 fw 11, part |
| A lost RC on `rc via ros` holds a stop instead of letting go of the slot | 9 gate 4 |
| The web page refuses a write with no `Origin` header | 5.4, part |
| The radar driver restarts after a USB glitch | 9 pose 10 |
| `car_kit.sh` refuses to delete a folder that isn't a kit | 6 |
| `replay_commands.sh` refuses `--loop` and needs the word `replay` typed | 9 gate 9 |
| Ravensim's car outline from `vehicle.yaml` | 9 sim 4 |
| Every sim-check session fails on a contact; a wall contact fails a course | 9 sim 1 |
| The docs: the ESP32's firmware (Rust since 28 Nov), the e-stop's layers, a lost RC on Computer, `gps_guard`, the back-up line, no Python fall-backs | 4, 6, 9 pose 10 |

Reversing stays on the car (Ben, 23 Dec: "We need reverse on the car becasue it has
terrible turning").

## Audit fixes, 24-26 Dec

Ben went through every group on 24 Dec and chose. **None of it changes normal driving**: only
what happens when something breaks, and how honestly the simulator tests it. Every row, with
its number: [the list](history/todo-done.md#the-whole-list-as-it-was-on-26-dec-before-the-finish).

| Group | What the car does now |
|---|---|
| **Stopping** | an e-stop is a state one node keeps: only a person clears it, and a restart doesn't. After an e-stop or a fault every goal ends. A person arms the UART car. From stale to braking in 0.5 s, written down |
| **Who may drive** | only `ego` may command the backend. A guard stops **every** program for an obstacle, not only navigation. A scripted drive ends if it takes too long or the car doesn't move. Two stacks at once: refused |
| **Watching** | the joystick, each camera, the detector and NDT against the GPS are watched, and stop the car when they fail |
| **The boards** | the ESP32 limits its own speed; idle means full brake; a repeated wheel count means nothing; the RC taking over means a person arms the computer again. **Needs one flash** |
| **Reversing** | the car waits 20 s before it backs up, and never into anything on its map |
| **Where it is** | one map projection, in true metres; the lidar's cloud corrected for the car's own motion |
| **Seeing** | a low thing stays on the map when the lidar passes over it; a stop sign needs 3 pictures; a new thing shaped like a person is one at once |
| **Junctions and passing** | a gap in the traffic before it crosses; no pass when it isn't sure what is coming; no passing at all on the real car yet |
| **Car day** | the installer keeps the version before, and goes back to it (`car_install.sh --back`). The car starts at 0.3 m/s |
| **The simulator** | the sensors' measured noise, a new seed each run; a car the stack wasn't told about; today's ESP32 in the loop ([an honest car](simulation.md#an-honest-car-26-dec)) |

### What the honest simulator found (26 Dec)

They would have happened on the real car too (the last one once it may pass).

| Found | Fixed |
|---|---|
| **Normal driving stopped the car.** The car's wheels count 8 pulses a turn, so their speed moves in steps of 0.28 m/s; the wheel check took the steps for a fault | it compares half a window with the next ([how](simulation.md#frozen-wheels)) |
| **After a wait the car set off crooked**, its heading up to 35° wrong for a few metres: the filter turned the car to explain the GPS's slow drift | it trusts the GPS 3 times less: under 3° for 95 % of the time ([how](learn-localization.md#why-the-filter-trusts-the-gps-3-times-less-26-dec)). A long wait with a gyro that drifts can still give 20° for a moment |
| **A kerb that was gone still held the car**: the costmap kept its own copy of the mark | the kerbs' memory is the only one ([kerbs](kerbs.md#one-memory-not-two-26-dec)) |
| **Coming back from a pass, the car stopped across the line** for 3-5 s with nothing coming: under 1 m out it took the pass as not begun | a pass begun is finished until the car is back in its lane ([stopping](stopping.md#a-pass-waits-for-the-oncoming-lane-14-dec)) |

## New since 26 December

Tried on virtual cars and in tests. **None of it on the real car.**

| What | In plain words | Page |
|---|---|---|
| **The Garage** | one command, then dropdowns in the browser: the cars, their worlds, their sensors | [design](designs/2026-12-28_the-garage.md) |
| **Who drives** | the **Drive** tab: a person, a pattern, a goal; any gamepad, on any computer | [design](designs/2026-12-28_the-garage.md#5-who-drives-a-dropdown) |
| **Eyes** | the **Eyes** tab: what the camera and the lidar see, live | [bench to road](bench-to-road.md) |
| **Real sensors, a virtual car** | walk in front of a real lidar, and the virtual car stops. A sensor on another computer works too | [Real sensors](real-sensors.md) |
| **Whose car it is** | take over with the joystick, and the car stays yours until **GIVE IT BACK** | [taking over](every-step.md#taking-over) |
| **ONLY TALKS** | a person drives; the computer writes down what it would have done. `pixi run measure would` compares | [taking over](every-step.md#taking-over) |
| **The car's test, with buttons** | the test on stands and in the hall, from the **Tests** tab | [Actuator tests](actuator-tests.md#from-the-page) |
| **Always recording** | the last half hour is kept, and a **KEEP** button | [Always recording](drive-and-record.md#always-recording) |
| **The map editor in the browser** | take out parked cars; draw lanes, stop lines and signs | [Map editor](map-editor.md#in-the-browser) |
| **How far off are we?** | `pixi run measure where`: the wheels, GPS, the lidar's map and the mix, against tape marks | [Every step](every-step.md#which-way-of-knowing-where-we-are) |
| **Every step** | 124 small jobs, from a laptop to the road, each with its exact steps | [Every step](every-step.md) |

## Run it

| To | Command |
|---|---|
| a virtual car (Ravensim, the whole stack, the web page on 8780) | `pixi run virtualcar` |
| every screen for whichever car runs | `pixi run screens` |
| the test ladder, every rung in the simulator | `pixi run ladder all --sim --headless` |
| a Lab session in the simulator, on stands | `pixi run lab-sim` |
| the nightly scores | `pixi run nightly` |
| is this laptop ready for car day? | `pixi run car-day-check` |
| the kit for the car's computers | `pixi run car-kit` |

---

## On the real car

**Nothing of 0.6 to 0.9 has run on the real car yet.** The car still runs what it ran in
0.5 ([Release 0.5](history/release-0.5.md#on-the-real-car)). The order for car day:
[From the bench to the road](bench-to-road.md), then [Car day](car-day.md).

## Known issues

| Issue | Where it stands |
|---|---|
| With GPS alone the car's place drifts by about 1 m in the simulator, so it may pass wider than it needs (up to 4 m out, once) | NDT's map holds it better; passing is off on the real car |
| **Before** it pulls out, the car may wait a moment for a new thing by the road with nothing coming | meant so: unsure = wait (Ben, 19 Dec) |
| Going round a person keeps 0.68-1.08 m clear; the check asks 0.7 m | 1 fail in 8 runs (23 Dec): a thin margin, not a touch |
| **On a car with hidden differences** (27 Dec, `AAV_HIDDEN_CAR=draw`), `--pass-wait` is weaker: behind a car queued at a stop line it began to pull out (1.2 and 2.3 m) before that car went, 2 runs of 4; a standing person passed at 0.66 and 0.69 m, 2 of 4 | nothing touched; passing is **off on the real car**, and stays off until this passes. To see it again: hidden car 67685 with noise 3680, and 42915 with 81494 ([TODO](../TODO.md#safety-and-driving), A30) |
| Behind traffic, a stop-line wait first left only 5 s of standing before the car ahead drove off | the check's timing, the car stood (1 fail in 8 runs, 1 in 1 on 30 Dec). Fixed 30 Dec: the car ahead now goes once ours has stood 10 s |
| Removing lanes.yaml waits for the street maps and the tiles' stops | [TODO](../TODO.md#maps-the-page-the-tools), row 1 |
| The sim's CPU numbers overstate the car's: every node wakes for each of `/clock`'s 1000 ticks a second | measured above (CPU); the car has no `/clock` |

## Before 0.9 is done

| # | What | State |
|---|---|---|
| 1 | One pull request with everything ([#88](https://github.com/AAV-2025-2026/ecolo-av/pull/88), `next-10`; it holds #87, 0.5 to 0.9), reviewed and merged | ⬜ needs a teammate (winter break) |
| 2 | The car kit on the Orin and the Motor Pi, then the ladder on stands | ⬜ needs the car |
| 3 | The safety questions for the hardware lead: what each stop cuts, the brake on power loss, the e-stop input (B3, B4, Q3, Q6) | ⬜ |
| 4 | A licence (TODO, upstream 1) | ⬜ the team decides |

## Older releases

[0.5](history/release-0.5.md) (12 Dec) · [0.4-rc1 on the car](history/release-0.4-rc1.md) (18 Nov) ·
[0.4](history/release-0.4.md) · [0.2 and 0.3](history/release-0.2.md)
