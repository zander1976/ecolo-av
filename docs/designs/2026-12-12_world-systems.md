# World systems: the NEO-M9N's GPS and one shared sky

* **Author:** Ben Woodhead
* **Status:** Proposed (12 Dec). Reviewed the same night (EGM, consolidated:
  [the review](2026-12-12_world-systems_review.md)) and revised: two steps, not five.
  WQ1, WQ3 and WQ4 are Ben's; the rest marked **Decided-by-recommendation** are flagged for him.
* **Date:** 2026-12-12
* **Builds on:** [physics and sensor parts](2026-12-06_physics-and-sensor-parts.md) (its
  steps 1 and 2 are built: IMU noise with gravity, GPS noise with the sky's rays),
  [the digital twin](2026-12-03_digital-twin.md) (car files, slots, the world sim)

---

## Overview

What Ben asked, 12 Dec:

> "Would we consider a GPS and gravity to be systems in the ECS. They can feed noise data to
> any gps antenna that is listening?"

> "Lets get the world system design done and then gps retune stuff as part of it? and safety
> and gravity."

> "I am working towards a unified platform for testing robots in a real world including
> drones." ... "I don't know if I want drones in it yet."

> "Each car has a state that has a local understanding of the world around it ... Since it
> can't actually see we need a world state that keeps track of all the virtual cars and
> virtual data like gps."

So there are two kinds of state:

| State | Holds | Kept by |
|---|---|---|
| **each car's own** | what it believes, from what its own sensors see | the car's own stack; never the world's truth |
| **the world's** | the truth a virtual sensor can't see for itself: where every virtual car is, the GPS error every receiver shares | the world sim, once for everyone |

This design does two things:

| Step | What | Why |
|---|---|---|
| **W1** | the NEO-M9N's own numbers in the simulator, and a league of three ways for `ekf_global` to trust a drifting GPS | the car now has a NEO-M9N (PR #80); on 6 Dec the EKF followed a drifting GPS 1.4-1.8 m off for 100 s while NDT was within 5 cm. That is the real car's risk |
| **W2** | **one sky**: the world sim hands every virtual car the same seed for the shared GPS error, and each car's simulator works it out itself | two cars side by side are wrong in the same direction, as real receivers are |

The rest of Ben's list, and where it went:

| Ben's word | Where it is |
|---|---|
| gravity | already one value: `World::gravity` in `sim-core/src/world.rs`, read by every IMU ([6 Dec, section 2](2026-12-06_physics-and-sensor-parts.md#2-gravity-one-setting)). Nothing to build |
| the physics library as a plugin; the Orin may not run it | a rule for the 6 Dec Rapier step ([below](#changes-to-the-6-dec-design)): a Cargo feature, off unless a laptop build asks |
| drones, a platform for robots | the door kept open (WQ4): nothing in W1 or W2 assumes wheels. A `vehicle:` key comes with the first other kind |
| safety | [section 3](#3-safety) |

---

## Problem Statement

| Today | Why it hurts |
|---|---|
| Ravensim's GPS model is `gps_ublox.yaml`: every number a GUESS, from the ZED-F9R era | the car has a NEO-M9N since 3 Dec; its 4 Dec drive isn't used |
| The virtual car's GPS sends 5 Hz | the NEO-M9N sends 10 Hz (saved on the receiver) |
| The sky loses the fix at 12 of 16 rays blocked | on 4 Dec the NEO-M9N kept a 3D fix in all 13,449 epochs, under a building too |
| `ekf_global` follows a drifting GPS (6 Dec drive) | no setting has been scored against the drift |
| Every virtual car gets the same GPS seed (`virtual_cars.py` copies `virtual.yaml`, `seed: 12`) | their "own" noise is the same stream, started at different times |
| Each car draws its own drift | real receivers in one area drift together |

---

## Glossary

The project's words (EKF, NDT, RTK, Ravensim, the domains...): [the glossary](../glossary.md).
The 6 Dec words (component, model file, Gauss-Markov, `plain`/`measured`):
[its glossary](2026-12-06_physics-and-sensor-parts.md#glossary). New here:

| Word | Means |
|---|---|
| **GUESS** | a number not yet measured; the files tag each one |
| **per axis** | east and north each, the way the model files give every GPS number |
| **`h_acc`** | the receiver's own estimate of its horizontal error. u-blox doesn't say per axis or 2D; we take it as 2D (WQ6) |
| **shared error** | the part of a GPS error every receiver nearby has at the same moment (mostly the air's delay on single-band receivers) |
| **own error** | the part only one receiver has |
| **sky seed** | the numbers that fix the shared error: seed, sigma, tau, the shared fraction, and the moment it starts (the epoch) |
| **league** | the same routes driven by each choice, scored the same way ([the league](../league.md)) |
| **domain 42 / 61-80** | the real car's ROS network (only watched) / the virtual cars' |

---

## What exists today

| Piece | Where |
|---|---|
| GPS noise: drift, sky rays, multipath, dropout | `sim-core/src/sensors/gps.rs` (`GpsModel`, `GpsNoise`, `Hysteresis`), `sensor_noise:=measured` |
| its numbers | `aav_description/config/sensors/gps_ublox.yaml`, read by `sensor_models.py` and `car_file.py` |
| the virtual car's GPS slot | `config/cars/virtual.yaml`: `component: {model: gps_ublox, rate: 5, seed: 12}` |
| `plain` (the default) | today's white noise, bit for bit: `sim-core/tests/plain_streams.rs`, `stands-core/tests/plain_streams.rs` |
| the stands model on the Orin | `aav_stands`, its own Cargo workspace, `sim-core` with no features, always `plain` |
| GPS on to the EKF | `navsat_transform` → `gps_guard` (Rust, drops navsat's placeholder) → `ekf_global`, on the car and in the simulator |
| the league runner | `pixi run measure controllers` (`tools/controller_compare.py`): `--tours`, `--runs`, `--ndt-leads`, `--launch`, the EKF against the truth in `results.json` |
| the world sim | `ros/hud/aav_world`; its guard (`world-core/src/guard.rs`) gives it **no publishers** today and refuses any on domain 42 |

### The 4 Dec drive

From [the GPS guide](../learn-gps.md#the-first-drive-4-dec) on `main` (PR #80). This
branch must merge `main` before W1 is built. 22 minutes, about 1.2 km, driven by remote
control, bag `2026-12-04-0126_full-route-2`:

| Measure | Value |
|---|---|
| fix | 3D in all 13,449 epochs at 10 Hz, beside and under a building too |
| satellites used | median 15, at least 8 |
| `h_acc` | median 0.69 m, 95 % under 1.10 m, worst 2.36 m |
| parked 15 s (2D) | half the fixes within 0.11 m, 95 % within 0.20 m |

`h_acc` is the receiver's own guess: there was no truth. The bag isn't on Ben's Mac; the
numbers are the guide's.

---

## Goals

| # | Goal | Done when |
|---|---|---|
| G1 | **The sim's GPS acts like the car's** | under `measured`, `neo_m9n`: (a) parked 15 s in open sky, the fixes' 2D 95 % radius is 0.15-0.25 m; (b) on the `campus` tour, the sim's reported sigma's 95th percentile over its median is 1.3-2.0 (the car's: 1.6); (c) no NO_FIX on the `campus` and `university` tours |
| G2 | **The EKF against a drifting GPS, scored** | the league (W1e) writes A, B and C's numbers into [the league](../league.md) and this file, whichever wins |
| G3 | **One sky** | two GPS streams with the same sky seed and different own seeds, 20 tau long, 5 seeds: the east errors' correlation is 0.69 ± 0.1 (the formula's, W2); without a sky seed, 0 ± 0.1 |
| G4 | **Each virtual car its own noise** | `virtual_cars.py` gives car n its own GPS seed; a test checks two cars differ |
| G5 | **The real car unchanged** | `gps_guard`'s new `cov_scale` is 1.0 unless set; `plain` and the stands model bit for bit (both `plain_streams.rs`) |

## Non-goals

* RTK in the simulator. `zed_f9r.yaml` keeps the old receiver's numbers, for history.
* One process for every vehicle (the 6 Dec PQ2 stays: one Ravensim per vehicle).
* Another kind of robot now. Nothing here assumes wheels; car files gain `vehicle:` (default
  `ground`) when a second kind is designed (WQ4).
* Gravity work: it is already one field, `World::gravity`.
* Changing the real car's EKF in this design: only after the league **and** a car check (WQ3).
* The shared sky when a simulator runs faster or slower than real time: that car keeps its
  own drift.

---

## Decisions

| # | Question | Decision |
|---|---|---|
| WQ1 | Where does the shared GPS error live? | **Ben, 12 Dec: in the world sim's world state.** It sends each virtual car **one latched sky seed**; each car's simulator works out the shared error from it. The review turned down a 1 Hz stream: it lagged, jumped when it started or stopped, wasn't repeatable, and put the truth on a topic the car's stack could read |
| WQ2 | How much of the drift is shared? | **Decided-by-recommendation:** 70 %, GUESS. The air's delay is the biggest error on single-band receivers, and nearby receivers share it. Measure later with two receivers side by side |
| WQ3 | If the league says `ekf_global` should change, does the car? | **Ben, 12 Dec: yes, after a car check:** its own commit, once the league and one parked-and-driven check on the car agree |
| WQ4 | Drones? | **Ben, 12 Dec: keep the door open, build nothing that flies** |
| WQ5 | Physics on the Orin? | **Decided-by-recommendation: no.** The stands model doesn't need bumps |
| WQ6 | Is `h_acc` per axis or 2D? | **Decided-by-recommendation: 2D**, so per axis = `h_acc` / √2. GUESS: u-blox doesn't say. The league's sensitivity runs cover a wrong guess |

---

## Technical Plan

### 1. W1: the NEO-M9N, and the league

**The model file**, `config/sensors/neo_m9n.yaml`, every key written out:

| Key | Value | From |
|---|---|---|
| `source` | `"4 Dec drive, h_acc and parked scatter; no truth"` | |
| `white` | **0.05 m** | parked 15 s, 2D 95 % 0.20 m. Built 12 Dec: 0.20 ÷ 2.45 = 0.08 m gave 0.258 m in the sim, because the drift wanders too in 15 s; 0.05 m gives 0.204 m (`measured_gps.rs`, median of 21 seeds) |
| `vertical_white` | 0.6 m | copied, GUESS |
| `drift.sigma` | **0.49 m** | √((0.69/√2)² − 0.05²): `h_acc` median as 2D, per axis, white taken out |
| `drift.tau` | 300 s | copied, GUESS |
| `sky` | as `gps_ublox.yaml` | copied |
| `multipath.enter`, `leave`, `rate`, `hold`, `settle` | as `gps_ublox.yaml` | copied, GUESS |
| `multipath.size` | **[1.0, 4.0] m** | `h_acc` worst 2.36 m on the route. GUESS |
| `dropout` | **`{enter: 2.0, leave: 2.0}`: off** | a fix in every epoch, under a building too; `f` never reaches 2 |
| `cov_gain` | **1.0** | `h_acc` 95 % ÷ median = 1.6; G1 (b) checks it. GUESS |

| Change | Where |
|---|---|
| `virtual.yaml`'s GPS component: `model: neo_m9n`, `rate: 10` | the car file. `GpsComponent::default().rate` stays 5, and `plain` stays 5 Hz |
| `gps_ublox.yaml` → `zed_f9r.yaml` | its tests stay on it, renamed (W1b) |

**The league (G2).** Run first: `pixi run campus` (the campus NDT map that B needs).

| Choice | Command |
|---|---|
| A, today | `pixi run measure controllers --tours campus university --runs 5 --launch sensor_noise:=measured` |
| B, NDT leads | the same, `--ndt-leads` (`pose_source:=ndt`: the GPS only while NDT isn't trusted) |
| C, trust the GPS less | the same, `--launch gps_cov_scale:=3` |

**C** is new: `gps_guard` gains the parameter `cov_scale` (default 1.0: what it does today),
which multiplies each GPS pose's covariance by `cov_scale²`. Its maths goes in
`gps-guard-core`, with tests. 3 is a GUESS: a 0.49 m drift then reads as 1.4 m, about its
95 % span. `sim.launch.py` and `car.launch.py` pass `gps_cov_scale:=` on; the car's default
stays 1.0.

**Scored**, from each run's `results.json`: the global EKF against Ravensim's truth (mean,
95th percentile, max, seconds over 1 m), and goals reached. Then the winner and A once more
at tau 60 s and 900 s (`--launch gps_model.drift_tau:=60`), so a wrong tau guess shows.

### 2. W2: one sky

```text
  the world sim (aav_world)                          each virtual car's Ravensim
  ┌────────────────────────────┐   /vehicle/sim/sky   ┌─────────────────────────────────┐
  │ sky.yaml: seed, sigma,     │ ── once, latched ──▶ │ shared = Gauss-Markov on a 1 s  │
  │ tau, shared 0.7, epoch     │    domains 61-80     │   grid from the epoch, the seed │
  └────────────────────────────┘    (never 42)        │ + own drift (smaller), white,   │
                                                      │   sky view, multipath           │
                                                      └─────────────────────────────────┘
```

| Part | What |
|---|---|
| message | new `aav_interfaces/SkySeed`: `seed` (uint64), `sigma` (m, per axis), `tau` (s), `shared` (0-1), `epoch` (wall clock). In `docs/interfaces.yaml` first |
| topic | `/vehicle/sim/sky`: the simulator's own area, beside `/vehicle/sim/truth`. Reliable, transient local, depth 1. Only the simulator subscribes; the contract says so |
| its numbers | `aav_description/config/sensors/sky.yaml`: sigma 0.49, tau 300, shared 0.7, seed. The world sim reads it (`--sky`) |
| the maths | `sim-core` `noise.rs`: `SharedDrift`: steps a Gauss-Markov on a 1 s grid from the epoch with its own stream from the seed, then joins the two grid points either side linearly. Every simulator gets the same value at the same wall-clock second |
| into the GPS | `sim-node` hands it to `Simulator::set_sky` before the first fix. Shared part: `sigma·√shared`. Own drift: `√(max(0, d² − sigma²·shared))`, `d` the receiver's own `drift.sigma`, so two receiver models can share one sky. The reported sigma stays the total |
| repeatable | without a sky seed, every stream and its draw order is today's (`measured_gps.rs`' same-seed test unchanged). The shared stream comes from its own seed, never from `Simulator::new`'s forks |
| no jumps | the sky seed counts only if it arrives before the first fix **and** the simulator runs at real time. Otherwise that car keeps its own full drift for the whole run, and logs it once. Built 12 Dec: Ravensim's first fix is at time 0, as it starts, so the simulator waits up to `sky_wait` s (1) for the latched seed before it starts (only at real time with `sensor_noise:=measured`); camera lockstep counts as not real time (`node.rs` `SkyDoor`). **Open (12 Dec):** a car started before the world sim keeps its own drift, and the world sim can't start first: a node already on a domain makes a car's launch refuse it (`aav_io_mux` `domains.car_on`), so `twin-demo` joins after every car is ready. As built, the sky never counts in `twin-demo`. Ways out, for Ben: the domain check lets `aav_world` be there, or the sky is taken mid-run with the own drift set so the fix doesn't move (`own = total − shared` at that moment) |
| the world sim's guard | `world-core`: `Plan::for_kind` gives a virtual domain one publisher, `SKY`; `Plan::watch_only_for_kind` clears publishers (so `aav_web --domains` never inherits it); `world-ros` makes it. `Plan::check` already refuses any publisher on 42 |
| each car its own noise | `virtual_cars.py` gives car n GPS seed `12 + n` in its car file (G4) |

**G3's number.** With per-axis drift `d` = 0.49 m, white 0.05 m and 70 % shared, two
parked receivers' east errors correlate at 0.7·0.49² / (0.49² + 0.05²) = **0.69**.

### 3. Safety

| Rule | How |
|---|---|
| The safety locks are never swapped out | unchanged: W1 and W2 change only the virtual GPS's numbers |
| Domain 42 watch-only | `/vehicle/sim/sky` only on 61-80; `Plan::check` refuses publishers on 42; a test (W2c) |
| The truth stays out of the car's stack | the sky seed is on the simulator's own topic; only the simulator subscribes |
| The real car unchanged | `cov_scale` 1.0 unless set; `plain` and the stands model bit for bit |
| A drifting GPS pulls the EKF off | W1's league measures it; the car changes only after Ben's yes and a car check |

### Changes to the 6 Dec design

One line for its step 5 (Rapier), taking WQ5 and the old steps 3 and 4 of this design:
Rapier comes in behind `sim-core`'s feature `physics`, **off by default**. Only `sim-node`
(laptops) turns it on, and Rapier reads `World::gravity`. `aav_stands` never turns it on.

---

## Alternatives Considered

| Alternative | Why not |
|---|---|
| A 1 Hz `/world/sky` stream (this design's first draft) | it lagged a second, jumped when it started or stopped, wasn't repeatable, and put the truth under `/world`, where the car's stack reads (the review) |
| The sky seed in the world's own config, no message | simpler, but the world sim, not a file, is the world's state (WQ1) |
| One process for every vehicle | one Ravensim per vehicle spreads over laptops; only the seed is shared |
| A file per receiver vs. changing `gps_ublox.yaml` | the ZED-F9R's numbers stay as history |
| A `vehicle:` key now (this design's first draft) | it would hold one value and change four interfaces; adding it later with a default breaks nothing |
| Gravity and physics as steps here (the first draft) | gravity is already one field; physics belongs to the 6 Dec Rapier step |
| Rapier always compiled in (the 6 Dec plan) | the Orin would carry code nobody measured there |
| Avian (Bevy's physics) | `sim-core` has no Bevy |

## Risks & Mitigations

| Risk | Mitigation |
|---|---|
| A sky seed on domain 42 | refused by `Plan::check`; a test |
| The car's EKF follows the drift | W1's league; the car changes only after a car check |
| `h_acc` isn't 2D, or isn't the truth | GUESS tags; the league reruns at tau 60 and 900 s; two receivers side by side later |
| The league favours its own tau guess | the reruns at 60 and 900 s show how much |
| The shared sky needs the world sim | without it each car keeps its own drift, as today |
| The world sim's first publisher | only `SKY`, only on 61-80; watch-only plans clear it; tests |

## Future Improvements

* Two NEO-M9Ns parked side by side for an hour: the real shared fraction, and tau.
* An RTK base, if the RTK-PI port's setup is found: the drift against truth.
* Satellites by name, so a building blocks particular ones.
* The shared sky at other than real time.
* Other kinds of robot (a drone): a `vehicle:` key, a motion model, the vehicle contract.

---

## Detailed Implementation Plan

### W1: the NEO-M9N, and the league

| Step | Change | Checks |
|---|---|---|
| W1a | merge `main` into the branch (PR #80's GPS guide) | `tools/test.sh` passes |
| W1b | rename `gps_ublox.yaml` → `zed_f9r.yaml`, and every place that names it: `sensor_models.py`, `car_file.py`, `test_car_file.py` (lines 209, 294-354), `test_car_file_launch.py` (327-329), `parts-core` `slots.rs` (350), `gps.rs` (18, 165, 404), `measured_gps.rs` (`ublox()` → `zed_f9r()`), `sim.launch.py` (114), `ravensim.launch.py` (98), the `aav_description` and `aav_simulator` READMEs, `docs/features.md` (299) | the same tests pass on `zed_f9r` |
| W1c | add `neo_m9n.yaml` (section 1); `virtual.yaml`'s GPS: `model: neo_m9n`, `rate: 10`; `test_car_file_launch.py` expects 10 Hz under `measured`; `sim_gps.py`'s docstring says 10 Hz | `measured_gps.rs`: a `neo_m9n()` fixture; the fix kept at `f` = 1 (dropout off); G1 (a) as a test |
| W1d | `gps_guard`'s `cov_scale` (`gps-guard-core`, the node, its docstring); `gps_cov_scale:=` in `sim.launch.py`, `car.launch.py`, `localization.launch.py`; default 1.0 | `gps-guard-core` tests: 1.0 leaves the message as it was, bit for bit; 3 multiplies the covariance by 9 |
| W1e | the league: `pixi run campus`, then A, B, C (section 1), 5 runs each; the reruns at tau 60 and 900 s | G1 (b), (c) and G2 read from `results.json`; the table into `docs/league.md` ("GPS drift, NEO-M9N") and this file |

**W1e's results (12 Dec)**, in full on [league results, 12 Dec](../league-results-2026-12-12.md):


| Choice | How | Runs | Legs reached | EKF off: mean | 95 % | worst | over 1 m |
|---|---|---|---|---|---|---|---|
| A | today: NDT and the GPS into the EKF (`ndt_ekf:=auto`) | 5 | 24/30 | 0.03 m | 0.06 m | 0.29 m | 0 s |
| B | NDT leads, the GPS checks (`--ndt-leads`) | 5 | 24/30 | 0.03 m | 0.06 m | 0.25 m | 0 s |
| C | A, the GPS trusted 3 times less (`gps_cov_scale:=3`) | 5 | 27/30 | 0.03 m | 0.07 m | 0.29 m | 0 s |
| A0 | the GPS alone (`ndt_ekf:=false`) | 3 | 18/18 | 0.51 m | 0.79 m | 0.85 m | 0 s |
| C0 | A0, the GPS trusted 3 times less | 3 | 18/18 | 0.50 m | 0.76 m | 0.86 m | 0 s |

What it says:

- **NDT in the EKF is what keeps the car where it is**: 0.51 m off with the GPS alone,
  0.03 m with NDT. A, B and C can't be told apart: in Ravensim NDT's map is the world's own
  (5 cm off), so the GPS hardly counts.
- **Trusting the GPS less doesn't help** (A0 0.51 m, C0 0.50 m): the drift is slow
  (minutes), so the EKF can't average it away, only follow it more slowly.
- So the car's 6 Dec drive (the EKF 1.4-1.8 m off with NDT 5 cm off) points at NDT not
  feeding the EKF there, not at the GPS's weight. On the car, check `ndt_ekf` and its map.
- **Every leg missed (6 in A, 6 in B, 3 in C) was the sensor watchdog**, not the GPS:
  `odom DISAGREE`, the wheels and the IMU 0.5 m/s apart over 1.5 s, latched before the goal.
  The measured IMU's accelerometer bias (`imu_yahboom.yaml`, a GUESS) drifts its speed.
  The threshold is unchanged; the IMU model needs the stand recording (physics and sensor
  parts, step 0).
- Not run: the reruns at tau 60 s and 900 s (the design's). With NDT in, tau can't show.

### W2: one sky

| Step | Change | Checks |
|---|---|---|
| W2a | `SkySeed.msg`; `/vehicle/sim/sky` in `docs/interfaces.yaml`, then `tools/gen_interfaces_md.py > docs/interfaces.md` | the contract tests |
| W2b | `sim-core`: `SharedDrift` in `noise.rs`; `Simulator::set_sky`; the own drift's smaller sigma; `sim-node` subscribes and refuses it after the first fix or off real time | G3 as a `sim-core` test; `measured_gps.rs`' same-seed test unchanged; both `plain_streams.rs` |
| W2c | `world-core` guard: `SKY` for virtual domains only, cleared by `watch_only_for_kind`; `world-ros` makes publishers; `aav_world --sky` reads `sky.yaml` | `world-core` guard tests (`a_watch_only_plan_writes_nothing_anywhere` still passes; a new one: 42 has none); `world-app/tests/real_car_guard.rs` |
| W2d | `virtual_cars.py`: car n's GPS seed `12 + n` | `tools/tests/test_virtual_cars.py`: two cars' seeds differ |

**Every step:**

- one commit on Ben's fork (`world-systems`);
- `tools/test.sh` passes, and the full `pixi run test`;
- both `plain_streams.rs` (`sim-core`, `stands-core`) pass unchanged;
- `docs/features.md`: W1 updates the GPS noise row; W2 adds one for the shared sky.
