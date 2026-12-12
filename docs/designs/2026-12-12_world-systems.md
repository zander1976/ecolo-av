# World systems: one sky, gravity, receivers and vehicles as parts

* **Author:** Ben Woodhead
* **Status:** Proposed (12 Dec). WQ1, WQ3 and WQ4 decided by Ben the same night; the
  rest marked **Decided-by-recommendation** are flagged for Ben.
* **Date:** 2026-12-12
* **Builds on:** [physics and sensor parts](2026-12-06_physics-and-sensor-parts.md) (its steps 1
  and 2 are built: IMU noise with gravity, GPS noise with the sky's rays),
  [the digital twin](2026-12-03_digital-twin.md) (car files, slots, the world sim)

---

## Overview

Ben, 12 Dec:

> "Would we consider a GPS and gravity to be systems in the ECS. They can feed noise data to
> any gps antenna that is listening?"
>
> "Lets get the world system design done and then gps retune stuff as part of it? and safety
> and gravity. Maybe we can start supporting drones. I know there is a physics library for
> rust? Myabe we should make that a plugin if needed. We don't know if the orin can run it."

Ben, later that night: "I am working towards a unified platform for testing robots in a
real world including drones", but "I don't know if I want drones in it yet". And on the
world: "Each car has a state that has a local understanding of the world around it. The
car works to figure out what everybody is doing based on what it sees. Since it can't
actually see we need a world state that keeps track of all the virtual cars and virtual
data like gps."

So there are two kinds of state:

| State | Holds | Who keeps it |
|---|---|---|
| **each car's own** | what it believes about the world around it, from what its sensors see | the car's own stack (RavenPerception, RavenPose); never the world's truth |
| **the world's** | the truth a virtual sensor can't see for itself: where every virtual car is, the shared GPS error, gravity | the world sim, once for everyone |

The world gets **systems** that every vehicle in it shares. Each vehicle carries
**components** (its sensors) that read from those systems and add their own error.

```text
   the world (shared by every virtual vehicle)
   ┌──────────────────────────────────────────────────────────────┐
   │ Sky: the error every receiver in this area shares            │
   │      (the air's delay, which satellites are up), and which   │
   │      part of the sky each place can see (the buildings)      │
   │ Gravity: one value, down                                     │
   │ Physics (plugin, off unless asked): bumps, pushes            │
   └───────────────┬──────────────────────────┬───────────────────┘
                   ▼                          ▼
     car 1 (ground)                    another robot (later: a drone?)
     gps: NEO-M9N component            gps: its receiver component
       = sky's shared error              = sky's shared error
       + the sky its antenna sees        + the sky it sees
       + its own receiver's noise        + its own receiver's noise
     imu: Yahboom component            imu: its IMU component
       = motion + gravity + noise        = motion + gravity + noise
```

| Ben's idea | This design |
|---|---|
| GPS as a system feeding every antenna | the **Sky**: a shared error for the area plus each place's view of the sky; each antenna adds its own receiver's noise. Two cars side by side are wrong in the **same** direction, as real ones are |
| gravity as a system | **Gravity**: one world value that the physics and every IMU read. In the ECS, a world resource that systems read |
| the GPS retune, as part of it | **step 1**: the NEO-M9N's own model file from the 4 Dec drive, and the EKF's trust in a drifting GPS retuned by league scores |
| physics library as a plugin; the Orin may not run it | **Rapier as a build feature**, off in every build that goes on the car, and switched on at run time on laptops |
| a platform for robots, drones too, later | **the door kept open**: car files and the contract name the vehicle (`ground` today) without assuming wheels; nothing that flies is built (WQ4) |
| safety | world systems feed **virtual parts only**; never domain 42 (section 7) |

---

## Problem Statement

| Today | Why it hurts |
|---|---|
| Ravensim's GPS model is `gps_ublox.yaml`: every number a GUESS, made for the ZED-F9R era | the car now has a NEO-M9N (PR #80); we measured it on 4 Dec, and the file doesn't use it |
| Ravensim sends GPS at 5 Hz | the NEO-M9N sends 10 Hz (saved on the receiver, 3 Dec) |
| The sky model loses the fix at 12 of 16 rays blocked | on 4 Dec the NEO-M9N kept a 3D fix in all 13,449 epochs, also beside and under a building |
| Each Ravensim draws its own drift | two virtual cars side by side drift apart; real receivers in one area drift together |
| The 6 Dec drive: under drift, `ekf_global` sat 1.4-1.8 m off for 100 s while NDT was within 5 cm | the EKF treats each fix as independent and follows the drift. That is the **real car's** risk: its GPS drifts too, now with no RTK |
| Rapier (step 5 of the 6 Dec plan) would compile into `sim-node` always | `aav_stands` runs `sim-core` on the Orin; nobody has measured Rapier there |
| Car files and the contract assume a ground car | a drone has nowhere to go |

---

## Glossary

| Word | Means |
|---|---|
| **world system** | something the whole world has once, read by every vehicle: the sky, gravity, physics |
| **component** | one sensor on one vehicle: its model file, mount, rate, seed (the 6 Dec design's word) |
| **receiver model** | one GPS receiver type's numbers: `config/sensors/<receiver>.yaml` |
| **shared error** | the part of a GPS error every receiver in the area has at the same time (mostly the air's delay on single-band receivers) |
| **own error** | the part only this receiver has: its noise, its filter, its antenna |
| **sky view** | the 16 rays from an antenna against the scene: how much of the sky the buildings block (6 Dec, built) |
| **vehicle kind** | what motion model moves the vehicle: `ground` today; others later (WQ4) |
| **plugin** | a Cargo feature: code that is built in only when asked for |
| **league** | the same routes driven by each choice, scored the same way |

---

## What exists today

| Piece | Where | State |
|---|---|---|
| GPS noise: drift, sky rays, multipath, dropout | `sim-core/src/sensors/gps.rs` | built 6 Dec, `sensor_noise:=measured` |
| its numbers | `aav_description/config/sensors/gps_ublox.yaml` | all GUESS |
| IMU noise and gravity | `sim-core/src/sensors/imu.rs`; `world.rs` `GRAVITY` (9.8, a world's own value if it gives one) | built 6 Dec |
| the switch | `sensor_noise:=plain` (default) or `measured` | `plain` is the old white noise, bit for bit |
| the world sim | `ros/hud/aav_world`: one context per domain, watch-only on 42, moves each car's body in the others' Ravensims | built |
| the stands model on the Orin | `aav_stands` builds a `sim_core::Simulator` with `plain` | real car, on stands |
| the 4 Dec drive | `docs/learn-gps.md` section 3; bag `2026-12-04-0126_full-route-2` (not on Ben's Mac) | numbers below |

**The 4 Dec drive (NEO-M9N, 22 min, about 1.2 km, by RC):**

| | |
|---|---|
| fix | 3D in all 13,449 epochs at 10 Hz, also beside and under a building |
| satellites used | median 15, at least 8 |
| the receiver's estimate (`h_acc`, 1 sigma) | median 0.69 m, 95 % under 1.10 m, worst 2.36 m |
| parked 15 s | half the fixes within 0.11 m, 95 % within 0.20 m |

`h_acc` is the receiver's guess, not a measured error: there was no RTK truth.

---

## Goals

| # | Goal | Done when |
|---|---|---|
| G1 | **The sim's GPS is the car's GPS** | `neo_m9n.yaml` from the 4 Dec numbers; under `measured` the sim's `h_acc`-like sigma has a median within 25 % of 0.69 m, the parked scatter's 95 % within 25 % of 0.20 m, and no NO_FIX on the campus routes |
| G2 | **The EKF survives a drifting GPS** | the league (below) scores `ekf_global` against the other choices under `measured`; the best is written down with its numbers, whichever it is |
| G3 | **One sky for everyone** | two virtual cars parked 5 m apart: their GPS errors' correlation over 10 min above 0.7 (with the default split); one car's own noise still its own |
| G4 | **Gravity read from one place** | every IMU component and the physics read `World::gravity`; a test changes it and both follow |
| G5 | **Physics as a plugin** | `sim-core` builds without feature `physics`; the car kit's and `aav_stands`' builds leave it out; a laptop build has it, off until `physics:=true` |
| G6 | **The door open for other robots** | car files, `CarInfo`, the world sim and the vehicle contract say `vehicle: ground` without assuming wheels; nothing flies; a real car file can't say anything else |
| G7 | **The real car unchanged** | every node the real car runs gives today's output for today's input (the 6 Dec design's G9 table, kept) |

## Non-goals

* RTK in the sim. The car has none now; `zed_f9r.yaml` keeps the old receiver for history only.
* One process holding every vehicle (the 6 Dec PQ2 stays: one Ravensim per vehicle).
* The drone's motion model and its flight controller now (step 6, after a named need).
* Changing the real car's EKF without a car check (step 1 ends in a recommendation, not a switch).
* Physics on the Orin.

---

## Open Questions

| # | Question | Status |
|---|---|---|
| WQ1 | Where does the shared sky error live? | **Decided (Ben, 12 Dec): in the world sim's world state**, beside every virtual car; it sends it to each virtual domain (`/world/sky`, 1 Hz). A Ravensim that hears none (no world sim) draws its own, as today. Section 2 |
| WQ2 | How much of the drift is shared? | **Decided-by-recommendation:** 70 % shared, 30 % own (variance), GUESS. On single-band receivers the air's delay is the biggest error and it is the same for receivers a few km apart; that is what RTK's base station subtracts. Measure later with two receivers parked side by side |
| WQ3 | If the league says `ekf_global` should change, does the car change? | **Decided (Ben, 12 Dec): yes, after a car check:** its own commit, once the league says so and one parked-and-driven check on the car agrees |
| WQ4 | Drones: whose drone, and when? | **Decided (Ben, 12 Dec): keep the door open, build nothing that flies.** The aim is one platform for testing robots in the real world, drones included, later. So car files, the world and the vehicle contract use words that don't assume wheels (step 5); the flying model (step 6) waits until Ben wants it |
| WQ5 | Physics ever on the Orin? | **Decided-by-recommendation: no.** The stands model doesn't need bumps. If a need comes, measure it there first |

---

## Technical Plan

### 1. The NEO-M9N's numbers (step 1)

A new `config/sensors/neo_m9n.yaml` beside the old file. `gps_ublox.yaml` becomes
`zed_f9r.yaml` (history). Every virtual car file names its receiver
(`gps: {component: {model: neo_m9n}}`); the default is `neo_m9n`.

| Key | GUESS before | NEO-M9N | From |
|---|---|---|---|
| rate | 5 Hz | **10 Hz** | saved on the receiver, 3 Dec |
| `white` | 0.3 m | **0.1 m** | parked: 95 % within 0.20 m, so 1 sigma about 0.1 m |
| `drift.sigma` | 1.0 m | **0.65 m** | `h_acc` median 0.69 m, white taken out: sqrt(0.69² − 0.1²) |
| `drift.tau` | 300 s | 300 s (still GUESS) | no truth on 4 Dec; an RTK or two-receiver test later |
| `dropout.enter` / `leave` | 12/16, 10/16 | **15/16, 13/16** | a fix all 13,449 epochs, under a building too (8 or more satellites) |
| `multipath` | 2-8 m jumps | **1-4 m** (GUESS) | `h_acc` worst 2.36 m on the route |
| `cov_gain` | 4.0 | 2.0 (GUESS) | `h_acc` 95 % 1.10 m against median 0.69: it grows less than ×5 |

`sim_gps`' sigma follows the model, as built. `plain` keeps today's numbers and rate.

**The EKF league (G2).** The same campus routes, `sensor_noise:=measured`, three runs
each, scored by `tools/score_drive.py` and the localization error against Ravensim's truth:

| Choice | What |
|---|---|
| A | `ekf_global` as today |
| B | `ekf_global_ndt_leads.yaml`: the GPS only while NDT isn't trusted |
| C | today's EKF with the GPS covariance inflated for its correlation: sigma × sqrt(1 + 2 tau / dt)-style, capped |

The results go into this file and `docs/league.md`. Scores, not gates (Ben, 19 Nov): a
worse score is written down, not hidden.

### 2. The sky (step 2)

```text
   aav_world (when it runs)                 each virtual vehicle's Ravensim
   ┌───────────────────────────┐  /world/sky  ┌───────────────────────────────────┐
   │ shared drift: east, north │ ───1 Hz────▶ │ GPS component:                    │
   │ (Gauss-Markov, one seed)  │  each domain │   shared (interpolated)           │
   └───────────────────────────┘    61-80     │ + own drift (sqrt(0.3) of sigma)  │
                                              │ + sky view, multipath, white      │
                                              └───────────────────────────────────┘
```

| Choice | What | Why |
|---|---|---|
| message | `/world/sky`, new `aav_interfaces/SkyState`: stamp, `shared_east`, `shared_north` (m), `seed`, `sigma`, `tau` | in `docs/interfaces.yaml` first; `world` is its area |
| rate | 1 Hz, reliable, transient local; the receiver interpolates between two | the shared drift's tau is minutes: 1 Hz is plenty |
| where it is drawn | `world-core` (no ROS), a Gauss-Markov stream with its own seed | the same maths as `gps.rs`' drift, one place |
| no world sim | the Ravensim draws the whole drift itself, as today | a lone virtual car still works |
| real car's domain (42) | never published there | section 7 |
| time | the world sim's wall clock; each Ravensim maps its sim time by its own `/clock` start | virtual cars run at real time (`virtual_cars.py`) |

Each place's **sky view** stays the Ravensim's own: its 16 rays against its own copy of
the scene. The scene is the same campus for everyone, so two cars at one spot see the same
blocked sky.

### 3. Gravity (step 3)

| Today | After |
|---|---|
| `world.rs` `GRAVITY` and `World::gravity`; the IMU reads it | the same value, now also handed to the physics plugin; a test changes `World::gravity` and checks the IMU at rest and a falling body both follow |

Small: gravity already lives in the world. This step makes it the **one** place.

### 4. Physics as a plugin (step 4)

| Build | Feature `physics` | Run-time switch |
|---|---|---|
| `sim-core`, `sim-node` on a laptop (`pixi run build`) | on | `physics:=false` default |
| `aav_stands` (the Orin), the car kit | **off**: the code isn't in the binary | none |
| `tools/test.sh` | both: once without, once with (`sim-core` only) | |

This changes the 6 Dec plan's "compiled into `sim-node` always". Rapier itself (step 5
there) is unchanged: `rapier3d-f64`, Apache-2.0, `enhanced-determinism`.

### 5. Vehicle kinds (step 5): the door kept open

Nothing that flies is built (WQ4). This step only keeps the words general, so another
robot (a drone, a partner team's rover) can join later without renaming anything.

```yaml
# config/cars/<name>.yaml
name: mppi-1
kind: virtual          # real or virtual, as today
vehicle: ground        # new, the default and the only one accepted today
```

| Where | Change |
|---|---|
| `car_file.py`, `parts-core` | read `vehicle:`; anything but `ground` refused: "only ground vehicles so far" |
| `CarInfo` | a `vehicle` field |
| the vehicle contract (6 Dec step 6) | a full twist in (all six numbers, ground vehicles use three), poses in 3D |

### 6. The drone (later, when Ben wants it)

A multirotor model in `sim-core` (no Rapier needed): thrust and body rates in, 6-DoF out,
gravity from the world, the same IMU and GPS components. Not planned now (WQ4).

### 7. Safety

| Rule | How |
|---|---|
| The safety locks are never swapped out | unchanged: noise, sky and physics sit below every lock |
| Domain 42 watch-only | `/world/sky` is published only on 61-80; the world sim's guard (`world-core` `guard.rs`) refuses 42 for any publisher; a test checks |
| The real car's GPS stays real | a real car file can't name a receiver model; the stands model keeps `plain` (G7) |
| A drifting GPS pulls the EKF off | step 1's league measures it; the car changes only after Ben's yes and a car check (WQ3) |
| Another kind of robot | nothing but `ground` is accepted until it is designed and Ben wants it |

---

## Alternatives Considered

| Alternative | Why not |
|---|---|
| One process for every vehicle, the sky inside it | the 6 Dec PQ2: one Ravensim per vehicle scales over laptops; only the shared drift needs sharing, and it is two numbers a second |
| Each Ravensim computes the shared drift from a shared seed and the clock | each Ravensim's clock starts at its own time, so they'd disagree; a topic is simpler to check |
| Keep `gps_ublox.yaml` and change its numbers | the ZED-F9R's numbers are history worth keeping; a file per receiver says which is which |
| Gravity as a step of its own | it is one number; the physics and the IMUs read it (the 6 Dec design's view, kept) |
| Avian (Bevy's physics) | `sim-core` has no Bevy (its rule) |
| A drone model now | no named drone, no partner team yet; the kind costs little, the model a lot |

## Risks & Mitigations

| Risk | Mitigation |
|---|---|
| `h_acc` isn't the truth: the NEO-M9N may be worse than it says | marked GUESS where it is; a two-receiver or RTK test later; the league shows how sensitive the EKF is |
| The 70/30 split is wrong | one number in the file; G3's test reads it |
| `/world/sky` lost or late | interpolate, then hold the last; after 5 s without it, the Ravensim draws its own shared part and logs it once |
| A feature-gated Rapier rots | `tools/test.sh` builds `sim-core` both ways |
| A new message type | `aav_interfaces` gains one message; the contract checks it |

## Future Improvements

* Two NEO-M9Ns parked side by side for an hour: the real shared and own split, and tau.
* An RTK base, if the RTK-PI port's setup is found: the drift measured against truth.
* Satellites by name (elevation, azimuth) in the sky, so a building blocks particular ones.
* The drone model and a partner team's drone.

---

## Detailed Implementation Plan

| Step | Change | Switch | Checks |
|---|---|---|---|
| 1 | `neo_m9n.yaml`; `gps_ublox.yaml` → `zed_f9r.yaml`; virtual car files name the receiver; 10 Hz under `measured`; the EKF league A, B, C | `sensor_noise:=measured` (default stays `plain`) | `test_car_file.py`, `gps.rs` tests (fix kept at 14/16, gone at 15/16), plain streams bit for bit; the league table |
| 2 | `SkyState`, `/world/sky` from the world sim; the GPS component splits shared and own | none: without the topic, today's behaviour | `world-core` and `gps.rs` tests; G3 with two cars; `test_web_guard`-style test that 42 gets nothing |
| 3 | `World::gravity` handed to physics; tests | none | `sim-core` |
| 4 | feature `physics` off in `aav_stands` and the car kit | `physics:=` (laptops) | both builds in `tools/test.sh` |
| 5 | `vehicle: ground` in car files, `CarInfo` and the contract, nothing else accepted yet | `vehicle:` | `test_car_file.py`, `parts-core` |

Every step: its own commit or branch on the fork, `tools/test.sh` and the full `pixi run
test` green, `docs/features.md` updated, and `plain` and the stands model unchanged
bit for bit.
