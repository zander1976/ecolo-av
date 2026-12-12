# Physics and sensor parts: Ravensim as our own Gazebo

* **Author:** Ben Woodhead
* **Status:** Proposed (6 Dec), revised the same day after its
  [review](2026-12-06_physics-and-sensor-parts_review.md). **Steps 1 and 2 built** (6 Dec,
  [step 1](#built-in-step-1-6-dec), [step 2](#built-in-step-2-6-dec)); steps 0, 1b and 3-6 not yet.
  Choices marked **Decided-by-recommendation** were made while Ben was away; each is flagged for Ben.
* **Date:** 2026-12-06
* **Builds on:** [the digital twin](2026-12-03_digital-twin.md) (car files, slots, parts),
  [our own simulator](2026-11-05_own-simulator.md), [screens in the browser](2026-12-05_screens-in-the-browser.md)
  (the Parts tab)

---

## Overview

Ben, 5 Dec: "gravity should be a system and our world should maybe use the physics library?
and the noisy sensors and all of that should be components that get attached to the car."

The agreed direction (5 Dec): grow Ravensim and the digital twin into **our own replacement for
Gazebo**, for us and for partner teams. Not a general simulator for everyone.

```text
                    Ravensim (one per virtual car, a laptop)
  ┌────────────────────────────────────────────────────────────────────────┐
  │ one clock (1 ms steps)                                                 │
  │                                                                        │
  │ car model ──x, y, yaw──▶ carrier (kinematic) ══joint══ chassis         │
  │ (vehicle.yaml, the MPC's model)                          │             │
  │                                     physics (Rapier): z, roll, pitch;  │
  │                                     gravity, springs, contacts;        │
  │                                     cones pushed; people and other     │
  │                                     cars moved along their paths       │
  │                                                                        │
  │ sensor components on the car: imu, gps, wheels, lidar ...              │
  │  each: mount error + rate + noise model + seed                         │
  └───────────┬────────────────────────────────────────────────────────────┘
              ▼
   /vehicle/sim/*  ──▶ sim_imu, sim_gps ... ──▶ /sensors/*  (the same topics as the real car)
```

| Ben's idea | What this design does |
|---|---|
| "gravity should be a system" | gravity is **one setting** of the world, read by every body and every IMU. Not a system of its own |
| "use the physics library" | **Rapier** (`rapier3d-f64`), stepped inside Ravensim's step, on its one clock. It adds the ride (bumps), contacts, and bodies that get pushed |
| the car still drives like the car | the **measured car model** still moves the car in the plane: it is the MPC's model too |
| "noisy sensors ... components that get attached to the car" | each sensor is a **component** in a car file's slot: mount, rate, noise model, seed. A real or virtual part fills the slot |
| "for us and partner teams" | URDF import and a written **vehicle contract**, once a partner team is named (PQ6) |

**Order:** step 0 measure the real IMU → 1 IMU noise and gravity → 1b contacts scored →
2 GPS noise → 3 lidar and wheels noise → 4 the car editor → 5 Rapier → 6 URDF import and the contract.

---

## Problem Statement

| Today | Why it hurts |
|---|---|
| Ravensim's IMU and GPS noise is white only (`SensorNoise`: gyro 0.02, accel 0.2, GPS 0.5 m) | a real IMU's bias drifts; a real GPS wanders and jumps near buildings. The EKF and NDT are tested against an easier world than the campus |
| The noise numbers are Gazebo's URDF's (until 16 Nov), not our sensors' | nobody measured the real IMU's noise |
| Noise lives in three places: `sim.rs` defaults, `sim_imu`/`sim_gps` parameters, launch switches | a virtual car can't say "this car has a cheap GPS" |
| A wall stops the car (`Body::touches`, `Output::Hit`), and the node only logs it | hits are not scored; no cone to push, no other robot |
| The car's tilt on a slope comes from the ground under each wheel (`ground.rs`), with no springs | going up a kerb is a step, not a bump the IMU feels |
| Only our car can be in the world | a partner team's robot has no way in |

---

## Glossary

Acronyms: IMU = the turn-rate and acceleration sensor; GPS = the satellite position receiver;
EKF = the position filter; NDT = matching the lidar to a map; URDF and SDF = ROS's and Gazebo's
robot and world file formats; CUJ = a user journey below; PQ = an open question below.

| Word | Means |
|---|---|
| **Ravensim** | our simulator: `aav_simulator` (Rust: `sim-core`, `sim-node`) + `aav_sim_cameras` + `aav_sim_models` (Python sensor nodes) |
| **car model** | the measured model that moves the car: `aav_description`'s `car-model` crate and `car_model.py`; the MPC plans with it |
| **physics world** | the one Rapier world inside a Ravensim: bodies, colliders, gravity |
| **body** | one thing in the physics world: the car's chassis, a cone, a person, another car |
| **kinematic body** | a body moved by its path, not by forces (people, other cars, the carrier) |
| **carrier** | an invisible kinematic body that follows the car model's x, y and yaw |
| **chassis** | the car's body, on a joint to the carrier: free only in z, roll and pitch |
| **ride** | the car's height, roll and pitch, from its springs over the ground |
| **contact** | two bodies touching; sent on `/vehicle/sim/contacts` and scored as a hit |
| **slot**, **part**, **car file** | as in the [digital twin](2026-12-03_digital-twin.md#glossary): a job, what fills it, `config/cars/<name>.yaml` |
| **sensor component** | a sensor slot's settings for a virtual part: mount, rate, noise model, seed |
| **sensor model file** | `config/sensors/<name>.yaml`: one sensor type's measured noise (e.g. the real IMU's) |
| **noise profile** | `sensor_noise:=plain` (today's numbers, exactly) or `measured` (the model files) |
| **white noise** | a new random number each reading, no memory |
| **bias** | a slow offset the sensor adds to every reading |
| **random walk** | a bias that wanders: each step adds a small random number |
| **Gauss-Markov** | a bias that wanders but is pulled back towards 0 over a time `tau` |
| **multipath** | a GPS signal bounced off a building: the fix jumps metres |
| **dropout** | a reading that never comes (a GPS with too little sky; a lidar ray that comes back with nothing) |
| **Allan deviation** | how much a sensor's average wanders against how long you average; read off a still recording |
| **seed** | the number that starts a noise stream: the same seed, the same noise |
| **partner team** | another team running its robot in our world |
| **vehicle contract** | the written list of topics, frames and rules a robot takes and gets in our world |

---

## What exists today

| Piece | Where | Today |
|---|---|---|
| the loop | `ros/sim/aav_simulator/crates/sim-core/src/sim.rs` (`Simulator::step`) | 1 ms steps; car model, ground, contacts, sensors, all in one step |
| the car model | `sim-core/src/car.rs` (`TwistFollower`, `ActuatorCar`); `shared_car.rs` (the `car-model` crate, feature `shared`) | moves the car in the plane; the node runs `TwistFollower` behind `sim_adapter`'s actuator model |
| ground and tilt | `sim-core/src/ground.rs` (`Ground::settle`, `max_step` 0.1 m) | each wheel finds the ground; the car tilts on slopes; a step over `max_step` stops it |
| contacts | `sim.rs` `Body::touches`, `Output::Hit` | the car's box against the scene: the step is undone (`car.hold`), as at a wall; `sim-node` only logs a warning |
| gravity | `sim.rs` `const GRAVITY: f64 = 9.8` | read by the IMU only |
| noise | `sim-core/src/noise.rs` (`Noise`: SplitMix64, Box-Muller, seeded) | white Gaussian only; `Simulator::new` forks one stream per sensor **in a fixed order**: imu, gps, lidar, radar, wheels |
| IMU | `sim.rs` `Simulator::imu` → `/vehicle/sim/imu` 50 Hz → `sim_imu.py` → `/sensors/imu/data_raw` | real motion, gravity as the tilted car feels it, the mount's `imu_rpy`, white noise (per reading); `sim_imu` adds covariances, `gyro_bias` (a fixed offset, a test switch) and faults. The real IMU sends 200 Hz |
| GPS | `sim.rs` `Simulator::navsat` → `/vehicle/sim/navsat` 5 Hz → `sim_gps.py` → `/sensors/gps/fix`, `fix_velocity` | white noise (0.5 m, 1 m up); `sim_gps` adds velocity noise and faults (`drift` = 5 m north over a minute, on purpose) |
| wheels | `sim.rs` `read_wheels` (`wheel_noise`, `wheel_slip`, off by default) | Gaussian speed noise and a fixed slip fraction; no ticks. `vehicle.yaml` has `encoder_counts_per_rev: 8` |
| lidar | `sim-core/src/lidar.rs` (`LidarSpec.noise` 0.03 m) | range noise; every ray that hits returns |
| mounts | `vehicle.yaml` `sensors:` → `ravensim.launch.py` → `sim-node` (`imu_xyz`, `imu_rpy` ...) | one mount per sensor, the real car's |
| car files, slots, swaps | `ros/bringup/aav_description/config/cars/{real,virtual}.yaml`, `car_file.py`; `ros/bringup/aav_parts` (`car_announcer`, `parts_keeper`, `/system/swap_part`) | `virtual.yaml` has slots `follower`, `gps`, `localization`; no `imu` slot |
| the Parts tab | `ros/hud/aav_hud/crates/web-app/src/parts.rs`, `parts_ros.rs`, `web/index.html` | shows each slot; swaps a virtual car's part |
| other cars | `aav_world` → each Ravensim's `/vehicle/sim/set_entity_state` at 10 Hz | a still body (`model://car`), moved each 0.1 s |
| models | `sim-core/src/world.rs` reads SDF worlds, `model://`, OBJ | no URDF |
| scores | `tools/scorecard.py`, `tools/score_drive.py` | no hits |
| the stands model | `aav_stands` on the Orin: `stands_twin` builds a `sim_core::Simulator` with `SensorNoise::default()`; `lidar_merge` casts with `sim_core::lidar`; `sim_imu`, `sim_gps` relay | **feeds the real car on its stands** (STANDS data): a change to `sim-core`'s defaults, or to `sim_imu`/`sim_gps`, reaches it |

**Gazebo's noise models** (`vendor/gazebo/gz-sensors/src/GaussianNoiseModel.cc`, Apache-2.0; `pixi run get vendor` fetches it):
white noise, a fixed bias drawn once, and a "dynamic bias" (a Gauss-Markov process with
`dynamicBiasStdDev` and `dynamicBiasCorrTime`), plus quantisation (`precision`). Its NavSat
sensor (`NavSatSensor.cc`) has white noise only: no drift, no multipath. We take the
Gauss-Markov form and the bias-once idea; GPS drift, multipath and dropouts are ours.

---

## Goals

| # | Goal | Done when | CUJ | Step |
|---|---|---|---|---|
| G1 | **An IMU that reads like ours** | at rest, +g up within noise; with step 0's numbers, the sim's Allan deviation within 30 % of the real one's at 1 s and within 50 % at 10 s (10 minutes is too short to judge 100 s) | 1 | 0, 1 |
| G2 | **A GPS that wanders and jumps** | drift of about 1 m over minutes; jumps near tall buildings; no fix under deep cover; each with its covariance | 2 | 2 |
| G3 | **Lidar and wheels honest** | lidar rays drop with range and at glancing angles; the wheels read in encoder steps; slip grows with acceleration | 1 | 3 |
| G4 | **Sensors are components** | a virtual car file says, per sensor slot: model, mount error, rate, noise overrides, seed; two cars may differ | 3 | 1-3 |
| G5 | **Build a car in the browser** | the Parts tab changes a sensor's noise, rate and mount error, turns a sensor on or off, and saves a **new** car file | 3 | 4 |
| G6 | **Hits scored; bumps and pushes** | every hit is on a topic and in the scorecard (step 1b); over a 10 cm bump the IMU and the lidar see the pitch; a cone is pushed (step 5) | 4, 5 | 1b, 5 |
| G7 | **Other teams' robots join** | a URDF robot spawns, is drawn, is hit by rays, drives from a twist; the contract page says how | 6 | 6 |
| G8 | **Repeatable noise** | the same seed gives the same sensor noise streams: bit-for-bit on one machine type; the noise streams bit-for-bit on Mac and Linux too | 7 | every step |
| G9 | **The real car's behaviour unchanged** | every node the real car runs, on the road or on its stands, gives today's output for today's input (a test per node, below) | - | every step |
| G10 | **The realism pays** | the league reports the EKF's and NDT's error under `measured` beside `plain`, and the gap is explained in the results | 1 | 1-3 |

## Non-goals

* A general simulator for everyone (Gazebo's job). We support our car and named partner teams' robots.
* Replacing the car model with physics. The car model moves the car; it is the MPC's model.
* Flying robots now (PQ1).
* Tyre physics (Pacejka), engine models, suspension tuning to the millimetre.
* Lidar from Rapier's queries: the lidar keeps its own ray caster (`lidar.rs`), which is tested and fast.
* Dark surfaces: the scene has no reflectivity, so lidar dropout depends on range and angle only.
* Cameras: they stay `aav_sim_cameras`'. Camera noise is a later step.
* A second sensor of a kind (two lidars): `Settings` holds one of each today; Future.
* Replaying a closed-loop run exactly: the stack runs on DDS timing, so the same seed gives the
  same noise, not always the same drive (Future: open-loop replay of the commands).
* Writing to the real car's car file or domain 42.

---

## Open Questions

| # | Question | Status |
|---|---|---|
| PQ1 | Ground vehicles only now, or flying too? | **Decided-by-recommendation (for Ben):** ground only now. The contract's topic names don't assume the ground (`/robots/<name>/cmd_vel` is a full twist), so a flying robot can come later without renaming |
| PQ2 | One Ravensim per virtual car (today), or one process holding every virtual car in one physics world? | **Decided-by-recommendation (for Ben):** one per car now. Other cars and partner robots appear in each Ravensim as kinematic bodies, moved by the world sim (as today). One shared world is a Future Improvement |
| PQ3 | May a virtual car put a sensor somewhere else? `vehicle.yaml` is "the only place car measurements live", and the stack's TF comes from it | **Decided-by-recommendation (for Ben):** every mount is `vehicle.yaml`'s link. A virtual car file may add a **mount error** (`mount_error: {xyz, rpy}`): the sensor really sits there, while the stack still believes `vehicle.yaml`. That tests a mis-measured mount. A car with other mounts and its own TF (an imagined car), and a second lidar, are Future |
| PQ4 | When does `measured` become the default? | **Decided-by-recommendation (for Ben):** `plain` stays the default until step 0's numbers exist **and** a league run with `measured` reaches every leg. Then flip it, one commit |
| PQ5 | Rapier, or our own four springs in `ground.rs`? | **Decided-by-recommendation (for Ben): Rapier, as agreed 5 Dec**, at step 5. The review's simplicity reviewer recommends the opposite: springs in `ground.rs` give the bump at a fraction of the cost, and only pushed cones need Rapier. Both are written down; Ben picks. If Rapier misses step 5's gate, the springs are the fallback |
| PQ6 | Who are the first partner teams? | **Open, for Ben.** Step 6 starts only once one is named; the contract is written against their robot |
| PQ7 | Contacts with people: a scored event, or does the person fall? | **Decided-by-recommendation (for Ben):** people stay kinematic (they walk their path); a contact is a scored hit. No falling people |
| PQ8 | The car editor (step 4): build it, or copy and edit a car file by hand? | **Decided-by-recommendation (for Ben): build it** (agreed 5 Dec), after steps 1-3, as a small step. The simplicity reviewer would drop it: copying `virtual.yaml` does the same. Ben picks |

---

## Critical User Journeys (CUJs)

### CUJ 1: Tune the EKF against a drifting IMU

* **Given:** a virtual car, `sensor_noise:=measured`, the stand's IMU numbers in `config/sensors/imu_yahboom.yaml`.
* **When:** drive the University tour, `plain` then `measured`, the same seed.
* **Then:** the heading drifts as on the car; the scorecard shows the EKF's error under both, side by side (G10).

### CUJ 2: The GPS by the Library

* **Given:** the campus world, `sensor_noise:=measured`.
* **When:** drive between tall buildings.
* **Then:** the fix wanders slowly, jumps a few metres where the buildings block the sky, and
  its covariance grows with it; where they block most of the sky the fix drops (`NO_FIX`,
  and no `fix_velocity`). NDT holds the car.

### CUJ 3: A car whose lidar sits lower than the stack thinks

* **Given:** the laptop's page with `aav_web --edit-cars DIR`, a virtual car.
* **When:** Parts tab, **Edit car**: the lidar's mount error 5 cm down and 1° nose-down, range noise 0.05 m; **Save as** `low-lidar`.
* **Then:** `DIR/low-lidar.yaml` is written (a new file); `virtual.yaml` untouched; a virtual car
  started with it sees the ground ring where the stack doesn't expect it, and the scorecard shows
  what that costs NDT. The real car's file is never offered.

### CUJ 4: Over a speed bump

* **Given:** `physics:=true`, the proving ground's 10 cm bump.
* **When:** drive over it at 2 m/s.
* **Then:** the IMU's up axis jumps, then settles within 1 s; the lidar's ground ring dips and
  returns; the car's path in the plane is the car model's.

### CUJ 5: Push a cone

* **Given:** `physics:=true`, a cone spawned on the path, the follower's barriers off.
* **When:** drive into it.
* **Then:** the cone slides and tips; `/vehicle/sim/contacts` says `aav` hit `cone_1`; the scorecard counts one hit.

### CUJ 6: A partner team's robot joins (after PQ6)

* **Given:** their `rover.urdf` with a lidar and an IMU; our `docs/join-the-world.md`.
* **When:** `pixi run ravensim-spawn --urdf rover.urdf --name rover`; they publish a twist.
* **Then:** the rover is drawn, hit by our car's lidar, moved by its twist; its sensors come out
  on `/robots/rover/...`; our car's stack is unchanged.

### CUJ 7: The same noise again

* **Given:** a league run, its seed in the result file.
* **When:** run it again with that seed, on another laptop (Mac or Linux).
* **Then:** the same sensor noise streams. The drive is usually the same; a failure that depends
  on DDS timing may not repeat (Non-goals).

---

## Technical Plan

### 1. Who moves what

```text
      every 1 ms step (one clock)
      ───────────────────────────────────────────────────────────────
  1   car model.step(command)               → a proposed x, y, yaw, speed
  2   blocked? (the proposed pose)          → if so, the step is undone (car.hold), as today
        today's rules: a wheel step over max_step (ground.rs), the car's box in a wall (Body::touches)
        + with physics: a dynamic body over blocked_mass (50 kg) in the way
  3   physics (only physics:=true): the carrier moves to the committed pose; Rapier steps
        → the chassis' z, roll, pitch; cones pushed; contact events
  4   sensors read the chassis (pose, motion), each at its own rate, with its own noise
```

| Thing | Moved by | Why |
|---|---|---|
| the car in the plane (x, y, yaw, speed) | the car model | it is measured, and the MPC plans with it: physics must not change how the car drives |
| the carrier | follows the car model: Rapier's kinematic **position-based** body, so Rapier knows its velocity | contacts get real pushes, not overlaps |
| the chassis (z, roll, pitch) | Rapier: a joint to the carrier, free only in z, roll and pitch; four ray-cast springs | bumps and kerbs shake the IMU and lidar as on the car |
| squat, dive, lean in a turn | a force at the centre of mass each step: the car's mass × the car model's acceleration (forward and sideways), backwards | the joint hides the car model's own motion from the springs |
| cones, boxes, bins | Rapier, dynamic | they get pushed and fall |
| people | their path (kinematic, as `set_entity_state` today) | they walk where told; a contact is a hit (PQ7) |
| other virtual cars, partner robots | the world sim (kinematic, 10 Hz, as today) | each car's own Ravensim moves it (PQ2) |
| the world (ground, kerbs, walls) | nothing: static colliders | built from the scene |

* **Without physics** (`physics:=false`, the default) the loop is today's: `ground.rs` gives the tilt.
* **Kerbs have one rule:** `ground.rs`'s `max_step` decides "rolls up or stops", physics on or off.
  Rapier's springs only shape the ride over what `ground.rs` let through.

### 2. Gravity: one setting

| Today | After |
|---|---|
| `const GRAVITY: f64 = 9.8`, read by the IMU | `World::gravity`, one value (default 9.8 m/s², down), given to Rapier **and** to every IMU component |

At rest on flat ground the IMU reads +9.8 up, plus noise and bias. Ottawa's g is about 9.806:
0.006 m/s² is far under the accelerometer's noise, so nothing reads it from a file now.
A test checks the reading at rest, and that Rapier's free body falls at the same g.

### 3. Rapier

| Choice | What | Why |
|---|---|---|
| crate | `rapier3d-f64` (Dimforge) | f64 like `sim-core`; the campus is about 2 km across |
| licence | Apache-2.0 (Rapier, its `parry3d-f64` and `nalgebra`); checked again at step 5 | fits the repo |
| version | the newest on crates.io at step 5, pinned in `Cargo.lock` | |
| determinism | feature `enhanced-determinism`; colliders inserted in sorted id order | the same seed, the same run on one machine type |
| where | `sim-core`, behind feature `physics`, compiled into `sim-node` always; `physics:=` turns it on at run time | the rule "keep the maths out of ROS"; one binary |
| rate | every step (1 ms), the same clock | one clock, no second loop |
| static colliders | the scene's shapes that rays hit (`RAY_FLAG`), within 150 m of the car; added and dropped each 10 m the car travels, in sorted id order; a shape over 500 triangles becomes its box | the campus mesh is large; far shapes never touch |
| ride | Rapier's ray-cast springs (`DynamicRayCastVehicleController`'s suspension) on the chassis; `vehicle.yaml` `suspension:` (below) | Rapier's own, tested |
| events | contact-force events on; kinematic-kinematic contacts on (people and other cars against the carrier) | people and cars are kinematic, so contacts between them are off by default in Rapier |

```yaml
# vehicle.yaml (new section, GUESS until measured)
suspension:
  stiffness: 20000.0   # N/m per wheel
  damping: 1500.0      # N·s/m per wheel
  rest_length: 0.15    # m
  travel: 0.08         # m, each way
```

**Cost budget:** physics may add at most 0.2 ms a step on average, over the steps without a
lidar cast (a cast alone takes a few ms), with the car, 20 cones and 5 people near, on a MacBook
(measured in step 5). Over it: the springs fallback (PQ5).

### 4. Contacts: one message (step 1b)

Today `Output::Hit` is only a warning in the log. Step 1b sends it, before any physics.

```text
aav_interfaces/msg/Contact.msg
  builtin_interfaces/Time stamp
  string a                      # 'aav' (our car), or a model's name
  string b                      # the other: a model's name, or 'world' (a wall, a kerb)
  geometry_msgs/Point where     # map frame, m
  float64 impulse               # N·s; 0 where unknown (step 1b's hits)
aav_interfaces/msg/Contacts.msg
  Contact[] contacts
```

`/vehicle/sim/contacts` (`Contacts`): reliable, depth 10, sent when a new contact starts
(the same pair again within 1 s is the same contact, as today's `last_contact_ns`). The
scorecard counts "hits" from it.

### 5. Sensor components

A virtual car file's sensor slot gets a `component:` block. A real part ignores it (the real
sensor has its own noise); `real.yaml` may not carry one.

```yaml
# config/cars/virtual.yaml (new imu slot; the gps slot gains component:)
  imu:
    part: sim                       # sim: sim_imu; off: no IMU
    allowed: [sim, 'off']
    switch: imu_part
    launch: aav_sim_models/part_imu.launch.py
    topics: [/sensors/imu/data_raw]
    ready_topic: /sensors/imu/data_raw
    component:
      model: imu_yahboom            # config/sensors/imu_yahboom.yaml
      mount: imu_link               # vehicle.yaml's link, always (PQ3)
      mount_error: {xyz: [0, 0, 0], rpy: [0, 0, 0]}   # m, rad: where it really sits, unknown to the stack
      rate: 200                     # Hz; plain keeps 50
      seed: 11
      noise: {}                     # overrides of the model's keys, e.g. {gyro_white: 0.01}
```

```yaml
# config/sensors/imu_yahboom.yaml (new): one sensor type's noise
kind: imu
source: GUESS                # or: "10 min on the stand, <date>, bag <name>" (step 0)
gyro_white: 0.0              # rad/s/√Hz       (Allan deviation at tau = 1 s)
gyro_bias_walk: 0.0          # rad/s²/√Hz      (the +1/2 slope at long tau)
gyro_bias_start: 0.0         # rad/s, 1 sigma  (drawn once per run, as Gazebo's)
gyro_bias_gm: {sigma: 0.0, tau: 0.0}    # rad/s, s: a Gauss-Markov bias (for URDF imports, step 6)
accel_white: 0.0             # m/s²/√Hz
accel_bias_walk: 0.0         # m/s³/√Hz
accel_bias_start: 0.0        # m/s²
accel_bias_gm: {sigma: 0.0, tau: 0.0}
```

**Which number wins**, highest first:

| # | Source | Example |
|---|---|---|
| 1 | a switch typed by hand | `wheel_noise:=0.05`, `imu_model.gyro_white:=0.01` |
| 2 | the component's `noise:` | `{gyro_white: 0.01}` |
| 3 | the sensor model file | `imu_yahboom.yaml` |
| 4 | the profile | `sensor_noise:=plain` uses **today's numbers and today's code path**, and ignores 2 and 3 |

* **Who writes it:** `car_file.py`'s new `sensor_params(car_file, profile)` turns the car file and
  the model files into flat parameters; `ravensim.launch.py` calls it and passes them to `simulator`.
  `sim-node` keeps plain parameters (`imu_model.gyro_white`, `imu_model.gyro_bias_walk`, ...,
  `imu_rate`, `imu_seed`; the same pattern for `gps_model.*`, `lidar_model.*`, `wheels_model.*`).
* **Units:** `plain`'s numbers stay what they are: standard deviations **per reading** at 50 Hz.
  The model files use densities (per √Hz); the code turns a density into a per-reading spread
  with `sigma_white / sqrt(dt)`.

**Seeds** (G8):

* `plain` keeps today's code: one `Noise` from `seed`, forked in today's order (imu, gps, lidar, radar,
  wheels), the IMU at 50 Hz. Its streams stay bit-for-bit today's.
* `measured` gives each component its own stream: `Noise::new(splitmix(run_seed ^ fnv1a(slot) ^ component.seed))`.
  Adding or removing a sensor never changes another's noise.
* The noise's maths (`ln`, `sin_cos`, `sqrt` in `noise.rs`) goes through the `libm` crate, so a
  seed gives the same numbers on Mac and Linux. The rest of `sim-core` keeps `std` (a run is
  bit-for-bit on one machine type, close on another).

### 6. The noise models

All in `sim-core` (Rust, no ROS): the noise is added where the truth is known.
`sim_imu` and `sim_gps` stay the relays (frame, covariance, faults).
**Without a `model_file` parameter they keep today's covariances** (the stands model passes none).

| Sensor | Model |
|---|---|
| **IMU** gyro, accel (each axis) | reading = truth + bias + white. bias = start (drawn once) + random walk (+ Gauss-Markov if set). white per reading = `white / sqrt(dt)`; walk per reading += `walk * sqrt(dt) * N(0,1)`. Plus gravity (section 2), plus the component's `mount_error`. `sim_imu`'s `gyro_bias` (on z only) stays: now only a test switch |
| **GPS** drift | Gauss-Markov, east and north each: sigma 1 m, tau 300 s (GUESS) |
| **GPS** sky | 16 fixed rays from the antenna: 8 directions (every 45° from north) × 2 elevations (25°, 50°), 200 m long, against the scene. `f` = the fraction that hit |
| **GPS** multipath | in when `f ≥ 0.5`, out when `f < 0.375`. While in: new jumps start at 0.1 a second; each is 2-8 m (uniform), horizontal, pointing away from the mean direction of the blocked rays, held 2-20 s (uniform) |
| **GPS** dropout | in when `f ≥ 0.75`, out when `f < 0.625`: `status = STATUS_NO_FIX` (-1); `sim_gps` sends no `fix_velocity` |
| **GPS** covariance | horizontal sigma = `white * (1 + 4f)`, plus the jump's size while one is held |
| **Lidar** | range white (today's 0.03 m) + **dropout**: each ray is lost with chance `p = base + range_k * (r / 100 m)² + (glancing if the angle to the surface's normal > 75°)`, capped at 1. `LidarSpec.dropout` is `None` by default (no draw), so `lidar_merge` on the Orin is unchanged |
| **Wheels** | ticks: `vehicle.yaml`'s `encoder_counts_per_rev` (8 today); the wheel's turn counted in whole edges, so slow speeds read in steps. Slip = today's fixed fraction + `slip_per_accel` (a fraction per m/s²) × the car's acceleration |

The GPS numbers live in `config/sensors/gps_ublox.yaml` (`drift: {sigma, tau}`, `sky: {rays_az, elevations, length}`,
`multipath: {enter, leave, rate, size: [min, max], hold: [min, max]}`, `dropout: {enter, leave}`, `cov_gain`),
the lidar's in `vlp16.yaml` (`range_white`, `dropout: {base, range_k, glancing, glancing_angle}`),
the wheels' in `wheel_encoder.yaml` (`speed_white`, `slip`, `slip_per_accel`). All marked GUESS until measured.

**Gauss-Markov** (from Gazebo's `GaussianNoiseModel.cc`): each step,
`bias = phi * bias + sigma * sqrt(1 - phi²) * N(0,1)`, with `phi = exp(-dt / tau)`.
**Random walk** (as in Kalibr's IMU noise model): `bias += walk * sqrt(dt) * N(0,1)`.

### 7. Step 0: the real IMU's numbers

A car-day step (`docs/car-day.md`): the car still on its stand, everything still, 10 minutes.

```text
ros2 bag record /sensors/imu/data_raw   (10 min, 200 Hz = 120,000 readings)
      ▼
pixi run allan <bag>  →  Allan deviation plot (PNG) + config/sensors/imu_yahboom.yaml
      white = the curve at tau = 1 s; walk = the +1/2 slope fitted over tau 20-100 s (marked "short");
      mount_error rpy (roll, pitch) = the mean acceleration's direction against straight up; |g| = its length
```

* The bag is read with `rosbag2_py` (as `tools/atob_score.py` does); the maths is a module with no ROS.
* 10 minutes judges tau up to about 10 s well; the walk is marked "short" until a 1-hour recording.
* Step 1 can land first, with GUESS numbers: it then proves G4, G8 and G9, and G1 waits for step 0.

### 8. The car editor (the Parts tab, grown)

```text
 Parts tab  ─  car: mppi-1 (61)                              [Edit car]
 ┌───────────┬──────────┬────────────────────────────────────────────┐
 │ slot      │ part     │ component                                  │
 │ imu       │ sim      │ imu_yahboom · imu_link · 200 Hz · seed 11  │
 │ gps       │ real     │ gps_ublox · gps_link · 5 Hz                │
 │ lidar     │ sim      │ vlp16 · lidar_link · 10 Hz · error 5 cm    │
 │ + turn a sensor on ▾                                              │
 └───────────────────────────────────────────────────────────────────┘
   [Save as new car file ...]       (needs aav_web --edit-cars DIR)
```

* A browser-screens step, in the page's Parts tab: **not** a new window.
* Per sensor: on or off, rate, noise overrides, mount error. (Another body, other mounts, a second sensor of a kind: Future.)
* It reads and writes car files with `parts-core`'s parser (`slots_from_yaml`), the one `parts_keeper` uses: web-app gains it as a dependency.
* **Save as** writes a **new** file in `DIR`; never overwrites; never `real.yaml`. The car uses
  it when a virtual car starts with that file (no live write into a running car).
* `--edit-cars` is off by default; `car.launch.py` never passes it (a test checks).

### 9. URDF import and the vehicle contract (step 6, after PQ6)

| Part | What |
|---|---|
| Read | URDF (with `urdf-rs`, licence checked at step 6) and simple SDF models (already read: `world.rs`) |
| Body | the links' collision shapes → one compound body (a shape over 500 triangles: its box); the visual meshes → the cameras and the browser |
| Sensors | URDF `<gazebo><sensor>` blocks of type imu, navsat, ray/gpu_lidar → sensor components. Gazebo's `<noise>`: `stddev` → white (per reading, so `stddev * sqrt(dt)` as a density); `bias_mean`, `bias_stddev` → `bias_start`; `dynamic_bias_stddev`, `dynamic_bias_correlation_time` → the Gauss-Markov bias |
| Drive | a twist on `/robots/<name>/cmd_vel` moves it as `TwistFollower` (ground). Joints: wheels turn for the eye only |
| Publisher | `simulator` itself publishes the robot's topics (no relays: those exist for our car's faults) |
| Other cars | the world sim copies the robot's pose into the other virtual cars' Ravensims as a kinematic body (as it does for cars) |
| Our car | keeps its car file and `vehicle.yaml`; `aav.urdf.xacro` stays for `robot_state_publisher` |

**The vehicle contract** (`docs/join-the-world.md`, new; its topics in `docs/interfaces.yaml`), version 1:

| Rule | What |
|---|---|
| where | their stack on the same laptop as the Ravensim, on that virtual car's domain (61-80), `ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST` (`tools/ros.sh --local`); never domain 42 |
| frames | `<name>/base_link`, `<name>/<sensor>_link`; TF `map → <name>/base_link` from `simulator` (REP-103, REP-105) |
| clock | `/clock` (sim time); they run `use_sim_time` |
| in | `/robots/<name>/cmd_vel` (`TwistStamped`, reliable, depth 1; stale after 0.2 s → stop, as our car) |
| out | `/robots/<name>/odom` (Odometry, 50 Hz, `odom`), `/robots/<name>/truth` (Odometry, 50 Hz, `map`, for their checks) |
| out | `/robots/<name>/sensors/<sensor>/...` (the ROS type of each URDF sensor; clouds best effort, the rest reliable; the URDF's rate) |
| out | `/vehicle/sim/contacts` |
| version | `contract: 1` on `/robots/<name>/info` (latched); a change bumps it |

`/robots/...` is a new area; `tools/tests/test_topic_areas.py` gets it.

### 10. Safety

| Rule | How this design keeps it |
|---|---|
| The safety locks are never swapped out | no slot may name one (the car file check, unchanged); noise and physics sit below every lock |
| Domain 42 watch-only | Ravensim runs only through `tools/ros.sh --local`; the editor never offers or writes `real.yaml`; `--edit-cars` never on the Orin's launch; the contract forbids 42 |
| The real car's behaviour unchanged (G9) | what the real car runs, and how this design keeps it the same: see the table below |
| A noisy sensor in a sim could hide a bug | every model can be turned off (`sensor_noise:=plain`, or `off` per slot); scores kept for both |

| Runs on the real car | Touched by | Kept the same by | Test |
|---|---|---|---|
| `stands_twin` (`sim_core::Simulator`) | steps 1, 2, 5 | it names `plain` (not "the default"); `physics` never on | `stands-core`: its IMU and GPS streams, same seed, equal to today's (saved before step 1) |
| `lidar_merge` (`sim_core::lidar`) | step 3 | `LidarSpec.dropout` `None` by default | `stands-core`: a far cast equal to today's |
| `sim_imu`, `sim_gps` (stands mode) | steps 1, 2 | no `model_file`: today's covariances; `sim_gps`'s status passed through only when `simulator` sets it | `aav_sim_models` tests: covariances and output without a model file equal today's |
| `car_announcer`, `parts_keeper` (`parts-core`), `car_file.py` | step 1 | `component:` is new and optional; `real.yaml` refuses it | `test_car_file.py`: `real.yaml`'s parsed result unchanged; `parts-core` tests |
| `aav_web` on the Orin | step 4 | `--edit-cars` off; `car.launch.py` never passes it | `test_car_launch.py` |

---

## Alternatives Considered

| Alternative | Why not |
|---|---|
| Gravity as its own system | Ben's words, but gravity is one number every body and IMU reads: a setting, not a step of its own |
| Physics moves the car (tyres, motor in Rapier) | then the sim's car is not the MPC's model, and its numbers aren't measured. The car model stays the authority in the plane |
| Pin the chassis back to the car model after each Rapier step (the first draft) | a teleport: Rapier never sees the car move, so a cone is overlapped and thrown out, not pushed. The kinematic carrier and joint replace it (review) |
| Our own four springs in `ground.rs` (no Rapier) | simpler and cheaper for bumps alone; no pushed bodies. The simplicity reviewer's pick; kept as the fallback and for Ben (PQ5) |
| Avian (Bevy's physics) | tied to Bevy's ECS; `sim-core` has no Bevy (its rule) |
| Lidar through Rapier's ray casts | `lidar.rs` is tested, threaded and seeded; no gain |
| A new robot file format | URDF is what every ROS team has; SDF we already read |
| Noise in the Python relays (`sim_imu`, `sim_gps`) | Rust first (Ben, 16 Nov); the truth and the scene (for the GPS's sky rays) are in `sim-core` |
| A virtual car's own `mount:` (the first draft) | the stack's TF comes from `vehicle.yaml`, so the sim and the stack would disagree silently; a mount error says it on purpose (PQ3, review) |
| Fork order by slot name for every profile (the first draft) | changes today's streams and breaks `plain` and the stands model; per-component seeds replace it (review) |
| Measure noise on a moving car | the stand gives a still truth; moving needs RTK truth (Future) |

## Risks & Mitigations

| Risk | Effect | Mitigation |
|---|---|---|
| The joint lets the chassis jitter | z, roll, pitch shake on flat ground | test: flat ground, physics on: under 1 mm and 0.001 rad after 1 s |
| Rapier slows the step | the sim runs slower than real time | the budget (section 3); off by default; the springs fallback |
| Not bit-for-bit across Mac and Linux | CUJ 7's streams differ | `libm` for the noise; a CI test hashes 10 s of each noise stream on Linux against a saved hash; the Mac nightly runs the same test |
| Colliders added and dropped change Rapier's order | runs differ | sorted id order; a test runs a 300 m drive twice and compares contact lists |
| The guessed GPS numbers are wrong | we tune against a made-up GPS | marked GUESS; `plain` stays the default (PQ4); RTK drive later |
| 10 min is short for the bias walk | the walk's number is rough | marked "short"; G1 judged at 1 s and 10 s; a 1-hour recording later |
| A partner's URDF has odd shapes | spawn fails or is slow | 500-triangle limit, then its box; a clear refusal |
| Noise makes old league scores incomparable | trends broken | scores keep their `sensor_noise` value; the league compares like with like |
| A sim change reaches the stands model on the Orin | the real car on its stands sees different data | the G9 table: each node named, each with its test |

## Future Improvements

* One process, every virtual car in one physics world (PQ2): car-car contacts both ways.
* Flying robots (PQ1): a 6-DoF body, a thrust input.
* GPS numbers from an RTK drive on the campus; a 1-hour IMU recording.
* Open-loop replay: a run's `/vehicle/sim/cmd_vel` saved and played back, for the same drive exactly.
* Camera noise (blur, exposure, dropped frames) in `aav_sim_cameras`.
* Radar noise beside the lidar's.
* The car editor picking another body (a URDF); an imagined car with its own mounts and TF; a second lidar.

---

## Detailed Implementation Plan

### Every step also

* Its switch (in its heading) defaults to today's behaviour.
* `docs/interfaces.yaml` first for any new topic, then `tools/gen_interfaces_md.py > docs/interfaces.md`.
* `docs/features.md` row; `docs/acknowledgements.md` row for each new crate or idea.
* `sim-core`: `cargo fmt`, `cargo clippy`, `cargo test -p sim-core --features shared,physics` (in `tools/test.sh` from step 5).
* `aav_simulator/README.md`, `aav_sim_models/README.md` updated; `docs/codemap.md` regenerated.
* A `save/` tag before steps 1 and 5 (they replace today's noise path and ride).
* **Checked by hand:** the CUJs it names, in a virtual car on a laptop. Untested profiles are said to be untested.

### Step 0: measure the real IMU (car day; no switch)

| File | Change |
|---|---|
| `tools/allan.py` (new, reads the bag with `rosbag2_py` through `tools/ros.sh`), `tools/allan_core.py` (new, no ROS) | Allan deviation; writes a sensor model file and a PNG |
| `tools/tests/test_allan.py` (new) | a made-up stream (600 s at 200 Hz, seed 1) with known white noise and walk: the numbers come back within 10 % (white) and 30 % (walk) |
| `docs/car-day.md` | the 10-minute still recording, its command |
| `ros/bringup/aav_description/config/sensors/imu_yahboom.yaml` (new) | the numbers; `source:` names the bag |
| `pixi.toml`, `README.md` "Every command" | `pixi run allan <bag>` |

**Proves:** the numbers for G1.

### Step 1: sensor components, IMU noise and gravity (switch `sensor_noise:=plain|measured`, default `plain`)

| File | Change |
|---|---|
| `ros/sim/aav_simulator/crates/sim-core/Cargo.toml` | `libm` |
| `sim-core/src/noise.rs` | `GaussMarkov`, `RandomWalk`; `ln`, `sin_cos`, `sqrt` through `libm` (test: today's stream for seed 7 unchanged on this machine, saved first) |
| `sim-core/src/sensors/mod.rs`, `sensors/imu.rs` (new) | `NoiseProfile { Plain, Measured }`; `ImuModel` (white, bias start, walk, Gauss-Markov, mount error); per-component seeds (section 5) |
| `sim-core/src/sim.rs` | `Simulator::imu`: `Plain` = today's code; `Measured` = `ImuModel`, the component's rate. `GRAVITY` → `World::gravity` |
| `sim-core/src/world.rs` | `World::gravity` (9.8) |
| `ros/sim/aav_simulator/crates/sim-node/src/main.rs` | parameters `sensor_noise`, `imu_model.*`, `imu_rate`, `imu_seed`; the docstring |
| `ros/bringup/aav_description/aav_description/car_file.py` | `component:` read and checked (refused with `kind: real`); `sensor_params(car_file, profile)` |
| `ros/bringup/aav_description/test/test_car_file.py` | `component:` in `real.yaml` refused; `real.yaml`'s parsed result unchanged; `sensor_params` |
| `ros/bringup/aav_description/config/cars/virtual.yaml` | the `imu` slot; `gps` gains `component:` |
| `ros/bringup/aav_description/config/sensors/imu_yahboom.yaml` | GUESS numbers until step 0 |
| `ros/sim/aav_sim_models/launch/ravensim.launch.py` | `sensor_noise:=`; calls `sensor_params`; `sim_imu` moves out to `part_imu.launch.py`, included (as the GPS was) |
| `ros/sim/aav_sim_models/launch/part_imu.launch.py` (new) | the IMU alone (`imu_part:=sim\|off`) |
| `ros/bringup/aav_bringup/launch/sim.launch.py` | declares `imu_part` (default from the car file, as `gps_part`) and `sensor_noise`; `PART_FALLBACK` gains `imu_part: sim` (so `CAR_FILE_SWITCHES` has it); passes the car file's path to `ravensim.launch.py` |
| `ros/bringup/aav_description/aav_description/car_file.py` `KEEPER_SLOTS` | gains `imu` (swappable: sim, off) |
| `ros/sim/aav_simulator/crates/sim-core/src/node.rs` | range checks for every new parameter (as `wheel_noise` today) |
| `ros/sim/aav_sim_models/aav_sim_models/sim_imu.py`, `test/` | `model_file` parameter (empty: today's covariances); a test that without it nothing changes |
| `ros/bringup/aav_parts/crates/parts-core/src/slots.rs`, `parts-node` (the `Parts` builder) | `component:` carried; `/system/parts` shows it |
| `ros/ecolo_msgs/aav_interfaces/msg/PartSlot.msg` | a field `string component` (a one-line summary: model, rate, seed); `docs/interfaces.yaml` first |
| `ros/sim/aav_stands/crates/stands-core/src/` (new `twin.rs`), `stands-node/src/bin/stands_twin.rs` | the `Settings` builder moves from `stands_twin.rs` into `stands-core` and names `NoiseProfile::Plain` |
| `ros/sim/aav_stands/crates/stands-core/` tests | the stands IMU and GPS streams from that builder equal today's (saved before the change) |
| `ros/sim/aav_stands/launch/stands.launch.py`, `ros/bringup/aav_bringup/launch/car.launch.py` | unchanged: `sim_imu`, `sim_gps` get no `model_file` (a launch test checks) |

**Tests:** `cargo test -p sim-core`:
* at rest, bias start 0: the mean of 10 s of up-acceleration within 3 standard errors of 9.8;
* the bias walk's Allan slope at long tau within 0.4-0.6 (+1/2 expected);
* `measured`, the same seed: the same stream on 1 and 8 threads; adding a lidar component leaves the IMU's stream unchanged;
* `plain`: today's streams bit-for-bit (saved before the change).

**Proves:** G4, G8, G9 (G1 with step 0). **Check:** CUJ 1 (GUESS numbers until step 0), CUJ 7.

### Step 1b: contacts on a topic, scored (switch: none; a new topic, no change in driving)

| File | Change |
|---|---|
| `ros/ecolo_msgs/aav_interfaces/msg/Contact.msg`, `Contacts.msg` (new), `CMakeLists.txt` | section 4 |
| `docs/interfaces.yaml`, `docs/interfaces.md` | `/vehicle/sim/contacts` |
| `sim-node/src/main.rs` | `Output::Hit` → `/vehicle/sim/contacts` (b = `world`, impulse 0), beside today's warning |
| `tools/scorecard.py`, `tools/score_drive.py`, `tools/drive_metrics.py`, `tools/controller_compare.py`, their tests | a "hits" score, beside the league's other numbers |
| `tools/record.sh` | records `/vehicle/sim/contacts` |

**Tests:** `test_scorecard.py` counts hits from a made-up list; `pixi run sim-check --kerb` sees one contact.
**Proves:** the first half of G6.

### Step 2: GPS noise (switch: `sensor_noise:=measured`; `gps_model.*` to tune)

Drift lands first; multipath and dropout follow in the same step once NDT has been run against drift.

| File | Change |
|---|---|
| `sim-core/src/sensors/gps.rs` (new) | drift, the sky rays, multipath, dropout, the covariance (section 6) |
| `ros/sim/aav_sim_models/launch/part_gps.launch.py` | `gps_part:=world` turns off Ravensim's GPS noise too (today it zeroes only `sim_gps`'s, while `sim.rs` still adds 0.5 m) |
| `sim-core/src/sim.rs` | `Simulator::navsat` returns a fix or no fix, with its sigma; `Plain` = today's |
| `sim-node/src/main.rs` | `NavSatFix.status` and covariance from it; `gps_model.*` |
| `aav_sim_models/aav_sim_models/sim_gps.py` | passes status and covariance through when set; no `fix_velocity` without a fix |
| `ros/bringup/aav_description/config/sensors/gps_ublox.yaml` (new) | GUESS numbers, marked |
| `docs/interfaces.yaml` | the `/vehicle/sim/navsat` and `/sensors/gps/fix` notes: status and covariance now move under `measured` |

**Tests:** open sky: the drift's spread (1 m ± 20 %) and tau (300 s ± 30 %) over a long run; a test
wall blocking half the rays: jumps of 2-8 m away from it; boxed in: `NO_FIX`; the hysteresis
(no flicker at `f` = 0.5); the same seed, the same stream. **Proves:** G2. **Check:** CUJ 2.

### Step 3: lidar and wheels (switch: `sensor_noise:=measured`)

Two halves, landed separately: the lidar's needs nothing; the wheels' wait on the encoder's real count (the hardware lead).

| File | Change |
|---|---|
| `sim-core/src/lidar.rs` | `LidarSpec.dropout: Option<Dropout>`, `None` by default and on `LidarSpec::ROOF`: no number drawn (section 6) |
| `sim-core/src/scene.rs` | a hit also returns its triangle's normal (for the glancing angle) |
| `ros/sim/aav_stands/crates/stands-core/` tests | `lidar_merge`'s far cast (`merge.rs`, `LidarSpec::ROOF`) equal to today's |
| `sim-core/src/sensors/wheels.rs` (new) | edges per turn from `encoder_counts_per_rev`, counting, slip with acceleration; `read_wheels` uses it under `measured` |
| `ros/bringup/aav_description/config/sensors/vlp16.yaml`, `wheel_encoder.yaml` (new) | GUESS numbers |
| `ros/bringup/aav_description/config/cars/virtual.yaml`, `car_file.py` | `lidar` slot (parts `sim`, `off`; switch `lidar`) and `wheels` slot (part `sim`), each with `component:` |

**Tests:** a glancing wall loses more rays than a square one; dropout `None` gives today's scan;
at 0.1 m/s the wheel speed reads in steps of one edge; slip grows with acceleration; `plain` unchanged.
**Proves:** G3.

### Step 4: the car editor (switch `aav_web --edit-cars DIR`, off)

| File | Change |
|---|---|
| `ros/hud/aav_hud/crates/web-app/src/parts.rs` | the car file's slots and components, as JSON; **Save as** → a new file in `DIR` |
| `ros/hud/aav_hud/crates/web-app/src/main.rs` | `--edit-cars DIR`; refuses `real.yaml` and an existing name |
| `ros/hud/aav_hud/crates/web-app/web/index.html` | the Parts tab: Edit car; per sensor on or off, rate, noise, mount error |
| `ros/bringup/aav_description/test/test_car_file.py` | reads a car file the Rust test wrote (a fixture) and accepts it |
| `ros/bringup/aav_bringup/test/test_car_launch.py` | `--edit-cars` never passed on the car |

**Tests:** `cargo test -p web-app --no-default-features parts`: save writes a new file (and the
fixture); `real.yaml` refused; an existing name refused. **Proves:** G5. **Check:** CUJ 3.

### Step 5: Rapier: ride and pushes (switch `physics:=false`, default off)

**Changed 12 Dec** ([world systems](2026-12-12_world-systems.md#changes-to-the-6-dec-design)):
Rapier comes in behind `sim-core`'s feature `physics`, **off by default**; only `sim-node`
(laptops) turns it on, and Rapier reads `World::gravity`. `aav_stands` (the Orin) never does.

**Gate before the default flips:** the cost budget (section 3); the flat-ground test; the
contact-list repeat test; a league run reaches every leg with physics on; hits with physics on
and off the same on the proving ground (walls and kerbs). Miss one: the springs fallback (PQ5).

| File | Change |
|---|---|
| `ros/sim/aav_simulator/crates/sim-core/Cargo.toml`, `Cargo.lock` | `rapier3d-f64` (`enhanced-determinism`), feature `physics` |
| `sim-core/src/physics.rs` (new) | the world, static colliders near the car, the carrier, the chassis and its joint, the springs, the squat-and-lean force, cones, contact events; today's `Mover`s (people, `move_models`) and placed cars become kinematic bodies |
| `sim-core/src/world.rs` | reads SDF `<inertial><mass>` (the cone's 1 kg) |
| `sim-core/src/sim.rs` | step order of section 1; blocked by a dynamic body over `blocked_mass`; sensors read the chassis |
| `sim-node/src/main.rs` | `physics`, `blocked_mass` (50 kg); contacts with their impulse |
| `ros/bringup/aav_description/config/vehicle.yaml` | `suspension:` (GUESS) |
| `ros/sim/aav_sim_models/models/cone/` (new) | a cone, 1 kg |
| `tools/proving_ground.py` (then the world it makes) | a 10 cm bump station |
| `tools/test.sh` | `cargo test -p sim-core --features shared,physics` |
| `docs/acknowledgements.md` | Rapier row (runs) |

**Tests:** a free box falls at g; flat ground: the ride still; the 10 cm bump: pitch seen, then
settled within 1 s; braking at 2 m/s²: the nose dips; a cone pushed; a 300 m drive twice, the
same contact list. **Proves:** G6. **Check:** CUJ 4, CUJ 5.

### Step 6: URDF import and the contract (after PQ6; switch: none, a new spawn kind)

| File | Change |
|---|---|
| `sim-core/src/urdf.rs` (new), `Cargo.toml` | `urdf-rs`; links → shapes; `<gazebo><sensor>` → components (section 9) |
| `sim-core/src/sim.rs` | robots: a body, its components, a twist follower each |
| `sim-node/src/main.rs` | `spawn_entity` takes a URDF; the robot's topics and TF (section 9) |
| `ros/hud/aav_world/crates/world-ros/src/lib.rs`, `world-core/src/others.rs` | copy a robot's pose into the other virtual cars' Ravensims |
| `tools/ravensim_spawn.py` (new), `pixi.toml`, `README.md` | `pixi run ravensim-spawn --urdf FILE --name NAME` |
| `docs/join-the-world.md` (new), `tools/build_docs.py` `PAGES` | the contract, for the partner team |
| `docs/interfaces.yaml`, `tools/tests/test_topic_areas.py` | the `/robots/` area |
| `docs/acknowledgements.md` | urdf-rs row |

**Tests:** a two-link test URDF spawns; its lidar hits our car; a twist moves it; a stale twist
stops it; its Gazebo `<noise>` becomes our numbers; a URDF with a huge mesh falls back to its box.
**Proves:** G7. **Check:** CUJ 6.

### Verification Plan

| What | How |
|---|---|
| Every step | `tools/test.sh`; `pixi run test`; `pixi run sim-check` (with no GPU: `tools/software_gl.sh pixi run sim-check`) |
| G1 | `cargo test -p sim-core` (gravity, Allan slope); step 0's plot beside the sim's, from the same tool |
| G2, G3 | `sim-core` tests; CUJ 2 by hand on the campus |
| G4, G5 | `test_car_file.py`; `web-app` tests; CUJ 3 |
| G6 | `test_scorecard.py`, `sim-check --kerb`; `sim-core --features physics` tests; CUJ 4, 5 on the proving ground |
| G7 | `sim-core` URDF tests; CUJ 6 with a test URDF |
| G8 | same-seed tests per sensor; the noise-hash test on Linux CI and the Mac nightly |
| G9 | the G9 table's tests (section 10) |
| G10 | the league: `plain` against `measured`, then `physics` off against on; each kept, each labelled |

---

## Built in step 1 (6 Dec)

Sensor components, the IMU's noise and gravity. Switch: `sensor_noise:=plain|measured`
(sim and Ravensim launches), default `plain`. Branch `physics-step1` on Ben's fork;
`save/physics-step1-before` tags the code before it.

### What came in

| Piece | Where |
|---|---|
| `NoiseProfile`, `Components`, `ImuModel`, `ImuNoise` (white, bias drawn once, random walk, Gauss-Markov, mount error) | `sim-core` `sensors/mod.rs`, `sensors/imu.rs` |
| `RandomWalk`, `GaussMarkov`, `component_seed`, `Noise::portable` | `sim-core` `noise.rs` |
| `Simulator::imu`: plain = today's code; measured = the component, its rate, its seed, its real mount | `sim-core` `sim.rs` |
| `World::gravity` (9.8), read by the IMU | `sim-core` `world.rs` |
| range checks: `imu_model.*`, `imu_rate`, `imu_mount_error_*` | `sim-core` `node.rs` |
| parameters `sensor_noise`, `imu_model.<key>`, `imu_rate`, `imu_seed`, `imu_mount_error_xyz`, `_rpy` | `sim-node` `main.rs` |
| the stands' Ravensim settings, naming `NoiseProfile::Plain` | `stands-core` `sim_settings.rs` (not `twin.rs`: that name was taken by the twin's pose) |
| `component:` read, checked, refused on a real car; `sensor_params`, `imu_relay_params`, `typed_imu_model` | `aav_description` `car_file.py` |
| sensor model files: `load`, `imu_numbers`, `imu_variances` | `aav_description` `sensor_models.py` (new) |
| `imu_yahboom.yaml`, every number tagged GUESS | `aav_description` `config/sensors/` |
| the `imu` slot (`sim`, `off`) with its component; `gps` gains a component (model file in step 2) | `config/cars/virtual.yaml` |
| `sim_imu` moved into its part launch; `imu_part:=`, `sensor_noise:=`, `car_file:=`, `imu_model.<key>:=` | `part_imu.launch.py` (new), `ravensim.launch.py`, `sim.launch.py` (`PART_FALLBACK` gains `imu_part`) |
| `KEEPER_SLOTS` gains `imu`: the keeper swaps sim and off | `car_file.py` |
| `sim_imu` `model_file`, `model_rate`, `model_noise`: covariances from the model; none = today's | `aav_sim_models` `imu.py` `covariances`, `sim_imu.py` |
| `PartSlot.component`; parts-core carries it, refuses it on a real car | `aav_interfaces`, `parts-core` `slots.rs`, `swap.rs`, `parts-node` |

### Where the build differs from the plan

| Plan | Built | Why |
|---|---|---|
| `noise.rs`'s `ln`, `sin_cos`, `sqrt` through `libm` for every stream | `libm` for `measured` only (`Noise::portable`); `plain` keeps the platform's maths | `libm`'s `ln` and the Mac's differ in the last bit for 7 % of numbers (measured, 10 million draws), so switching would break "plain = today's, bit-for-bit". Measured noise is still the same on Mac and Linux |
| the plain streams bit-for-bit everywhere | bit-for-bit on the machine type they were saved on (Mac, aarch64); within 1e-9 on Linux | the platform's own `ln` and `sin_cos` differ between macOS and glibc; plain never claimed more than one machine type (G8) |
| the IMU model's GPS twin in `virtual.yaml` | `gps` carries `model: gps_ublox`; its file and its noise come in step 2 | the step's file table asks for the component; its model is step 2's |

### Checks

| Check | Result |
|---|---|
| plain = today's: `sim-core` `tests/plain_streams.rs` (seed 7's noise, 2,000 numbers; Ravensim's IMU and GPS for 10 s of driving, 5,163 numbers; saved before the change, commit `2135063d`) | equal, bit-for-bit |
| the stands model = today's: `stands-core` `tests/plain_streams.rs` (its IMU and GPS for 10 s, through the new builder) | equal, bit-for-bit |
| at rest, +g up within 3 standard errors; the walk's Allan slope 0.4-0.6; white noise at 1 s; 1 and 8 threads the same; a lidar leaves the IMU's stream alone; a mount error tilts gravity | pass (`sim-core` `tests/measured_imu.rs`, `sensors/imu.rs`) |
| the portable stream's hash, seed 7 | saved on the Mac; Linux CI checks it |
| `real.yaml` parses as before (snapshot saved before the change); `component:` on a real car refused (`car_file.py`, `parts-core`, `car.launch.py`) | pass |
| `stands.launch.py`'s `sim_imu`, `sim_gps` get no `model_file` | pass (`test_car_launch.py`) |
| plain: `simulator` gets `sensor_noise: plain` and no `imu_model.*`; `sim_imu` only `imu_x` | pass (`test_car_file_launch.py`, `test_sim_launch.py`) |
| `cargo fmt`, `cargo clippy -D warnings` (`aav_simulator`, `aav_stands`, `aav_parts`); `pixi run lint`; `tools/test.sh` | clean; pass |
| `pixi run test` (Mac, `ROS_DOMAIN_ID=149`, local discovery) | 2,347 tests, 0 failures, 8 skipped |

### The drive (6 Dec, one virtual car, the campus, route north from lot P4, 2 goals)

`pixi run virtualcars mppi_lag --no-cameras --loop --route north sensor_noise:=<profile>`,
stopped after goal 3/6 (two goals reached); pose errors against Ravensim's truth.

| | plain | measured |
|---|---|---|
| goals | 2 reached (40 s, 70 s) | 2 reached (40 s, 70 s) |
| IMU rate (`/sensors/imu/data_raw`) | 50.0 Hz | 199.5 Hz |
| global EKF: mean, p95, max | 0.032, 0.055, 0.23 m | 0.043, 0.071, 0.46 m |
| NDT: mean, p95, max | 0.049, 0.087, 0.45 m | 0.049, 0.085, 0.49 m |
| heading, mean | 0.04° | 0.04° |
| sensor watchdog latched while driving | no | no |

The GUESS IMU costs the EKF about 1 cm on average; NDT holds the car. One bug the drive
found, fixed before the numbers: `ravensim.launch.py` reused a variable name, so
`sim_adapter` lost `rendered` and the output mux latched (a launch test now checks).

### Untested

* G1 against the real IMU: waits for step 0's stand recording.
* The keeper swapping the IMU (`keeper:=true`, `/system/swap_part imu off`): launch tests only.
* `imu_part:=off` driving (the watchdog should hold the car): launch test only.
* The portable hash on Linux: CI's first run.

---

## Built in step 2 (6 Dec)

The GPS's noise. Switch: `sensor_noise:=measured` (the same as step 1's), and
`gps_model.<key>:=<number>` to tune by hand. `plain` stays the default. Branch
`physics-step2` on Ben's fork; `save/physics-step2-before` tags the code before it.

### What came in

| Piece | Where |
|---|---|
| `GpsModel`, `GpsNoise`, `Sky`, `SkyView`, `Multipath`, `Hysteresis`, `GpsFix`, `FixStatus`; the drift, the 16 sky rays, multipath, dropout, the sigma | `sim-core` `sensors/gps.rs` (new) |
| `Components.gps` (`GpsComponent`: model, rate, seed, mount error); `Output::GpsFix` under `measured`, `Output::NavSat` (today's) under `plain` | `sim-core` `sensors/mod.rs`, `sim.rs` |
| range checks: `gps_model.*` (`GPS_MODEL_KEYS`), `gps_rate`, `gps_mount_error_xyz` | `sim-core` `node.rs` |
| parameters `gps_model.<key>`, `gps_model.sky_elevations`, `gps_rate`, `gps_seed`, `gps_mount_error_xyz`, `gps_noise`; NavSatFix with status and a DIAGONAL_KNOWN covariance | `sim-node` `main.rs` |
| `gps_ublox.yaml`, every number tagged GUESS | `aav_description` `config/sensors/` |
| `gps_numbers` (the file's sections flattened, degrees to radians, each checked) | `aav_description` `sensor_models.py` |
| `sensor_params` gives the GPS's too; `typed_gps_model`, `gps_component` | `aav_description` `car_file.py` |
| `sim_gps` passes the simulator's status and covariance on when it set them; no `fix_velocity` without a fix | `aav_sim_models` `gps.py` (`simulator_says`, `has_fix`), `sim_gps.py` |
| `gps_part:=world` turns Ravensim's GPS noise off too; `gps_model.<key>:=` reaches the simulator | `ravensim.launch.py`, `sim.launch.py` |
| the `/vehicle/sim/navsat` and `/sensors/gps/fix` notes | `docs/interfaces.yaml` |

### How the buildings are found

The sky rays are cast into the world's own scene: the same triangles the lidar hits
(`Scene::cast`). On the campus that is every building, wall and tree `pixi run campus`
made. Nothing new is read.

### Where the build differs from the plan

| Plan | Built | Why |
|---|---|---|
| sigma = `white * (1 + 4f)` + the jump | sigma = hypot(`white * (1 + 4f)`, drift sigma) + the jump as it is now | honest: the drift is part of the error. Measured: 94 % of fixes within 2 sigma (86 % expected) |
| only the sigma grows with `f` | the white noise grows with it too, `x (1 + cov_gain f)` | a sigma that grows while the error doesn't would not be honest either |
| a jump starts at once | the fix moves onto a jump, and back off, with a 1 s time constant (`multipath.settle`, GUESS) | a receiver's own filter smooths; an 8 m step in one fix would also trip the watchdog's GPS jump latch (15 m/s x 0.2 s + 5 m = 8 m), which a real receiver rarely does |
| (not said) | the drift starts settled: drawn from its spread | a receiver that has been on a while; the covariance is honest from the first fix |
| `part_gps.launch.py`: `world` turns Ravensim's noise off | `ravensim.launch.py` sets `simulator`'s `gps_noise:=false` for `gps_part:=world` | the part's launch file can't reach the simulator. Set at start: a keeper's swap to `world` later changes only `sim_gps` |
| `mount_error: {xyz, rpy}` | the GPS reads `xyz` only | an antenna has no direction |
| model files as densities | the GPS's are per fix (m) | a receiver reports its own filtered fix; its datasheet gives m, 1 sigma |
| drift first, multipath and dropout after NDT ran against drift | all three in this step, one switch | the drive below ran NDT against drift; multipath and dropout never trigger on its route anyway |

### Plain is today's

| Check | Result |
|---|---|
| `sim-core` `tests/plain_streams.rs` (seed 7's noise; Ravensim's IMU and GPS for 10 s), unchanged | equal, bit-for-bit |
| `stands-core` `tests/plain_streams.rs` (the stands model's IMU and GPS), unchanged | equal, bit-for-bit |
| `sim_gps` without a simulator covariance (plain, the stands model: type UNKNOWN) | FIX and 0.5 m, as before (`test_gps.py`) |
| plain's `simulator` parameters: no `gps_model.*`, `gps_rate`, `gps_seed`, `gps_noise` | `test_car_file_launch.py` |

### Tests

| Test | Result |
|---|---|
| open sky: the drift's spread and memory (40 runs x 1 h) | 1 m +- 20 %, 300 s +- 30 %: pass |
| a wall to the north: 6 of 16 rays, pointing north | pass |
| half the sky blocked: jumps of 2-8 m, all away from the wall; the sigma = the jump | pass |
| a jump moves on over `settle`, never more than 1.5 m in one fix | pass |
| both sides blocked alike: jumps either way | pass |
| boxed in: NO_FIX at 12/16, back at 9/16 (hysteresis); at 8/16 multipath stays in, no flicker | pass |
| the white noise and its sigma x 3 at half the sky | pass |
| the same seed, the same stream; a lidar changes nothing; a perfect GPS reads nothing | pass (`gps.rs`, `tests/measured_gps.rs`) |
| in the loop: a street between 60 m blocks: the sky closes, NO_FIX, the sigma grows | pass (`tests/measured_gps.rs`) |
| `gps_ublox.yaml` reads, tagged GUESS; overrides; every bad number refused | pass (`test_car_file.py`) |

### The campus's sky

The design's rays (8 directions x 25° and 50°, 200 m), cast along the routes every 2 m:

| Route | Blocked fraction | Multipath (8/16) | No fix (12/16) |
|---|---|---|---|
| north (University Drive) | at most 3/16, but one spot | never | one spot under something overhead, near (58.7, 19.0) |
| ring (Campus Avenue too) | at most 6/16, but that spot | never | the same spot |
| the whole campus, outdoors, every 8 m | 8/16 or more at 9 % of points, mostly in the west (x below -400) | | |

So University Drive in our world is open sky: wide, its buildings set back. Even rays at
10° and 30° stay under 7/16 there. CUJ 2's jumps and dropouts are proved by the tests,
not yet seen on a campus drive (Untested).

### The drive (6 Dec, one virtual car, the campus, route north from lot P4, 4 goals)

`AAV_NO_OPEN=1 pixi run virtualcars mppi_lag --no-cameras --loop --route north
sensor_noise:=<profile>`, stopped after goal 5/6 (four reached: University Drive
northbound twice, the roundabout, University Drive southbound); errors against Ravensim's
truth. `measured, no drift` adds `gps_model.drift_sigma:=0`.

| | plain | measured | measured, no drift |
|---|---|---|---|
| goals (s each) | 4 (40, 69, 98, 35) | 4 (40, 70, **174**, 35) | 4 (40, 69, 98, 35) |
| GPS error: mean, p95, max | 0.54, 1.06, 2.00 m | 1.20, 2.13, 2.80 m | 0.39, 0.78, 1.31 m |
| GPS sigma said (mean) | 0.50 m | 1.05 m | 0.31 m |
| fixes within 2 sigma | 93 % | 94 % | 86 % |
| NO_FIX fixes | 0 | 0 | 0 |
| global EKF: mean, p95, max | 0.04, 0.16, 0.32 m | **0.45, 1.69, 1.92 m** | 0.04, 0.10, 0.33 m |
| NDT: mean, p95, max | 0.03, 0.05, 0.41 m | 0.03, 0.05, 0.41 m | 0.03, 0.05, 0.41 m |
| NDT fits published | 2,206 | 2,209 | 2,158 |
| sensor watchdog latched while driving | no | no | no |
| geofence | OK | OK (LOST for 2.6 s at start-up, before the first fix) | OK |
| gps_guard held a placeholder | 0 | 0 (1, at start-up, in an earlier measured run) | 0 |

**What the drive found.** The global EKF held within 6 cm for the first 150 s, then sat
1.4-1.8 m off the truth for about 100 s between y = 225 and 290 m (towards the
roundabout), while the GPS's drift was about 1.6 m west. NDT stayed within 5 cm and
published as many fits as under plain, so the EKF was following the GPS, not NDT: most
likely NDT's fits fell outside its 5-sigma gate once the EKF had moved. The car slowed
there (174 s for the leg, not 98: two "kept path is blocked" replans), but no lock
latched. Without the drift the EKF is as good as plain. Plain's 0.5 m white noise averages
out; a 300 s drift doesn't, and the EKF takes each fix as independent.

**For Ben:** the real car's GPS drifts too, so this is the car's risk, not the sim's. Two
ways to look at it, both outside this step (the localization's settings are the real
car's): run `ekf_global_ndt_leads.yaml` (GPS only while NDT isn't trusted) against
`measured` in the league, or inflate the GPS's covariance for its correlation.

### Checks

| Check | Result |
|---|---|
| `cargo fmt`, `cargo clippy -D warnings` (`aav_simulator`, `aav_stands`) | clean (sim-node and stands-node too, through `tools/ros.sh`) |
| `cargo test` (`sim-core --features shared`, `stands-core`) | pass: `sim-core` 103 + 5 (`measured_gps`) + 5 + 2 + 9; `stands-core` 12 + 1 |
| `pixi run lint` | no problems |
| `pixi run bash tools/test.sh` | pass (503 s) |
| `pixi run build` | 80 packages, pass |
| `pixi run test` (Mac, `ROS_DOMAIN_ID=157`, local discovery) | 2,355 tests, 0 failures, 8 skipped, first run |
| the drive above | 3 profiles, 4 goals each, no latch |

### Untested

* Multipath and dropout on a campus drive: the routes' sky never closes enough (above).
  A street canyon would show them: the proving ground could get one.
* The real GPS: every number is a GUESS until an RTK drive.
* The keeper swapping the GPS to `world` while it runs (Ravensim's noise stays on until a
  restart; noted in `part_gps.launch.py`).
* `gps_mount_error_xyz` on a drive (a unit test only).
