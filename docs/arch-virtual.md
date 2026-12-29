# RavenBody: a virtual vehicle's body kit

**Its job:** be the body of a virtual car: its actuators, its physics and its sensors,
under its own `ego`, on the real car's topics. It never runs on the real car.

Around the car, one of the nine parts ([How it fits](how-it-fits.md#the-parts-by-name)).
Folder: `ros/sim/`. It was called RavenSim until 14 Dec; the program keeps its name,
**Ravensim**. The design: [RavenBody](designs/2026-12-15_raven-body.md).

## The picture

```text
 the same stack as the car (Perception, Pose, World, Plan, Control, Safety)
                     │ ego
                     ▼
 /control/sim/actuator_cmd                        /sensors/*, /vehicle/odom (SIM)
                     │                                        ▲
 ┌───────────────── RavenBody: the body kit ───────────────┴─────┐
 │ sim_adapter ─▶ the actuators (the car model: lags, dead times)    │
 │             ─▶ physics (Ravensim, aav_simulator)                  │
 │             ─▶ virtual sensors: IMU, GPS, wheels, lidar, radar,   │
 │                cameras (on the GPU)                               │
 │ the world's map (RavenWorld tiles) · others' bodies (sim_bodies)  │
 └───────────────────────────────────────────────────────────────────┘
          /vehicle/sim/truth: only RavenBody and the scorers read it
```

One body kit per virtual car or drone. With the shared world there is no central
simulator: each virtual car runs its own ([One world](arch-one-world.md)).

## Topics in and out

| In | From |
|---|---|
| `/control/sim/actuator_cmd` | the output mux ([RavenSafety](arch-safety.md)) |
| `/world/virtual/bodies` | the world link: others' bodies to draw |
| `/safety/estop` | everyone |

| Out | Read by |
|---|---|
| `/sensors/imu/data_raw`, `/sensors/gps/fix`, `/sensors/lidar/points`, `/sensors/radar/points`, `/sensors/camera/*` | the same nodes as on the car |
| `/vehicle/odom`, `/vehicle/wheels`, `/vehicle/status`, `/vehicle/steering`... | the same nodes as on the car |
| `/system/source` (SIM) | the sensor mux: so the real car is never driven from here |
| `/vehicle/sim/truth` | the scorers, screens |
| `/clock` | everyone (simulated time) |

Services: `/vehicle/sim/spawn_entity`, `delete_entity`, `set_entity_state`, `set_jacks`.

## Packages

| Package | Language | Does |
|---|---|---|
| `aav_simulator` | Rust | Ravensim: the worlds, the car, lidar, radar, IMU, GPS, wheels ([Our simulator](own-simulator.md)) |
| `aav_sim_cameras` | Rust (Bevy) | the cameras, on the GPU ([Its cameras](own-simulator-cameras.md)) |
| `aav_sim_nodes` | Rust | `sim_adapter` (the car), `sim_gps`, `sim_imu`, `sim_radar`, the relays (17 Dec) |
| `aav_sim_models` | Python | the worlds, `ravensim.launch.py`, the ESP32 stand-in |
| `aav_spine_sim` | Rust | `spine_sim` and the virtual ESP32: the spine's logic without the board |
| `aav_bench`, `aav_stands` | Python, Rust | bench mode's pretend sensors; the stands model |
| `aav_ghost` | Rust | ghost obstacles ([Ghost obstacles](ghost-obstacles.md)): `ghost_obstacle` and the `ghost` command |
| `aav_peer` | Rust | the world link, `sim_bodies`, `crowd`, virtual things |
| `aav_turtlesim` | Python | the other stand-in: turtlesim |

## What runs

| Job | What runs | You can also pick |
|---|---|---|
| Simulator | Ravensim (`pixi run virtualcar`) | turtlesim (`pixi run turtle`), bench mode |
| GPS noise | `sensor_noise:=measured` (a slow drift) | plain |
| Cameras | on the GPU; with none, `tools/software_gl.sh` in front | `--no-cameras` |
| Physics | the car model | a URDF robot (`diff_drive`, `pixi run robot`), a drone (`drone`, `pixi run drone`) |

## What is tested

| What | How | Status |
|---|---|---|
| The car's whole graph in Ravensim | `pixi run check virtual`, `pixi run sim-check` | [[works]]; in CI as a contract check |
| Same topics as the real sensors | `pixi run drop-in` | [[works]] |
| Several virtual cars at once | `pixi run virtualcars mpc mpc` | [[works]], up to 4 |
| The IMU's gravity (9.81), sensors as components (IMU, GPS, lidar, radar, wheels, cameras) | `sim-core`'s tests; `tools/test.sh` | [[works]] (17 Dec) |
| A robot and a drone from their vehicle files | `pixi run robot`, `pixi run drone` | [[works]] (17 Dec) |

## Read more

[Simulation](simulation.md) · [Our simulator](own-simulator.md) ·
[The real car = the virtual car](arch-real-and-virtual.md) · [Bench mode](bench.md)
