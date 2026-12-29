# RavenSafety: the locks

**Its job:** stop the car when anything is wrong, whatever the rest of the stack does.
**The locks are never swapped out.**

One of the nine parts ([How it fits](how-it-fits.md#the-parts-by-name)). Folder:
`ros/safety/`; the last layers live in the firmware ([RavenSpine](arch-spine.md)).

## The picture

```text
 drivers ─▶ ┌─────────── twist_mux (the command mux) ───────────┐
            │ highest priority that spoke in 0.5 s wins          │
            │ LOCKS hold every driver below their priority:      │
            │   e-stop 255 · no-timeout 60 · geofence 51 ·       │
            │   stop sign, sensor watchdog 30 · stop hold 21     │
            └──────────────────────┬─────────────────────────────┘
                                   ▼
                                  ego (RavenControl)
                                   ▼
 sensor mux: is every source REAL? ─▶ output mux ─▶ ONE backend
                                       (silent, latched, if not)
                                   ▼
 firmware: no valid frame for 100 ms ─▶ throttle off, brake on
 hardware: the red button, the RC override ─▶ always
```

Navigation has one more lock of its own, the **stop zone**: points in the box just
ahead stop it, and the stop hold keeps it stopped until the box stays clear for 1 s.

## The locks

| Lock | Package | Stops |
|---|---|---|
| **E-stop** (`/safety/estop`) | twist_mux, ego, every backend | everything, until someone clears it |
| **Sensor mux** | `aav_io_mux` | the real car on data that isn't REAL (a sim, a replay, the bench) |
| **Output mux** | `aav_io_mux` | everything but one target; silent and latched when the sensor mux says no |
| **Sensor watchdog** | `aav_watchdog` | the automatic drivers, when a sensor or an EKF is quiet, NaN, frozen or jumps; the HUD freezes; a camera stops |
| **Stop zone** | `aav_stop_zone` | navigation, when the lidar, radar or cameras see something just ahead, or go quiet |
| **Stop hold** | `aav_safety` | navigation, after the stop zone stopped it |
| **Geofence** | `aav_safety` | every program before its stopping distance reaches the fence |
| **Goal leash** | `aav_safety` | the language driver, when its heartbeat goes |
| **Stop sign** | `aav_stop_sign` (RavenPerception) | navigation: a 4 s stop |
| **Joystick alive** | `aav_joy_alive` | a pad that is unplugged or frozen |
| **Boot self-test** | `aav_self_test` | arming the spine until the checks pass |
| **The firmware's watchdog** | RavenSpine | the car, 100 ms after the last valid frame |

`aav_command_mux` holds twist_mux's configuration; `aav_mux_state` says who drives now.

## Topics in and out

| In | From |
|---|---|
| `/drivers/*/cmd_vel` | every driver |
| `/system/source` | every source of data: REAL, SIM, BENCH, REPLAY |
| the sensors, the EKFs, `/hud/heartbeat`, `/perception/detections` | for the watchdog |
| `/sensors/lidar/scan`, `/perception/voxels/*`, `/sensors/radar/points` | for the stop zone |
| `/ego/actuator_cmd` | for the output mux |

| Out | Read by |
|---|---|
| `/control/cmd_vel` | ego |
| `/control/<target>/actuator_cmd` (`car`, `sim`, `bench`, `turtle`) | the one backend |
| `/safety/*/lock` | twist_mux, behaviour, the screens |
| `/safety/sensor_watchdog/state`, `/safety/output_mux/state`, `/system/sensor_mux/state` | screens, the spine bridge |
| `/safety/stop_zone/state`, `/safety/stop_zone/box` | the stop hold, the navigator, screens |

Services: `/safety/output_mux/clear`, `/safety/sensor_watchdog/clear`,
`/safety/geofence/clear`: a person clears a latch, never a program.

## Beside the locks, not a lock

| What | Default | Why |
|---|---|---|
| Virtual things (`aav_peer`) | off | others' bodies as a scan: only adds caution ([One world](arch-one-world.md)) |
| The MPC's barriers | on | part of the follower ([RavenControl](arch-control.md)), not a lock |

## What is tested

| What | How | Status |
|---|---|---|
| Each lock's logic | `cargo test`, the packages' `test/` | [[works]] |
| Sensors that fail on purpose | `pixi run sim-check --faults`, `pixi run sim-fault` | [[works]] in Ravensim |
| E-stops, the muxes, the spine | `pixi run bench-check` | [[works]] on the bench |
| The firmware's stop | QEMU: brakes 111-120 ms after frames stop | [[works]] in QEMU; [[untested]] timed on the car |
| The whole chain on stands | [Tests](tests.md), [the safety case](safety-case.md) | [[needs-you]] |

## Read more

[Safety case](safety-case.md) · [Sources and targets](sources-and-targets.md) ·
[Stopping](stopping.md) · [Geofence](geofence.md) · [Switches](switches.md)
