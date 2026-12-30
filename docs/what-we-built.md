# What we built

The software for Carleton's autonomous car (AAV), by the 2026-27 capstone team, as it
stands on 30 December 2026. About 5 minutes to read.

!!! warning "The numbers come from our simulator"
    Every number here comes from **Ravensim** (our simulator) or from tests, unless it says
    "car". People have driven the real car with our firmware and our joystick software. Our
    stack hasn't driven it by itself yet ([Status](status.md)).

## In one line

**A self-driving stack of our own, almost all in Rust, that drives a simulated Carleton
campus end to end, and the tools for a team to take it onto the real car one step at a time.**

![The virtual campus](img/ravensim-campus-after.png)

## The headline numbers

| What | Number |
|---|---|
| Legs reached, three tours, 3 runs each (13 Dec) | **30 of 30** |
| Nav2, the standard ROS stack, on the same tours before we replaced it (16 Nov) | 14 of 20 |
| Time over the centre line on University Drive (16 Nov) | **0 %** |
| Where am I, with the lidar's map: the error | **1.8 cm** (17 cm on GPS alone) |
| Going round a parked car: a new plan in | **1-2 s** |
| Python programs on the car | **0** |
| Tests | **2,253**, 0 failures (30 Dec) |

## The picture

```text
 SENSORS  lidar · radar · cameras · IMU · GPS · wheels     (real, simulated, or some of each)
    │
    ▼
 WHERE AM I ─────┐
 WHAT IS THERE ──┼──▶ WHAT TO DO ──▶ HOW TO MOVE ──▶ THE LOCKS ──▶ THE CAR, or a virtual one
 THE MAP ────────┘
```

Each box talks only through ROS topics written in one file. So a box can be swapped, and
nothing above can tell a virtual car from the real one. The boxes in detail:
[How it fits](how-it-fits.md).

## The nine parts

| Part | What we built |
|---|---|
| [RavenPerception](arch-perception.md) | the lidar as 0.25 m cubes; kerbs; things, tracked with their speed; a camera detector (RF-DETR); stop signs; lane lines |
| [RavenPose](arch-pose.md) | two EKFs, corrected by the painted lanes and by the lidar's map |
| [RavenWorld](arch-world.md) | the campus from OpenStreetMap, in 64 m squares with lanes, stop lines and lidar shapes; maps from recorded drives |
| [RavenPlan](arch-plan.md) | the route, the rules of the road, the path and its speed |
| [RavenControl](arch-control.md) | the one MPC, which knows the car acts late; `ego`, the one place a command becomes a steering angle |
| [RavenSafety](arch-safety.md) | the locks: the e-stop, the stop zone, the watchdog, the geofence, whose car it is |
| [RavenSpine](arch-spine.md) | the firmware in Rust, on the **car** since 28 Nov, and its bridge |
| [RavenBody](arch-virtual.md) | Ravensim: the world, the car and every sensor, on the car's own topics; up to 4 cars |
| [RavenView](arch-view.md) | the Garage, the car's web page, the screens in the car, the 3D window |

## What a teammate sees

One command, then a browser: `pixi run virtualcar`.

![The Garage](img/garage.png)

| In the browser | What you can do |
|---|---|
| **The Garage** | pick a car, its world and its sensors from dropdowns; share a gamepad or a camera; edit a map |
| **Drive** | pick who drives; take over; let the computer only talk |
| **Eyes** | see what the camera and the lidar see |
| **Tests** | run the car's tests with buttons; take a job |
| **Places** | record, keep the last half hour, copy a recording home |

## Real and virtual, mixed

| Mix | Why |
|---|---|
| the car's own software, on a virtual car | find the bug on a laptop, not in the lot |
| a real lidar or camera, on a virtual car | walk in front of it, and the virtual car stops |
| a pretend person, on the real car | test stopping with nobody in the way ([Ghost obstacles](ghost-obstacles.md)) |
| several virtual cars, in one world | see what they do about each other |

The real car obeys only real data: one lock checks where every sensor comes from
([Sources and targets](sources-and-targets.md)).

## What we replaced

| Was | Now | Why |
|---|---|---|
| Nav2 | our navigation, in Rust | we understand it, and it drives our car better |
| Gazebo | Ravensim | faster, and runs on a Mac |
| the 2025-26 team's C++ firmware on the ESP32 | our Rust firmware | it brakes by itself when the computer goes quiet |
| Python on the car | Rust | less CPU, fewer surprises |

How we tested our way to it, algorithm against algorithm and then all together:
[How we chose](how-we-chose.md). Everything we dropped, with its last score:
[Lessons learned](history/lessons-learned.md).
Small, proven parts we kept: `robot_localization`, `twist_mux`, the teleop packages.

## What's next

The car: the bench, the stands, the hall, the lot, then the roads
([From the bench to the road](bench-to-road.md)). Each step is written down for anyone to do
([Every step](every-step.md)).

## Who built it

| Person | What |
|---|---|
| Ben | most of the stack, the simulator and the tools |
| Arsh | the spine's state machine, self-test and stop rules; the Rust ESP32 on the car; the measured numbers; how we contribute |
| Senura | the RC's modes, the GPS on the car, the IMU's noise, the car's computers |
| Betsi | the IMU noise tool (Allan deviation), the first localization health checks, the measured wheelbase |
| the 2025-26 and 2024-25 teams | the car, its first firmware, the radar driver, lane keeping, the battery monitor |

Feature by feature: [Features](features.md). What we learned from or copied:
[Acknowledgements](acknowledgements.md). This page as it was in November:
[17 November](history/what-we-built-2026-11-17.md).
