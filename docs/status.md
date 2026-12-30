# Status: what works and what doesn't yet

30 December 2026. With pictures, on one page: [Status in pictures](status-pictures.md).

> **The short answer**
> - **In the simulator**, the whole stack drives itself.
> - **On the real car**, people drive it: by the RC, and by a joystick through our software
>   and our Rust ESP32 firmware.
> - **Our stack has never driven the real car by itself.** That is what is left to do, one
>   step at a time: [From the bench to the road](bench-to-road.md).

| Word | Means |
|---|---|
| [[works]] | it ran, and did what it should, where the row says |
| "In Ravensim" | our simulator, `pixi run virtualcar` |
| "On the bench" | the car's own software, with stand-ins for the hardware ([Bench mode](bench.md)) |
| [[untested]] | it is built, but hasn't run there yet |

**The software is finished for now** (30 Dec): what is left needs people, or the car.
The work left: `TODO.md`, and every step as a job anyone can take ([Every step](every-step.md)).

## Part by part

| Part | Works | Not yet |
|---|---|---|
| [RavenPerception](arch-perception.md) | lidar cubes, kerbs, tracked things, stop signs and the detector, in Ravensim; a real camera and a real lidar on a virtual car | the car's lidar, radar and cameras together; cones by name |
| [RavenPose](arch-pose.md) | the two EKFs, the lanes and the lidar's map, in Ravensim | the real IMU, GPS and wheels together; a lidar map of anywhere real |
| [RavenWorld](arch-world.md) | the campus from OpenStreetMap; the lane layer; maps from simulated drives; the map editor in the browser | a map from a real lidar drive |
| [RavenPlan](arch-plan.md) | the route, the rules, the path; going round a parked car in 1-2 s | a goal on the real car. Passing stays off there |
| [RavenControl](arch-control.md) | the one MPC: 30 of 30 legs in Ravensim | the MPC on the car, at walking pace |
| [RavenSafety](arch-safety.md) | every lock, in the tests, in Ravensim and on the bench | the whole chain timed on stands |
| [RavenSpine](arch-spine.md) | the Rust ESP32 drives the car, with a person at the controls | the newest firmware flashed; its stop timed; the CAN spine |
| [RavenBody](arch-virtual.md) | the virtual car: every topic the car has, up to 4 cars at once | its numbers are guesses until the car is measured |
| [RavenView](arch-view.md) | the Garage, the web page (Drive, Eyes, Tests, Places), the developer window | the web page on the Orin |

## New since 26 December

All of it tried on virtual cars or in tests. **None of it on the real car.**

| What | Try it | Tried how |
|---|---|---|
| **The Garage**: dropdowns for the cars, their sensors and worlds | `pixi run virtualcar`, then <http://127.0.0.1:8770> | live |
| **Who drives**: a person, a pattern, a goal, picked on the car's page | the **Drive** tab | live |
| **Eyes**: what the camera and the lidar see | the **Eyes** tab | live |
| **A real sensor on a virtual car**: walk in front of the lidar and the virtual car stops | [Real sensors](real-sensors.md) | with stand-ins for the sensors |
| **Share a gamepad, a camera or a lidar** with a car on another computer | the Garage, "What this computer shares" | on one computer |
| **Whose car it is**: take over, and it stays yours until **GIVE IT BACK** | the page's bar; `pixi run clear hand` | live |
| **ONLY TALKS**: the computer says what it would do while a person drives | the **Drive** tab, then `pixi run measure would <bag>` | live |
| **The car's test with buttons** | the **Tests** tab | in tests |
| **Always recording**: the last half hour, and a KEEP button | the **Places** tab | in tests |
| **The map editor in the browser** | the Garage, "Edit a map" | in tests |
| **How far off is each way of knowing where we are** | `pixi run measure where <bag> --marks <csv>` | in tests |
| **Every step**, from a laptop to the road, as jobs | [Every step](every-step.md) | - |

## On the real car

| When | What happened | Record |
|---|---|---|
| 16, 21 Oct | two read-only audits: every computer, port and connection | [16 Oct](history/audit-2026-10-16-car.md), [21 Oct](history/audit-2026-10-21-car.md) |
| 6 Nov | nothing of ours installed: a fuse and a circuit board, then it moved forward | [6 Nov](history/audit-2026-11-06-car.md) |
| 13 Nov | the car drove "and stopped well" (Ben), with only our localization update installed | no recording |
| 28 Nov | the **Rust ESP32** firmware drives the car, in place of the 2025-26 team's C++ | #52 (Arsh) |
| 30 Nov, 1 Dec | the joystick through our software on the Motor Pi, on stands; it starts at boot | |
| 2-3 Dec | the RC's Eco and Sport modes | #60 (Senura), #65 (Arsh) |
| 3 Dec | the old GPS's antenna input failed; a **NEO-M9N** went on | [GPS](learn-gps.md#3-our-receiver-u-blox-neo-m9n), #80 (Senura) |
| 4 Dec | a 22-minute RC drive, about 1.2 km, a GPS fix every time | bag `2026-12-04-0126_full-route-2` |
| 8 Dec | 18 measured numbers in `vehicle.yaml` | #69 (Arsh) |
| 16 Dec | the car's lidar and a USB camera, on a Mac: no car computer | [the Lab on a Mac](lab-on-the-mac.md) |

## Builds and tests

| Check | Result |
|---|---|
| `pixi run test` | [[works]] 2,253 tests, 0 failures (30 Dec, on a Mac) |
| CI: Linux (Intel and 64-bit ARM), every pull request | [[works]] |
| The whole stack in the simulator, 22-30 Dec | [[works]]: [every check and its number](release-0.9.md#tested-again-on-30-december) |
| The car's kit installed with no network | [[works]] in CI on ARM; [[untested]] on the car's computers |

## Next

| # | Next | Needs |
|---|---|---|
| 1 | [#87](https://github.com/AAV-2025-2026/ecolo-av/pull/87) reviewed and merged, then the smaller pull request with all that is newer | a teammate |
| 2 | The bench: each sensor alone, then together | the car's sensors on a table |
| 3 | The car's computers get today's software; the ESP32 gets one flash | the hardware lead |
| 4 | On stands: every stop timed | the car, and people |
| 5 | The hall, the lot, then the roads | each step passed before the next |

What was here before, box by box and date by date: [the status log](history/status-log.md).
