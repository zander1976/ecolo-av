# Status in pictures

One page for the supervisor and the team: what works, what the real car has done, and what
comes next. 29 December 2026. The detail: [Status](status.md).

## The short answer

| | |
|---|---|
| **In the simulator** | the whole stack drives itself: the map, the plan, the steering, every safety lock |
| **On the real car** | people drive it, by the RC and by a joystick through our software, on our Rust firmware. **Our stack has not driven the car by itself** |
| **Next** | the bench, the stands, the hall, the lot, then the roads. One at a time |

## The nine parts

🟢 works where it runs today · 🟡 works in the simulator, not yet on the car

```text
                       ┌───────────────────────── RavenSafety 🟡 ─────────────────────────┐
  sensors ─▶ RavenPerception 🟡 ─┐                                                         │
          ─▶ RavenPose 🟡 ───────┼─▶ RavenPlan 🟡 ─▶ RavenControl (ego) 🟡 ─┬─▶ RavenSpine 🟢  (the real car)
             RavenWorld 🟡 ──────┘                                          └─▶ RavenBody 🟢   (a virtual car)
                       └──────────────────────────────────────────────────────────────────┘
  RavenView 🟡 watches every part, from outside
```

| Part | Does | Status | Why that colour |
|---|---|---|---|
| [RavenPerception](arch-perception.md) | what's around the car | 🟡 | works in the simulator; the car's own sensors, not yet together |
| [RavenPose](arch-pose.md) | where the car is | 🟡 | works in the simulator; a real GPS drive is recorded (22 minutes) |
| [RavenWorld](arch-world.md) | the map | 🟡 | the campus from OpenStreetMap; no real lidar drive yet |
| [RavenPlan](arch-plan.md) | what to do | 🟡 | the route, the rules, the path; round a parked car in 1-2 s |
| [RavenControl](arch-control.md) | how to move | 🟡 | 30 of 30 legs on three tours |
| [RavenSafety](arch-safety.md) | the locks | 🟡 | every lock tested; not yet timed on stands |
| [RavenSpine](arch-spine.md) | the hardware link | 🟢 | our firmware is on the car since 28 Nov, with people at the controls |
| [RavenBody](arch-virtual.md) | a virtual car's body | 🟢 | every topic the car has, up to 4 cars |
| [RavenView](arch-view.md) | every screen | 🟡 | the Garage and the car's page, on virtual cars |

## What it looks like

| | |
|---|---|
| ![The virtual campus](img/ravensim-campus-after.png) | ![The Garage](img/garage.png) |
| Ravensim: the virtual campus | The Garage: pick a car and its sensors |
| ![A course with a car in the way](img/course-s-in-the-way.png) | ![The trajectory line](img/dev-window-trajectory-line-live.png) |
| A test course, with something in the way | The trajectory line: where the car will go |
| ![The street map](img/map-campus.png) | ![The dash screens in the car](img/car/dash-screens.jpg) |
| The street map, on the campus | The screens in the real car |

## Numbers from the simulator

| Test | Result | When |
|---|---|---|
| Three tours of the campus and the lot | 30 of 30 legs | 13 Dec |
| Wait, or go round what is in the lane | 18 of 18 | 22 Dec |
| 10 people walking about at random | 10 of 10, never closer than 0.40 m | 26 Dec |
| The whole test, `pixi run test` | 2,243 tests, 0 failures | 29 Dec |

## What the real car has done

| When | What |
|---|---|
| Oct, Nov | read-only audits of every computer |
| 28 Nov | our Rust firmware drives the car (RC) |
| 30 Nov, 1 Dec | the joystick, through our software, on stands |
| 4 Dec | a 22-minute RC drive, about 1.2 km, GPS recorded |
| 8 Dec | 18 measured numbers in `vehicle.yaml` |
| 16 Dec | the car's lidar and a USB camera, on a Mac |

**Not yet:** our stack in charge of the car, even on stands.

## What's next

| Place | What happens there |
|---|---|
| **The car's computers** | today's software, and one flash of the ESP32 (the hardware lead decides when) |
| **The bench** | each sensor alone, then together |
| **The stands** | every stop, timed |
| **The hall** | walking pace, indoors |
| **The lot** | navigate, on its own |
| **The roads** | the campus |

Each one, step by step: [Every step](every-step.md).
