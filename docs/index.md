# Start here

The software for Carleton's autonomous car: a ROS 2 Jazzy workspace, plus the firmware
for the microcontroller that drives the actuators. These pages explain how it fits
together, and how to run it.

## The whole stack in one picture

![How the stack fits together](img/architecture.svg)

Read it top to bottom: **sensors become telemetry, drivers become one command, and ego
moves the car.**

| Step | What happens |
|---|---|
| 1. Sense | Sensors publish raw data. Two filters (EKFs) work out where the car is. |
| 2. Propose | Each driver proposes a speed and a turn rate: joystick, keyboard, script or navigation (a route, a plan, a path follower). |
| 3. Pick | `twist_mux` passes on the highest-priority driver. `/safety/estop` blocks them all. |
| 4. Convert | **ego**, the command point, turns that into a speed and steering angle the car can do. |
| 5. Move | One backend moves something: the real car, Ravensim (our simulator) or a turtle on the screen. |

## New here?

| You are | Start with |
|---|---|
| new to the stack | [How it fits](how-it-fits.md), then the nine parts (from [RavenPerception](arch-perception.md) to [RavenView](arch-view.md)), then [Status](status.md) |
| after what we built, on one page to share | [What we built](what-we-built.md) |
| after the current release: what's new, how to run it, what's left | [Release 0.9](release-0.9.md) |
| after what works today, and what's next | [Status](status.md), or [in pictures](status-pictures.md); the work list is `TODO.md` |
| after which algorithm does each job, and why | [What the car runs](league.md) |
| after how we tested our way to that choice | [How we chose](how-we-chose.md) |
| after what we tried and dropped, and the final scores | [Lessons learned](history/lessons-learned.md) |
| after where it's heading | [the digital twin](designs/2026-12-03_digital-twin.md) (built), [world systems](designs/2026-12-12_world-systems.md) (proposed) |
| after the older releases | [0.5](history/release-0.5.md), [0.4-rc1](history/release-0.4-rc1.md), [0.2 and 0.3](history/release-notes.md) |
| looking for something to do | [Every step](every-step.md): each job, with its exact steps; or [Team tasks](team-tasks.md): pick a track. And [what to do when the car does something wrong](team-tasks.md#from-a-problem-on-the-car-to-a-fix) |
| new to the team | [Your first day](first-day.md), then [Try the car](try-the-car.md), and your area in [Starting points](team.md) |
| making a change | [CONTRIBUTING.md](../CONTRIBUTING.md): fork, branch, pull request, merge queue |
| new to the car, or to ROS | [The car, box by box](learn-car.md), then [A command's journey](learn-journey.md); words in the [Glossary](glossary.md) |
| a professor, or anyone with a question | [Questions people ask](faq.md) |
| going to the car | [From the bench to the road](bench-to-road.md), then [Car day](car-day.md): the runbook, session by session, and `pixi run car-day-check` |
| looking for what the car audit found (16 Oct) | [The hardware audit](history/audit-friday.md) |
| putting the whole thing together | [Infrastructure](infrastructure.md), then [The plan](plan.md) and [Decisions](decisions.md) |
| looking for what a package does | [Every module](modules.md); the file by file map in [Codemap](codemap.md) |
| after a command | [Every command](commands.md) |
| writing a driver, or drawing a map | [Build a driver](howto-driver.md), [Costmaps](costmaps.md) |
| testing the car's software without the car | [Simulation](simulation.md), [Bench mode](bench.md); what you can change: [Switches](switches.md) |
| working on cameras, the detector, stop signs or lanes | [Perception](perception.md) |
| bringing in the previous teams' code | [The older code](older-code.md) |
| connecting Claude or another AI app | [AI apps (MCP)](mcp.md) |

## Learn the ideas, from zero

New to cars, robots or ROS? Each page explains one idea simply, then shows exactly how
our car uses it.

| Idea | Page |
|---|---|
| Sensors: every one on the car, and what it's good for | [Learn: sensors](learn-sensors.md) |
| GPS: where the car is on the earth, and RTK | [Learn: GPS](learn-gps.md) |
| Localization: odometry, Kalman filters, frames and TF | [Learn: localization](learn-localization.md) |
| Speed: how fast the car is going, from wheels, IMU, GPS and lidar | [Learn: speed](learn-speed.md) |
| Lidar: points, cubes, the costmap, named objects, NDT | [Learn: lidar](learn-lidar.md) |
| Control: feedback loops, PID, steering geometry, safe stops | [Learn: control](learn-control.md) |
| State space: from a drawing to a car simulator; poles, Bode, roll | [Learn: state space](learn-state-space.md) |
| Navigation: planning a path and steering along it | [Learn: navigation](learn-navigation.md) |
| CAN: the wire for steering, brake and throttle | [Learn: CAN](learn-can.md) |

## Read these, in order

[[pages]]

## Try it in five minutes

On a Mac or on Linux, once [pixi is installed](first-day.md):

```bash
pixi run virtualcar      # a virtual car; its page opens in your browser
```

Pick a car and its sensors from the dropdowns, open its page, and drive it from the **Drive**
tab. The full hour is [Your first day](first-day.md).

## Where things live

| Folder | What's in it |
|---|---|
| `ros/` | ROS 2 packages, one folder per area of the picture |
| `firmware/` | microcontroller code: the CAN contract and the Rust spine, on the ESP32 today |
| `tools/` | scripts: tests, keyboard, graph check, recording, these docs |
| `vendor/` | other people's source, to look things up. Not ours, and not in git |
| `docs/` | these pages. Edit a `.md` file, then run `pixi run docs`. |

## Where decisions live

| What | Where |
|---|---|
| The architecture, its decisions, and open questions Q1–Q34 | the team design doc (a Claude Doc); a short copy in [Decisions](decisions.md) |
| Every topic: its type, and who publishes and reads it | `docs/interfaces.yaml`, shown as [Topics](interfaces.md) |
| The CAN frames between the computer and the spine | `firmware/can/aav.dbc`, explained in [Firmware](firmware.md) |
| The car's measurements | `ros/bringup/aav_description/config/vehicle.yaml`: [Car numbers](car_measurements.md) |
| Rules for code, names and secrets | `CLAUDE.md` |
| How a change gets into `main` | [CONTRIBUTING.md](../CONTRIBUTING.md) |
