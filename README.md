# ecolo-av: Carleton's self-driving car, 2026–27

The software for the Ecolo autonomous vehicle (SYSC 4907, Carleton University).
**The goal, 26 February 2027:** drive from one GPS point to another at 1 m/s, and stop within 1 m.

![The Garage: every virtual car on one page, its sensors in dropdowns](docs/img/garage.png)

**The same software drives the real car and virtual cars** on a copy of Carleton's campus.
So you can do most of the work with a laptop, and no car.

## Try it now

Install it once ([Your first day](docs/first-day.md), about an hour), then:

```bash
pixi run virtualcar
```

The Garage opens in your browser. Pick a world, pick the sensors, drive. Run it again, in
another terminal, for a second car.

## Where to go

| You want to | Go to |
|---|---|
| **help, today** | [How to help](TODO.md#how-to-help-start-here): pick one row |
| see everything it can do | [The walkthrough](docs/walkthrough.md) |
| **know exactly what to do at the car** | [Every step](docs/every-step.md): 124 small jobs, with pictures, addresses, what each proves and what it doesn't |
| see all those jobs in one table | [From the bench to the road](docs/bench-to-road.md) |
| know what works today | [Status](docs/status.md) |
| understand the parts | [How it fits](docs/how-it-fits.md) |
| look up a command | [Every command](docs/commands.md) |
| read it all, with pictures | **<https://aav-2025-2026.github.io/ecolo-av/>** (offline: `pixi run docs`, then `docs/html/index.html`) |

## How it works

Everything flows one way. Any box can be swapped for another that makes the same messages:
a real sensor, a virtual one, or a recording.

```text
 sensors ──▶ where am I ──▶ drivers propose ──▶ one is picked ──▶ ego ──▶ one body
 lidar, GPS,  wheels, IMU,   navigation,         a person wins;    keeps to   the real car,
 IMU, wheels, GPS, the       joystick, remote,   e-stop, fence     the car's  or a virtual
 cameras      lidar's map    scripts             and watchdogs     limits     one
```

| Part | What it does |
|---|---|
| [RavenPerception](docs/arch-perception.md) | what is around the car |
| [RavenPose](docs/arch-pose.md) | where the car is |
| [RavenWorld](docs/arch-world.md) | the map |
| [RavenPlan](docs/arch-plan.md) | what to do: the route, the rules, the path |
| [RavenControl](docs/arch-control.md) | how to move: the path follower, then **ego** |
| [RavenSafety](docs/arch-safety.md) | keeps it safe. Never swapped |
| [RavenSpine](docs/arch-spine.md) | the real car's boards and motors |
| [RavenBody](docs/arch-virtual.md) | a virtual car's body: physics and sensors |
| [RavenView](docs/arch-view.md) | every screen |

How we picked each algorithm, by driving them against each other: [How we chose](docs/how-we-chose.md).
What we dropped, and why: [Lessons learned](docs/history/lessons-learned.md).

## Your first day

On a Mac or on Linux. [Your first day](docs/first-day.md) shows each step and what you should see.

```bash
xcode-select --install                        # 1. Mac only: Apple's git and compiler
curl -fsSL https://pixi.sh/install.sh | sh    # 2. Pixi; then open a new terminal
git clone git@github.com:<you>/ecolo-av.git ~/ecolo-av && cd ~/ecolo-av   # 3. your fork
git remote add upstream git@github.com:AAV-2025-2026/ecolo-av.git       #    the team's repo
pixi install                                  # 4. ROS 2 Jazzy and everything else: about 7 GB
pixi run build && pixi run test               # 5. our packages, then every test
pixi run virtualcar                           # 6. drive
```

**Making a change?** [CONTRIBUTING.md](CONTRIBUTING.md): fork, branch, pull request, merge queue.

## What's where

| Folder | What's in it |
|---|---|
| [`ros/`](ros/README.md) | the ROS 2 packages, one folder per part of the car |
| [`firmware/`](firmware/README.md) | the boards: the CAN contract (`can/aav.dbc`), the Rust firmware (`spine/`), the 2025-26 C++ (`legacy/`) |
| [`tools/`](tools/README.md) | tests, checks, recording, the Garage, the docs builder |
| `docs/` | these pages. Edit the Markdown; the website is made from it |
| [`models/`](models/README.md), [`vendor/`](vendor/README.md) | downloaded, never in git: the detectors; other people's source, to read |
| `archive/` | the 2025-26 and 2024-25 teams' repos, as they were. Only to read |

## The rules every part keeps

The full list: [CLAUDE.md](CLAUDE.md).

| Rule | What it means |
|---|---|
| Contracts first | messages: `docs/interfaces.yaml`; CAN: `firmware/can/aav.dbc`; the car's measurements: `vehicle.yaml`. Change the contract, then the code |
| One command path | drivers → `twist_mux` → ego → output mux → **exactly one** body |
| Units and frames | metres, radians, seconds; x forward, y left; positive steering = left |
| Safety | the red button always stops the car; an old command stops it; nothing clears an e-stop by itself; **a person outranks the computer, and keeps the car until they give it back** |
| No secrets in git | write where a secret is, never what it is |

| Check it | |
|---|---|
| before every commit | `tools/test.sh` (no ROS needed) |
| before asking for a review | `pixi run test` (everything) |
| beside something that runs | `pixi run check <virtual, turtle, sim, road, spine, car, replay or bench>` |

The turtle, the simulator and the bench stay on your computer. Only `pixi run car` and
the tools at the car move the real one.

## Where it stands

It all runs on virtual cars, on Macs and Linux. **Most of it has not driven the real car
yet**: that is what [Every step](docs/every-step.md) is for. [Status](docs/status.md) has
the dates; [Release 0.9](docs/release-0.9.md) is the version for the next car day.

## Credits

| Who | What |
|---|---|
| The 2026-27 AAV capstone team | this design, the new code, and every decision: [Decisions](docs/decisions.md), [who built what](docs/features.md) |
| The 2025-26 team (`AAV-2025-2026`) | the ESP32 actuator firmware, the wheel encoder, the IMU and radar drivers, lane keeping, the HUD app, the steering geometry |
| The 2024-25 team (`Carleton-AAV-Capstone`) | the battery monitor, the camera calibrations, the first stop-sign detector |
| Betsi | the IMU's noise by Allan deviation: the method and the first tool |
| Open-source projects | ROS 2, robot_localization, twist_mux, rclrs, Bevy, raylib, RF-DETR, KISS-SLAM, Pixi and RoboStack, and many more |

Everything we copied, ported or took an idea from, with its licence:
[Acknowledgements](docs/acknowledgements.md). Reused code keeps a `PROVENANCE.md` that says
where it came from. Old passwords in the earlier teams' public repos were not copied, and
must still be changed (Q34).

**Licence:** none chosen yet, so all rights are reserved for now. The team, the supervisor
and Carleton's rules decide ([TODO](TODO.md#at-the-end-give-back-and-open-source)).
