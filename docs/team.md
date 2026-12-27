# Starting points: find your area

Which part of the car is yours? This page helps you choose, says what to read and run
first, and where the code is. The jobs themselves are the cards of
[Team tasks](team-tasks.md), so there is one list of them.

```text
 1 Your first day ──▶ 2 this page: an area ──▶ 3 its first card ──▶ 4 an issue with your name on it
```

Everyone starts with [Your first day](first-day.md). An area may have one owner or two;
none is named yet (Q33): say which one you want in the team chat.

## The areas

| Area | In one line | Read first | Run first | First cards |
|---|---|---|---|---|
| **Perception** | what the car sees: lidar, cameras, people, cars | [RavenPerception](arch-perception.md) | `pixi run cam-check` | [1](team-tasks.md#1-camera-finds-a-person), [2](team-tasks.md#2-lidar-bakes-the-lab) |
| **Localization** | where the car is: IMU, GPS, wheels, the map | [RavenPose](arch-pose.md) | `pixi run virtualcar`, then the page's **Car** tab | [3](team-tasks.md#3-gps-walk-outside), [4](team-tasks.md#4-imu-on-our-stack) |
| **Planning and control** | where to go, when to stop, how to steer | [RavenPlan](arch-plan.md), [RavenControl](arch-control.md) | `pixi run course s-course` | [9](team-tasks.md#9-driving-tests-on-the-virtual-car), [21](team-tasks.md#21-the-cars-numbers-speed-up-braking-top-speed-stopping-distance) |
| **Safety and firmware** | what stops the car: the ESP32, the RC, the e-stops | [RavenSafety](arch-safety.md), [the ESP32's rules](esp32-safety.md) | `pixi run rc-pad` with a PS4 gamepad | [18](team-tasks.md#18-the-esp32-loses-the-computer), [19](team-tasks.md#19-the-rc-takes-over-from-the-computer) |
| **The car's computers** | the Orin, the Pis, the network, the installs | [Car setup](car-setup.md) | `pixi run doctor` | [5](team-tasks.md#5-the-orin-upgrade-car-kit-tests), [7](team-tasks.md#7-the-pis-and-the-dash-screens) |
| **Maps** | the rooms, the hall, the campus | [RavenWorld](arch-world.md) | `pixi run lab-sim` | [11](team-tasks.md#11-campus-areas-virtually), [16](team-tasks.md#16-map-editor-on-a-virtual-drive) |
| **Screens** | the web page, the HUD, the map | [HUD](hud.md) | `pixi run hud --demo`, `pixi run map --demo` | [8](team-tasks.md#8-web-page-tour), [7](team-tasks.md#7-the-pis-and-the-dash-screens) |
| **Simulation and testing** | Ravensim, the tests, CI | [Simulation](simulation.md) | `pixi run showcase` | [9](team-tasks.md#9-driving-tests-on-the-virtual-car), [27](team-tasks.md#27-tests-that-fail-in-ci) |

## Where the code is

| Area | Folders | Good to know |
|---|---|---|
| Perception | `ros/perception/`, `ros/sensors/` | the maths is in the `*-core` crates: no ROS, tested on a laptop |
| Localization | `ros/pose/` | the filters' settings: `ros/pose/aav_localization/config/` |
| Planning and control | `ros/plan/`, `ros/control/` | the path follower is `aav_mpc`; stopping and passing are `aav_behaviour` |
| Safety and firmware | `ros/safety/`, `ros/spine/`, `firmware/` | hardware choices are the hardware lead's |
| The car's computers | `tools/car_*.sh`, `ros/bringup/aav_bringup/config/machines/` | try every script as a dry run first |
| Maps | `ros/perception/aav_voxel_map/`, `tools/campus_world.py`, `tools/map_*.py` | nothing in `maps/` goes in git |
| Screens | `ros/hud/`, `ros/view/` | colours and topic names live in config files |
| Simulation and testing | `ros/sim/`, `tools/`, `.github/workflows/` | one simulator at a time |

Every package, one line each: the [Code map](codemap.md).

## At the car

Before the car moves, on stands or on the ground: the
[first-drive checklist](first-drive-checklist.md), an e-stop in a hand, and the hardware
lead there. When it does something it shouldn't:
[from a problem on the car to a fix](team-tasks.md#from-a-problem-on-the-car-to-a-fix).

## Who to ask

| About | Ask |
|---|---|
| the software | Ben |
| anything on the car's hardware | the hardware lead |
| GitHub, CI, a pull request that is stuck | Arsh |
