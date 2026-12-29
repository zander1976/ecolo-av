# ros

## Overview

The ROS 2 Jazzy packages, one folder per part of the car (Ben, 13 Dec; the parts by name:
`docs/how-it-fits.md`). colcon finds every package under here.

```
sensors ─▶ pose, perception ─▶ plan ─▶ control (follower) ─▶ safety (twist_mux) ─▶ control (ego) ─▶ safety (output mux) ─▶ backend
                                         inputs (people, scripts) ─┘                                                spine = the car
                                                                                                                     sim = a stand-in
          hud: the car's screens · view: screens from outside · bringup: launch + vehicle.yaml · interfaces: messages
```

## Subdirectories & Boundaries

| Folder | Part | What it does |
|---|---|---|
| [sensors](./sensors/README.md) | the real sensors | sensor drivers: IMU, GPS, radar, lidar, cameras, battery |
| [perception](./perception/README.md) | RavenPerception | objects, stop signs, lanes, the lidar's scan and cubes, the things tracker, radar clusters |
| [pose](./pose/README.md) | RavenPose | two robot_localization EKFs: `map → odom → base_link`; GPS heading, NDT, AMCL, the lane pose, the health checks |
| [plan](./plan/README.md) | RavenPlan | navigation: the navigator, planner, costmap, behaviour planner and street routes |
| [control](./control/README.md) | RavenControl | the path follower (the MPC), the smoother, and ego: `TwistStamped` in, Ackermann out, within the car's limits |
| [safety](./safety/README.md) | RavenSafety | twist_mux and its locks, the sensor and output muxes (exactly one backend, the real car only on real data), the watchdogs, the stop zone |
| [spine](./spine/README.md) | RavenSpine (ROS side) | the real car's backend: CAN to the spine, or UART to the 2025-26 ESP32 |
| [inputs](./inputs/README.md) | people and scripted drivers | joystick, keyboard, RC, actuator tests, scripted, drive to point, language |
| [sim](./sim/README.md) | RavenBody | a virtual car's body kit and the other stand-ins: turtlesim, Ravensim, bench mode, the stands model; `spine_sim`; ghost obstacles |
| [hud](./hud/README.md) | the car's own screens | the HUD, the map window, the debug and hardware screens, the Orin's web page (Rust, raylib) |
| [view](./view/README.md) | RavenView | watching from outside, on laptops: the developer window, the world sim, the views in a browser (Bevy) |
| [bringup](./bringup/README.md) | starting it all | the launch profiles, and `vehicle.yaml`: the only place car measurements live |
| [interfaces](./interfaces/README.md) | messages | the team's own message, service and action types |

A package has its plain name, with no `_rs`: the Rust node is the default (13 Dec). No
`_py` package is left: the last Python twin of a Rust node, `aav_spine_py`,
went on 29 Dec. Where a Rust node's Python twin had only maths, a launch file and config, the two are one
package (`aav_ego`, `aav_spine`, `aav_legacy`, `aav_io_mux`, `aav_safety`, `aav_lidar`, `aav_lane_finder`,
`aav_drive_to_point`): the Python modules are the Rust's yardstick in the tests.

## Global Invariants

- Topic names start with their area: `/<area>/<device or node>/<thing>`.
  `docs/interfaces.yaml` is the contract; change it first.
- Drivers publish `TwistStamped` on `/drivers/<driver>/cmd_vel`. Ackermann appears only
  after ego (`/ego/actuator_cmd`), except the car command beside a twist: navigation's,
  the joystick's and the RC's (`car_command:=true`, `joy_teleop:=ackermann`; challengers
  since 1 Dec). Exactly one backend runs at a time.
- REP-103 and REP-105: metres, radians, seconds; x forward, y left; positive steering = left.
- A node's maths lives in a module with no ROS imports, with its own tests.
- Each node's module docstring lists what it subscribes, publishes, serves and calls.
- A person on the joystick always outranks the computer. Nothing in software clears the e-stop on its own.

## Global Side Effects

- On the car: the sensors' serial, USB and UDP ports, CAN on `can0`, and the actuators.
- In stand-ins: simulator processes, `/clock`, localhost-only DDS (`tools/ros.sh --local`).

## Verification

- Run: `pixi run test` (builds, then `colcon test` and the style check), and
  `pixi run check <turtle|sim|car|replay>` against a running profile.
