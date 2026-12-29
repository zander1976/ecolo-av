# Switches: what you can change when you start

You rarely need one. Each default is the pick we made ([what the car runs](league.md)).

| Easiest | How |
|---|---|
| **The Garage**: dropdowns in the browser | `pixi run virtualcar`, then <http://127.0.0.1:8770> |
| By hand | `pixi run virtualcar <name>:=<value>`; given twice, the last wins |
| Every switch, in its own words | `pixi run tools/ros.sh ros2 launch aav_bringup sim.launch.py --show-args` |

## The virtual car

### Where it is

| Switch | What it does | Default |
|---|---|---|
| `world:=campus`, `test_lot`, `road`, `empty` | the world. The campus needs `pixi run campus` once | `campus` |
| `start_x`, `start_y`, `start_yaw` | where it starts (m, m, rad) | `0.0` |
| `graphics:=simple` | plain pictures, for a slow computer | `auto` |
| `season:=none` | no Christmas, no snow | `auto` |

### What it senses

| Switch | What it does | Default |
|---|---|---|
| `lidar:=real`, `cameras:=real` | your real sensor, on the virtual car ([Real sensors](real-sensors.md)) | simulated |
| `lidar:=from/<computer>`, `cameras:=from/<computer>` | the same, plugged into another computer | |
| `lidar:=false`, `radar:=false` | take a sensor off | on |
| `ndt_ekf:=false` | don't use the lidar's map for "where am I" | `auto`: used where the world has one |

### How it drives

| Switch | What it does | Default |
|---|---|---|
| `sim_speed:=3` | a higher top speed, up to 5 m/s. The simulator only | 1 m/s; the campus 2.5 |
| `reversing:=false` | forwards only | `true` |
| `people:=false` | don't stop for people | `true` |
| `plan_around:=false` | stop for an obstacle, don't go round it | `true` |
| `geofence:=false` | no fence | `true` |
| `trajectory:=false`, `reference:=path`, `replan_from:=car` | the fall-backs of the speed plan and the replan | the plan in time, from the old line |

### Make it harder

| Switch | What it does |
|---|---|
| `obstacle:=true` | a 1 m box, 15 m ahead |
| `ghost:=true` | a pretend person only navigation sees ([Ghost obstacles](ghost-obstacles.md)) |
| `payload:=150` | 150 kg more aboard the simulated car |
| `lag_scale:=2` | the throttle, brake and steering twice as late |

Break a sensor while it drives: `pixi run sim-fault` ([Simulation](simulation.md)).

## The real car

`pixi run car orin` and `pixi run car motor-pi`; the steps are in [Car day](car-day.md).

| Switch | What it does | Default |
|---|---|---|
| `max_speed:=` | the top speed, m/s | **0.3**: walking pace |
| `geofence_radius:=` | the fence, a circle round the start, m | 30 |
| `always_record:=off`, `light`, `lidar` | the last half hour, always kept ([Always recording](drive-and-record.md#always-recording)) | `light` |
| `lane_map:=` | the lane map | `~/aav/maps/campus/lanes.yaml`, if it is there |
| `ndt_map:=` | the lidar's map of this place | none |
| `reversing:=false` | forwards only | `true` |
| `frame_version:=` | the message to the ESP32. 4 is for the Rust firmware | `4` |
| `behaviour:=false` | without the road's rules | on |

The stop zone, the watchdog and the e-stop have no switch on the car
([RavenSafety](arch-safety.md)). The geofence has one (`geofence:=false`): leave it on.

## The defaults: what runs if you say nothing

| Job | The virtual car | The car |
|---|---|---|
| Where am I | the EKFs, the lanes, and the lidar's map where there is one | the same; the lidar's map only with `ndt_map:=` |
| The path | the lane's centre; the lattice off the lanes | the same; with no lane map, the lattice |
| Steering and speed | the one MPC, on the trajectory | the same |
| What the costmap sees | the one voxel map of the lidar | the lidar's flat scan |
| The speed loop | the bridge's `pi`, through the pretend ESP32 | the bridge's `open` |
| The programs | navigation in one, the lidar's nodes in one | the same |
| Top speed | 1 m/s | 0.3 m/s |

Switches that picked another algorithm are going, one by one, as each job settles on one.
The old page, with every option there was: [Switches, December](history/switches-2026-12.md).
