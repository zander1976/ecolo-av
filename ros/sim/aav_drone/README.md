# aav_drone

## Overview

**The virtual drone's eyes, and its landing on a printed marker.** Built and flown in
Ravensim 29 Dec. How to run it: [Join the world](../../../docs/join-the-world.md#the-drones-eyes-and-landing-on-a-marker).

```text
sim_cameras ─ picture ─▶ drone_eyes ─ where the marker is ─▶ drone_land ─ velocity ─▶ Ravensim's drone
                             └──────── where people are
```

## Interface

| Crate | Holds | ROS? |
|---|---|---|
| `crates/drone-core` | `eye.rs`: a pixel to a place on the ground, the tilt taken out, and how unsure. `tag.rs`: our own reader of the tag36h11 markers 0 to 7. `landing.rs`: the landing's steps. `people.rs`: the detector's boxes to people on the ground. `draw.rs`: pretend pictures, for the tests | no |
| `crates/drone-node` | the two nodes below | yes |

Every name is under the drone's own (`/drone_1/...`), but the command.

| Node | Reads | Publishes |
|---|---|---|
| `drone_eyes` | `sensors/camera/down/image_raw`, `camera_info`, `vehicle/sim/truth`, `perception/detections` | `perception/marker`, `world/people` |
| `drone_land` | `perception/marker`, `vehicle/sim/truth`, `camera_info` (it waits for its camera) | `/control/sim/cmd_vel`, `drivers/land/state` |

| Tool | Does |
|---|---|
| `cargo run --example print_marker` | writes the markers to print |
| `cargo run --example read_marker` | reads the markers in a picture |

## Invariants

- **Virtual only.** Both nodes refuse the real car's domain, and neither has a topic that can move a car.
- It comes down only while it sees the marker. Lost above 1.8 m: up, and look again. Not found after three climbs: it hovers. Under 1.8 m it goes straight down on the place it knows: leaning into a wind, it may not see the whole marker.
- It learns the wind's push from its own speed, marker or not, and keeps it when the marker is lost.
- Down, it asks for down. Told to hover on the ground its thrust carries its weight, and a gust skids it (0.54 m, 29 Dec).
- The drone knows where it is from the simulator (`truth`). A real drone would need its own estimate.
- A flat ground: a person on a slope or a step is put in the wrong place.

## Side Effects

- `drone_land` flies the drone: run it only through `tools/ros.sh --local`.

## Verification

```sh
cd ros/sim/aav_drone && cargo test --locked -p drone-core   # 20 landings, then twenty in wind, a lost marker
pixi run drone --land                                       # the live check
```
