# One world: peers and maps

Many cars, people and drones can share one world. **Nobody sits in the middle**: each
car runs its own stack and its own physics, reads the same map, and tells the others only
where its body is. This page puts the shared world and the maps on one page.

## The picture

```text
                world domain 101: bodies only (id, kind, size, pose, speed, map's hash)
   ┌──────────────────┬──────────────────┬──────────────────┬──────────────────┐
   │                  │                  │                  │                  │
 the real car      virtual car        virtual car         crowd            world sim
 domain 42         domain 61          domain 62           people, cones    (aav_world)
 world_link        world_link         world_link          walkers          watches only
   │                  │                  │
   ▼                  ▼                  ▼
 virtual things    the others' bodies placed in its own Ravensim:
 (only add         its cameras and lidar see them,
  caution)         like any other thing on the road
   │                  │                  │
   └──────── each reads the same RavenTiles map of the campus ────────┘
```

| A car shares | A car never shares |
|---|---|
| its body: where it is, how fast, its size | its sensors, its costmap, its goal |
| its name and colour (for people watching) | why it stops, waits or passes |

Another team's vehicle joins by the same two topics: [Join the world](join-the-world.md)
(the vehicle contract, level A).

Each car decides for itself what it sees, with its own [RavenPerception](arch-perception.md)
and [RavenPlan](arch-plan.md). So one faulty car can't confuse the others.

## The parts of the shared world

| Part | What it does | Switch | Status |
|---|---|---|---|
| **The world link** (`world_link`, `aav_peer`) | sends the car's own body to domain 101; brings the others' into `/world/virtual/bodies` | `world_peer:=true` | built, off by default |
| **Peers on domain 101** | Cyclone DDS with a static peer list (`ROS_STATIC_PEERS`) where multicast is blocked; no server | - | built (TODO 10, steps 0-5 and 7) |
| `sim_bodies` | places the others' bodies in a virtual car's Ravensim | `world_peer:=true` | built |
| `crowd` | walks people and stands cones from a course file's `people:` | `pixi run crowd <course>` | built |
| `virtual_things` | turns others' bodies into a scan, a list and markers that **only add caution** | `virtual_things:=true` | built, off; step 6 (the real car) waits |
| The world sim (`aav_world`, `pixi run world`) | draws every car; attach to one to look inside it | - | built |
| `pixi run world-record` | records `/world/bodies` and `/world/peers` | - | built |

The rules for another's body (refused, held, dropped, the 150 m limit) are in
[`aav_peer`'s README](../ros/sim/aav_peer/README.md). The design:
[One world, many peers](designs/2026-12-14_p2p-world.md).

## The maps: RavenTiles

Every peer reads the same map: [RavenWorld](arch-world.md)'s 64 m tiles. A peer with
another datum is refused; another tiles hash only warns.

| Layer of a tile | Comes from |
|---|---|
| fine and coarse cells (the costmap's) | OpenStreetMap today; drives later |
| NDT's lidar map | Ravensim's world today; real drives later |
| lanes and stop lines | `lanes.yaml` today; our own lane layer next |
| objects, scene (buildings, trees, lamps) | OpenStreetMap ([The campus](campus.md)) |

## The Places bakes

The Orin's web page has a **Places** tab: each place is mapped once, then tested there
([the design](designs/2026-12-13_places-tab.md)).

| Place | Where the car is | The bake | GPS? | Status |
|---|---|---|---|---|
| **Lab** | on stands | record the room 2-3 times, bake one file | no | built, used for the lab visit |
| **Hall** | on the ground, very slow | LEARN passes both ways, bake; NDT leads | no: NDT + IMU | built; proven on the virtual car only |
| **Campus** | the streets | RECORD THE DRIVE; the campus split into **areas**, each ✓ mapped or ✗ not yet | yes | built; areas ✓ only unit-tested (TODO 28) |

A Lot test (Real or Virtual) runs on a lot from `tools/courses/lots.yaml`; Virtual always
runs, because Ravensim builds the lot from OpenStreetMap.

## The map joiner (a design)

Today a recorded drive becomes its **own** map folder, beside the campus. The joiner bakes
it **into** the campus tiles, one area at a time, after a person approves it in the map
editor. Each join is a new folder; `maps/campus/current` points at the newest approved one.
Steps 1-7 of [the map joiner](designs/2026-12-15_map-joiner.md) are built (17 Dec), and tried
on simulated drives only: nobody has made a real lidar drive yet.

## The one voxel map (the simulator only, for now)

One map of hashed blocks for every reader: the costmap, NDT, the things and the bakes;
fine near the car, coarse far away; its top level is one RavenTiles chunk.

| Run (s-course, lot P5) | Gates | Closest cone | Memory |
|---|---|---|---|
| the flat scan (the car's) | 5 of 5 | 2.74 m | a few MB |
| the voxel map as the costmap | 5 of 5 | 1.50 m | 320-430 MB |

**On the car it is off.** It drives the course, but slower and nearer the cones. The
simulator's local costmap has used it since 15 Dec ([Trials](history/trials-2026-12.md#the-one-voxel-map-feeds-the-costmap-15-dec);
[the design](designs/2026-12-14_one-voxel-map.md)).

## Lanes

| Piece | Today | Next |
|---|---|---|
| The route along lanes | our own lane layer, in the tiles, since 22 Dec ([build plan](designs/2026-12-15_lane-layer-plan.md)) | `lanes.yaml` goes |
| The path in the lane | `path:=lane`: the right lane's centre, in the sim | the car, once it has a lane map |
| Lanelet2 | an `.osm` importer only; never the default | - |
| Lanes from the camera | `lane_finder` → `lane_pose` → `ekf_global` | - |
| Fix a lane | the map editor, in the browser | the map joiner, from drives |

## Read more

[RavenWorld](arch-world.md) · [RavenBody](arch-virtual.md) ·
[The real car = the virtual car](arch-real-and-virtual.md) · [Map tiles](map-tiles.md) ·
[Routes](routes.md)
