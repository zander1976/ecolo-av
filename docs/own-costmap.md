# Our own costmap

The costmap says what is in the way: a grid round the car, where a square costs more the
nearer it is to something solid. `aav_costmap`, in Rust. The idea, from zero:
[Costmaps](costmaps.md).

```text
 the map's squares ─┐
 the lidar ─────────┤──▶ costmap ──▶ global: the map round the car and along the route
 the radar ─────────┤             ──▶ local: 20 m round the car, 5 times a second
 kerbs ─────────────┘
```

| Which | Who reads it |
|---|---|
| the global one | the planner |
| the local one | the navigator's checks and the screens |

## What goes in

| Layer | What it does |
|---|---|
| **The map** | walls and kerbs that are always there |
| **What the sensors see** | each lidar or radar point marks a square; a beam that passes through clears it |
| **Kerbs** | sudden steps in the ground, kept 10 s ([Kerbs](kerbs.md)) |
| **Painted by hand** | a pretend obstacle for a test ([rung 5](proving-it.md#rung-5-navigate-a-hand-painted-obstacle)) |
| **Swelling** | the cost fades with distance, so a path keeps its distance |

## Three things it gets right

| Problem | What it does |
|---|---|
| **Something the radar saw has gone.** An empty view cleared nothing, so the car stood before a ghost | seeing nothing, where the radar can see, clears the mark |
| **A low box disappears under the lidar's beams** as the car gets near | each mark remembers how high its thing was; only a beam that could still see it may clear it |
| **The campus is 41 million squares** | only the 64 m tiles round the car and along the route are held: a third of the memory |

```text
  lidar ●───______
        │         ───______  the lowest beam
        │     ▪ box         ───______      under it: the mark stays
  ══════╧═════╧══════════════════════───   road
```

When the car is stuck, the navigator asks it to forget every mark and look again.

## Try it

| To | Run |
|---|---|
| see it | `pixi run virtualcar`, then `pixi run ravensim` |
| check it | `pixi run sim-check --legs-only --lidar-obstacle --plan-around` |
| test the maths, no ROS | `cd ros/plan/aav_costmap && cargo test -p costmap` |

Its settings are the costmap blocks of `ros/plan/aav_navigation/config/nav2.yaml` (Nav2's
layout, kept). It began as Nav2's costmap layers, ported. **Not yet on the real car.**

How it got here, with its timings: [Our costmap, December](history/own-costmap-2026-12.md).
