# Our own planner

The planner finds a path from the car to the goal that the car can really drive.
`aav_planner`, in Rust, on the virtual car and the real one. Never driven on the real car yet.

```text
 the costmap (what is in the way) ──┐
 where the car is ──────────────────┤
 the map's lanes ───────────────────┤
                                    ▼
 navigator ──"a path to here?"──▶ planner ──▶ /plan ──▶ the MPC, the screens
```

## Two ways to draw a path

| Where | How | Why |
|---|---|---|
| **On a road** | the **lane's centre**: the route along the map's lanes, on the right side | a search that only knows obstacles spent half its time over the centre line; this one, none |
| **Off the lanes** (a lot, a hall), or with no lane map | the **lattice**: join short moves the car can make | it can reverse, turn round and squeeze out of a spot |

### The lane's centre

| Step | What happens |
|---|---|
| 1. Route | the shortest way along the lanes; one-way roads only their way |
| 2. Line | the right lane's centre, corners rounded so the car can take them |
| 3. Join | the car eases onto the line, about 3 s long, never a jerk sideways |
| 4. End | one smooth curve to the goal |

```text
  sideways
   1 m ┤●╮                      the car: beside its lane
       │  ╲_
   0   ┼────╲______________     the lane's centre
       └────┴─────────┴────▶ along the lane
            ◀ the join ▶
```

### The lattice

A ready-made list of car moves: straight, gentle, sharp, backwards. A search joins them
round what is in the way, then smooths the corners.

| It keeps to | |
|---|---|
| the car's tightest turn | no path the car can't drive |
| the car's whole outline | not only its middle |
| few changes of gear | each one costs as much as 4 m of driving |

## Something parked in the lane

```text
                 ramp out     hold beside it      ramp back
 lane ═════════╗ ╭─────────────────────────────╮ ╔═════════════ ▶
               ╚═╯            ▓ the box          ╚═╝
```

Only the blocked stretch moves left, by the least that clears it, then back. The behaviour
planner says **when** it may, or that the car should wait
([Pass or wait](stopping.md#pass-or-wait-behind-it-19-dec)). On the real car it always waits:
passing is off there.

## Rules it always keeps

| Rule | Why |
|---|---|
| Nothing in the metre ahead of the bumper, at every point of the path | the stop zone would stop the car there, and it would stand still |
| A goal behind the car, on a road: **no path** | the car doesn't back up a road |
| A goal far off the costmap: the path goes as far as the costmap, then on | the rest is planned as the car gets there |
| No way through: it says why, on `/drivers/nav/planner/status` | the screen shows the reason |

## Try it

| To | Run |
|---|---|
| see it | `pixi run virtualcar`, then **Drive**, a goal |
| test the maths, no ROS | `cd ros/plan/aav_planner && cargo test -p lattice-planner` |
| time it on hand-made maps | `cargo run --release -p lattice-planner --example scenes` |
| score it | `pixi run measure controllers --stacks own --tours lot campus --runs 3` |

## Where it came from

The lattice is Nav2's State Lattice, ported to Rust and changed
(`ros/plan/aav_planner/PROVENANCE.md`). Keeping to the lane and moving only the blocked
stretch are Autoware's ideas, in our own code.

Each step of how it got here, with its scores (and the searches that lost):
[Our planner, December](history/own-planner-2026-12.md),
[October and November](history/own-planner-log.md).
