# aav_nav_group

## Overview

**The default in the sim and on the car since 15 Dec** (`nav_group:=true`; `false`:
the five programs; TODO 23, [the design](../../../docs/designs/2026-12-14_navigation-group.md),
[the scores](../../../docs/history/trials-2026-12.md#the-navigation-group-one-program-15-dec-the-default)). The navigation nodes
in one program, `nav_group`, as the lidar group did for the lidar's:

```text
            ┌──────────── nav_group (one process) ────────────┐
            │ costmap   planner   navigator   velocity_smoother │  each its own thread
            │ follower: mpc (tracker:=)                          │  and executor
            └────────────────────────────────────────────────────┘
   the same node names, parameters, topics, services and actions as five programs
```

Each part is built by its own package's node library (`costmap_node::run`,
`planner_node::run`, `navigator_node::run`, `smoother_node::run`, `mpc_node::run`): no maths here, none copied. They still talk over ROS; nothing is
handed over in memory yet (the design's step 5, only if measured).

The stop zone, behaviour and localization stay outside: a crash in
navigation must not take a lock down.

## Interface

| Crate | Is | ROS? |
|---|---|---|
| `crates/nav-group-core` | which parts run (`--nodes`), their node names, at most one follower | no |
| `crates/nav-group-node` | the program `nav_group`: one thread and executor per part; one part stopping halts them all, so launch's respawn starts the group again | yes |

`navigation.launch.py nav_group:=true` (and `sim.launch.py`) writes each part's
parameters into one file, a block per node name, and its remappings by node name
(`-r velocity_smoother:cmd_vel:=cmd_vel_nav`). The follower comes from
`part_follower.launch.py`'s `follower_spec`; left to the parts keeper, it stays its own
program.

## Invariants

- The same node names and parameters as the separate programs.
- One follower.
- No `unwrap` in library code; `cargo clippy -D warnings` clean.

## Testing

```sh
cd ros/plan/aav_nav_group && cargo test --locked -p nav-group-core   # tools/test.sh
```

`test/test_same_answers.py` (`colcon test`; the design's steps 2 and 3) launches
`navigation.launch.py` twice, alone and as the group, on the same clock, map, car and
goal: every parameter of the five nodes, both costmaps, the plan and every command
must match.

The measured run (CPU, memory, processes, the course's score) is on
[the load check page](../../../docs/history/load-check-2026-12-13.md).
