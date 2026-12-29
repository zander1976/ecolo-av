# The navigation group: five parts, one program

* **Author:** Ben Woodhead
* **Status:** Steps 1, 3 and 4 built 15 Dec (TODO 23, Ben's 14 Dec list: "the navigation
  group in one program, as the lidar group"): package `ros/plan/aav_nav_group`, program
  `nav_group`, switch `nav_group:=false` (a challenger). Each node crate's logic moved from
  `main.rs` into `lib.rs` (`run(executor)`); `main.rs` is a few lines
* **Date:** 2026-12-14
* **Builds on:** [the lidar group](2026-12-13_lidar-merge.md),
  [the load check](../history/load-check-2026-12-13.md)

---

## The problem

Navigation is five programs, each its own ROS process. They talk over DDS on one computer.

```text
                 /drivers/nav/planner/compute_path_to_pose (action)
navigator ─────────────────────────────────────────────▶ planner
    │                                                      ▲
    │ /follow_path (action)          costmap (global, 1 Hz) │ the whole grid, MBs on the campus
    ▼                                                      │
follower (mpc or mppi) ◀── costmap (local, 5-10 Hz) ───── costmap
    │ cmd_vel_nav
    ▼
smoother ─▶ /control/cmd_vel_smoothed ─▶ stop zone ─▶ /drivers/nav/cmd_vel ─▶ twist_mux
```

| Cost | Why |
|---|---|
| The global costmap is copied out to the planner, the local one to the follower | the biggest messages after the lidar's cloud: a publish, a copy, a deserialise each time |
| Two actions between programs (plan, follow) | each goal, feedback and result goes through DDS: more to go wrong, more to wait for |
| Five processes: five DDS participants, five sets of threads | the load check: "what is tight is how many parts there are" |
| A replan waits on DDS | the planner reads the costmap it was last sent, not the newest |

## The answer

**One program, `navigation_group`, with the same five ROS nodes inside it.** The same
recipe as the lidar group.

```text
              ┌──────────────── navigation_group (one process) ────────────────┐
              │  costmap ──(newest grid, in memory)──▶ planner                  │
goals ──────▶ │  navigator ──(plan, in memory)──▶ planner                       │
              │  navigator ──(follow, in memory)──▶ follower (mpc or mppi)      │
              │  costmap ──(newest local grid, in memory)──▶ follower           │
              │  follower ──▶ smoother ──▶ /control/cmd_vel_smoothed ───────────┼──▶ stop zone
              └─────────────────────────────────────────────────────────────────┘
               every topic and action is still published, for the screens and tests
```

| Rule | So that |
|---|---|
| The **same node names** (`costmap`, `planner`, `navigator`, `velocity_smoother`, `mpc` or `mppi`), parameters, topics and actions | nothing downstream changes; `docs/interfaces.yaml` stays as it is |
| The maths stays in its crates (`costmap`, `planner`, `navigator-core`, `smoother`, `mpc`, `mppi`) | no maths is copied; each crate's tests stay |
| Each node's logic moves from its program's `main.rs` into its node crate's `lib.rs`, which both its own program and the group build from | the separate programs keep working, as the lidar group did |
| The grids go to the planner and follower **in memory** (the newest only, a depth-1 slot); they are still published | one fewer copy each |
| The actions stay real ROS actions first; in-memory calls are step 4, only if the numbers ask for it | the first steps change nothing a test can see |
| **One** follower, picked as today (`tracker:=mpc` or `mppi`) | the league's swap works as before |
| Each part keeps its own thread where it has one (the follower's 20 Hz tick never waits for a plan) | a slow plan never makes the car late |

## What stays separate

| Part | Why |
|---|---|
| the stop zone and stop_hold | safety locks: a crash in navigation must not take a lock down (CLAUDE.md: the locks are never swapped) |
| the safety filter | it judges navigation; it can't live inside what it judges |
| behaviour | it serves ego and the screens too, not only navigation |
| map_server, AMCL, NDT, the EKFs | localization: heavy or stock, and not navigation's |
| ego, twist_mux | after the mux: they serve every driver |

## Steps

| # | Step | Done when |
|---|---|---|
| 1 | Each of the five node crates gets a `lib.rs` (its node built from parameters), its `main.rs` a few lines; new package `ros/plan/aav_navigation_group`: one binary that builds the five | it builds; `cargo clippy` clean; every package's own tests still pass |
| 2 | The same answers: the group against the five programs, on the same recorded goals and costmaps | a test, as the lidar group's `test_same_answers.py` |
| 3 | Launch: `navigation_group:=false` first (a challenger); `true` starts the group, the five programs otherwise | `sim.launch.py` and `car.launch.py` tests; a test checks each node gets the parameters it gets alone |
| 4 | Measure: the league's lot and campus tours, 3 runs each, before and after (sway, legs, the follower's tick, CPU, memory, processes) | written on the load-check page; the group becomes the default if no score is worse (a person approves) |
| 5 | Only if step 4 shows the copies cost: the grids in memory, then the actions | each one its own before and after |
| 6 | After car day: the five separate programs go (a `save/` tag first) | the group has run on the car |

## Risks

| Risk | What we do |
|---|---|
| A slow plan (the campus: up to 250 ms) delays the follower's tick | the follower has its own thread and executor; plans arrive through a slot |
| A crash takes all five down | `respawn` as today; the watchdog sees the follower and costmap go quiet and holds the car; the stop zone is outside |
| The two followers both built into one binary | both are built (the binary is a few MB bigger); only the picked one starts |
| A shared executor starves a node | one executor and thread per node, as the lidar group's `things` |

## Open questions

| # | Question | Options | Recommended |
|---|---|---|---|
| N1 | Is the smoother in the group? | in; or beside the stop zone | **in**: it only shapes navigation's own command, and the stop zone after it stays outside |
| N2 | Both followers in one binary? | both; or one binary per follower | **both**: one program to launch, the league picks |
| N3 | In-memory actions? | step 5 only if measured; or now | **only if measured**: real actions keep the screens and tests as they are |

## Not in this step

* Zero-copy between processes: not needed once they share one process.
* Merging navigation with the lidar group: different rates and owners; two groups are
  easier to reason about.
