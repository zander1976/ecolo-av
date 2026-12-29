# aav_watch

## Overview

A Rust ROS node watching itself: how often each topic arrives, how old it is, what was
lost, how long each callback runs. ros2_tracing's idea, on a Mac too
([the design](../../../docs/designs/2026-12-21_watching-ros.md)).

```text
 a Rust node ── watch-rclrs ──► /system/<node>/health   (watch:=true, 1 Hz)
                   │
                   └──────────► <trace_dir>/<node>-<pid>.json   (trace:=true)
                                        │
                     watch-trace merge ─┴─► run.json ─► ui.perfetto.dev
```

| Crate | What | ROS? |
|---|---|---|
| `watch-core` | the numbers (`TopicStats`, `CallbackStats`, `ProcessStats`, `Watcher`), the trace writer and the merge | no |
| `watch-rclrs` | `Watch`: reads the parameters, wraps callbacks, publishes the health | rclrs |
| `watch-trace` | `watch-trace merge <dir>`: one timeline, an arrow from each publish to its take | no |
| `map-loaded` | `say(&node, Kind::Ndt, &path, what)`: which map a node really loaded, latched on `/system/maps_loaded`. Call it after the load; keep what it returns | rclrs |
| `car-timer` | `Duration::car_time(&node)`: the clock every node's timers follow, steady on the car (it can't jump), the simulator's with `use_sim_time` | rclrs |

## Use it in a node

```rust
let watch = watch_rclrs::Watch::new(&node)?;
worker.create_subscription("vehicle/odom".keep_last(50),
    watch.worker_sub("vehicle/odom", |s: &mut State, m: Odometry| { /* as before */ }))?;
node.create_timer_repeating(period, watch.timer("tick", period, move || { /* as before */ }))?;
publisher.publish(msg)?;
watch.published("system/algorithms");
```

Add to the node's `Cargo.toml`: `watch-rclrs = { path = "<to>/ros/bringup/aav_watch/crates/watch-rclrs" }`.

## Parameters (every watched node)

| Parameter | Default | Means |
|---|---|---|
| `watch` | `false` | count, publish `/system/<node>/health` |
| `trace` | `false` | also write the trace file (turns `watch` on) |
| `trace_dir` | `~/aav-tests/trace` | where the trace files go |

Off, a wrapped callback costs one branch. On, about 65 ns (measured 21 Dec on Ben's Mac,
release, `cargo test --release -p watch-core cost -- --nocapture`).

## The health message

`diagnostic_msgs/DiagnosticArray`, best effort, depth 1. One status per part:

| Name | Values |
|---|---|
| `<node>: topic <t>` | `count`, `hz`, `gap_max_ms`, `age_mean_ms`, `age_max_ms` (DDS's send to receive), `lost` |
| `<node>: callback <c>` | `count`, `run_mean_ms`, `run_max_ms`, `budget_ms`, `overruns` |
| `<node>: sent <t>` | `count` |
| `<node>: process` | `cpu_pct` (100 = one core), `rss_mb` (Linux: now; macOS: the peak) |

WARN when something was lost or a timer overran its period in that second.

## A trace

```sh
ros2 run aav_localization_health localization_health --ros-args -p trace:=true
ros2 run aav_watch watch-trace merge ~/aav-tests/trace > run.json   # then ui.perfetto.dev
```

Empty `~/aav-tests/trace` between runs: the merge reads every file in it.

## Wired in (21 Dec)

| Node | What it watches |
|---|---|
| `localization_health` | its 8 subscriptions and its tick |
| `run_info` | its republish timer, what it sends on `/system/algorithms` |
| `behaviour` | its subscriptions (locks, fence, plan, odometry, things, TF...) and its three timers |
| `things` | its subscriptions and its publish timer; the same inside the lidar group's program |

22 Dec (step 6): every other Rust node of the stack and of Ravensim, listed in
[the design](../../../docs/designs/2026-12-21_watching-ros.md#built-22-dec-step-6).

The web page shows them all: **System > Health** (`GET /api/health`).

The safety locks stay unwired until step 5's numbers (the design's W10):
`tools/tests/test_watch_wiring.py` names them, and fails if one starts watching itself.

## One switch for a whole run

```sh
pixi run virtualcar                           # watch is on: /system/<node>/health
pixi run virtualcar watch:=false              # as before step 5: nothing set
ros2 launch aav_bringup car.launch.py machine:=orin trace:=true
pixi run profile --launch watch:=false        # step 5: the s-course, measured, off
```

`sim.launch.py`, `car.launch.py` and `navigation.launch.py` take `watch:=` (true since
23 Dec: step 5 measured about 2 % of one core for the whole stack, 3 runs each way) and
`trace:=` (false). On, each becomes launch_ros's `SetParameter`: every node of the run gets it, the
included files' too; the detector and the camera streams (processes) and the parts
keeper's parts get it by hand (`aav_description/watching.py`). Off sets nothing.

## Is the arrow right?

`examples/ping.rs`: one node sends at 50 Hz and takes it back, traced. 21 Dec, on Ben's
Mac (Cyclone): 150 of 150 takes joined; the trace's publish and DDS's source stamp
5 µs apart (median), 28 µs at most, well inside the merge's 2 ms window.

## Tests

`cargo test -p watch-core` (no ROS): the numbers, lost messages, overruns, the trace file
and the merge's arrows, and the cost budget.
