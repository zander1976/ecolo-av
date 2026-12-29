# aav_planner

Our own path planner, in Rust: Nav2's Smac **State Lattice** planner ported
(`planner:=own`); and Nav2's **Hybrid-A\*** on the same search, a challenger
(`planner_search:=hybrid`, 14 Nov). The simulator's default since 14 Nov (`stack:=ours`);
the only planner, sim and car, since Nav2 went on 17 Nov. The page: [docs/own-planner.md](../../../docs/own-planner.md).

```
global costmap (ours, /drivers/nav/costmap/global_raw), /tf
  -> planner -> /plan, /drivers/nav/planner/status
the navigator -> /drivers/nav/planner/compute_path_to_pose
```

## Overview

| Part | What it is |
|---|---|
| `crates/lattice-planner` | the maths, no ROS: the primitives file and Hybrid-A*'s arcs (`Lattice::hybrid`), the A* search (`Expansion`: lattice or Hybrid), the Reeds-Shepp and Dubins curves, the car's outline check, the two estimates (heuristics), the smoother; `lane.rs`: the lane-centre planner (`path:=lane`: the right lane's centre by the lane map's road graph, the lattice joining the ends; a loop round the block to a goal close by is the lattice's, unless the lattice goes round too: its path at most 1.2 times + 10 m shorter than the lanes', the lanes are driven, 19 Dec); with `lane_graph:=lanemap` it routes on our own lane layer instead (`lanelet-map`: each lane its own centre, neighbours, one way, the stop lines on the way; Lanelet2's `.osm`, `lane_graph:=lanelet2`, until 18 Dec) (`LaneRouter::from_lanemap`: a tiles folder's `lanemap/`, loaded whole and validated; the same model; its route line simplified to 5 cm before the corners are rounded, so a point a metre is no full-lock corner each (19 Dec); a lot's aisles (`kind: parking_aisle`) left out of its routing, so a car in a lot drives out by the lattice and the lanes start at the lot's exit, as on `lanes.yaml` (`LaneRouter::from_layer`, 19 Dec); both ends on lanes with no lane path between them: no plan, `Fallback::NoLanePath`, "no lane path for road route"; the lane layer plan's step 3, a challenger); `pass.rs`: something parked on the lane line is passed by moving only its stretch left, the least that clears it, then back (Ben, 16 Nov; on a narrow road up to 0.75 m past the room to the kerb where no kerb is marked, the `shoulder`, 14 Dec; `lane_pass:=false`: the lattice, as before); `jerk_pass.rs`: the same pass as a piecewise-jerk QP along the lane (Apollo's idea; Clarabel), the lateral jerk held at the car's top speed (`lane_pass_shape:=jerk`, TODO 214, a challenger); `join.rs`: the smooth lane join, the car and the goal eased onto the lane line by a quintic over about 3 s at the planned speed, at least 6 m, the sideways push under 0.5 m/s² (1 Dec; the only join since 3 Dec, the lattice only where it can't); a leg too short for both joins, the last 10-15 m to a goal, one ease from the car to the goal (`join: whole`, 6 Dec, [page](../../../docs/history/own-planner-2026-12.md#the-last-metres-to-a-goal-one-ease-6-dec)); `steps.rs`: a goal off the costmap planned to where the way there leaves it (TODO 175); off the lane map the step is on the straight line to the goal (`far_step: straight`, the lattice's) or at the end of the cheapest way over the costmap, down the road (`far_step: grid`, Hybrid-A*'s since 2 Dec: on a bend the straight line's step left the road and the search ran out, [page](../../../docs/history/own-planner-2026-12.md#a-far-goal-round-a-bend-the-step-goes-down-the-road-2-dec)); `snap.rs`: the goal snap (`goal_snap:=line`, 29 Nov, a challenger, off by default): a goal less than one cell beside the car's line planned to the point on it, and the curve estimate measured from the goal's cell, so a straight doesn't swerve near the goal ([page](../../../docs/history/own-planner-2026-12.md#the-goal-snap-goal_snapline-29-nov-a-challenger)); the stop box (21 Dec, `stop_box_check:=true`): each pose also keeps the stop zone's box it drives into (1 m past the bumper, ahead or behind) free of obstacles, except within 1 m of the goal, so no plan leaves the car where the stop zone stops it (`collision.rs`, `search::box_ok`, [page](../../../docs/history/own-planner-2026-12.md#the-stop-box-21-dec)); `scenes.rs`: the hand-made maps and the example lot; `spec.rs`: the planner from its `settings` JSON (`planner_from_json`, the node's) |
| `crates/planner-node` | the ROS node, binary `planner` (rclrs): messages in and out only, one thread a plan |

```sh
pixi run virtualcar planner:=own
pixi run measure controllers --planners own own_hybrid --reversing --tours lot
pixi run virtualcar planner:=own planner_search:=hybrid                 # Hybrid-A* instead
```

## Interface

**`planner`** (`crates/planner-node/src/main.rs`), started by `aav_navigation`'s
`navigation.launch.py planner:=own`

| Item | What |
|---|---|
| Actions | `/drivers/nav/planner/compute_path_to_pose` (ComputePathToPose) and `/drivers/nav/planner/compute_path_through_poses` (ComputePathThroughPoses: a plan a leg, joined); our navigator calls both (Nav2's `bt_navigator` did, until 17 Nov) |
| Subscribes | the global costmap (`costmap_topic`: ours, `/drivers/nav/costmap/global_raw`); `/tf` (map -> odom -> base_link; older than 1 s is no pose). A goal waits up to 1 s for a current costmap and pose, then fails: TIMEOUT or TF_ERROR (17 Dec); `/drivers/nav/behaviour/state` (DiagnosticStatus): while its `wait_behind` is not `-` (heard in the last 1 s), the lane plan is held: no pass, and no lattice round what blocks the lane (TODO 0.8 5e, 19 Dec); while its `round_person` is not `-`, the pass goes wider than round a box (`PassSettings::round_person`, 1.5 m more than the least, not 1.0; 20 Dec) |
| Serves | `is_path_valid_service` (nav2_msgs/srv/IsPathValid, as Nav2's planner_server's: `/is_path_valid`): from the pose nearest the car on, a pose on a lethal or inscribed cell makes the path invalid |
| Publishes | `/plan` (nav_msgs/Path); `/drivers/nav/planner/route` (nav_msgs/Path: the route level's whole way to the goal, however far: the lane line, or the start and goal; a costmap made of chunks holds the chunks along it); `/drivers/nav/planner/route_stops` (geometry_msgs/PoseArray, with a lane map: the stop lines the route meets; the lane layer only); `/drivers/nav/planner/status` (DiagnosticStatus, one a plan; `how`: lane, pass (with `pass_m`) or lattice and why; `cut`: the goal was off the costmap; `held`: the behaviour waits, so the lane plan neither passes nor goes round; `round_person`: the pass went wide round a person); with a lane map `stops`, how many, and `join`: how the car's end and the goal's end met the lane line (`smooth`, `straight` or `lattice`; 2 Dec, so a run shows whether `lane_join:=smooth` was used; `whole` both ends: a short leg eased from the car to the goal in one, 6 Dec) |
| Parameters | `settings`: one JSON block from `aav_description`'s `vehicle.planner_params` (nav2.yaml's Lattice block as tuned, with its `smoother` weights when `plan_smoothing:=strong`, or with `"search": "hybrid"` its Hybrid-A* block; `far_step`: `straight` or `grid`, the search's own by default; the car's outline, the global inflation; `stop_box` {forward, backward}: the stop zone's corners, null with `stop_box_check:=false`; with `lane_route:=`, `lanes`: the lane map's roads, or `{"lanemap": "<tiles folder>"}` with `lane_graph:=lanemap` (a bad lane layer: no start), and the lane-centre planner runs; in it `join`: `lattice` or `smooth`, and `join_speed` (m/s, `max_speed`) with `smooth`); `costmap_topic`, `costmap_updates_topic`, `costmap_latched`, the frames |

## Invariants

- The same input as Nav2's lattice: the same primitives file, block and costmap.
  Hybrid-A*: nav2.yaml's own Hybrid-A* block, as Nav2's SmacPlannerHybrid gets it.
- One search for both: they differ only where `search::Expansion` says.
- Nav2's error codes; Nav2's message types.
- No ROS in `crates/lattice-planner`; no maths in the node.
- `cargo fmt` and `cargo clippy` clean.

## Side Effects

- Serves the action, publishes the topics above. Nothing else.

## Verification

```sh
cargo test -p lattice-planner                                # curves, hand-made maps
cargo test -p lattice-planner --test stop_box               # the stop box: a parked car, an open road, a goal before a wall, the lot and campus tours
cargo test -p lattice-planner join                           # the smooth lane join (the only join), and the short leg's one ease
cargo test -p lattice-planner --test lanemap                 # the lane layer (lane_graph:=lanemap): a closed lane, the campus legs as Lanelet2's
cargo run --release -p lattice-planner --example scenes      # the maps, timed
cargo bench -p lattice-planner                               # the lot's and campus's legs, lattice and Hybrid-A*, forward and reversing (criterion)
cargo run --release -p lattice-planner --example hybrid      # Hybrid-A* against the lattice, the lot tour and the maps
W_DATA=0.02 cargo run --release -p lattice-planner --example staircase   # a road at an angle: the plan's own swing (TODO 168)
cargo run --release -p lattice-planner --example cusps       # the turns in a street by cusp_penalty (TODO 174)
cargo run --release -p lattice-planner --example goal_snap   # the swerve near the goal, goal_snap off and line, on the straight
cargo run --release -p lattice-planner --example lane -- <lanes.json>   # path:=lane on the campus's legs (its header: how to make the file)
cargo run --release -p lattice-planner --example steps -- <lanes.json> <chunks>   # the same legs on the chunks round the car, in steps
cargo run --release -p lattice-planner --example steps -- - <chunks> --hybrid   # the same, no lane map (lane_route:=false), Hybrid-A*; the last leg from where the 2 Dec league's car stopped
cargo run --release -p lattice-planner --example lanelets -- maps/campus/chunks maps/campus/lanes.yaml   # the campus legs on the lane layer against lanes.yaml, driven with a replan every 10 m; the metres tighter than the car and the kinks; `--spots`: where; `--curves`: each leg's first line and plan side by side (spacing, curvature over 1 m and 4 m, how far apart; 19 Dec, gate 2), `--dump=DIR` them as JSON (without `--curves`: each drive's poses, to find where it sways, 20 Dec)
pixi run build && colcon test --packages-select aav_planner
```
