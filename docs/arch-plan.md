# RavenPlan: what to do

**Its job:** decide where the car goes and how fast, in three layers: the **route**
(which roads), the **rules** (stop, yield, wait, pass) and the **path and speed** near the
car.

One of the nine parts ([How it fits](how-it-fits.md#the-parts-by-name)). Folder:
`ros/plan/`.

## The picture

```text
 a goal (/goal_pose, a place, a GPS point)
        │
 1. ROUTE     the lane layer, or street_router (aav_routes) ──▶ which roads
        │
 2. RULES     behaviour (aav_behaviour): stop signs, things, the oncoming lane
        │         ──▶ /world/road_ahead, /world/trajectory (the speed in time)
        │
 3. PATH      navigator ──▶ planner (lattice) ──▶ /plan
              costmap: where the car may go (cells, the scan, the cubes, kerbs)
        │
        ▼
 RavenControl: the follower (MPC) turns the path and the trajectory into a command
```

## Topics in and out

| In | From |
|---|---|
| `/goal_pose`, `/drivers/nav/route/*` | screens, people, the language driver |
| `/localization/odom/local`, `/localization/odom/global` | [RavenPose](arch-pose.md) |
| `/sensors/lidar/scan`, `/perception/voxels/*`, `/perception/camera_obstacles`, `/perception/lane/geometry` | [RavenPerception](arch-perception.md), for the costmap |
| `/world/things`, `/perception/stop_sign/distance` | RavenPerception, for behaviour |
| `/map`, the tiles | [RavenWorld](arch-world.md) |
| the locks (`/safety/*/lock`), `/safety/stop_zone/state` | [RavenSafety](arch-safety.md): behaviour and the navigator respect them |

| Out | Read by |
|---|---|
| `/plan` | the followers, `look_ahead`, behaviour, screens |
| `/world/road_ahead`, `/world/trajectory` | the followers, ego, screens |
| `/drivers/nav/costmap/local_raw`, `global_raw` | the planner (`global_raw`) |
| `/drivers/nav/behaviour/state` | screens: why the car waits |
| `/drivers/nav/route/path` | screens |

Actions: `/navigate_to_pose`, `/navigate_through_poses`, `/follow_waypoints`,
`/follow_gps_waypoints` (navigator); `compute_path_to_pose` (planner).

## Packages

| Package | Language | Layer | Does |
|---|---|---|---|
| `aav_routes` | Rust | route | street routes (Valhalla, offline) or the campus's road graph |
| `aav_behaviour` | Rust | rules | the road ahead, the trajectory, stop, yield, wait, pass ([Stopping](stopping.md)) |
| `aav_navigator` | Rust | path | plan, follow, replan, back up, recover ([Our navigator](own-navigator.md)) |
| `aav_planner` | Rust | path | the lane's centre, and the lattice off the lanes ([Our planner](own-planner.md)) |
| `aav_costmap` | Rust | path | where the car may go ([Our costmap](own-costmap.md)) |
| `aav_nav_group` | Rust | path | costmap, planner, navigator, smoother and follower in one program, the default |
| `aav_navigation` | launch, config | all | starts the chain as a driver on `/drivers/nav/cmd_vel` |

## Path rounding: the first of three smoothers

Three different things smooth the drive. Their plain names:

| Plain name | Where | Switch |
|---|---|---|
| **Path rounding** (plan smoothing) | the planner rounds the path's corners | `plan_smoothing:=` (`strong` on the car with no lane map) |
| **Follow-smoothing** (MPC reference smoothing) | the MPC averages the path over ±2 m before it follows it | always on ([RavenControl](arch-control.md)) |
| **Command limiter** (`aav_smoother`) | caps speed, acceleration and the steering's rate | the only one ([RavenControl](arch-control.md)) |

## What runs

| Job | What runs | Good to know |
|---|---|---|
| The route | the lanes in the map's tiles (the lane layer) | a named place on the campus: `aav_routes` ([Routes](routes.md)) |
| The path | the lane's centre; off the lanes, or with no lane map, the lattice | [Our planner](own-planner.md) |
| The speed ahead | the trajectory | each moment has its own speed |
| The rules | the behaviour planner | not tried on the car. Passing is off there |
| Kerbs in the costmap | on | not tried on a real kerb |
| The programs | one for navigation (`nav_group`) | costmap, planner, navigator, smoother and follower together |

## What is tested

| What | How | Status |
|---|---|---|
| Each crate's logic | `cargo test` in each package | [[works]] |
| Every route, scored | `pixi run measure controllers --stacks own --tours lot campus --runs 3` | [[works]] in Ravensim ([13 Dec](history/league-results-2026-12-13.md)) |
| Plan round a parked car | `pixi run sim-check --plan-around` | [[works]] in Ravensim: 1-2 s to replan |
| A test course | `pixi run course s-course` | [[works]] in Ravensim: 5 of 5 gates |
| Behaviour waits, passes | `pixi run sim-check --behaviour` | [[works]] in Ravensim |
| On the car | goals on the lot | [[untested]] |

## Read more

[Learn: navigation](learn-navigation.md) · [Stopping](stopping.md) · [Costmaps](costmaps.md) ·
[A to B](a-to-b.md) · [What the car runs](league.md)
