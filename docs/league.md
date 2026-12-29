# The league

The league says **what the car is**: for each area, the leader (the **champion**), the
**challengers** waiting to beat it, and how they are scored. A challenger runs **beside**
the champion, picked at launch, on the same routes (Ben, 29 Oct: "We want to make other
nodes or plugins that we can test and then replace the main ones if they work").

> **The car runs ours (13 Dec).** Ben, 13 Dec: "Car = ours". `stacks.yaml`'s `car` stack
> copies ours' picks, and `car.launch.py` runs it (`stack:=car`, the default), so the real
> car and the virtual car run one stack. With no lane map on the Orin, the lane parts
> step back to the champions'. Untested on the car: [car day A15](car-day.md#a15-car-equals-ours).
> `stack:=best` runs every champion, the car as it was.

> **The short version (3 Dec)**
> - **One file** holds it: `ros/bringup/aav_description/config/stacks.yaml`.
> - **The latest scores:** [2 Dec, every algorithm with comfort](league-results-2026-12-02.md).
>   No champion changed.
> - **New defaults on 3 Dec:** the trajectory and its speed (`trajectory:=true
>   reference:=trajectory`), keep the line (`replan_from:=path`), and the smooth lane join
>   (now the only join).
> - **The one MPC** (`tracker:=mpc`): calm, the barriers, the trajectory's speed and
>   the steering's deadband always on. The Python MPCs and the `mpc_smooth`, `mpc_calm`
>   and `safe_mpc` variants went (tag `save/mpc-variants`).
> - **The one MPC is the default follower since 13 Dec** (`tracker:=mpc`; `mppi` a
>   challenger): calmer than MPPI on the lot and University Drive, within the noise on the
>   campus, every leg ([13 Dec](league-results-2026-12-13.md)).
> - Nav2 and Gazebo are gone (17 and 16 Nov). Every challenger runs in Ravensim, inside our
>   own stack.

## The areas

```text
  config/stacks.yaml (aav_description)
  ┌────────────┬───────────┬──────────────────────────────┐
  │ Level      │ Champion  │ Challengers                  │
  ├────────────┼───────────┼──────────────────────────────┤
  │ pose       │ ekf       │ ndt_ekf, ekf_lane, gps_ekf   │
  │ costmap    │ ours      │ ours_all_chunks              │
  │ navigator  │ ours      │                              │
  │ path       │ lattice   │ hybrid, lane                 │
  │ steer      │ mpc       │ mppi                         │
  │ smoother   │ ours      │                              │
  │ lanes      │ off       │ ramp, camera, both           │
  │ behaviour  │ off       │ on (road ahead and things)   │
  │ kerbs      │ off       │ on (the step finder)         │
  └────────────┴───────────┴──────────────────────────────┘
          │
          ▼
  pixi run virtualcar                  ours: the simulator's default stack
  pixi run virtualcar stack:=best      every level's champion
```

Each area, what runs where, and why the leader leads (from the 1 Dec review:
[every algorithm, 1 Dec](history/algorithms-2026-12-01.md), which has the pluses and
minuses of each):

| Area | The car | The sim (`ours`) | Challengers | Why the leader leads |
|---|---|---|---|---|
| Pose | `ekf_lane` with its lane map, else `ekf`: GPS, IMU, wheels | `ekf_lane` (+ the lane finder) | `ndt_ekf` (the closest: heading 17° → 1-2°) | needs only the GPS; NDT needs a lidar map of each place |
| Maps | empty; the campus's lane map (`pixi run campus --to-orin`) | the world's map and lane map | KISS-SLAM maps from drives (`map-drive`) | no map of anywhere real yet |
| Route | the lane layer in the tiles beside the lane map (none there: `lanes.yaml`) | the lane layer (`lane_graph:=lanemap`, since 22 Dec) | `lanes.yaml` (`path:=lane_yaml`) | gate 2 passed 20 Dec: sway within 10 % of `lanes.yaml`'s on the lot, University and the campus, and in its lane more ([Trials](trials.md#the-lane-layer-gate-2-the-third-time-20-dec)) |
| Path | `lane` with the lane map, else the lattice (`plan_smoothing:=strong`) | `lane` (the right lane's centre; the smooth join) | `hybrid` (calmest); `goal_snap:=line` | keeps the turning radius with no map; `lane` needs a lane map |
| Speed ahead | the trajectory (behaviour on since 13 Dec, untested) | the trajectory (default since 3 Dec) | `trajectory:=false reference:=path` (the fallback) | one plan in time, with a jerk limit |
| Follower | **the one MPC** (`mpc`, since 13 Dec, untested on the car) | `mpc` | `mppi` | the car's stack, 3 runs: sway 0.021 lot / 0.038 University / 0.093 campus against MPPI's 0.038 / 0.069 / 0.090, 30 of 30 legs; half the CPU; it keeps out of circles round things ([13 Dec](league-results-2026-12-13.md)) |
| Smoother | ours | ours | none | the only one |
| Costmap | `ours_all_chunks` (the whole map while it has no chunks) | none | the car's map is empty, so chunks save nothing there yet |
| Behaviour | `on` (13 Dec, untested) | `on` (the road ahead and things) | none | not yet tested on the car |
| Kerbs | `on` (13 Dec, untested) | `on` | none | not yet tested on the car |
| Lane costs | off | off | `ramp`, `camera`, `both` | `path:=lane` already keeps right in the sim |
| Speed loop | Motor Pi `open` | spine-core `default` | `pi`; spine `smooth`, `firm`, `lqi` | `open` is what the 2025-26 team proved; `pi` waits for a ground test |
| Joystick | `teleop_twist_joy` | the same | `joy_teleop:=ackermann` | not yet tested on the car |
| Safety locks | stop zone, watchdog, geofence, e-stop, heartbeat | the same | never swapped | (CLAUDE.md: the locks are never swapped out) |

## How they are scored

One scorecard for every challenger, on the same routes, inside the same stack.

| Rule | Why |
|---|---|
| One option swapped at a time, inside `stack:=ours` | only that option differs |
| The same tours (`lot`, `university`, `campus`, `straight`) | the same "done" for all |
| 3 runs or more before a swap | MPPI is random; one run names no winner |
| Comfort first: **sway**, then jerk, speed changes, push in a turn, steering | Ben, 1 Dec: "Sway is the most important" |
| One speed policy for every follower: the trajectory's (3 Dec) | a steering law is compared, not a speed |
| Loop time and missed 20 Hz ticks recorded | a slow follower mustn't look like bad maths |
| Nothing in the safety path changes | the same stop zone, twist_mux slot and e-stops |

```sh
pixi run measure controllers --trackers mppi mpc --tours lot university --runs 3
pixi run measure controllers --stacks own --tours lot campus --runs 3
pixi run measure controllers --ndt-ekf --tours lot --runs 3      # a pose challenger
pixi run virtualcar world:=campus tracker:=mpc                  # watch one
```

Every tour reverses where it must, as the stack does (`reversing:=true`, the default since
15 Dec). `--forward-only` runs the old way: then nothing can back the car out where it
doesn't fit (the lot tour's turn back stuck 1 of 2 on 15 Dec). A score from before 15 Dec
without `--reversing` beside it was forward only.

`tools/controller_compare.py` runs them; `tools/drive_metrics.py` and
`tools/score_drive.py` hold the numbers (no ROS). How a localizer or an odometry is scored
fairly: [Trials](trials.md#scoring-a-localizer-fairly).

## How a challenger wins

| Rule | Why |
|---|---|
| It wins by a margin, on 3 or more runs of the same routes | 7 of 12 against 8 is a tie |
| Scored by one scorecard: `tools/score_drive.py` on a recording | every challenger is judged the same way |
| A person approves each swap | a number alone doesn't change the car |
| The car needs its own win, on the Orin | a sim win isn't a car win |
| Scores, not gates (Ben, 19 Nov) | a worse score is fine if it opens room to improve |
| Strip only what we know won't work (Ben, 19 Nov) | its scores stay in the docs, a `save/` tag in git |

To swap a champion: change its `champion:` in `stacks.yaml`, and write the score's date and
recording in its `score:`.

## The scores

| When | What | Page |
|---|---|---|
| **13 Dec** | the MPC against MPPI on the car's stack: the MPC becomes the default follower | [league results, 13 Dec](league-results-2026-12-13.md) |
| 12 Dec | the GPS drift: how the EKF copes with the NEO-M9N, NDT in or out | [league results, 12 Dec](league-results-2026-12-12.md) |
| **2 Dec** | every algorithm, with comfort (the current results) | [league results, 2 Dec](league-results-2026-12-02.md) |
| 29 Nov | the followers; straight lines | [29 Nov](history/league-results-2026-11-29.md) |
| 20 Nov | stage 2: challengers, planners, lanes, MPC against MPPI | [20 Nov](history/league-results-2026-11-20.md) |
| 16 Nov | every level inside `ours`; Nav2's last scores | [16 Nov](history/league-results-2026-11-16.md) |
| 29 Oct-15 Nov | the first trials, most in Gazebo inside Nav2 | [the trials' log](history/trials-log.md) |

## The stacks

**Ours is the simulator's default** (Ben, 14 Nov: "Ours default now, then delete").

| `stack:=` | What it runs |
|---|---|
| `ours` (the default) | every level we built: the costmap from chunks (`ours_all_chunks`, [why](own-costmap.md#from-map-chunks-on-every-core-16-nov-todo-175-195)), the lane planner (`lane`, [why](own-planner.md#the-swap-16-nov-3-clean-runs-each)), the one MPC (`mpc`, since 13 Dec, [why](league-results-2026-12-13.md); `mppi` before it), the lane finder in the EKF (`ekf_lane`), the road ahead (`behaviour:=true`) and the kerbs (`kerbs:=true`, [why](kerbs.md#in-the-simulator)) |
| `best` | every level's champion |
| `car` | the champions approved for the car (`car.launch.py` runs these today) |
| (empty) | no stack: each switch as you give it, else the champion's |

A switch you give by hand **always wins**:

```sh
pixi run virtualcar world:=campus                       # all ours
pixi run virtualcar world:=campus tracker:=mppi  # all ours, but MPPI follows
pixi run virtualcar stack:=best behaviour:=true         # the champions, with the road ahead
```

The launch prints what it picked, such as
`stack:=ours - pose ekf_lane, costmap ours_all_chunks, navigator ours, path lane, steer mpc, ...`.

!!! note "How a hand-set switch is seen"
    The switches a stack sets are empty by default in `sim.launch.py`, meaning "the
    stack's choice". Any value you give is yours, even one that matches the champion:
    `tracker:=mppi` wins over `stack:=ours`' `mpc`.

## One switch per level (15 Nov)

Pick a level's option by its name in `stacks.yaml`, not by the switches under it.

| Switch | Options | Sets |
|---|---|---|
| `pose:=` | `ekf`, `ndt_ekf`, `ekf_lane`, `gps_ekf` (`ekf` and `ekf_lane` take NDT where the world has its map, `ndt_ekf:=auto`, since 3 Dec; `gps_ekf`: never) | `ndt_ekf`, `lane_pose` |
| `path:=` | `lattice`, `hybrid`, `lane`, `lane_yaml` | `planner`, `planner_search`, `plan_smoothing`, `lane_route`, `lane_graph` |
| `steer:=` | `mpc` (the one MPC, the champion), `mppi` | `controller`, `tracker` |
| `lanes:=` | `off`, `ramp`, `camera`, `both` | `lane_costs`, `lane_source` |

```sh
pixi run virtualcar world:=campus path:=hybrid       # all ours, but our Hybrid-A*
pixi run virtualcar stack:=ours steer:=mppi         # all ours, but MPPI
```

| Who wins | Over |
|---|---|
| a single switch by hand (`planner_search:=lattice`) | everything |
| a level switch (`path:=hybrid`) | the stack's pick for that level: the level's other switches go back to their fallback (`plan_smoothing` to `nav2`) |
| the stack (`stack:=ours`) | the fallback (the champions') |

`costmap`, `navigator`, `smoother` and `behaviour` are switches already (by `own`, `true`...),
so they stay as they are.

## Gone, with a tag

| What | When | Tag |
|---|---|---|
| Stanley, LQR, pure pursuit (as followers) | 26 Nov | `save/trackers-stanley-lqr-pp-2026-11-26` |
| The Python MPCs (`mpc`, `mpc_full`, `mpc_lag`), `mpc_smooth`, `mpc_calm`, `safe_mpc` | 3 Dec, into the one MPC | `save/mpc-variants` |
| The lattice's lane join, `lane_join:=` | 3 Dec | `save/lattice-join` |
| The camera lane followers | 19 Nov | `save/lane-followers` |
| Stock AMCL | 20 Nov | `save/nav2-amcl` |
| Nav2, Gazebo | 17 and 16 Nov | [Nav2, as it was](history/nav2-as-it-was.md), [Gazebo, as it was](history/gazebo-as-it-was.md) |

## Removed 13 Dec

Ben, 13 Dec: "strip that never won". Each went on the
[2 Dec league's](league-results-2026-12-02.md) evidence; its code is in its tag.

| Option | Its best score (2 Dec) | Why it went | Tag |
|---|---|---|---|
| steer `mppi_lag_calm` | sway 0.025 lot / 0.100 box (20 Nov, stage 2; not run on 2 Dec) | folded into `mppi_lag_1k`: the same settings, half the samples, no column worse (20 Nov) | `save/mppi-lag-calm-smooth-2026-12-13` |
| steer `mppi_lag_smooth` | sway 0.010 lot, but 4 of 7 legs | failed on University twice (0.9 m off the path, then wedged) | `save/mppi-lag-calm-smooth-2026-12-13` |
| costmap `ours_chunks` | ours' pick 16-17 Nov (the global costmap from chunks, a third of the memory); not run on 2 Dec | the middle step: `ours_all_chunks` does the same and the local costmap too. The code stays (`ours_all_chunks` uses it) | `save/ours-chunks-2026-12-13` |
| path `lattice_rs_strong` | sway 0.025 lot / 0.079 Univ., every leg (base 0.021 / 0.057) | worse sway; its smoother setting lives on inside `lane` | `save/lattice-strong-smooth-2026-12-13` |
| path `lattice_rs_smooth` (with `lattice_moves:=` and its generator) | sway 0.021 lot / 0.114 Univ. | twice the base's sway on University; no win offline either ([scores](controllers.md#smooth-moves-a-trial-14-nov)) | `save/lattice-strong-smooth-2026-12-13` |
| behaviour `on_per_kind` (`things_tracker:=per_kind`) | sway 0.025 lot / 0.056 Univ., every leg (`on`: 0.021 / 0.057) | within the noise of `on`: no gain shown; the motion model per kind went with it | `save/things-per-kind-2026-12-13` |
| kerbs `patchwork` (`ground:=patchwork`, Patchwork++'s idea) | sway 0.021 lot / 0.070 Univ. (`on`: 0.021 / 0.057); push in a turn 1.63 | sways more than `on`; the ground-by-patch code went with it | `save/patchwork-2026-12-13` |
| path `lane_lanelet2` | 6/7 legs, sway 0.023 lot / 0.100 Univ. (base 0.021 / 0.057); 3 runs: 17/21 legs, 0.020 / 0.070 | fewer legs and more sway on University, twice; our lane map replaced it. The Lanelet2 reader and `lane_graph:=lanelet2` stay: the map tiles' lanes and `lanes_from:=tiles` use them | `save/lane-lanelet2-2026-12-13` |
| pose `kiss_ekf` (`aav_kiss_icp`, the `kiss` environment) | never ran on 2 Dec (it needed its own environment); 1 Nov: no clear win in `ekf_local` (0.30-1.27 against 0.44-1.91 m per 100 m) | never won; KISS-SLAM keeps KISS-ICP offline for `map-drive` | `save/kiss-ekf-2026-12-13` |
| pose `kinematic_ekf` (`aav_kinematic_icp`, `odom_lidar:=`) | sway 0.020 lot / 0.062 Univ., every leg (base 0.021 / 0.057) | no gain over the EKF it fed | `save/kinematic-ekf-2026-12-13` |
| path `diffusion` (`aav_diffusion_planner`, `aav_diffusion_rs`, the `diffusion` Pixi task) | 7/7 legs, sway 0.020 lot / 0.081 Univ. (base 0.021 / 0.057) | never beat the base | `save/diffusion-2026-12-13` |

## Where things are

| Item | Where |
|---|---|
| The file | `ros/bringup/aav_description/config/stacks.yaml` |
| The code (no ROS) | `aav_description.stacks`: `load`, `switches`, `resolve`, `describe` |
| Its tests | `ros/bringup/aav_description/test/test_stacks.py`: every switch real, `ours` reverses, a hand-set switch wins; `aav_bringup/test/test_sim_launch.py`: ours by default, `best` is the champions, `stock` refused, a hand-set switch wins |
| The launch | `sim.launch.py stack:=` |
| The designs | [one shape](designs/2026-11-13_one-shape.md), "The league"; [the whole car](designs/2026-11-14_the-whole-car.md), step 7; the first trials |

Not yet: `stack:=` on `car.launch.py`, and `pixi run measure league` (re-score every
challenger and propose a swap).

Latest scores: [13 Dec, the MPC against MPPI](league-results-2026-12-13.md).
