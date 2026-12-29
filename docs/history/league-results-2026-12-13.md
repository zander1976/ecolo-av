# League scores, 13 Dec: the MPC against MPPI

Ben, 13 Dec: "ideally we want safe mpc ... (can we get them equal)": the MPC keeps out of
circles round things, MPPI doesn't. His rule: **the MPC becomes the default follower when its sway on the
lot is within 10 % of MPPI's and it reaches every leg** on the same tours.

> **The short version**
> - On the car's stack the MPC was **already calmer** on the lot and University Drive.
>   The campus was the gap: 0.106 against MPPI's 0.090.
> - One knob closed it: the sideways jerk's weight, **0.03 → 0.1** (`config/mpc.yaml`).
> - Confirmed, 3 runs: lot **0.021** (MPPI 0.038), University **0.038** (0.069),
>   campus **0.093** (0.090, within the noise). **30 of 30 legs.**
> - **Decision: the MPC is the default follower** (`stacks.yaml` champion, ours' and the
>   car's pick, `vehicle.DEFAULT_TRACKER`). MPPI stays a challenger. Untested on the car.
> - The safety filter now runs in shadow on a switch (`safety_filter:=shadow`): 2 % of
>   commands it would have trimmed.

How the league works: [league](../league.md). The day before: [12 Dec](league-results-2026-12-12.md).
History docs keep the old names (`mppi_lag` is `mppi`, `mpc_lag_rs` is `mpc`).

## How it was run

| Item | Value |
|---|---|
| Branch | `mpc-league` (from `next-13dec`) |
| Stack | the car's: `--launch stack:=car` (= ours' picks: the lane planner, the road ahead and things, the kerbs, `ekf_lane`) |
| Tours | `lot` (4 legs), `university` (3), `campus` (3), with `--reversing` |
| Where | Ben's MacBook, Ravensim headless, ROS domain 157, one sim at a time |
| Results | `~/aav-tests/2026-12-13-mpc/<run>/` (not in git) |
| Sway | m/s² RMS, lower is better (`drive_metrics.sway`, unchanged) |

```sh
pixi run measure controllers --trackers mppi mpc --tours lot university campus \
  --reversing --runs 3 --domain 157 --launch stack:=car
```

## The baseline (3 runs each)

| Tour | Follower | Legs | Sway | Left-right /100 m | Steering (rad/s) | Off the path, mean (m) | Time (s) |
|---|---|---|---|---|---|---|---|
| lot | MPPI | 12/12 | 0.038 | 45.3 | 0.491 | 0.25 | 522 |
| lot | MPC | 12/12 | **0.022** | **4.5** | **0.196** | 0.22 | 522 |
| University | MPPI | 9/9 | 0.069 | 13.2 | 0.312 | 0.17 | 600 |
| University | MPC | 9/9 | **0.046** | **0.8** | **0.104** | 0.19 | 557 |
| campus | MPPI | 9/9 | **0.090** | 12.0 | 0.322 | 0.34 | 1037 |
| campus | MPC | 9/9 | 0.106 | 7.8 | 0.166 | 0.34 | 925 |

- **The lot was not the gap any more.** On 3 Dec (the old defaults, `stack:=best`) the MPC
  swayed 0.028 against MPPI's 0.016. On the car's stack MPPI sways more (0.038) and the
  MPC less (0.022): the lane planner's smoother and the trajectory suit the MPC.
- **The campus was.** The MPC drove faster (1.71 against 1.54 m/s) and swung through
  S-shaped turns at 2-2.5 m/s, where MPPI drove straighter. Its spread: 0.108 ± 0.004
  against MPPI's 0.097 ± 0.008 (mean of each run's legs).

## Tuning (2 runs each, all three tours)

The sideways jerk's cost grows with v⁴, so it calms fast roads and leaves the lot's
1 m/s alone. One knob, two values:

| `lateral_jerk` | Legs | Lot | University | Campus | Campus: in the lane | Verdict |
|---|---|---|---|---|---|---|
| 0.03 (baseline, 3 runs) | 30/30 | 0.022 | 0.046 | 0.106 | 19-97 % | the gap |
| **0.1** | 20/20 | 0.021 | 0.038 | 0.093 | 91-97 % | **picked** |
| 0.3 | 20/20 | 0.017 | 0.033 | 0.086 | 56-100 % | calmest, but over the centre line 20-38 % on three of its four road legs, once 3 % past the kerb |

"In the lane": `tools/lane_score.py` on the campus's two road legs (the lot has no lane
map). MPPI's, baseline: 82-100 %. 0.3 sways least but drifts in its lane; 0.1 keeps its
lane best of all.

Not tried: `r_rate`, `q` e_y, `smooth_window`, the horizon. The lot needed nothing, and
the campus's gap closed with the first knob.

## The confirm runs (3 runs, `lateral_jerk` 0.1)

| Tour | MPPI (baseline) | MPC 0.1 | Within 10 %? | Legs |
|---|---|---|---|---|
| lot | 0.038 | **0.021** | yes: 45 % less | 12/12 |
| University | 0.069 | **0.038** | yes: 45 % less | 9/9 |
| campus | 0.090 | 0.093 | yes: 3 % more (each run's mean: 0.096 ± 0.008 against 0.097 ± 0.008) | 9/9 |

| Campus, MPC 0.1 | Value |
|---|---|
| Off the path, mean | 0.33 m (MPPI 0.34) |
| In the lane, the road legs | 83-100 % (MPPI 82-100 %) |
| Left-right changes /100 m | 7.2 (MPPI 12.0) |
| Steering work | 0.148 rad/s (MPPI 0.322) |

## The cone course and the parked car

| Test | Command | Result |
|---|---|---|
| The S-course on lot P5 | `pixi run course s-course --follower mpc` | **PASSED**: 5 of 5 gates in order, no cone touched (closest 2.46 m), stayed in the area, stopped 0.9 m short of the end; 113 s, 143 m |
| The parked car, MPC | `pixi run sim-check --parked-car-only --tracker mpc` | run 1 **FAIL**: the camera never named it a vehicle (only "unknown"); it still went round and reached the goal, 1.66 m clear, 0.87 m/s at the slowest beside it. Run 2 **PASS**: named 13.7 m away, round it, 1.21 m clear, 0.73 m/s |
| The parked car, MPPI | the same, `--tracker mppi` | **PASS**: named 14.5 m away, round it, 3.60 m clear, stopped beside it (0.00 m/s) |

The one fail was the camera's naming, not the drive: both MPC runs kept well over the
0.3 m it asks. But the MPC passes nearer (1.2-1.7 m against 3.6 m) and doesn't stop
beside the car: MPPI reads the costmap itself; the MPC follows the planner's path round
it and keeps out of a circle round each thing the lidar sees.

## How the MPC avoids (13 Dec)

Ben asked why the MPC passed the parked car at 1.66 m when MPPI kept 3.60 m.

| Question | Found |
|---|---|
| The path smoothing cutting the costmap's room? | no: the ±2 m smoothing moves a lane pass's middle under 0.1 m |
| Kerbs in the planner's costmap? | **no**, only the local one: now the global costmap's `kerb_layer` too (with `plan_around`) |
| The replan time with the MPC | the first plan round the parked car 5.2-9.9 s after the lidar had it, 17.8 m away (a replan each second) |
| Why nearer | the plans kept only 0.24-0.43 m off the car's true body (the lidar sees its near faces): the planner's pass clearance went 0.5 → 1.0 m. And each thing was a circle as wide as it was long, wider than the pass, so the MPC fought the plan and stood behind the car (2 of 3 runs) |

The fix (Ben's choice, 13 Dec): no costmap in the MPC; each thing a **pill by its
kind** (`aav_mpc`'s `pill.rs`).

| `sim-check --parked-car-only --tracker mpc` | Went past | Clear | Barrier stops |
|---|---|---|---|
| circles, 3 runs | 1 of 3 (2 stood) | 1.08-1.31 m | 1,709 of 3,386 ticks (run 3) |
| **pills**, 2 runs (14 Dec) | **2 of 2** | 1.41 m, 2.60 m | 19 of 1,224; 0 of 1,486 |

## The safety filter in shadow

New switch: `sim.launch.py safety_filter:=shadow` (default `off`). The filter runs beside
navigation and publishes only what it would send (`/safety/filter/shadow/nav/cmd_vel`,
`/safety/filter/status`); nothing drives from it. Its car numbers come from vehicle.yaml.
One run of each tour with the MPC, the bag scored by its report tool (`safety_filter_report.py`, removed with the filter on 15 Dec; git tag `save/safety-filter-2026-12-15`):

| Commands judged | Would have trimmed | Why | Closest call (`h_speed`) |
|---|---|---|---|
| 13,263 (nav) | **2 %** | the stopping rule 188, no fresh road ahead 36, the steering 1 | -0.045 m (once 4.5 cm nearer the road ahead's end than its stopping rule allows) |

- The lane rules never acted: the car's stack gives the behaviour planner no lane map,
  so the road ahead has no lane edges for the filter.
- Its stops table means little in shadow: the car never took the stops it called.
- My test load overlapped one University leg (6 missed ticks, the stop zone 3 times):
  that leg's commands are in the count.

## The decision

**By Ben's rule, the MPC wins**: the lot's sway 45 % below MPPI's, every leg, and no tour
worse beyond the noise. Swapped on 13 Dec:

| Where | Change |
|---|---|
| `stacks.yaml` | `steer` champion `mpc`; ours' (and so the car's) pick `mpc`; MPPI a challenger |
| `vehicle.py` | `DEFAULT_TRACKER = 'mpc'` (the sim's fallback, navigation's default, the car's one follower) |
| `config/cars/` | the real car's follower slot `mpc`; the virtual car's default `mpc` |
| `config/mpc.yaml` | `lateral_jerk: 0.1` (the crate's default stays 0.03: its path bounds at 2-3 m/s are set for it) |
| The sensor watchdog | watches the MPC's node and status (`node_mpc`, `status_mpc`, warn only), as it did MPPI's |

The car still needs its own win, on the Orin ([league](league-2026-12.md#how-a-challenger-wins)).
`tracker:=mppi` brings MPPI back in the simulator.

## What went wrong, or was odd

| What | Runs | Why |
|---|---|---|
| "The geofence held the car: LOST" at a leg | 4 baseline (2 MPPI, 2 MPC), 4 C1, 2 C2, 0 confirm | both followers alike; every leg still reached |
| The stop zone stopped the car | 2 legs each in C1, C2 and the confirm | short stops; every leg reached |
| One shadow-run leg slowed | the shadow run, University | the launch tests ran beside it (my fault) |
| The parked car not named a vehicle | 1 of 2 MPC runs (MPPI's 1 of 1 named it) | the camera's naming; the drive kept 1.66 m clear and reached the goal |
