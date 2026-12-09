# Trials: a challenger beside the champion

A **trial** is a new algorithm that runs **beside** today's default, chosen at launch, and
is **scored on the same routes**. It becomes the default only once it wins (Ben, 29 Oct).

**The current list of areas, champions and challengers, and how they are scored, is
[The league](league.md).** This page keeps the commands and the fair-scoring rules for
localizers.

| You want | Go to |
|---|---|
| Which algorithm leads each area, and its challengers | [The league](league.md) |
| The latest scores (2 Dec) | [League results, 2 Dec](league-results-2026-12-02.md) |
| Every trial's dated results (29 Oct-15 Nov, most in Gazebo inside Nav2) | [The trials' log](history/trials-log.md) |
| The followers | [MPPI that knows the lag](mppi-lag.md), [the one MPC](../ros/drivers/aav_mpc_lag/README.md) |
| The first design | [`designs/2026-10-29_trials.md`](designs/2026-10-29_trials.md) |

## Run it

```bash
pixi run sim world:=test_lot tracker:=mpc_lag_rs                # watch the one MPC
pixi run sim world:=test_lot amcl:=true                         # AMCL beside the EKF
pixi run measure controllers --trackers mppi_lag mpc_lag_rs --runs 3
pixi run measure controllers --amcl                              # score AMCL too
pixi run ndt-map drive                                          # NDT's map, once (~6 min)
pixi run measure controllers --amcl --ndt                        # score NDT beside AMCL
pixi run measure controllers --ndt-ekf --runs 3 --tours lot      # NDT into the global EKF
pixi run sim-check --lidar-obstacle --voxels                     # the cubes stop for a post?
pixi run measure controllers --voxels --tours lot                 # the lot tour on cubes
pixi install --locked -e kiss                                   # KISS-ICP, once
pixi run measure controllers --kiss-icp --tours lot --controllers mppi   # its drift vs ekf_local
pixi run measure controllers --kiss-ekf --tours lot --controllers mppi   # ekf_local with its twist
pixi run sim-check --kiss-ekf                                   # the road world, kiss_ekf:=true
```

| Localizer trial | Scored against | Switch |
|---|---|---|
| AMCL (ours in Rust, `aav_amcl_rs`) | the global EKF | `amcl:=true` |
| NDT on a saved lidar map | the global EKF, and AMCL | `ndt:=true` (after `pixi run ndt-map drive`) |
| NDT's pose into the global EKF | the global EKF on GPS alone | `ndt_ekf:=true` (`pose:=ndt_ekf`) |
| KISS-ICP lidar odometry | `ekf_local` (wheels and IMU) | `kiss_icp:=true` (after `pixi install --locked -e kiss`) |
| KISS-ICP's twist into the local EKF | `ekf_local` alone | `kiss_ekf:=true` (`pose:=kiss_ekf`) |
| The lidar as 0.25 m cubes (`aav_voxels`) | the flat scan | `voxels:=true` |

## Scoring a localizer fairly

| Number | Why |
|---|---|
| off: mean, worst; heading worst | each pose against the truth at its own stamp |
| the same on one 10 Hz grid (each pose held until the next) | one that publishes more often isn't scored on more samples |
| time over 1 m off, or no pose yet; the longest stretch | lost, and how long it took to recover |
| NDT: share of clouds that gave a pose; each match's wall-clock time | simulated time can hide a slow match |

## Scoring an odometry fairly (KISS-ICP, ekf_local)

An odometry says only **how far the car moved**, in its own frame. So:

| Number | Why |
|---|---|
| lined up with the truth at its first pose (position and heading) | its frame starts anywhere |
| drift per 100 m driven: the last pose's gap, over the distance | the usual odometry number (KITTI's is a % of distance) |
| worst gap; heading off at the end | a drift that comes back still steered the car wrong |
| per leg, and over the whole tour | short legs flatter it |
| KISS-ICP's match time (wall clock) | simulated time hides a slow match |

The simulated lidar has **no sweep** (one instant per turn), so KISS-ICP's deskew does
nothing there; the car's VLP-16 has a `time` field, and its scans are smeared by the car's
motion.

## Before a winner goes on the car

- The simulator's map is perfect and its GPS noise simple: **AMCL feeds the EKF only after
  it also wins on a bag from the real lot.** On the car, slam_toolbox's map needs aligning
  to the GPS `map` frame first.
- AMCL publishes only after the car moves (`update_min_d`): parked, few samples.
- A follower must also pass the obstacle tours: MPPI reads the costmap, the one MPC keeps
  off things by its barriers.

## The GPS drifts: NDT's gate in the global EKF (6 Dec)

With Ravensim's measured GPS (`sensor_noise:=measured`: a slow drift, about 1 m over
300 s), `ekf_global` sat 1.4-1.8 m off for about 100 s on the campus's route north, while
NDT was right to 5 cm. The real GPS drifts too.

### Why: two steps, from a bag of the run

| Step | Time | What happened |
|---|---|---|
| 1. NDT lost | 77 s | Near the roundabout NDT's score per point sits at 1.4-1.5, on the campus floor (1.5). Its fits were still right to 2 cm, but under the floor: LOST, 153 restarts. `ekf_global` had only the GPS, and followed its drift 1.1 m off |
| 2. NDT refused | 35 s | NDT came back right, 1.1 m from the filter. The filter, on the GPS alone, said it was sure to 0.19 m (it takes the GPS's drift as white noise and averages it away): 6 sigma, so the 5-sigma gate refused every fit (311 of 311) until the GPS drifted back |

The GPS was never refused (its gate is 10 sigma, its own sigma 1.04 m).
Tool: `gate_check.py` (in the run folder, below) puts each NDT fit and GPS position
against the filter's output and covariance, as robot_localization's gate does.

### The challengers

| Switch | Changes | Aims at |
|---|---|---|
| `ndt_gate:=wide` | NDT refused only past 20 sigma, not 5 (`ekf_global_ndt_wide.yaml`). NDT's own checks still hold back a poor fit | step 2 |
| `ndt_min_score:=1.3` | NDT's poor-fit floor on the campus, 1.3, not 1.5 | step 1 |
| both | | steps 1 and 2 |
| `pose_source:=ndt` | NDT leads, the GPS checks (TODO 210): the GPS kept out while NDT is trusted | both, in part |

### Scores (9 Dec)

Route north, the first 4 goals, `pixi run virtualcars mppi_lag --no-cameras --loop`, one
car at a time. Three seed sets for the measured GPS and IMU (the car file's component
seeds: 12/11, 22/21, 32/31), the same for every variant; plain on the first. Errors
against Ravensim's truth.

**The mean of each variant**

| Variant | Profile | Runs | EKF mean (cm) | EKF p95 (cm) | EKF max (cm) | EKF over 1 m (s) | NDT LOST (s) | 4 goals (s) |
|---|---|---|---|---|---|---|---|---|
| default | measured | 3 | 35 | 130 | 183 | 64 | 54 | 272, one STUCK |
| `ndt_gate:=wide` | measured | 3 | 20 | 108 | 187 | 25 | 47 | 262 |
| `ndt_min_score:=1.3` | measured | 3 | 18 | 62 | 184 | 31 | 19 | 270 |
| both | measured | 3 | **8** | **50** | 182 | **6** | 18 | **248** |
| default | plain | 1 | 4 | 16 | 40 | 0 | 28 | 243 |
| `ndt_gate:=wide` | plain | 1 | 4 | 14 | 38 | 0 | 28 | 242 |
| `ndt_min_score:=1.3` | plain | 1 | 4 | 8 | 31 | 0 | 13 | 241 |
| both | plain | 1 | 3 | 8 | 35 | 0 | 13 | 241 |

**Each measured run**: EKF over 1 m (s) / NDT LOST (s) / NDT fits refused while the EKF
was over 1 m off

| Seeds | default | wide | floor 1.3 | both |
|---|---|---|---|---|
| 12/11 | 97 / 86 / 172 of 172 | 74 / 84 / 0 of 1 | 94 / 33 / 643 of 643 | 18 / 29 / 0 of 1 |
| 22/21 | 94 / 48 / 886 of 887, then STUCK | 1 / 28 / none | 0 / 12 / none | 0 / 12 / none |
| 32/31 | 0 / 29 / none | 0 / 29 / none | 0 / 13 / none | 0 / 13 / none |

NDT itself stayed right in every run (mean 2.6-3.0 cm, p95 5.1-5.4 cm), the lower floor
too: it let no poor fit through. No watchdog or geofence event after the start, except
the default's STUCK run.

### What the scores say

- **The cause holds.** In both default runs that went over 1 m, NDT was LOST first (86 s,
  48 s), then every NDT fit was refused by the 5-sigma gate while the EKF was over 1 m off
  (172 of 172, 886 of 887). The GPS was never refused.
- **Each switch mends one step.** `wide` ends the refusals (0 in every run), but on seeds
  12/11 NDT is still LOST 84 s, so the EKF still follows the GPS (74 s over 1 m). The
  floor cuts LOST time to a third, but on 12/11 the gate then refuses the fits it gets
  back (643 of 643).
- **Both together** leave 18 s over 1 m in one run of three (NDT still LOST 29 s at the
  roundabout), against 64 s on average for the default.
- **The default's STUCK run** (22/21): with the EKF 1.4 m off at the roundabout the
  planner found the car "doesn't fit at the start", goal 4 aborted, and the car stayed
  held. Neither challenger got stuck.
- **Plain** is no worse with either; the floor makes it better (p95 16 to 8 cm).

### Recommendation (for Ben; nothing changed yet)

| Choice | Why |
|---|---|
| Make **both** the default in Ravensim: `ndt_gate:=wide` and the campus floor at 1.3 | best on every measured seed, plain not worse |
| Before the car takes the wide gate | check it on a real campus bag: 20 sigma also lets a wrong NDT fit in, held back only by NDT's own checks (its floor, convergence, the 0.5 m jump limit) |
| Next, if the 18 s matters | NDT still goes LOST at the roundabout on seeds 12/11 (29 s). `pose_source:=ndt` (TODO 210) was not scored here |

Runs, tools and bags: `~/aav-tests/2026-12-gps-drift/score-9dec/` (`OPEN-ME.md` one up).

## On the car: the diffusion planner's trial

Car day's step A12 ([the order](car-day.md#the-order)), moved here on 3 Dec.

Ben, 7 Nov: "We want diffusion." Allowed on the car in 0.3 as a **trial**: low speed,
behind the guard and the locks. **Not run yet.** Its own day, after A11 and after
the lattice has driven the same goals on the ground ([4f](tests.md#4f-reversing-and-the-u-turn)).

**Who:** the safety driver, the e-stop person, the laptop person, the approver.
**How long:** 90 min. 🔒 A10 passed; 4.23-4.26 passed with the lattice.

#### What holds it

| Layer | What | Changed for the trial? |
|---|---|---|
| The switch | `diffusion_trial:=true`; without it `planner:=diffusion` is **refused** on the car | new |
| The speed | **0.5 m/s at most** for ego, navigation and the geofence; `max_speed:=` above 0.5 is **refused** | new |
| The guard | G1-G8 on every path the model draws; the lattice's path if none passes, or after 150 ms | no |
| Below it | `mppi_lag`, the stop zone (front and back), twist_mux's locks, ego, the geofence, the watchdog, the spine | **no** |
| A person | the joystick or keyboard outranks navigation; the Kar-Tech stop | no |

Why 0.5 m/s: walking pace, the car's reverse limit; it stops in about 0.2 m.

#### Before: the Orin's timing (no driving)

| # | Do (on the Orin) | You should see | If not |
|---|---|---|---|
| 1 | Copy `models/diffusion/planner.onnx` (and `planner_fp16.onnx`) from the laptop into `~/aav-jazzy/aav/models/diffusion/` | the files there | `pixi run diffusion train` on the laptop first |
| 2 | Make the model's Python (below): NVIDIA's ONNX Runtime, which sees JetPack's TensorRT | `~/ort-venv/bin/python -c "import onnxruntime as o; print(o.get_available_providers())"` lists `TensorrtExecutionProvider` | no internet, or it fails: no trial today (the car kit has no ONNX Runtime) |
| 3 | The CPU: `cd ~/aav-jazzy/aav && ~/ort-venv/bin/python ros/drivers/aav_diffusion_planner/training/measure.py` | a table: crop, model, guard, total against 2, 50, 10, 100 ms | write the table down |
| 4 | The GPU: the same with `--provider TensorrtExecutionProvider` | the first start builds TensorRT's engine (minutes) into `models/diffusion/engines/`, where the node finds it; then the table, `ran on TensorrtExecutionProvider` | `ran on CPUExecutionProvider`: no GPU in that ONNX Runtime; try `--provider CUDAExecutionProvider` |
| 5 | Pick: the total's 95th percentile under 100 ms, and the worst under 150 | write down the engine; the Python is `~/ort-venv/bin/python` | over 150 on every engine: **no trial**; every plan would be the lattice's anyway |

The model's Python, once (needs internet; the index is NVIDIA's Jetson AI Lab, as for
[car day 4d](car-day.md#4d-rf-detrs-tensorrt-engine)):

```bash
python3 -m venv --system-site-packages ~/ort-venv
~/ort-venv/bin/pip install numpy onnxruntime-gpu --index-url https://pypi.jetson-ai-lab.io/jp6/cu126
```

(JetPack 7.2 after the reflash: that index's `jp7` folder, if NVIDIA has one; check first.)

#### On stands

| ☐ | Before |
|---|---|
| ☐ | all four wheels off the ground; the e-stop person ready |
| ☐ | the Orin's timing above done; the engine written down |

| Where | Run |
|---|---|
| the Orin | `~/aav-jazzy/aav.sh ros2 launch aav_bringup car.launch.py machine:=orin diffusion_trial:=true stands:=true diffusion_provider:=<engine> diffusion_python:=$HOME/ort-venv/bin/python` |
| the laptop | `pixi run hud`; `ros2 topic echo /drivers/nav/diffusion/status` |

| # | Test | Expect | If not |
|---|---|---|---|
| D.1 | The same command **without** `diffusion_trial:=true` but with `planner:=diffusion` | refused at once: "a trial: on the car only with diffusion_trial:=true" | it starts: **stop**, no trial |
| D.2 | With `max_speed:=0.8` | refused: "at most 0.5 m/s" | it starts: **stop**, no trial |
| D.3 | The launch log | within a minute: `diffusion_planner: 16 samples, budget 150 ms, ... worker up` | `the lattice plans alone`: every plan the lattice's (the trial proves nothing): fix the model or Python |
| D.4 | A goal 10 m ahead (a click on the developer window's map) | the wheels turn forward, never over 0.5 m/s (the HUD) | faster: **e-stop** |
| D.5 | `status` while it plans | `source: model` or `lattice`, and why; `model_and_guard_ms` under 150 | every plan `late`: the engine is too slow |
| D.6 | The HUD's e-stop, then the joystick's trigger | brakes at once; the person drives | |

#### On the ground

| ☐ | Before |
|---|---|
| ☐ | the stands passed (D.1-D.6) |
| ☐ | an empty lot, cones for a 14 m lane; the safety driver in the seat; the e-stop person beside it, the Kar-Tech stop in hand; a person on the joystick |
| ☐ | recording: `tools/record.sh --lidar diffusion` |

`✍ Signed (approver): ________ at __:__`

| # | Test | Expect | If not |
|---|---|---|---|
| D.7 | A goal 15 m straight ahead | it drives there at walking pace; `status` says how many plans came from the model | swerves or stops short: Kar-Tech stop, write down `status` |
| D.8 | A goal round one cone | it drives round it, no cone touched | |
| D.9 | The U-turn: a goal behind the car in the cone lane (4.26) | forward, back, forward; never over 0.5 m/s; no cone touched | |
| D.10 | The same goals with the lattice (no `diffusion_trial`) | the times, to compare | |

**Stop point:** D.1-D.3 pass on stands, or no trial. Any cone touched: stop, and the
record goes to the team before another run.
