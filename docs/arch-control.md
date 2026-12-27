# RavenControl: how to move

**Its job:** follow the plan, and turn every driver's command into one Ackermann command
for the car: a speed and a steering angle, inside the car's limits.

One of the nine parts ([How it fits](how-it-fits.md#the-parts-by-name)). Folder:
`ros/control/`.

## The picture

```text
 /plan, /world/trajectory, /world/things (RavenPlan, RavenPerception)
        │
 follower: the MPC (the only one) ──▶ /cmd_vel_nav, /drivers/nav/follower/car_cmd
        │
 command limiter (aav_smoother) ──▶ stop zone ──▶ /drivers/nav/cmd_vel
        │                          (RavenSafety)
        ▼
 twist_mux (RavenSafety): the highest-priority driver ──▶ /control/cmd_vel
        │
 ego: THE COMMAND POINT ──▶ /ego/actuator_cmd (AckermannDriveStamped)
        │   bicycle model, limits, 0.3 s timeout, the car's lags
        ▼
 output mux (RavenSafety) ──▶ the one backend: RavenSpine or RavenBody
```

**ego is the command point.** Every command goes into ego, and only ego's command goes out
to the car. It is the only node that knows the car is a car. Below ego sits either the
real car or a virtual one: [The real car = the virtual car](arch-real-and-virtual.md).

## Topics in and out

| In | From |
|---|---|
| `/plan`, `/world/trajectory`, `/world/road_ahead` | [RavenPlan](arch-plan.md) |
| `/world/things`, `/safety/ghost/marker` | [RavenPerception](arch-perception.md), the ghost: the MPC keeps out of their pills |
| `/localization/odom/local`, `/vehicle/odom` | [RavenPose](arch-pose.md), the car |
| `/control/cmd_vel` | twist_mux, for ego |
| `/drivers/<driver>/car_cmd` | the car-command challengers, for ego |
| `/safety/estop` | everyone with a red button |

| Out | Read by |
|---|---|
| `/cmd_vel_nav`, `/drivers/nav/follower/car_cmd` | the command limiter |
| `/control/cmd_vel_smoothed`, `/control/car_cmd_smoothed` | the stop zone |
| `/drivers/nav/track/status` | the watchdog, screens |
| `/ego/actuator_cmd` | the output mux, the watchdog, screens |
| `/ego/trace`, `/ego/stop_point`, `/ego/plan_ahead`, `/ego/ahead` | screens: the trajectory line |

## Packages

| Package | Language | Does |
|---|---|---|
| `aav_mpc` | Rust | the one MPC: the car's lags, follow-smoothing, the sideways jerk's cost, barriers round things ([README](../ros/control/aav_mpc/README.md)) |
| `aav_smoother` | Rust | the command limiter ([Our smoother](own-smoother.md)) |
| `aav_ego` | Rust (+ Python yardstick) | ego and `look_ahead`; the car model (Ackermann, lags) |

## The three smoothers

| Plain name | Where |
|---|---|
| **Path rounding** (plan smoothing) | the planner, in [RavenPlan](arch-plan.md) |
| **Follow-smoothing** (MPC reference smoothing) | the MPC: the path averaged over ±2 m before it is followed |
| **Command limiter** (`aav_smoother`) | after the follower: speed, acceleration, the steering's rate |

## Defaults and challengers

| Level | Default | Challenger | Where it stands |
|---|---|---|---|
| Follower | the MPC (`tracker:=mpc`, since 13 Dec) | none: MPPI removed 15 Dec, git tag `save/mppi-2026-12-15` | MPC sway 0.021 lot / 0.038 University against MPPI's 0.038 / 0.069; half the CPU ([13 Dec](league-results-2026-12-13.md)) |
| Command limiter | ours | none | the only one |
| ego | Rust | none | the Python removed 20 Nov |
| Joystick to ego | twist (`teleop_twist_joy`) | `joy_teleop:=ackermann` | untested on the car |
| Navigation to ego | twist | `car_command:=true` (the steering angle beside the twist) | a challenger |

## What is tested

| What | How | Status |
|---|---|---|
| The MPC, the limiter, ego | `cargo test` in each package | [[works]] |
| Followers on the same routes | `pixi run measure controllers --trackers mpc --runs 3` | [[works]] in Ravensim, 30 of 30 legs |
| ego's timeout and e-stop | `pixi run bench-check` | [[works]] on the bench |
| The stop point ego predicts | `pixi run sim-check --stop-point` | [[works]] in Ravensim |
| On the car | the MPC at walking pace | [[untested]] |

## Read more

[Learn: control](learn-control.md) · [Control, explained](control-explained.md) ·
[The car model](car-model.md) · [Controllers](controllers.md) · [MPPI, removed](mppi.md)
