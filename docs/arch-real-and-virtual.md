# The real car = the virtual car

One stack, two bodies. Above `ego` the real car and a virtual car run **the same code on
the same topics**. Only what sits below `ego` changes.

## The picture

```text
          THE REAL CAR                                  A VIRTUAL CAR
 ┌───────────────────────────────┐            ┌───────────────────────────────┐
 │ RavenPerception · RavenPose   │            │ RavenPerception · RavenPose   │
 │ RavenWorld · RavenPlan        │    same    │ RavenWorld · RavenPlan        │
 │ RavenControl · RavenSafety    │ ◀────────▶ │ RavenControl · RavenSafety    │
 │              ego              │    code    │              ego              │
 └───────┬───────────────▲───────┘            └───────┬───────────────▲───────┘
         │ /control/car/ │ /sensors/*                 │ /control/sim/ │ /sensors/*
         │ actuator_cmd  │ /vehicle/odom              │ actuator_cmd  │ /vehicle/odom
 ┌───────▼───────────────┴───────┐            ┌───────▼───────────────┴───────┐
 │ RavenSpine + the real sensors │            │ RavenBody: the body kit    │
 │ bridge, ESP32, CAN, motors;   │            │ car model, physics, virtual   │
 │ the world itself is physics   │            │ sensors, the world's map      │
 └───────────────────────────────┘            └───────────────────────────────┘
     real car = ego + RavenSpine                virtual car = ego + RavenBody
```

## The two bodies, side by side

| | The real car | A virtual car |
|---|---|---|
| Below ego | [RavenSpine](arch-spine.md) and the real sensors | [RavenBody](arch-virtual.md) |
| ego's command goes to | `/control/car/actuator_cmd` | `/control/sim/actuator_cmd` |
| The sensors | VLP-16, radar, NEO-M9N GPS, Yahboom IMU, cameras | the same topics, from Ravensim |
| `/system/source` says | REAL | SIM |
| The physics | the world itself | the car model (lags, dead times) in Ravensim |
| Its ROS domain | 42 | 61-80, one per virtual car |
| How to start it | `car.launch.py` (`pixi run car`) | `pixi run virtualcar` |
| Its stack | `stack:=car`, which copies ours (13 Dec) | `stack:=ours` |

The output mux sends ego's command to **one** target only. The sensor mux makes sure the
real car is driven only on REAL data: a virtual car's data can never move the real car
([Sources and targets](sources-and-targets.md)).

## RavenState: a word, not a part

**RavenState** means one vehicle's **belief**: where it thinks it is, how fast, the things
it sees, the map near it, what it has decided, and its health.

| RavenState is | RavenState is not |
|---|---|
| a word for what one car believes | a package, a node or a topic |
| private: it stays in that car's domain | shared: other cars see only its body |
| what the screens show when you open one car | the truth (only RavenBody and the scorers know that) |

## The drop-in rule

Everything is a drop-in replacement (Ben, 5 Nov: "just swap out and test"):

| Rule | So that |
|---|---|
| Ravensim and the real sensors publish the same topics | nothing downstream can tell which one runs |
| Every algorithm for a job publishes the same topics | a new one can take its place |
| `docs/interfaces.yaml` is what they all must match | `pixi run check`, `pixi run drop-in` measure it |
| Tests score every one the same way | a win is a win on the same routes |
| The safety locks are never swapped out | safety never depends on which one runs |

## Read more

[How it fits](how-it-fits.md) · [One world: peers and maps](arch-one-world.md) ·
[The RavenBody design](designs/2026-12-15_raven-body.md) · [Interfaces](interfaces.md)
