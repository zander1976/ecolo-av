# Controllers: which loop, where, and why

Four loops turn a path into motion. Each one is simple, and each sits as near to the motor
as it can.

```text
 ORIN
   planner        1 Hz    a path to the goal
     ▼
   the one MPC   20 Hz    speed and turn, along the path
     ▼
   ego           50 Hz    a speed and a steering angle, inside the car's limits
     │
     ▼
 MOTOR PI (the bridge), then the ESP32
   speed loop    50 Hz    throttle or brake
     ▼
 THE STEERING'S OWN CONTROLLER (a Jrk G2)
   position PID           turns the wheels to the angle
```

**The rule:** the inner loops are fast and simple. The outer one can change without touching
them. The ideas, from zero: [Learn: control](learn-control.md).

## What runs

| Loop | What it is | On the car today |
|---|---|---|
| Follow the path | **the one MPC** (`aav_mpc`, Rust) | in the car's software; never driven there |
| Speed and brake | the bridge's **open loop**: ego's speed becomes a throttle, and it brakes while the car is too fast | yes, with a person driving |
| Speed and brake, next | **feed-forward + PI** on the wheel speed (`speed_loop.mode: pi`) | written and tested in the simulator; waits for a test on the ground |
| Steering angle | the position PID inside the steering actuator | yes; its settings are for the hardware lead to confirm |
| Drive to one GPS point | pure pursuit (`aav_drive_to_point`): steer at a point ahead | in the simulator |

## Follow the path: the one MPC

MPC means *model predictive control*. Twenty times a second it:

1. imagines the next few seconds with a model of the car;
2. finds the steering and speed that stay closest to the path, inside the limits;
3. sends the first step, and does it all again.

| What it knows | So |
|---|---|
| the throttle, brake and steering all act late | it acts early |
| the steering's angle and how fast it turns | it never asks for what the car can't do |
| the curve ahead | it slows and turns in time |
| the things near the path | it keeps out of a circle round each |
| the path is a little jagged | it follows the path averaged over 2 m each way |

It drives backwards too. Its numbers are in `ros/control/aav_mpc/config/mpc.yaml`; how it
works inside: [its README](../ros/control/aav_mpc/README.md).

**Its scores** (our simulator, 13 Dec, 3 runs): 30 of 30 legs; sway 0.021 on the lot, 0.038
on University Drive, 0.093 on the campus ([the page](history/league-results-2026-12-13.md)).

## Speed and brake

### Open loop: what the car does today

```text
 ego's speed ──► ÷ full-throttle speed ──► throttle
 the car faster than asked? ─────────────► brake
```

It needs no sensor, which is why it was first. It can't know about a hill, a flat battery
or a heavy driver.

### Feed-forward + PI: the next one

```text
 the acceleration we want ──► the car's model ──┐
                                                ▼
 the speed we want ──►(+)──► PI ──────────────►(+)──► throttle or brake ──► car
                      ▲ -                                                    │
                      └──────────────── wheel speed ◄────────────────────────┘
```

| | |
|---|---|
| The good | the model acts **at once**; the PI only tidies up what the model got wrong |
| The bad | it is as good as the model, so the car must be measured first |
| The stop | eases the brake near zero, then holds it, so nobody nods |
| Never | on stands with a still speed sensor: it would push harder and harder |

The choice and its order: [the control plan](designs/2026-10-27_control-plan.md).

The virtual car already drives with it (`esp32_loop:=pi`).

### On the CAN spine, later

`spine-core` (the firmware's logic) has a PI on the wheel speed. It overshoots by about
14-18 % and takes about 13 s to settle: a known weak point, waiting for the car's real
numbers ([the car as a linear model](vehicle-model.md)).

## The steering's own controller

The Jrk G2 is a small motor driver. You give it a position; it reads the steering sensor
and turns the motor until it is there. We tune it, we don't replace it. It is about 10 times
faster than the path loop, so the MPC sees it as a short delay.

## The numbers are guesses until the car is measured

| Measure it with | Page |
|---|---|
| a tape, a scale, a stopwatch | [Measure the car](measure-the-car.md) |
| the actuator tests, on stands, then on the ground | [Actuator tests](actuator-tests.md) |

`pixi run python3 tools/vehicle_model.py --set ...` then redoes the maths.

## Where it is in the code

| What | Where |
|---|---|
| The MPC | `ros/control/aav_mpc` (the maths: `crates/mpc-core`) |
| ego: the bicycle model and the limits | `ros/control/aav_ego` |
| The bridge's speed loops | `ros/spine/aav_legacy/crates/legacy-bridge` (`open`, `speed`) |
| The firmware's speed loop | `firmware/spine/crates/spine-core/src/speed_loop.rs` |
| Drive to a point | `ros/inputs/aav_drive_to_point` |
| The planner | `ros/plan/aav_planner` ([Our planner](own-planner.md)) |

## Where the ideas came from

| Idea | From |
|---|---|
| Feed-forward + PI | our own plan, 27 Oct; Autoware does the same |
| The smooth stop | Autoware's design (Apache-2.0); our own code |
| MPC for the steering | Autoware's design; our own code |
| Pure pursuit | Coulter, CMU-RI-TR-92-01, 1992 |
| PI and feedback | Åström and Murray, *Feedback Systems* (2nd ed., 2021) |

The other controllers we compared (pure pursuit, Stanley, LQR and MPPI as path followers;
LQI for speed), each with its good, its bad and its papers:
[Controllers, December](history/controllers-2026-12.md).
