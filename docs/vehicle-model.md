# The car as a linear model

Ben, 24 Oct: "Do we have a mathematical model for the car now for the ego? ... a matrix
control thing ... Maybe second order system". Now we do. This page writes the car the
way SYSC 3600 (Systems and Simulation) would: differential equations, Laplace, transfer
functions, state space, poles, step responses and Bode margins.

**New to this, or rusty?** Start with [Learn: state space](learn-state-space.md): the whole
process, from a free-body diagram to a simulator, one step at a time.

!!! note "The short version"
    - **Three parts:** speed (second order, with the spine's PI around it), steering
      (second order), and the path errors (state space, 3 states).
    - **Today's numbers are guesses** from `vehicle.yaml`. The car day's actuator tests
      measure each one; `pixi run python3 tools/vehicle_model.py --set throttle_lag=0.25` redoes it all.
    - **The spine's speed loop is slow:** it settles in about 13 s, and overshoots 15%.
      Delays don't matter to it (62° of phase margin even in the worst case).
    - **The `smooth` profile fixes the overshoot** (TODO 27): a setpoint weight. 0%
      overshoot, settles in 8 s, and holds up when the throttle guess is 5x off. Not
      the default: it waits for the stands ([Tuning the speed loop](#tuning-the-speed-loop)).
    - **The lateral loop is where delays matter:** 52° of phase margin with none, 45°
      with today's 84 ms, 31° with the worst case (259 ms) at 1 m/s.
    - **The simulated car steers as `vehicle.yaml` says:** Ravensim steers to the model's
      angle itself (section 6).
    - **Nothing here drives the car.** It is for tuning, checking, and the report.

[[works]] the maths and its 35 tests: 30 cases in `test_vehicle_model.py`, 5 in
`tools/tests/test_vehicle_model_tool.py` (24 Oct, Ben's Mac; the speed loop's 25 Oct). [[needs-you]] the car day's
numbers.

## The picture

The whole chain, from the set speed and the path to the car:

```text
 SPEED (the spine, every 10 ms)
                     ┌──────────┐ u   ┌────────────┐ u_a ┌──────────────┐  v
 v_set ──►(+)──e────►│ PI       │────►│ throttle   │────►│ the car      │──┬──► speed
           ▲ -       │ kp+ki/s  │     │ 1/(τt s+1) │     │ K/(τv s+1)   │  │
           │         └──────────┘     └────────────┘     └──────────────┘  │
           └──────────────────── wheel speed (a delay) ◄────────────────────┘

 STEERING AND THE PATH (the controller, every 50 ms)
                     ┌──────────┐ δcmd ┌─────────────────────┐ δ  ┌────────────────┐
 path ───►(-)───────►│ pure     │─────►│ Jrk + linkage       │───►│ bicycle        │──┬─► e_y, e_θ
           ▲         │ pursuit K│      │ ωn²/(s²+2ζωn s+ωn²) │    │ θ'=vδ/L, y'=vθ │  │
           │         └──────────┘      └─────────────────────┘    └────────────────┘  │
           └──── camera, detections, the controller's cycle: e^(-sT) ◄────────────────┘
```

## The symbols

| Symbol | Means | Today | From |
|---|---|---|---|
| v | speed along the car | m/s | |
| u | throttle command, 0 to 1 | | the spine |
| u_a | the throttle actually applied | | |
| a_max | acceleration at full throttle | 1.5 m/s² | `max_accel` GUESS |
| d | drag: speed lost per second per m/s | 0.1 /s | `drag` GUESS |
| K = a_max / d | speed that full throttle would hold | 15 m/s | |
| τv = 1 / d | the car's own time constant | 10 s | |
| τt | the throttle's lag | 0.1 s | `throttle_lag` GUESS |
| kp, ki | the spine's PI gains | 0.3, 0.1 | `speed_loop.rs` |
| r | the steering motor's top speed | 0.8 rad/s | `steer_rate` GUESS |
| τm | the motor, as a lag (below) | 0.0625 s | |
| τl | the linkage's lag | 0.1 s | `steer_lag` GUESS |
| ωn, ζ | the steering's natural frequency, damping | 12.6 rad/s, 1.03 | |
| δ | the wheel angle (centre wheel), + left | rad | |
| L | wheelbase | 1.57 m on this page; **measured 1.561 m** (1 Nov, `vehicle.yaml`): the page's numbers were worked with 1.57 | `wheelbase` MEASURED |
| e_y, e_θ | sideways and heading error from the path | m, rad | |
| ld | pure pursuit's lookahead | 1.5 to 4 m | `nav2.yaml` |
| T | a delay | s | |

## 1. Speed

### The differential equations

The throttle reaches its level with a first-order lag:

```text
τt · du_a/dt + u_a = u
```

The car speeds up in proportion to the throttle, and drag slows it in proportion to
its speed:

```text
dv/dt = a_max · u_a − d · v
```

Divide by d. It's the textbook first-order form:

```text
τv · dv/dt + v = K · u_a        τv = 1/d = 10 s,   K = a_max/d = 15 m/s
```

### Laplace and transfer functions

```text
V(s) / U_a(s) = K / (τv s + 1)                    the car
U_a(s) / U(s) = 1 / (τt s + 1)                    the throttle
P(s) = K / ((τv s + 1)(τt s + 1))                 throttle command to speed
```

Poles: s = −1/τv = **−0.1** (the car: slow) and s = −1/τt = **−10** (the throttle: fast).
Alone, the car reaches 63 % of its final speed after τv = 10 s.

### State space

```text
x = [v, u_a]

x' = A x + B u        A = [ −d    a_max ]      B = [  0   ]
                          [  0   −1/τt  ]          [ 1/τt ]
y  = C x              C = [ 1  0 ]
```

### The spine's speed loop around it

`firmware/spine/crates/spine-core/src/speed_loop.rs`, while it uses the throttle:

```text
e = v_set − v
throttle = kp·e + ki·∫e dt          C(s) = kp + ki/s = (kp s + ki)/s
```

The closed loop, T(s) = C P / (1 + C P). Leave out the fast throttle lag first: the
characteristic equation is

```text
s² + (d + a_max·kp) s + a_max·ki = 0
s² + 0.55 s + 0.15 = 0
s = −0.275 ± 0.273j          ωn = 0.39 rad/s,   ζ = 0.71
```

| Loop | Poles (1/s) | Rise (10-90 %) | Overshoot | Settles (2 %) |
|---|---|---|---|---|
| the car alone | −0.1 | 22 s | 0 | 39 s |
| spine PI, no throttle lag | −0.275 ± 0.273j | 2.7 s | 14 % | 12.9 s |
| spine PI + throttle lag | −0.28 ± 0.28j, −9.5 | 2.6 s | 15 % | 12.7 s |
| the `smooth` profile + throttle lag | −0.28, −1.61, −8.2 | 2.5 s | 0 | 7.9 s |

![Step responses](img/vehicle-model-steps.png)

**What the poles mean for the car:**

- The pair at −0.28 ± 0.28j: the car reaches a new speed in about 3 s, overshoots by
  15 %, and settles in 13 s. Slow, but smooth.
- The overshoot is more than ζ = 0.71 alone gives (about 4 %): the PI adds a zero at
  −ki/kp = −0.33, near the poles. The ramped set speed doesn't hide it: Gazebo's car
  reversed at 0.57 m/s for ego's 0.5 (TODO 27). The fix: [Tuning the speed
  loop](#tuning-the-speed-loop).
- The pole at −9.5 is the throttle: 30 times faster, so it hardly matters.

### Steady state: the final value theorem

| Case | Final value theorem | Result |
|---|---|---|
| a step, with the spine's PI | e = 1 / (1 + L(0)), and L(0) = ∞ (the integrator) | **0**: no error left |
| a step, P only (ki = 0) | e = 1 / (1 + kp·K) = 1 / (1 + 0.3 × 15) | 18 % short |
| a ramp of 1.5 m/s² (the spine's slew) | e = r / Kv,  Kv = lim s·L(s) = ki·K = 1.5 /s | 1.0 m/s behind while it ramps |
| a ramp of 1.0 m/s² (ego's limit) | the same | 0.67 m/s behind |
| today's open loop (no wheel speed) | v = K · (target / 0.9) | 17 × the target |

!!! warning "Two guesses disagree"
    Today's ESP32 has no wheel speed, so it runs the speed open loop: throttle =
    target / 0.9 m/s (`FULL_THROTTLE_SPEED`, set from a ground drive). The model's
    guesses say full throttle holds K = a_max / d = 15 m/s. Both can't be right: either
    the drag is far higher than the model's, or full throttle gives more than 0.9 m/s. Tests 4.2 (`coast`) and 4.4
    (`throttle-map`) settle it. Until then, keep ego's 1 m/s cap.

### What the linear model leaves out

| Nonlinearity | In the spine | Effect |
|---|---|---|
| throttle 0 to 1 | `clamp01` | big errors saturate: the car speeds up at a_max at most |
| the integral 0 to 0.3 | `integral_limit` | anti-windup; holds up to 0.3 × K = 4.5 m/s on the flat. **But** if K is really 3 (a 5x weaker throttle), only about 1.4 m/s: 2 m/s needs 0.67 of throttle |
| the brake | a P loop on the whole overspeed, once past the 0.2 m/s coast band (17 Dec, TODO 7a) | slowing down is a different, P-only loop: B(s) = −b_max / ((s + d)(τb s + 1)) |
| the set speed's ramp | 1.5 m/s² | steps become ramps (the table above) |
| the throttle's deadband | `throttle_deadband` | 0 today; a real one adds a dead zone at low speed |

## 2. Steering

The Jrk G2 turns the steering motor toward its target at up to r = 0.8 rad/s (a rate
limit: nonlinear). The linkage follows with a lag τl = 0.1 s.

**Linearising the rate limit.** For a step of size A, the rate limit takes A/r, and its
average delay is A/(2r). A first-order lag with that delay has

```text
τm = A / (2r) = 0.1 / (2 × 0.8) = 0.0625 s        (for A = 0.1 rad, a lane-keeping step)
```

Two lags in a row make a second-order system:

```text
G_s(s) = 1 / ((τm s + 1)(τl s + 1))
       = ωn² / (s² + 2ζωn s + ωn²)

ωn = 1 / √(τm·τl)                 = 12.6 rad/s
ζ  = (τm + τl) / (2·√(τm·τl))     = 1.03
```

| ωn | ζ | Rise | Overshoot | Settles |
|---|---|---|---|---|
| 12.6 rad/s | 1.03 (just overdamped) | 0.28 s | 0 | 0.49 s |

**What it means:** the steering is about 10 times faster than the path loop (ωn 12.6 vs
about 1 rad/s), so the path loop sees it as a small delay, τs = 2ζ/ωn = 0.16 s.

**What's a guess:** all of it. Two real lags can never overshoot (ζ ≥ 1). If the Jrk's own
position loop overshoots on the car, read the overshoot off test 3.11's step, and
`--set steer_overshoot=0.1` sets ζ from the textbook formula:

```text
overshoot = exp(−ζπ / √(1 − ζ²))        ζ = −ln(OS) / √(π² + ln²(OS))
```

**Left out:** the rate limit itself (big steps take A/r: full lock from centre takes
0.6 s), the deadband (0.005 rad), and the software's own rate limits before it (ego and
the spine: 0.6 rad/s, slower than the motor).

## 3. The path: lateral state space

### The kinematic bicycle

The same model as ego and the MPC, about the rear axle (`base_link`), the path along x:

```text
x' = v · cos θ
y' = v · sin θ
θ' = v · tan δ / L
```

### Linearised about driving straight

Small angles: sin θ ≈ θ, tan δ ≈ δ. With the steering as one lag τs:

```text
e_y' = v · e_θ
e_θ' = (v / L) · δ
δ'   = (δcmd − δ) / τs
```

```text
x = [e_y, e_θ, δ],   u = δcmd

     [ 0   v    0     ]        [  0   ]
A =  [ 0   0   v/L    ]    B = [  0   ]
     [ 0   0  −1/τs   ]        [ 1/τs ]
```

At 1 m/s, today: `A = [[0, 1, 0], [0, 0, 0.637], [0, 0, −6.15]]`, `B = [0, 0, 6.15]ᵀ`.
`lateral(v, steering_order=2)` gives the 4-state version with the second-order
steering (δ' as a state).

**Eigenvalues: 0, 0 and −1/τs = −6.15, at every speed.** The two at 0 are a double
integrator: steer, and the heading changes; the heading, and the car drifts sideways.
Left alone, nothing pulls the car back. Speed changes **B's reach** (v and v/L), not the
eigenvalues; in reverse, v < 0 flips the signs.

The test checks A against a finite-difference Jacobian of the nonlinear bicycle.

### Closing the loop: pure pursuit

These margins are for Regulated Pure Pursuit (`controller:=rpp`). MPPI, the default since
22 Oct ([Path followers](history/path-followers.md)), isn't modelled here.

Regulated Pure Pursuit steers for the curvature 2 sin α / ld toward a point ld ahead on
the path. For small errors:

```text
δcmd = −(2L / ld²) · e_y − (2L / ld) · e_θ          u = −K x
```

With no steering lag, the closed loop is

```text
s² + (2v / ld) s + 2v² / ld² = 0        ωn = √2 · v / ld,    ζ = 0.707 at every speed
```

RPP's lookahead grows with speed (ld = 1.5 s × v, from 1.5 to 4 m), so v / ld stays the
same from 1 to 2.7 m/s: **the car corrects in the same time at any of those speeds.**

| v (m/s) | ld (m) | Closed-loop poles (with the steering) | ωn, ζ |
|---|---|---|---|
| 0.5 | 1.5 | −0.35 ± 0.36j, −5.5 | 0.50, 0.71 |
| 1 | 1.5 | −0.76 ± 0.78j, −4.6 | 1.09, 0.70 |
| 2 | 3.0 | −0.76 ± 0.78j, −4.6 | 1.09, 0.70 |
| 3 | 4.0 | −0.87 ± 0.90j, −4.4 | 1.25, 0.69 |

![Pole map](img/vehicle-model-poles.png)

## 4. The delays

| Delay | Value | Where it comes from |
|---|---|---|
| camera to detections | 26 ms median, 42 worst | [Camera pipeline](camera-pipeline.md), on a Mac |
| the camera's frame | 67 ms (15 fps): half on average | the picture's age when taken |
| the controller's cycle | 50 ms (20 Hz): half on average | `nav2.yaml` `controller_frequency` |
| the heartbeat | up to 100 ms | the most a command may lag before the ESP32 brakes ([the heartbeat](rust-firmware.md#the-heartbeat-version-2-of-the-serial-frame-24-oct), TODO 50) |
| the spine's tick | 10 ms | `esp32-umod` `TICK` |
| the wheel speed's age | 50 ms GUESS | the time between Hall pulses at low speed |
| each actuator's dead time | 0 until measured | the actuator tests' fit: a dead time, then a lag (`*_dead_time` in `vehicle.yaml`) |

| Case | Lateral loop | Speed loop |
|---|---|---|
| none | 0 | 0 |
| typical | 26 + 33 + 25 = **84 ms** | 5 + 25 = **30 ms** |
| worst | 42 + 67 + 50 + 100 = **259 ms** | 10 + 100 = **110 ms** |

An actuator's dead time is part of the car, so it adds to **every** case, "none" too:
`speed_delay(case)` adds `throttle_dead_time`, `lateral_delay(case)` adds
`steer_dead_time`. Both are 0 until the car day, so the numbers below don't change yet.

The lateral delays are lane keeping's, by camera. Nav2 following a path from the EKF has
no camera in the loop (its own delay is the EKF's), so its margins sit between "none" and
"typical". The heartbeat isn't a delay in normal driving: it is the most a command may
lag before the brakes take over, so the worst case counts all of it.

**Padé.** A delay e^(−sT) isn't a ratio of polynomials. Padé replaces it with one, so
poles still make sense:

```text
e^(−sT) ≈ (1 − sT/2 + (sT)²/12) / (1 + sT/2 + (sT)²/12)        (second order)
```

The margins below use the exact delay (it only subtracts ωT from the phase); `pade()`
is there for pole maps and for simulation.

### The margins (Bode)

![Bode plots](img/vehicle-model-bode.png)

**Speed loop** (the spine's PI + the throttle's lag):

| Delay | Phase margin | Gain margin | Crossover | Bandwidth |
|---|---|---|---|---|
| none | 65° | ∞ | 0.52 rad/s | 0.70 rad/s |
| typical, 30 ms | 64° | 38 dB | 0.52 rad/s | 0.71 rad/s |
| worst, 110 ms | 62° | 27 dB | 0.52 rad/s | 0.74 rad/s |

Its crossover is so low (0.52 rad/s) that 0.11 s costs only 3°.

**Lateral loop** (pure pursuit + the steering), phase margin / gain margin:

| v (m/s) | None | Typical, 84 ms | Worst, 259 ms | Extra delay it could still take |
|---|---|---|---|---|
| 0.5 | 59° / ∞ | 55° / 25 dB | 48° / 16 dB | 1.3 s |
| 1 | 52° / ∞ | 45° / 19 dB | 31° / 9 dB | 0.55 s |
| 2 | 52° / ∞ | 45° / 19 dB | 31° / 9 dB | 0.55 s |
| 3 | 50° / ∞ | 43° / 17 dB | 27° / 8 dB | 0.46 s |

**What it means:** every delay costs phase = crossover × delay. At 1 m/s the crossover
is 1.4 rad/s, so 84 ms costs 7° and the worst case 21°. 30° is the usual lower limit:
the worst case at 3 m/s (27°) is below it: the car would swing past the path
before settling. At ego's 1 m/s cap today,
there's room.

## 5. Discrete time: as the computers run it

The spine runs every 10 ms; the controllers every 50 ms. `scipy.signal.cont2discrete`
with a zero-order hold (the command is held until the next one) gives

```text
x[k+1] = Φ x[k] + Γ u[k]        Φ = e^(AT),   Γ = ∫₀ᵀ e^(Aτ) dτ · B
```

| Loop | Period | Largest \|z\| | e^(sT) of the continuous poles |
|---|---|---|---|
| speed (the spine's own update: integral first, then kp·e + I) | 10 ms | 0.99720 | 0.99720 |
| lateral at 1 m/s, the command one cycle late | 50 ms | 0.960 | 0.963 |
| lateral at 3 m/s, the command one cycle late | 50 ms | 0.954 | 0.958 |

All inside the unit circle: stable. At 10 ms the spine is effectively continuous. The
tests check the discrete model against the continuous one at every sample, and the
discrete speed loop against the spine's own code, line by line.

## 6. The simulated car against the model

Ravensim runs the same car model (`car_model.py`, [One car model](car-model.md)) and steers
its wheels to the model's angle itself: no extra lag. (Gazebo's car, until 16 Nov, had
0.11 s of its own, fixed to 22 ms on 25 Oct: [the log](history/vehicle-model-log.md).)

## The body on springs

The car model moves `base_link` on the ground. Over it, the **body** sits on springs:
braking dips the nose, a turn leans the body out, a kerb lifts it. The lidar and cameras
ride the body, so they tilt too. On 16 Dec a "false ground ring" came from just this:
the lidar pitched on braking and saw the road as an obstacle.

```text
          mast (its own spring)  ◄─ the lidar and the IMU, on the top disc
            │
   ┌────────┴─────────┐  ◄─ the body: pitch, roll, heave
   │        ● cg      │     (about the centre of mass, h above the ground)
   └──o────────────o──┘
     ═╧════════════╧═  ◄─ base_link, on the ground (the truth)
```

### The three springs, and the mast

Each is one spring-damper, `x'' + 2ζω x' + ω² x = f`, with ω = 2π × frequency.

| Motion | Pushed by `f` | Settles at |
|---|---|---|
| pitch θ (+ nose down) | `-(h / r²) a`, a = forward acceleration | `-h a / (r² ω²)` |
| roll φ (+ left side up) | `(h / r²) a_y`, a_y = speed × yaw rate | `h a_y / (r² ω²)` |
| heave z (+ up) | `-a_z`, the ground's own up acceleration | 0: it only lags |
| a mast's swing δ | `-θ'' - a / L` (roll: `-φ'' + a_y / L`) | `a / (L ω²)` |

`h` is the centre of mass's height (`vehicle: centre_of_mass: height`), `r` the body's
radius of gyration about that axis, `L` the mast's length (foot to sensor). A mast swings
about its foot.

Each motion is a **second-order system with a delay**, as a transfer function from its
push to its angle: `gain ω² / (s² + 2ζω s + ω²) · e^(−τ s)`, τ its `delay`.

### Where the body turns

| Motion | Turns about | `body_springs:` | Today |
|---|---|---|---|
| pitch | the **pitch centre**, roughly between the axles | `pitch_centre: {x, z}` | 0.78, 0.30 m: GUESS |
| roll | the **roll axis**, along x | `roll_axis: {z}` | 0.25 m: GUESS |

A turn about another point is the same turn about `base_link` plus a shift
(`car-model` `Pivots::transform`). Without them in the file: the centre of mass. The
IMU's own lag (`imu_lag`, 15 ms: its 20 Hz filter and the serial link, GUESS) is for the
[level body](designs/2026-12-18_level-body.md). Braking at 3 m/s² with the
guesses below: the nose dips about 1.4°.

### The numbers

`vehicle.yaml`'s `body_springs:`. **Every number is a guess** (`UNMEASURED`, TODO measure).

| Spring | Frequency | Damping ζ | Other |
|---|---|---|---|
| pitch | 1.8 Hz | 0.4 | gyration 0.6 m |
| roll | 2.2 Hz | 0.3 | gyration 0.4 m |
| heave | 2.0 Hz | 0.4 | - |
| the lidar's and IMU's mast | 8 Hz | 0.08 | length 0.30 m (IMU 0.22 m) |
| delays (pitch, roll) | | | 0.05 s each |

A frequency of 0 is rigid: that motion never moves.

### In the simulator

| Switch | What it does |
|---|---|
| `body_springs:=false` (the default) | a flat body, as before: today's streams exactly, bit for bit |
| `body_springs:=true` | the lidar, radar, IMU and GPS ride the sprung body inside Ravensim; the cameras draw from `/vehicle/sim/sprung`. The truth stays `base_link`. The IMU also feels its point's own acceleration as the body turns and lifts (the lever arm, 18 Dec) |

```bash
pixi run virtualcar body_springs:=true
pixi run course s-course --launch body_springs:=true
```

The code: `car-model` `src/springs.rs` (the maths, its tests), `sim-core` `springs.rs`
(the poses), `sim.rs` (the sensors on the body).

### The false ground ring, measured (18 Dec)

The road world, `body_springs:=true`, 3 m/s held, then the e-stop (a hard stop, about
2.4 s to still). `voxel_map`'s cubes 2 to 30 m ahead, within 4 m to each side, each
cloud. A by-hand run, not a tool yet.

| `level_body:=` | Cubes ahead, steady | Cubes ahead, stopping | Off the stop sign's post | Body pitch seen |
|---|---|---|---|---|
| false | 15 to 28 | 0 to 19 | **0** | - |
| true | up to 25 | up to 20 | **0** | up to 1.8° |

- Every cube ahead was the road world's stop sign post (x 9.4 m, y −1.9 m, 0.3 to 2.1 m
  up), passing by. **No ground ring either way**: since 15 Dec `voxel_map` measures
  heights from each cloud's own fitted road, which takes out a lean the same over the
  whole road.
- The level body against the simulator's truth (`/vehicle/sim/sprung`) over the stop:

  | Run | Truth's peak | Level body's peak | RMS apart, the stop |
  |---|---|---|---|
  | 18 Dec, first | 1.26° | 1.83° (45 % high) | 0.32° |
  | 18 Dec, the push matched (below) | 1.26° | 1.20° (5 % low) | 0.12° to standing, 0.18° to 3.5 s |
  | the same, `ring_check` twice (the 5 Hz status) | 1.26° | 1.44°, 1.39° | 0.20°, 0.17° |
  | 19 Dec, `pixi run hard-stop` four times (the 5 Hz status once, `/tf` once, `/tf` paired by stamp twice) | 1.26-1.27° | 1.44°, 1.45°, 1.61°, 1.47° (**14-27 % high**) | 0.20°, 0.17°, 0.18°, 0.17° |

  **Not yet right (19 Dec).** The 5 % low above was one recording, read offline; the tool
  read 14-27 % high on four runs. The target is under 10 % (`hard_stop_score.verdict`).
  The level body is off by default and feeds only the voxel map, never a lock.

- **Why it read high (18 Dec)**: the odometry's acceleration, taken out of the accelerometer,
  came about 0.17 s late: our own 0.1 s low-pass on d(speed)/dt, and the EKF's speed
  about 0.08 s behind its stamp (measured against the truth). As the brake built up, the
  force not yet taken out read as nose-down tilt (about 1° of false tilt), and the slow
  filter kept it through the stop. **The fix** (`level-core`, D5): the IMU's force is held
  back `odom_lag` (0.08 s) and low-passed alike, and gravity's angle is set against the
  filter's angle of that same time. `cargo test` reproduces it: a synthetic stop with the
  odometry 80 ms late read 2.78° against 1.43° before, 1.51° after.

#### What was left, found (19 Dec)

`hard_stop.py` now keeps each run's inputs and truth (`raw.json`), and `level-core`'s
`replay` example plays them through the level body offline. Two causes, and one limit.

| # | Found | Evidence | Done |
|---|---|---|---|
| 1 | **The four runs were one.** Every run used `noise_seed:=1` and hit the e-stop at the same sim time (30.7 s): the same stretch of gyro noise each time | the gyro's noise (its reading less the IMU's true turn) matched run to run, correlation 0.9999999; it carried the gyro +0.24° to +0.28° over each stop | each run draws its own seed (`--seed` repeats one) |
| 2 | **The push still 0.02 s late.** d(speed)/dt over one odometry step stands for the step's middle, and was low-passed at the odometry's rate and held, against a force held back `odom_lag` sample by sample | the odometry's acceleration lags the truth 0.105 s, its speed 0.075 s (every run); while the brake built, the push came 0.07 m/s² short: gravity read 0.4° nose down | each odometry step's push is set against the IMU's **mean force over that same step** (D5); `cargo test`: a rigid body braking at 2.5 m/s³ read 0.15-0.33° of tilt, now 0.000° at 10, 25 and 50 Hz odometry |
| 3 | **Ravensim's gyro is 43 times noisier than the car's.** `sensor_noise:=plain`: 0.02 rad/s a reading; the filter is weighed by the Yahboom's measured 6.6e-5 rad/s/√Hz, so it trusts the gyro over a stop | over a 1.6 s stop the gyro's own noise carries ±0.2° (one sigma) | a limit of the test, not of the level body: see below |

The peak's error, % (+ high), each run on its own seed:

| Runs | Before (18 Dec code) | After (#2 fixed) |
|---|---|---|
| live, final code, 6 seeds | - | +2, +32, +17, −4, −42, −29 |
| replayed, 14 seeds: mean | +5 % | −3 % |
| replayed, 14 seeds: RMS | 22 % | 25 % |
| replayed, the gyro's noise taken out (its true turn put in), 14 seeds: mean | +4 % | −1 % |
| the same: RMS | 6 % | 6 % |
| the same: within 10 % | 13 of 14 | 12 of 14 |

- **The level body's own bias is gone**: +4 to +5 % before, about 0 now. The spread
  is the same.
- **One run cannot reliably pass under 10 % in plain Ravensim.** Its gyro alone moves the
  peak ±20 % either way. With the gyro's noise taken out, 12 of 14 seeds pass (6 % RMS).
- **`sensor_noise:=measured`** (the Yahboom's model, the filter's own numbers) takes the
  gyro's drift to under 0.1°, but there the EKF's speed lags 0.34 s (RMS 0.04 m/s) against
  `odom_lag`'s 0.08: the push is wrong and the peak reads +85 to +100 % (+35 to +39 %
  replayed with a 0.34 s lag). `odom_lag` must be measured for each setup, the car too.
- Tried, not kept: the slope learnt less the springs' predicted sway (a speed-up's last
  0.2° of lean is learnt as road; 0.05° in a `cargo test`), lost in the noise of 9 seeds;
  the IMU's force taken at each odometry message's own time (uneven samples of the gyro's
  derivative: ±1.5° of noise).
- **Left**: `odom_lag` measured on the car; the EKF's 0.34 s lag under `measured`; after the
  car stands, about 0.3° low for a few seconds (the filter trusts gravity slowly, about 5 s).
  The s-course still passes with the level body on and off (19 Dec).

#### A fair verdict (20 Dec)

One run can't fairly meet 10 %: the gyro alone moves its peak ±20 %. So `hard-stop`
now judges the **mean** over many noise draws, and shows the model's error beside it.

| Step | What it does |
|---|---|
| 1 | one live stop in Ravensim, recorded (`raw.json`) |
| 2 | the gyro's pitch noise found: its reading less the true turn (Ravensim's own pitch) |
| 3 | replayed 64 times (no ROS, about 3 s), each with a fresh draw of that noise |
| 4 | verdict: the **mean** peak error within 10 % (`--runs N`: N live stops pooled) |
| 5 | once more with no gyro noise: the **model** error, shown beside it |

**Is the replay faithful?** Checked on 11 live runs:

| Check | Found |
|---|---|
| the noise found | 0.0200 rad/s RMS: Ravensim's plain gyro is 0.02. White, Gaussian, not tied to the motion |
| the recording replayed as it came | the live peak to within 1 % (11 of 11) |
| one replay's spread | ±18-21 %, as live runs (±14-27 %) |

So the cheap replays stand in for live seeds. Live runs are still needed for the rest of
the noise (the accelerometer's, the odometry's): it moves the model error ±7 % a run.

The peak error, % (+ high), 20 Dec:

| | Runs | Mean | Spread (1 σ) | Within 10 % |
|---|---|---|---|---|
| live, one stop each | 11 | −6 | 14 | 7 of 11 |
| the model (no gyro noise) | 11 | 0 | 7 | 9 of 11 |
| replays, fresh gyro noise (`--runs 6`, seeds 601-606) | 6 × 64 | **+7** | 20 | 126 of 384 |

- **Verdict: passes** (+7 %, the mean known to about ±3 %).
- The replays read about 5 % higher than the model: a noisy pitch's biggest swing is
  bigger than the true one. On the car's quiet gyro that goes.
- The 11 live runs read lower (−6 %, known to ±4 %) than their replays (+7 %). Not
  explained yet; it is 2 to 3 σ, so it may be chance. More live runs (`--runs`) will say.
- The ground-ring check now needs 10 cubes more ahead while stopping than steady: the
  road world's stop sign post alone moves the count by a few (18 to 33).

#### Why the verdict swung, found (22 Dec)

On 22 Dec the verdict swung round its limit: +14 % (3 runs), +5 % (6 runs), +11 % and
+12 % (the showcase). Both guesses were true: a real bias, and runs that share their
noise. Found from the 13 stops recorded 20-22 Dec, replayed (no ROS), then checked live.

| # | Found | Size | Done |
|---|---|---|---|
| 1 | **A run's 64 replays are one draw, not 64.** They redraw only the gyro's noise; the run's other noise (the accelerometer's, the stop's timing) they all share | one run's mean moved **±7 %** run to run; its replays alone said ±2.5. Six runs pooled as 384 draws claimed ±1 | the verdict: the mean of the runs' means, known to their spread / √runs; 3 runs by default; each run its own replay seeds |
| 2 | **The stop crossed the stop line.** The road world (20 Dec, 19:00) put a stop line where the car stopped. Its paint stands 6 mm proud for the wheels. The front wheels rode up and off it mid-stop, the rear ones up as the car stood | the ground pitched 0.22° under the body: **+12 %**. The level body can't tell it from sway (the slope is learnt only while steady) | the car starts 6 m back (`start_x:=-6`): it stops on even tarmac, 4 m short of the line |
| 3 | **The EKF's speed runs ahead of the wheels.** Its control term (TODO 207) predicts the stop from the command. `odom_lag` took the speed as 0.08 s late; it was about 0.05 s early, 0.12 m/s below the wheels | the push came early, read as tilt: **−7 %**, and ±7 % a run | the push's speed from the wheels (`/vehicle/odom`), the EKF's only while they are silent (`level-core` `on_wheels`) |
| 4 | **A noisy pitch's biggest swing is bigger than the true one.** Ravensim's gyro is 43 times the car's | the replays read **+4 to +7 %** above the model | kept in the verdict (not loosened); on the car's gyro it goes |
| 5 | **A busy computer** (load 50-95) | Ravensim at half speed: the car still speeding up when stopped. Its brake came in fits (up to 3.4 m/s² a step, smooth is 0.085) | phases timed on Ravensim's clock; a stop in fits is listed and left out |

#2 and #3 nearly cancelled (+12 − 7), and #4 added the rest: about +9 %, at the limit,
with ±7 % a run. So one run passed or failed by chance.

**Each cause alone**, the 13 recorded stops replayed (32 gyro draws each), %:

| The push from | The ground | Replays' mean | Spread a run | Model (no gyro noise) |
|---|---|---|---|---|
| the EKF (as run) | the stop line | +9.5 | 7.6 | +5.3 |
| the EKF | even | −0.4 | 6.0 | −7.1 |
| the wheels | the stop line | +13.9 | 5.4 | +10.0 |
| the wheels | even | **+6.4** | **3.7** | **−0.6** |

- With the wheels the model's error barely moves with their lag (−2 to +2 % for 0 to
  0.08 s); with the EKF it swung from +7 to −7 %.
- Tried, not kept: the filter weighed by Ravensim's own gyro noise (it trusts gravity
  more): the model +34 %, ±35 a run. The push's errors then win.

**Before and after, live** (each run: its peak, and the mean of 64 replays):

| | Runs | Replays' mean | Spread a run | Mean known to | Model | Live peak | Runs within 10 % |
|---|---|---|---|---|---|---|---|
| before (20-22 Dec, as recorded) | 13 | +7.7 | 7.3 | ±2.0 | +5.3 | +16 (±23 a run) | 7 of 13 |
| after (22 Dec, new code) | 14 | **+5.2** | **4.0** | **±1.1** | **+1.0** | +10 (±22 a run) | 12 of 14 |

- After: 22 live runs, 8 left out for fits (a busy computer: 5 of 6 in one batch, none
  in the last 8). The 14 are 1 + 5 + 8 from three batches (`--runs 6`, `8`, `8`).
- **Verdict: passes, +5 % (±1).** The model's own error is about 1 %.
- One run's verdict is now ±4 %: one run fails by chance about 1 time in 8; three runs
  (the default) about 1 in 50. The tool says when the limit is within 2 σ.
- The ring: none in any run (0 cubes ahead in the car's lane, steady, stopping, after).
  Stopped 6 m back, the stop sign's post stood in the old 4 m window (30-41 cubes with
  the car still), so the ring is looked for in the car's own lane now.
- Replayed as recorded, a run still matches its live peak within 1 % on a quiet computer
  (3 of 5); on a busy one the filter's start differs (0.08° apart all along, 2 of 5).
- **Left**: `wheels_lag` on the car (its speed node's counting window); the road world's
  paint 6 mm proud (the cameras' layering, `tools/road_world.py`): a stop on it reads
  +12 %; the replays' +4 % from Ravensim's noisy gyro.

### Fitting the springs from a drive

`car-fit` (Rust, no ROS) reads a recorded drive (a bag, or a CSV of the IMU's roll and
pitch rates, the speed, and the yaw rate or the steering). It finds each step in the push
(a hard stop, a step steer), then fits each spring on those step responses. It prints the
lines for `vehicle.yaml`. `car-fit check --what pitch` (or `roll`) fits each motion with its
delay on three drives and runs the data's checks first. It was `fit_springs.py` (in `tools/`)
until 19 Dec (git tag `save/allan-python-2026-12-19`).

```bash
cargo run --release --manifest-path ros/bringup/aav_description/car-fit/Cargo.toml -- \
  springs bags/<drive> --vehicle ros/bringup/aav_description/config/vehicle.yaml
```

What to drive: three hard stops from 3 m/s on the Lot, and a step steer each way at
2 m/s (rung 4, [the ladder](../TODO.md#the-real-car-testing-ladder)). Start parked.
Heave needs a kerb of known height: not fitted yet.

## 7. Which numbers are guesses

| Number | Today | Measured by | Changes |
|---|---|---|---|
| `max_accel` | 1.5 m/s² | 4.1 `speed-up`, 4.4 `throttle-map` | K, the loop's speed |
| `drag` | 0.1 /s | 4.2 `coast` | K and τv: the slow pole |
| `throttle_lag` | 0.1 s | 4.1 `speed-up` | the fast speed pole |
| `max_brake`, `brake_lag` | 3.0 m/s², 0.2 s | 4.3 `brake` | the brake loop |
| `steer_rate` | 0.8 rad/s | 3.11 `steer-rate` | τm, ωn |
| `steer_lag` | 0.1 s | 3.11 `steer-rate` (and 4.5 `circles`) | τl, ωn, ζ |
| ζ of the steering | from the two lags | 3.11's step, if it overshoots | `steer_overshoot` |
| `wheelbase` | 1.561 m: **measured**, 1 Nov (this page used 1.57) | the tape measure (M-list): done | v/L in A |
| the wheel speed's age | 50 ms | the Arduino's pulse rate (H-list) | the speed loop's delay |
| `throttle_dead_time`, `brake_dead_time`, `steer_dead_time` | 0 (not set) | 4.1, 4.3, 3.11: only if the data resolves them | each loop's delay |
| delays on the Orin | the Mac's 26 ms | car day 4d, 5 | the lateral margins |
| `body_springs:` (pitch, roll, heave, the mast) | guesses: [the body on springs](#the-body-on-springs) | hard stops and step steers on the Lot, `car-fit check --what pitch` / `roll` | how the lidar and cameras tilt in the simulator |

At the car, the actuator tests print the numbers; then:

```bash
pixi run python3 tools/vehicle_model.py --set throttle_lag=0.25 --set drag=0.3 --set steer_lag=0.15
```

In code, `model.with_measured(report.yaml)` takes the actuator tests' report as it is.

**One key list.** Three readers take `vehicle.yaml`'s `actuators:`: this model, the
simulator's actuator model and ego. Each one uses a key or lists it as ignored (`NOT_LINEAR` here,
`IGNORED` in `car_model.py`). `tools/tests/test_vehicle_model_tool.py` fails if a new
key reaches only one. Since 7 Nov the car model (and so the simulator) uses the dead times too: 0 until measured.

**Check the path before you paste.** Each number the tests print says which signal it goes
from and to ([Trusting the fits](actuator-tests.md#trusting-the-fits)). `throttle_lag` is
throttle demand → throttle level. Through the wheel speed (today's ESP32) it is the
throttle **and** the drivetrain together.

## What it's for

### Tuning the speed loop

TODO 27: today's loop overshoots about 15%. Gazebo's car (25 Oct) reversed at 0.57 m/s for ego's
0.5; 1.0 gave 1.15, and 2.0 gave 2.20. The ground rules (25 Oct):

- **The firmware's defaults don't change.** The throttle's strength is a guess that two
  sources disagree on by 5x (TODO 52b): full throttle holds 15 m/s by the drag guess, 3 m/s
  by the ESP32's open loop. The real gains come from the stands, after the throttle tests.
- So the fix is a **profile**, ready to switch on, that works across that 5x.

#### Why it overshoots: the PI's zero

Not windup. The throttle is never pinned on the way to 0.5 m/s (it peaks at 0.15), so
clamping changes nothing (the table below). The cause is the PI's zero:

```text
T(s) = P (kp s + ki) / (s (1 + C P))       zero at −ki/kp = −0.33,  slow poles −0.28 ± 0.28j
```

The fix is a **setpoint weight** b: the P term sees only b × the set speed.

```text
throttle = kp·(b·r − v) + ki·∫(r − v) dt
T(s) = P (b kp s + ki) / (s (1 + C P))     zero at −ki/(b kp);  the poles don't move
```

The poles, the margins and how the car rejects a hill don't depend on b. Only the
response to a new set speed does.

#### The candidates, on the model

`pixi run python3 tools/vehicle_model.py --speed-loop` runs each one: the spine's own update (a Python port,
checked against the Rust), ego's 1 m/s² ramp, the wheel speed's delay, and the actuators.
Each cell is the worst of 6 runs (0.5, 1 and 2 m/s; lag 0.1 s with 30 ms of delay, and lag
0.2 s with 110 ms).

| Design | Overshoot at K | Settles (5%) at K | K/5 by a weak throttle | Phase margin, worst |
|---|---|---|---|---|
| today (kp 0.3, ki 0.1) | 18 % | 13.7 s | 17 %, **29 % short of 2 m/s** | 54° |
| today + clamping | 18 % | 13.7 s | the same | 54° |
| today + setpoint weight 0 | 5 % | 8.5 s | 14 %, settles in 57 s | 54° |
| today + feed-forward (1/a_max) | 5 % | 8.3 s | 12 %; **88 % at 2K** | 54° |
| pole placement (kp 1.13, ki 0.67) | 30 % | 5.8 s | 11 %, 13 % short | 31° |
| pole placement + weight 0.3 | 0 % | 4.3 s | **22 %** | 31° |
| **`smooth`: kp 1.0, ki 0.25, weight 0.75** | **0 %** | **5.7 s** | **8 %, reaches 2 m/s** | **42°** |
| `lqi` (TODO 3, 29 Oct): LQI, throttle and brake | 0 % | 5.0 s | 15 %, reaches 2 m/s | 44° |

Why not the others:

- **Clamping alone** does nothing: there's no windup to stop.
- **A feed-forward** from the throttle map is only as good as the map: with a stronger
  throttle than guessed it overshoots 88%.
- **Pole placement** is fast, but its ζ = 0.9 falls to 0.4 with a 5x weaker throttle
  (22% overshoot), and its kp 1.13 with ki 0.67 leaves 31° with a 2x stronger one.

#### The design: `smooth`

| Part | Value | Why |
|---|---|---|
| kp, ki | 1.0, 0.25 | real poles, −0.28 and −1.32 /s (ζ 1.3): nothing to ring |
| setpoint weight b | 0.75 | the zero moves to −ki/(b kp) = −0.33, just past the slow pole: no overshoot |
| integral limit | 1.0 (plus (1 − b)·kp·r) | a weak throttle needs up to full throttle from the integral; today's 0.3 stops 29% short |
| anti-windup | clamping | no integrating while the throttle is pinned: the bigger limit can't wind up (held back for 20 s, then let go: no surge) |

![Today's loop and smooth, on each plant](img/vehicle-model-speed-loop.png)

#### Across the uncertainty

The same runs, `smooth` against today:

| Plant | Today: overshoot / settles / end | `smooth`: overshoot / settles / end | `smooth`: phase margin, worst |
|---|---|---|---|
| K: the guesses (a_max 1.5, drag 0.1) | 18 % / 13.7 s / reached | **0 % / 5.7 s / reached** | 59° |
| K/5 by drag (0.5 /s) | 0 % / never / 29 % short | **0 % / 11.1 s / reached** | 75° |
| K/5 by a weak throttle (0.3 m/s²) | 17 % / never / 29 % short | **8 % / 15.3 s / reached** | 64° |
| 2K by a strong throttle (3 m/s²) | 15 % / 9.2 s / reached | **1 % / 6.9 s / reached** | 42° |

- The throttle's lag doubled is in every cell (the worst case is shown).
- The weak throttle still overshoots 8%: its ζ falls to 0.73. That throttle can't follow
  ego's 1 m/s² ramp anyway; test 4.1 would show it, and the gains would be redone.
- The price: kp 1.0 makes the throttle 3x more sensitive to a noisy wheel speed. Watch
  `/vehicle/throttle` for jitter on the stands.

#### What stays, and how to switch

| Where | Default (unchanged) | To try `smooth` |
|---|---|---|
| spine-core (`SpeedLoopConfig`) | `default()`: kp 0.3, ki 0.1, b 1, bounds only | `SpeedLoopConfig::smooth()`, or `SpeedLoopProfile::Smooth.config()`, in the board's `SpineConfig` |
| the simulator's actuator model | `speed_loop:=default` | `pixi run virtualcar speed_loop:=smooth` |
| the spine in the simulator, the bench | `speed_loop:=default` (spine_sim) | `... spine:=true speed_loop:=smooth`, `pixi run bench speed_loop:=smooth` |
| sim-check | today's | `pixi run sim-check --speed-steps --speed-loop smooth` |

Both copies of the loop, the Rust and the simulator's Python, check the same examples
(`firmware/spine/speed_loop_vectors.txt`, both profiles). Where to try it on the car:
[Actuator tests](actuator-tests.md#the-speed-loops-profile-todo-27).

#### The LQI (TODO 3)

`spine-core` also has an LQI (`speed_loop:=lqi`): one signed acceleration for throttle
and brake, its gains from this model by the discrete Riccati equation
(`VehicleModel.speed_lqi`). It sits in the study above as `'lqi'`, and in the figure.
The design and the results: [Controllers, 2a](history/controllers-log.md#2a-lqi-against-the-pi-results-29-oct).

#### Pole placement, after the car day

Match the closed loop (no throttle lag) to the poles you want:

```text
s² + (d + a_max·kp) s + a_max·ki  =  s² + 2ζωn s + ωn²
kp = (2ζωn − d) / a_max
ki = ωn² / a_max
```

With the measured a_max and drag (TODO 52b), place the poles real (ζ ≥ 1), then set b so
the zero −ki/(b kp) sits just past the slow pole. `smooth` is that recipe, done on today's
guesses: it is a starting point for the stands, not the answer.

### Checking the delays

The margins table is the check: before raising ego's speed cap, make sure the lateral
loop keeps 30° or more with the Orin's measured delays.

### Making the simulated car match the real one

Fit the car day's numbers, put them in `vehicle.yaml` (the simulator's actuator model follows them;
section 6), then compare the same step in both: that's the sim-versus-real report.

### After state space

| Next | What | Why it fits here |
|---|---|---|
| LQR for lane keeping | choose Q and R; `scipy.linalg.solve_continuous_are` gives K for u = −Kx | the same A and B: a better K than pure pursuit's, with a guaranteed 60° phase margin (before delays) |
| The EKF | robot_localization is a Kalman filter on a state-space model | x' = f(x, u) and its Jacobian: the same linearising as section 3 |
| Gain scheduling | K(v) | A changes with v; RPP's lookahead already does this |

## Run it

```bash
pixi run python3 tools/vehicle_model.py                  # the tables, and the three figures
pixi run python3 tools/vehicle_model.py --no-figures     # the tables only
pixi run python3 tools/vehicle_model.py --speed-loop     # TODO 27: the speed loop's designs, the uncertainty
pixi run python3 tools/vehicle_model.py --lqi            # TODO 3: the speed LQI's gains, as spine-core's constants
```

| File | What |
|---|---|
| `ros/control/aav_ego/aav_ego/vehicle_model.py` | the maths: no ROS, numpy and scipy only |
| `ros/control/aav_ego/test/test_vehicle_model.py` | 30 test cases (25 functions, 2 of them parametrized): textbook cases, the Jacobian, the final value theorem, discrete vs continuous, the gains against the Rust, the setpoint weight |
| `tools/vehicle_model.py` | the tables and `docs/img/vehicle-model-*.png` |
