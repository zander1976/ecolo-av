# How the car stops

One stopping law for every planned stop, a behaviour planner that uses it to slow navigation,
and a check of where the car really stops. Ben, 7 Nov: "we can use that to say if we have
turned enough or slowing down enough". The designs:
[how the car stops](designs/2026-11-05_how-the-car-stops.md),
[behaviour and speed](designs/2026-11-05_behaviour-and-speed.md).

> **Every number is a GUESS** until car tests 4.1-4.5 ([actuator tests](actuator-tests.md)).
> The locks don't use any of this: they keep their own laws.

## 1. The stopping law

```text
   S(v)  =  v·τ  +  v²/(2a)           τ = ρ + a/(2j)
            └┬─┘    └──┬──┘
       delay + easing  braking

   the cap:     v_cap(d) = a·( √(τ² + 2d/a) − τ )     the speed that stops in d metres
```

`aav_description` `stop_law.py` (no ROS): `StopCurve(a, j, rho)` with `distance(v)`,
`cap(d)`, `demand(v)`, `h(room, v, margin)`.

### Its numbers come from the car model

| Symbol | Means | From | Today |
|---|---|---|---|
| `a` | planned braking | half the softer of ego's `max_deceleration` and `max_brake` | 1.0 m/s² |
| `j` | jerk | ego's `max_jerk` | 2.0 m/s³ |
| `ρ` | every delay | input age 0.15 s + brake dead time + `brake_lag` + **the speed loop's lag** | 1.22 s |
| `τ` | delay + easing | ρ + a/(2j) | 1.47 s |

**The speed loop's lag** (new, not in the design): the spine's default PI coasts until the
car is 0.2 m/s too fast, then brakes 0.5 per m/s past that. To brake at 1 m/s² it must be
0.87 m/s too fast: 0.87 s behind. Without it, the law overran the point by 0.3-0.4 m on
the pretend car. `loop=None` gives the design's ρ 0.35.

| Distance left | 0.5 m | 1 m | 2 m | 5 m | 10 m |
|---|---|---|---|---|---|
| `v_cap` | 0.31 m/s | 0.57 m/s | 1.01 m/s | 2.02 m/s | 3.24 m/s |

### Who uses it

| User | Before | Now | Check |
|---|---|---|---|
| Trial trackers (`aav_track` `speed.py`) | `√(2·1.5·d)` | **the law** | never a higher speed, at every distance (`test_speed.py`) |
| Point driver (`aav_drive_to_point`) | `√(2a(d − 0.8v))` | the same; **`stop_law:=hybrid`** picks the law (a trial) | stops at B on the pretend car (`test_drive.py`) |
| ego's start-up log | `0.4v + v²/2a` | both lines: the hardest stop, and the planned one | the plan is never shorter (`test_dynamics.py`) |
| Behaviour planner | none | the law | below |
| The geofence's lock | RSS | **unchanged** (Simplex) | its worst case is never shorter than where the car model stops (`test_geofence.py`). Above about 0.7 m/s the law plans **more** room than the lock (1.97 against 1.40 m at 1 m/s on the spine), so the car slows before the lock closes |
| The stop sign's lock | 4.7 m | **unchanged** | |

### Point driver, pretend car (ego and the sim's actuator model)

| From | Law | Stop error | Peak braking | Time |
|---|---|---|---|---|
| 1 m/s, 10 m | approach | +0.06 m | 0.77 m/s² | 15.4 s |
| 1 m/s, 10 m | hybrid | +0.09 m | 0.77 m/s² | 15.3 s |
| 3 m/s, 30 m | approach | +0.04 m | 1.32 m/s² | 19.7 s |
| 3 m/s, 30 m | hybrid | +0.09 m | **0.78 m/s²** | 19.9 s |

Gentler at speed, 5 cm further past B. Not yet run in the simulator.

## 2. The behaviour planner

`aav_behaviour`: on in the simulator's `stack:=ours`, **off on the car** until it has been
tried there (`car.launch.py behaviour:=true`, since 10 Dec; [car day A13](car-day.md#a13-sim-only-so-far), row 3b).
It knows why the car should slow, and sends navigation a speed cap. **It can't stop the car**:
a lock or the navigator's goal check makes every final stop.

```text
 DRIVE ─► APPROACH ─► STOPPED ─► WAIT ─► GO ─► DRIVE
  (no cap)  (cap falls)  (lock on,  (lock on)  (cap rises)
                         still)        │
                                       └─► ASK (a person is told)
```

| Stop for | `left` | The final stop |
|---|---|---|
| A stop sign | camera range to the sign − 3.7 m: 1 m past where its lock goes on (`SIGN_PAST`, 30 Dec: aimed at the lock's 4.7 m, the car stood 0.4-0.6 m short, the lock never went on, and it waited there about a minute) | the `stop_sign` lock, at 4.7 m |
| An obstacle in the lane | lidar: nearest point ahead − bumper − stop zone | collision_monitor, then the `stop_zone` lock |
| A kerb on the road ahead (`kerbs:=true`, TODO 219) | along the road ahead to the kerb − bumper − stop zone (an `obstacle` stop) | the stop zone (its `steps` source), then the `stop_zone` lock |
| A moving thing (`things:=true`) | to the thing, in the lane now **or walking into it** before the car gets there (below) | the `stop_zone` lock |
| A person who could reach the path (`things:=true`, `people`, 29 Nov) | the stopping distance of the fastest safe speed, or short of them (below) | none needed: the road ahead's end, or the stop zone's lock |
| Traffic: a car that drove, then stopped, or a queue (`things:=true`, 19 Dec) | behind it − bumper − stop zone, never past where the plan leaves the lane (below) | the road ahead's end; the stop zone's lock |
| Someone standing in the lane, or a thing not yet known (`things:=true`, 19 Dec) | the same | the same |
| The fence | along the plan to where the geofence would say NEAR | the geofence's lock |
| The goal | along the plan to its end | the navigator's goal check |

### Someone walking into the lane (TODO 194)

With `things:=true`, a thing moving at 0.3 m/s or more counts when:

| It is | It counts if |
|---|---|
| in the lane now | always |
| beside the lane, walking towards it (0.2 m/s or more across) | at its speed it is in the lane before the car reaches it + 2 s, and within 6 s |

Before 15 Nov only "in the lane now" counted. A person crossing was seen about 1 m from the
bumper: too late to slow, and only the stop zone stopped the car (`behaviour.py`
`moving_ahead`, `Crossing`).

### Anything moving near: stop and wait (17 Nov)

Ben, 16 Nov: "if we see a car people or stuff moving around us we should likely just
stop."

```text
 a thing moving 0.3 m/s or more  ──┬── within 10 m of the car ─────────────┐
 (/world/things, aav_things)       └── on the road ahead within 3 s ───────┤
                                                                           ▼
                        WAIT (moving): the road ahead ends at the car, ego holds it at 0
                                                                           │
                        gone, or standing still, for 1 s (release_hold) ───► GO
```

| Rule | Number | Parameter |
|---|---|---|
| it moves | 0.3 m/s or more over the ground | `moving_speed` |
| and keeps moving | 1.5 s, the run started on a thing seen (not coasting) and not growing (a building coming into view); once sure, it stays sure while it coasts in the blind zone | `moving_settle` |
| near | 10 m from the car (its centre, less half its narrow side) | `moving_radius` |
| on the road ahead | within half the lane + half its narrow side of `/world/road_ahead`'s line, checked every 0.25 s for 3 s at its speed | `moving_within` |
| go again | 1 s after the last one has gone or stood still | `release_hold` |
| a long wait | after 10 s of holds, only what will be on the road's first 8 m within 1 s holds the car (a person pacing held it 50-110 s, 15 Dec); the full rule again after 10 s with no hold | `moving_patience`, `moving_gap_ahead`, `moving_gap_within`, `moving_forget` |
| off | `moving_hold:=false` (the node's parameter) | `moving_hold` |

- **Only a still thing is passed** (the planner's lane pass, `pass.rs`). Anything moving is
  waited for: an oncoming car, a person on the pavement, cross traffic.
- **How it stops the car:** a stop called `moving` at 0 m on the road ahead, so its end is
  the car and ego allows 0 m/s. The cap goes to the floor at once, as in any WAIT.
- **Never over the e-stop or ASK:** the e-stop's WAIT stays the e-stop's; ASK and a lock's
  WAIT don't go to GO while something moves near.
- It needs the things (`things:=true`). `stack:=ours` turns them on since 17 Nov, where
  nav and the lidar run (`stacks.yaml`'s behaviour level).
- **Why 1.5 s, and not growing:** the things' tracker gives still things a speed for a
  while (`MovingFor`):

  | Seen | Its speed | For | Without the rule |
  |---|---|---|---|
  | the parked box, as the car passes | 0.5-0.9 m/s | 0.1-0.6 s | 8 holds passing it |
  | new tracks, coasting off | 0.5-1.8 m/s | seen 3-7 times | (in those 8) |
  | buildings coming into view at 2 m/s, growing 1 → 9 m | 1-2 m/s | 2-3 s | not growing: never |
  | the lot's thin posts, a low patch of grass | 1.5-11 m/s | 1-1.4 s | 3 holds in 7 runs at 1 s, none at 1.5 s; the posts gone since the tracker's gates (17 Nov, TODO 222): 0 holds in 3 lot tours |
  | a person, a car really moving | 0.8-3 m/s | 9-42 s | held, every time |
- **Known limit:** a person walking beside the car the same way, within 10 m, holds it
  as long as they walk. That is the rule as asked. Since 29 Nov the stop for people
  (below) takes over for them: they slow the car only while they could reach its path.

Since 29 Nov, with the stop for people (below) on, this 10 m hold is for named vehicles
only; for people the rule below takes its place.

`behaviour.py` `moving_near`, `Nearby`, `MovingFor`; Rust `paths::moving_near`,
`MovingFor`. `mppi` waits too: while the road ahead says WAIT (moving) its progress
check starts again, so a long hold is not "no progress" (it failed the path after 10 s).

**In our simulator** (17 Nov, the road world, 2 runs each, `pixi run sim-check --movers
--moving --behaviour-things`):

| Case | Held | Clear of it ahead of the moving car | Then |
|---|---|---|---|
| an oncoming car, 3 m to the left, 2 m/s | 11.6 s | 2.4, 3.5 m | reached the goal 2/2 |
| a person on the roadside, 5 m right, walking towards the car | 20.3 s | 6.6, 6.8 m | goal 1/2 |
| cross traffic, 22 m ahead, 3 m/s | 2.0 s | 19 m | goal 1/2 |
| a person crossing ahead (`--moving`) | APPROACH, then 17.7 s | 1.9 m | goal 1/2 |
| the parked box (`--behaviour-things`) | never | passed 1.0 m clear | goal 1/1 |

Every miss was the computer, not the rule: two simulators at a load of 15-20, the
odometry or the costmap late ("no costmap yet", the sensor watchdog's lock), the goal
aborted. Each held every time.

### A pass waits for the oncoming lane (14 Dec)

To pass a parked car, the planner's line goes into the other lane. Something coming the
other way could meet the car there. So, before the car pulls out, the behaviour checks
the gap.

| Step | What | Number |
|---|---|---|
| 1 | The planner is passing (its status's `how` is `pass`) | |
| 2 | The road ahead's line goes left of its lane, on a two-way road: the pass stretch | 0.2 m left (`PASS_LEFT`) |
| 3 | The pass hasn't begun: the car has not yet been 1 m left of its lane (`PassUnderWay`) | begun at 1 m; over once the line ahead pulls out again |
| 4 | Something comes towards the car, beside the line (or straight on past its end) | 1 m/s; 5 m left, 1 m right; 60 m on |
| 5 | It would reach the pass's end before the car is back in its lane, plus a margin | the car at its speed (at least 1 m/s), + 2 s |

If all five hold: **WAIT, reason `oncoming lane`**. The road ahead ends at the car, as
for `moving`. It goes 1 s (`release_hold`) after the gap is clear.

- **Once out, the car carries on until it is back in its lane:** stopping in the other
  lane is worse. The moving hold still covers anything that comes near. Until 26 Dec a
  car on its way back counted as "not out yet" again under 1 m: a new thing beside the
  road stopped it across the line for 3-5 s with nothing coming (Ravensim). A line that
  moves outwards again (0.3 m or more along itself) is a new pass, and waits again.
- **Something moving near outranks it:** if both, the reason is `moving`.
- **Off:** `oncoming_hold:=false` (the node's parameter). It needs the lane map
  (`lane_map:=world`, or a lanes.yaml): without lanes, no pass stretch.
- **Code:** `lanes::pass_stretch` and `paths::oncoming_near` (no ROS, with tests);
  `Reason::Oncoming` in `machine.rs`.

#### Unsure = wait (21 Dec)

Ben's rule (19 Dec): if unsure, wait. Step 4 counted only things *sure* to be moving
(1.5 s at 1 m/s). A box that set off as the car did was sure only once the car was
already pulling out: 1.38 m out in 1 run of 10 (Ravensim, scene 6). Now step 4 also
counts what it is unsure of, and a pass into that lane **waits until it knows**:

| Thing | Why it counts |
|---|---|
| coming towards the car faster than 0.3 m/s, not yet sure | it is starting |
| seen in fewer than 20 clouds (2 s) | its speed is not known yet |
| counted in the last 5 s | the tracker's speed dips: one dip let the hold go for 3 s |

Parked things, and things going the car's way, still don't count.

**Two changes on 26 Dec** (the audit of 23 Dec):

| Was | Now |
|---|---|
| an unsure thing counted as coming at 1 m/s: a car first seen 28 m on, doing 6 m/s, was "missed" for 2 s | it holds the pass, whatever its speed |
| "towards us" was measured against the car's heading: round a 78° bend, an oncoming car didn't count | against the **road's** heading where the thing is |

**The line it looks along (30 Dec).** The road ahead ends at a held car. The check ran its
last 2 m on straight for 60 m, whichever way they pointed: it held the car about 10 s for a
walker already 14 m off to the side, and could have looked past a car really coming.

| Was | Now |
|---|---|
| the road ahead, cut at the car | the whole plan |
| "beside the line" by the sideways distance alone | and really that near it |

| People drives (`sim-check --people-only`), Ravensim | Before | Now |
|---|---|---|
| with a false oncoming-lane hold | 5 of 8 | 0 of 8 |

The log names what it waits for.

The pass itself is off on the real car (`go_round:=false`): it sees 30 m, too little for a
car coming at 5 m/s, and it has no way to break off. It stays off until both are solved.

Code: `paths::as_oncoming` (`SETTLED_CLOUDS`, `ONCOMING_KEEP`).

| Scene 6, Ravensim, cameras on | Before (21 Dec) | Now |
|---|---|---|
| out while the box was ahead, worst of 10 | 1.38 m | 0.70 m |
| the stop zone stopped the car | 0 of 10 (the planner's stop box) | 0 of 10 |

**In our simulator** (14 Dec, Ben's MacBook, ROS domain 177,
`pixi run sim-check --pass-oncoming-only --no-cameras`): a 1 m box parked 15 m ahead, a box
coming the other way 2.5 m left at 1.5 m/s.

| Run | Hold | Stop zone | Out while it was ahead | Goal |
|---|---|---|---|---|
| without the hold (`oncoming_hold` off) | none | **fired twice** | 0.00 m | reached |
| with it, 5 runs | WAIT(oncoming lane) in 4, WAIT(moving) in 1 | never | 0.00-0.05 m (measured in the last 3) | reached, 5/5 |

The check passes when the goal is reached, the car never pulls out while the other one is
ahead, and the stop zone never has to fire: the behaviour held it first.

### Crossing at a stop line (26 Dec)

After its 2 s stand, the car used to go unless something would be on the road within 3 s. At
0.3 m/s an 8 m junction takes 30 s. Now the car stays at the line until the way is free for
as long as **its own crossing** takes:

| Number | Value |
|---|---|
| how long it looks ahead | 10 m ÷ the car's top speed + 2 s: 12 s at 1 m/s; never over 30 s |
| what counts | things surely moving, faster than 2 m/s, that would be on the next 10 m |
| slower ones | people: the stop for people; the rest: the moving hold |
| the things went silent | not free: it stays |

**What it can't do:** the lidar sees 30 m. A car coming at 8 m/s is in view for 4 s. So at
walking pace the car must not cross a road with traffic without a person watching.

Code: `paths::CrossingGap`, `StopLines::update` (`free`).

### Pass or wait behind it (19 Dec)

Ben, 19 Dec: "if the car is moving and stopps then we don't want to [pass] ... if its
setting not moving like something in the way not like traffic". **The car may always go
round something in the way, but it never jumps traffic.**

```text
  traffic:     car ──►──►──► ■ stopped        the car waits behind it ▭ . . ■
  in the way:  ■ (never moved: a box, parked)  the car goes round       ▭ ╭──╮
                                                                            ■
```

**1. The things remember** (`aav_things` `memory.rs`). Each thing on `/world/things` now
says if it ever **really moved** (`moved`: 0.8 m/s, for 1 s, over 2 m; jitter is not a
move), how long it has stood (`still_for`), where it last moved, and its last name. A new
thing where one was just lost takes its memory: a car stopping behind something is still
the car that moved.

**2. The table** (`aav_behaviour` `traffic.rs`, no ROS, with tests):

| Kind | Moved, then stopped | Never seen moving |
|---|---|---|
| car, truck, bike | wait behind (`traffic`) | go round (the oncoming hold as before) |
| person | wait (`standing`) | wait; after 30 s still, go round **slowly** (0.5 m/s, `going round`) and wide |
| animal | wait | wait |
| box, cone | — | go round |

| Also | Then |
|---|---|
| A vehicle never seen moving near a stop line or a junction (6 m ahead, 2 m back), or in a row with traffic | a **queue** we did not see form: wait (`traffic`) |
| Seen for under 2 s | **unsure: wait** (`standing`) |
| A new piece within 1 m of something already gone round | a piece of it: gone round too (slowly, if shaped like a person: a slice of a car's cabin is 0.4 m wide and 1.8 m tall) |
| An unnamed thing | a person if 0.8 m or narrower and 1.4-2.2 m tall (once, for as long as it is listed); a vehicle if 0.9 m or wider |
| Already out in the other lane | a thing not yet known doesn't stop it there, nor a person who never moved within 3 m of the bumper (stopping there is worse): gone round, a person slowly |
| Going round slowly | the slow speed lasts until the person is 2 m behind the rear axle |
| Any plan into the oncoming lane | the oncoming-lane hold (14 Dec) now holds the lattice's way round too, not only the planner's pass |
| Far ahead | the lane's margin shrinks 3.5 cm a metre (the map's heading wanders 2°): a post 2 m off the centre, 24 m on, is not in the lane |
| Waiting 60 s or more | the state's warnings say so: "not passing (a person may drive round)" |
| No lane map (a lot) | anything in the way is gone round at 1.0 m/s; the lane is the plan ± 0.3 m (it already bends round things) |

**3. No pull-out.** The wait ends 1 m short of where the plan leaves the lane, and the
state's `wait_behind` tells the planner: while it is set, the lane plan neither passes nor
falls to the lattice ([own planner](own-planner.md)). The MPC's progress check waits too.
The safety locks are never loosened.

| Off | `traffic_hold:=false` (the node's parameter) |
|---|---|
| Numbers | `traffic_settle` 2 s, `person_patience` 30 s, `traffic_long_wait` 60 s, `traffic_slow` 0.5 m/s, `traffic_lot_slow` 1.0 m/s |
| Code | `traffic::decide`, `People`, `Patience`; `lanes::leaves_lane`, `follow_lane`; `aav_things` `memory::inherit`; `LaneSettings.hold` |

**In our simulator** (19-20 Dec, Ben's MacBook, `pixi run sim-check --pass-wait-only
--pass-wait-runs 3 --no-cameras`; `--pass-wait-case NAME` for one): 17 of 18.

| Case | What is placed | Must | Runs | Seen |
|---|---|---|---|---|
| box | a 1 m box 15 m ahead | go round, never wait | 3 of 3 | 2.11-2.33 m out beside it |
| parked-car | a parked car | go round, never wait | 3 of 3 | 2.34-3.06 m out |
| traffic | a car drives off ahead, stops 30 m out, drives on after 40 s | wait behind, never pull out | 3 of 3 | 0.09-0.42 m out, 0.78-1.00 m behind it, then on |
| stop-line | a car standing at the stop line | wait (a queue) | 3 of 3 | 0.02-0.15 m out, 0.91-1.00 m behind |
| person | a 1.8 m post (a person's shape) | wait, then round slowly and wide | 2 of 3 | out 44-48 s after the goal, at most 0.45-0.49 m/s beside; 1.46, 0.81 and **0.67** m clear (the check wants 0.7) |
| long-blocked | two parked cars, a box coming the other way | wait for the gap | 3 of 3 | 0.05-0.24 m out while it was ahead; the stop zone never fired |

The miss is the planner's pass width: 3 cm under the check's 0.7 m.

```text
  the trace:  sim-check writes each run's track, states and things to
              $AAV_PASS_WAIT_TRACE/<case>-<time>.json (when set)
```

### The stop for people: could they reach the path? (29 Nov)

Ben, 29 Nov: "for people we need to create a max distance they can travel assuming they
don't speed up to get hit by a car and use cbf to make sure we stop." The team's form is
a **reachable set**, the idea in Mobileye's RSS (Shalev-Shwartz, Shammah, Shashua, 2017,
[arXiv:1708.06374](https://arxiv.org/abs/1708.06374)): assume the worst a person can do,
and keep the car's own stop clear of it.

```text
   T = reaction + v / braking            how long the car needs to stop from v
   D = v · reaction + v² / (2 braking)   and how far

   r = r0 + v_top · T                    how far a person can get by then, any way

        ┌──car──┐════ the swept path: the front bumper .. + D, ± half the car ════►
        └───────┘              ╲
                                ( r )  ← a person
   the circle meets the swept path  →  slow to the fastest speed where it doesn't
                                       (stop short of them if even 0.3 m/s is too fast)
```

| Who counts | When | Top speed `v_top` |
|---|---|---|
| a walker | the camera says `person`, **or** nobody named it and it moves (`MovingFor`: 0.3 m/s for 1.5 s) | **2.5 m/s** (`people_walker`) |
| a cyclist | the camera says `bicycle` | **7 m/s** (`people_cyclist`) |
| nobody | a named car, a stop sign, a parked box | - |

| Number | Value | Why |
|---|---|---|
| a walker's top speed | 2.5 m/s | past where people break into a run, about 2 m/s (Hreljac 1993), and well past walking speeds at crossings, means of about 1.2-1.5 m/s (Knoblauch et al. 1996): anyone walking, or starting to jog |
| a cyclist's top speed | 7 m/s | 25 km/h: where an e-bike's motor must stop helping (EU Regulation 168/2013) |
| reaction | 0.5 s (`people_reaction`) | the lidar's sweep (0.1 s), the things' tick (0.1 s), the behaviour and ego, the brake's lag (0.2 s, `vehicle.yaml`) |
| braking | 2.0 m/s² | the softer of `vehicle.yaml`'s `max_brake` (3.0) and ego's `max_deceleration` (2.0): ego never brakes harder (`people_braking`, 0 = this) |
| r0 | half the thing's longer side + its position sigma | where it is now, and the tracker's doubt |
| the horizon's speed | the car's, at least the floor (0.3 m/s) | standing, the car is about to set off |

What it gives (the car's half width 0.5 m + 0.2 m margin):

| Car's speed | T | D | A walker's circle | A walker this far from the path is never a stop |
|---|---|---|---|---|
| 0.3 m/s (standing) | 0.65 s | 0.17 m | 1.9 m + r0 | about 2.6 m |
| 1 m/s | 1.0 s | 0.75 m | 2.5 m + r0 | about 3.2 m |
| 2 m/s | 1.5 s | 2.0 m | 3.75 m + r0 | about 4.5 m |
| 3 m/s | 2.0 s | 3.75 m | 5.0 m + r0 | about 5.7 m |

- **It slows, it rarely stops** (RSS's "proper response"). Slower, T and the circle
  shrink, so the node finds the fastest speed at which nobody could reach the path (a
  bisection, `people::safe_speed`) and puts a `person` stop at that speed's stopping
  distance (the stopping law's S(v)): its cap is that speed. A person on the sidewalk
  4 m away is passed slower, not stopped for. Only when even the floor (0.3 m/s) is too
  fast is the stop placed `person_gap` (0.5 m) short of where the circle meets the path:
  someone stepping in the way is stopped for.
- **Held on release**, as an obstacle is: once nobody is in reach it stays `release_hold`
  (1 s) before the cap rises, so no stop-go-stop.
- **Only ahead of the bumper.** Someone beside or behind the car can't be hit by it
  driving forward. Not yet for reversing.
- **The worst case, not the likely one.** The things' prediction (`ahead`, below) is not
  used here.
- The 10 m moving hold (above) is then for named vehicles only; what walks onto the road
  ahead still holds the car (`moving_within`): onto its first 10 m (`person_hold_ahead`,
  15 Dec), or further on if it comes across the road, 45° or more to it
  (`person_hold_across`, 19 Dec: cross traffic, an unnamed box and so a person, had not
  held the car since 15 Dec; [trials](history/trials-2026-12.md#cross-traffic-held-again-19-dec)).
- **Off:** `people:=false` (`sim.launch.py`, `navigation.launch.py`): the 10 m hold for
  everyone, as before.

The state says it: `APPROACH: person`, and the road ahead has a `person` stop.
Rust: `behaviour-core`'s `people.rs` (`meets`, `Reach`, `Who`), with its tests.

#### Only the camera sees them (30 Dec)

**One sensor is enough**, for a person as for a stop sign (Ben, 30 Dec; TODO A68). A person the
camera names and the lidar misses is a person here too: the car slows, then stops.

| What | How |
|---|---|
| A false sighting | needs 3 pictures in a row, about 0.2 s, before it counts |
| How far they are | a guess, so its doubt is added to their circle: the car slows sooner |
| They stand still for long | the car **waits**; it never goes round someone whose place is a guess |
| They leave | it goes on after 2 s; 10 s if they were too near the bumper to see |
| A picture of a person, on a wall or a bus | stops the car too. A person at the joystick drives past |
| Off | `camera_people:=false` |

It needs the camera's lens, so on the real car it does nothing until the cameras are
calibrated (Q22). How the place is guessed:
[aav_things](../ros/perception/aav_things/README.md#people-only-the-camera-sees).

**The things' prediction** (`aav_things`'s `ahead.rs`): each thing on `/world/things`
carries `ahead`, where it will be 0.5, 1, 2 and 3 s on: its constant-velocity Kalman filter
run on with no new sightings, so the doubt (`sigma`) grows with time. For the screens and
rung 7's answer.

**In our simulator, before and after** (29 Nov, Ben's MacBook, ROS domain 147,
`pixi run sim-check --movers-only --moving-only --no-cameras`, the car's 1 m/s; before:
`--with people:=false`, the 10 m hold for everyone):

| Case | Before: held | Clear ahead | After | Clear ahead |
|---|---|---|---|---|
| an oncoming car, 3 m left (unnamed, so a person) | WAIT(moving) 11.4 s | 3.30 m | APPROACH(person) 3.4 s, slowed to 0.94 m/s, never stood | 2.15 m |
| a person along the roadside, 5 m right | WAIT(moving) **20.2 s** | 6.29 m | **never held**: out of reach at 1 m/s | 4.10 m |
| cross traffic, 22 m ahead | WAIT(moving) 2.0 s | 18.95 m | WAIT(moving) 1.3 s (onto the road ahead) | 19.35 m |
| a person crossing ahead (`--moving`) | WAIT(moving) 17.3 s | 1.19 m | WAIT(moving) 5.3 s, then APPROACH(person) 3.2 s | 1.13 m |

All 8 passed. Rung 7 (2 m/s) scores the same rule:
[proving it, rung 7](proving-it.md#rung-7-things-around-the-car-moving-ones-too).

### The cap

| Rule | Why |
|---|---|
| `v_cap(left)` of the lowest stop | the stopping law, above |
| 0.0, or between 0.3 m/s and the top speed | 0.0 reads as **no limit** |
| Falls no faster than 2 m/s² | MPPI cuts its turn rate at once, its speed later |
| The sign's cap never rises in APPROACH | a new picture can't speed the car up |
| Rises at 0.5 m/s² in GO | |
| Odometry stale: the floor | |

### Topics

| Topic | Type | |
|---|---|---|
| `/world/road_ahead` | `aav_interfaces/RoadAhead`, 10 Hz | the cap is in its limits (none above it; TODO 233, 17 Nov): ego holds every follower to them. Before, `/drivers/nav/speed_limit`, read only by Nav2's controller |
| `/drivers/nav/behaviour/state` | `diagnostic_msgs/DiagnosticStatus`, 5 Hz | for the screens: state, reason, cap, left |
| `/perception/stop_sign/distance` | `geometry_msgs/PointStamped` | new, from the watcher: where the sign is |

### In Gazebo (8 Nov, `pixi run sim-check --behaviour`)

| Stop | Result |
|---|---|
| Obstacle | passed 2 of 4 runs: APPROACH, cap down to 0.3 m/s, the stop zone fired at 0.50 m/s, the bumper 0.8 m from the box |
| Obstacle, the other 2 | the car went round the box (the lidar is on, so MPPI may steer round it): no stop to score |
| Goal | APPROACH from 2 m out, lowest cap 0.48-0.68 m/s; reached, 0.9 m from the goal |
| Stop sign (`-e ml ... --perception`) | the lock stopped the car 3.5 m before the sign, but the behaviour **never entered APPROACH(sign)**: cause not found (see 14 Nov) |

### In Gazebo again (14 Nov, a Mac, `pixi run -e ml sim-check --simulator gazebo --behaviour-only --perception`)

| Stop | Result |
|---|---|
| Stop sign | **passed**: APPROACH(sign) 2.0 m out, the lock fired at 0.50 m/s, the bumper 4.0 m before the sign. One run |
| The campus lot's sign (30 Dec) | aimed 1 m past the lock's line (`SIGN_PAST`): first leg 36-64 s, was 149-161 s or failed; university and campus tours **18/18 legs**, 3 rounds |
| After the sign's hold | its old point came back as APPROACH(sign) at the floor, until "sign lost": **fixed**, a sign already stopped for is dropped (`test_a_sign_stopped_for_never_brings_the_approach_back`) |
| Obstacle | the car went round the box: no stop to score |
| Goal | passed: APPROACH, lowest cap 0.47 m/s |

The 8 Nov miss didn't come back. Ruled out: the sign's camera frame (`camera_left_link`
is in `/tf`), the lookup at the picture's stamp (220 of 220 found, parked), and the cap
(the node keeps the sign in `odom`, so `left` keeps falling between pictures). A dropped
picture now logs `stop sign dropped: <why>`.

### The obstacle leg: a wall across the road (15 Nov, TODO 162)

**Why it failed:** `plan_around:=false` hides the box only from the planner. The path
follower's own local costmap (`mppi`; Nav2's MPPI then) still sees it, and
steers round a 1 m box when there is room. At 1 m/s the stopping law's cap binds only in
the last 2 m, so by then the car was already beside the box: no APPROACH(obstacle), no stop
zone. It went round 2 of 4 runs on 8 Nov, and on 14 Nov; it stopped on 15 Nov. A coin toss.

**What the leg expects now:** the design says a parked box is passed and a person is
waited for. Passing a parked box is `--behaviour-things`' leg. So `--behaviour` puts a
**wall across the road** (10 m wide): nothing to go round. The car must slow
(APPROACH(obstacle)), the stop zone must stop it, and it drives on once the wall is gone.

| Run (our simulator, 15 Nov) | Result |
|---|---|
| ours, the 1 m box (before) | passed: stop zone at 0.43 m/s, 0.91 m before it |
| ours, a box in a walled lane (tried) | stopped at the box, but then stopped again for a wall it faced at an angle after rocking: goal aborted. Dropped |
| ours, the wall across | **passed**: stop zone at 0.45 m/s, 0.94 m before it, goal reached |
| stock (Nav2, its last runs), the wall across | **passed**: stop zone at 0.33 m/s, 1.04 m before it, goal reached |

At 1 m/s the law's cap binds only in the last 2 m, so the slowing is short.

### Not built yet

| Part | Why it waits |
|---|---|
| The `patient` progress checker | holds over 10 s still look stuck to the navigator's progress check |
| ASK's reply (`/hud/ask/answer`) | the HUD has no reply path |
| The car | the stage gates in the design: `pi` mode first |

## 3. Where the car really stops

`pixi run sim-check --stop-point` (the empty world, the spine in the loop, about 4 minutes).

| Step | What happens |
|---|---|
| 1 | a scripted drive at 0.5, 0.75 and 1 m/s (the spine's top speed: 1 m/s) |
| 2 | steady for 1.5 s, then the e-stop: the spine brakes fully |
| 3 | the prediction: the first `/ego/stop_point` after the press (ego, the shared car model, full brake) |
| 4 | moved to the map by `/tf` at its stamp |
| 5 | scored against the simulator's truth and the global EKF |

Pass: within 0.25 m, or 10 % of the distance if more. A drive that never reached half
its speed fails. The maths is `tools/stop_points.py`: it can score a bag from the car
later, with a tape measure for the truth.

### Numbers (8 Nov)

| From | Predicted | Truth | Localization | Stop point after the press |
|---|---|---|---|---|
| 0.54 m/s | 0.11 m | 0.12 m | 0.37 m | 3 ms |
| 0.77 m/s | 0.19 m | 0.18 m | 0.17 m | 43 ms |
| 0.98 m/s | 0.30 m | 0.24 m | 0.33 m | 83 ms |

The stopping law plans far more (0.95, 1.42 and 1.93 m): it plans a gentle stop at
1 m/s², not a full brake.

## 4. A heavier car: the adaptive brake

Ben, 8 Nov: "if we brake without a person vs with a person ... we are going to need to
dynamically realize that we aren't braking as fast as we expect and start applying more
force. We don't want to overwhelm the brakes though."

The same brake stops a heavier car more slowly (a = F / m). With 150 kg aboard, the
181 kg car brakes at 55 % of its empty strength.

### Where it sits

```text
 ego ─▶ speed loop ─▶ brake asked ─▶ adaptive brake ─▶ brake sent ─▶ brake actuator
                                         ▲
                                   wheel speed

 e-stop, stale command, silent spine ─▶ full brake   (the locks: never through it)
```

Below ego and every safety lock: it only adds to what the speed loop asks.

### What it does, each tick

| Step | What |
|---|---|
| 1 | measures the slowing from the wheel speed |
| 2 | works out the slowing the **empty** car model expects for the brake sent |
| 3 | learns the **effectiveness**: measured ÷ expected (1 empty, 0.55 with 150 kg) |
| 4 | brakes harder by 1 ÷ effectiveness (at most 3 times) |
| 5 | the extra rises at most 2 (full brake) a second |
| 6 | **never above the safe max** |
| 7 | near the safe max for longer than **max hold time**: the extra comes off |

It keeps what it learnt from stop to stop: a person aboard stays aboard.

### The brake's limits (`vehicle.yaml`, `brake:`)

Like the steering's ends. **Placeholders** until car day A7, rows 6-8
([car day](car-day.md#a7-the-brake-on-stands)).

| Key | Placeholder | Means |
|---|---|---|
| `released` | 400 | the brake actuator's target with the brake let go |
| `touch` | 800 | where the pads start to grip |
| `full` | 3500 | full brake |
| `safe_max` | 3200 | the most the brake may ever be pushed |
| `max_hold_time` | 5 s | how long near `safe_max` |

`released` and `full` must match the firmware's (`calibration.rs`); a test checks.

### Try it

| Command | What |
|---|---|
| `pixi run virtualcar payload:=150` | a heavier car, the adaptive brake off |
| `pixi run virtualcar payload:=150 adaptive_brake:=true` | the same, with it on |
| `ros2 param set /sim_adapter payload 90` | change the load while it runs |
| `pixi run sim-check --loaded-stop-only` | the check below |

Not with `spine:=true` or `esp32:=true`: there the firmware decides the brake.

### On the car (TODO 258, 19 Nov)

**Built; untested on the car.** Off by default.

| Command | What |
|---|---|
| `pixi run car motor_pi adaptive_brake:=true` | the adaptive brake in `legacy_uart_bridge`, after its pi speed loop |

```text
 ego ─▶ output mux ─▶ legacy_uart_bridge: pi loop ─▶ adaptive brake ─▶ frame ─▶ ESP32 ─▶ brake
                                                         ▲
                                               /vehicle/odom (wheels)
 e-stop, stale command ─▶ legacy_uart_bridge: full stop brake       (never through it)
```

| | |
|---|---|
| Where | `legacy_uart_bridge` (Rust, and the Python twin): the last place a brake level exists before today's ESP32 |
| The same maths | `firmware/spine/crates/adaptive-brake` is `adaptive_brake.py` in Rust; both pass `firmware/spine/adaptive_brake_vectors.txt` |
| Needs | `actuators:=uart` and `legacy.yaml`'s `speed_loop.mode: pi` (open asks for no brake): refused otherwise, saying why |
| Not yet | `actuators:=can`: the spine's firmware runs its own speed loop; refused there |
| Its numbers | the car model from `vehicle.yaml` `actuators:`, the limits from `brake:` (placeholders until car day A7) |

### The check: `--loaded-stop`

A stop from 2 m/s at 1 m/s², four times. The prediction is always the **empty** car
model's. Pass: within 0.25 m.

### Numbers (8 Nov): the car model alone

`test_adaptive_brake.py`, from 2 m/s; the empty model says 3.35 m.

| Aboard | Adaptive brake | Stopped in | Off by | Most brake |
|---|---|---|---|---|
| 0 kg | off | 3.35 m | 0.00 m | 0.30 |
| 150 kg | off | 3.93 m | **+0.58 m** | 0.42 |
| 0 kg | on | 3.35 m | 0.00 m | 0.30 |
| 150 kg | on | 3.40 m | +0.04 m | 0.59 |
| 150 kg | on, the next stop | 3.23 m | −0.12 m | 0.55 |

It learnt 0.55, the right share. The next stop brakes harder from the start, so it stops
a little short.

### In the simulator (8 Nov)

`pixi run sim-check --loaded-stop-only`, our simulator, the empty world. Each against
the empty car model fed the same commands.

| Aboard | Adaptive brake | From | Model | Truth | Off by | |
|---|---|---|---|---|---|---|
| 0 kg | off | 1.77 m/s | 3.00 m | 3.05 m | +0.04 m | ✅ |
| 150 kg | off | 2.05 m/s | 3.20 m | 4.08 m | **+0.87 m** | ✅ (must miss) |
| 0 kg | on | 1.77 m/s | 3.00 m | 3.05 m | +0.05 m | ✅ |
| 150 kg | on | 2.05 m/s | 3.22 m | 3.43 m | +0.21 m | ✅ |
| 150 kg | on, the next stop | 2.05 m/s | 3.22 m | 3.27 m | +0.05 m | ✅ |

The first loaded stop learns while it brakes; the next one starts knowing.
