# How we chose: testing whole cars, not only code

We did not pick our algorithms from a book. From October to December we drove them against
each other: different algorithms, different maps, different settings, alone and then
together. What was left is what the car runs. About 6 minutes to read.

!!! warning "Where the numbers come from"
    The drives here are in a **simulator** (Gazebo until 16 November, then Ravensim, ours).
    Numbers from the **real car** say so. Our stack hasn't driven the real car by itself yet
    ([Status](status.md)).

> **The short version**
> 1. **Unit tests** ask: is this piece of code right? We have over 2,200.
> 2. **Four more kinds of test** ask what unit tests can't: which algorithm is best, do the
>    parts work together, is our model like the real car, and what happens when it goes wrong.
> 3. **One thing swapped at a time**, on the same routes, scored the same way.
> 4. **The best parts do not always make the best car.** The winner changed when the parts
>    round it changed. So we score them together too.

## The five kinds of test

| Kind | The question | How | Where |
|---|---|---|---|
| **1. Unit** | is this piece right? | `pixi run test`, on every change | [Every test](tests.md) |
| **2. Algorithm** | which one is best at this job? | each drives the same routes, scored the same way | [below](#algorithms-what-raced-and-what-won) |
| **3. Together** | do the parts still work as one car? | swap one part inside the whole stack, drive again | [below](#together-the-surprise) |
| **4. Characteristic** | is our model of the car like the car? | measure, fit the numbers, put them in the simulator, compare | [below](#characteristics-making-the-virtual-car-the-real-one) |
| **5. When it goes wrong** | does it stop, safely and loudly? | break a sensor, step out in front, hide a difference in the car | [below](#when-it-goes-wrong) |

## The way we scored

```text
   an idea ──▶ built BESIDE today's pick, off
                        │
                        ▼
        the same routes, one thing swapped, 3 runs or more
                        │
          ┌─────────────┴─────────────┐
          ▼                           ▼
       it wins                   it doesn't
   a person says yes         its score is written down,
   it becomes the pick       its code kept under a tag
```

| What we scored | Why |
|---|---|
| Legs reached | did it get there? |
| **Sway** (m/s²) | the side-to-side push that makes you car sick. Lower is calmer |
| Distance off the path; time over the centre line | does it keep to its lane? |
| Lurches, and how busy the steering is | comfort, and wear on the steering |
| Time to think, and processor used | the car's computer has to keep up |

## The places we drove

| Place | What it is hard for |
|---|---|
| **The lot** | tight turns, a U-turn, backing up |
| **University Drive** | staying in the lane, a real road's bends |
| **The campus** | long routes, faster, stop lines |
| **A box or a parked car in the lane** | going round, or waiting |
| **The cone course**, with and without a walker | narrow gates; a person in the way |
| **The road world** | stop signs, people, cars crossing |

## Algorithms: what raced, and what won

| Job | What we tried | What runs now | What decided it |
|---|---|---|---|
| **Follow the path** | pure pursuit, Stanley, LQR, Nav2's RPP and MPPI, our MPPI, several MPCs | **one MPC** | 30 of 30 legs; sway 0.038 on University Drive, where MPPI had 0.069 ([13 Dec](history/league-results-2026-12-13.md)) |
| **Plan the path** | Hybrid-A*, the lattice (16 and 32 headings), Smac 2D, a learned (diffusion) planner, Lanelet2 lanes, our own lane planner | **the lane's centre**; the lattice where there are no lanes | 0 % of the time over the centre line; every other path scored that day, 45-74 % ([16 Nov](history/league-results-2026-11-16.md)) |
| **Where am I** | GPS + wheels + IMU, AMCL, KISS-ICP, kinematic ICP, NDT, the painted lanes | **two EKFs**, helped by the lanes, and by NDT where there is a map | 17 cm off without NDT, 1.6 cm with it, over 12 legs ([30 Oct](history/trials-log.md#the-numbers-gazebo-the-lot-tour-mppi)) |
| **What is in the way** | the flat scan, 0.25 m cubes, one voxel map; the whole map or squares of it | **cubes**, and the map in 64 m squares | the same drive for a third of the memory. The one voxel map drove the course too, for more computer and no gain: off |
| **Find people and cars** | RF-DETR Nano, D-FINE N and S, YOLO11n, on one live camera | **RF-DETR Nano** | it keeps up with the camera, about half a core on a Mac; D-FINE N was as fast. YOLO11n missed the books and most bottles ([the test](detector-test.md)) |
| **Speed** | one flat speed; a speed for each moment ahead; that with a limit on lurches | **the last one** | the smoothest speed of all that reached every leg ([2 Dec](history/league-results-2026-12-02.md)) |
| **Whole stack** | Nav2 (the standard one) or ours | **ours** | the best of ours kept right and reached every leg; Nav2's follower reached 3 of 6 on University Drive |
| **The simulator** | Gazebo, CARLA (never run against a server), Ravensim | **Ravensim** | faster, and it runs on a Mac |
| **Messages between programs** | Fast DDS, Cyclone DDS | **Cyclone** | 25 minutes each: up to 0.48 s late, against never over 0.05 s ([why](mac.md#why-we-use-cyclone-dds)) |

What went, with its best score and how to get it back: [Lessons learned](history/lessons-learned.md).

## Together: the surprise

Scoring each part alone was not enough. Three times the answer changed when the parts met.

### 1. The calmest planner did not suit the best follower

3 December, University Drive, sway:

| | with MPPI | with the MPC |
|---|---|---|
| Our lane planner | 0.056 | **0.046** |
| Hybrid-A* | **0.024** | 0.097 |

Hybrid-A* and MPPI were the calmest pair that night. Put the same planner in front of
the MPC and it was twice as bad as the lane planner. **You choose a pair, not a part.**

### 2. The loser became the winner

| Date | On the lot | MPPI | MPC |
|---|---|---|---|
| 2 Dec | the stack as it was | **0.021** | 0.044 |
| 13 Dec | a new path, a new speed plan, the MPC tuned | 0.038 | **0.021** |

The MPC was twice as rough on 2 December. We asked why. Making the car 30 % quicker or
slower than its model hardly changed it, so the model was not the trouble. It followed every
small wiggle in the path it was given. A smoother path and a speed planned ahead fixed the
lot; one setting (the cost of a sideways lurch) fixed the faster roads. Then it won ([the hunt](history/league-results-2026-12-02.md#the-mpcs-sway-tuning-or-model-2-dec-afternoon)).

### 3. A safety part that made the car worse

A filter that trimmed unsafe commands looked good alone: it would have touched 2 % of them.
Switched on in the whole car, it reached 9 of 12 legs, where the car without it reached 12.
Its job moved inside the MPC.

### The whole car, driven again and again

| When | What | Result |
|---|---|---|
| 3 Dec | seven set-ups, two followers, the lot and University Drive | **196 of 196** legs |
| 13 Dec | the final choice: three tours, 3 runs each | **30 of 30** legs |
| 15 Dec | the cone course, 5 times | 5 of 5 |
| 15 Dec | the same with a walker in the way | **3 of 5**: it lost its goal when its position was a second old. Fixed: 3 of 3 a week later |
| 22 Dec | pass or wait, 6 cases, 3 runs each | 18 of 18; the next day 16 of 18. The two that failed, run 5 times more each: 10 of 10 |

On 22 December these drives found three bugs that 2,196 unit tests had missed
([which](release-0.9.md#found-and-fixed-on-22-dec)). That is why we need both.

It happened again on 30 December. Every unit test passed, but in the whole car a **dead
brake was never reported**. The unit tests used smooth, perfect wheels. The real car's wheels
count 8 pulses a turn, so their speed jumps about, and that hid the fault. It is
[fixed](release-0.9.md#tested-again-on-30-december), and tested with the car's own wheels now.

## Characteristics: making the virtual car the real one

A simulator is only as good as its numbers. So we measure what the real car is like, and put
that back in.

```text
  drive a simple test ──▶ record it ──▶ fit the numbers ──▶ vehicle.yaml
  (a step of throttle,                   (car-fit)               │
   brake or steering)                                            ▼
          ▲                                            the simulator, the MPC,
          │                                            the limits: all read it
          └──── compare the two, on a run it has not seen ◀──────┘
```

A **step test** is a sudden, simple push: "steer 10°, now". How late it starts, how fast it
gets there and how it settles tell us what the car is.

| What | From the real car? |
|---|---|
| The IMU's noise | ✅ two hours standing still, twice ([IMU noise](imu-noise.md)) |
| 18 sizes and positions | ✅ 8 December ([Car numbers](car_measurements.md)) |
| Throttle, brake and steering: how late, how fast | ⬜ **the tests are built and pass in the simulator; the car's numbers are still guesses** |
| The springs, the weight | ⬜ the same |

How each test goes: [Actuator tests](actuator-tests.md). The fit is checked on a run it
has not seen, so it can't mark its own homework.

## When it goes wrong

| We do this | To see |
|---|---|
| Stop, freeze or bend a sensor while it drives | the car stops, and says why |
| People drawn at random, some from behind a box | it stops for people nobody planned |
| **A car with hidden differences** from what the stack was told | it still drives when our numbers are wrong |
| New sensor noise each run | a pass wasn't luck |

On 26 December: 10 of 10 random people, the closest 0.40 m clear (two more walked into the
car once it stood: the pretend people are blind). With hidden differences it is
weaker: it began to pull out behind a queue in 2 runs of 4. So **passing is off on the real
car** ([known issues](release-0.9.md#known-issues)).

## What this does not prove

| Not proven | What will |
|---|---|
| That the same choice is best on the real car | the same tests on the car, step by step ([Every step](every-step.md)) |
| That our model is like the car | the step tests, on stands and then in the hall |
| Anything from a single run | 3 runs or more: some of our early scores were 1 run, and say so |

**The method is the part to keep.** The next team can swap in a better algorithm, drive the
same routes, and see if it is better ([Trials](trials.md)).
