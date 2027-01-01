# Hints between vehicles: share what you see, not only where you are

* **Author:** Ben Woodhead
* **Status:** Working between virtual cars (30 Dec): shared, drawn, and demo 1 passes. Off on
  the real car; never tried on one
* **Builds on:** [one world, many peers](2026-12-14_p2p-world.md), [RavenBody](2026-12-15_raven-body.md)
  (the drone), [join the world](../join-the-world.md), [maps from drives](../maps-from-drives.md)

## Overview

Ben, 28 Dec: *"other cars should be hints not facts. I trust my car's sensors but I can get a
sense outside of that using other cars."* And: *"maybe over a blind hill there is stopped cars
that I don't know about."*

Today each vehicle shares **where it is**. This adds **what it sees**.

```text
   drone: sees a person ──hint──▶ our car: draws "drone sees a person, 2 s ago"
        ╲                              │
         ╲  the truck hides them       ╳ its own camera can't see them yet
          ▼                            │
        person ◀───── truck ───────────┘
```

## How well it works (30 Dec)

`pixi run -e ml hidden-person`: two whole virtual cars, a parked truck, and somebody who
appears behind it. The van up the road sees them. The car can't.

![The car's view: a parked truck, and behind it a dashed outline marked PERSON, van sees them, 0.2 s ago](../img/hidden-person.png)

| | Six drives |
|---|---|
| Warned after they appeared | 0.5 to 0.9 s |
| Before its own sensors found them | **19 to 22 s** (25 m away, against 8 m) |
| The warning's place | 0.2 to 0.3 m off |
| Once the car saw them itself | the warning went at once |

The seconds are this street's, at 1 m/s: a faster car, or a shorter truck, gives fewer. What
carries over is **25 m against 8 m**. In a seventh drive the Mac itself stalled for a second
at a time: the car lost its own sight of them, and rightly showed the hint again.

**What it does not show:**

- **Real radios, two computers, a real car:** not tried. Both cars ran on one Mac.
- **A real poor GPS:** only a van made wrong on purpose (below).
- **Second-hand hints on the road:** tested with a pretend third vehicle. On one network
  everybody hears everybody, so nobody needs passing on yet.
- **The drone:** it shares through the same node, but nobody has shown that the detector knows
  a person from above.

### When the other one is wrong (31 Dec)

The same drive, with the van's words changed on their way to the car: moved along the road, as
if its GPS were off and it didn't know, or late. Or the van sees somebody who isn't there.
Three drives each (2 m: two, the car didn't set off in the third).

| The van is | The warning's place | Sooner than its own sensors | Then shown beside the real person, in plain view |
|---|---|---|---|
| right | 0.2 to 0.3 m off | 18 to 23 s | no time |
| 1 s late | 0.1 to 0.3 m off | 17 to 27 s | no time |
| 3 s late | 0.1 to 0.3 m off | 15 to 31 s | no time |
| 1 m off | 1.1 to 1.2 m off | 18 to 19 s | **0 to 6 s** |
| 2 m off | 2.1 to 2.2 m off | 18 to 19 s | **14 s**: until it had driven past |
| 5 m off | 5.1 to 5.2 m off | 18 to 19 s | **14 s** |
| wrong: nobody is there | - | - | **14 to 37 s** |

- **Late is cheap here:** somebody standing still is still there 3 s on. Somebody walking was
  not tried: at 1.5 m/s, 3 s is 4.5 m.
- **Wrong about its place still warns in time**, but from about 2 m on the car can't tell that
  the warning and the person it sees are one, and shows both.
- **A false one stays** as long as the other vehicle says so. Since 31 Dec it can
  [fade](#i-can-see-that-spot-and-nobody-is-there-31-dec).
- **It hangs on the camera's names.** With the simulated van and all it saw moved 1 m, its
  camera named the person in 25 of 344 looks, not in all: nothing was told, and nobody warned.

Try it: `pixi run -e ml hidden-person --van-off 2`, `--late 3`, `--false-one`.

### I can see that spot, and nobody is there (31 Dec)

A warning **fades** where the car's own lidar sees past its place. It never goes.

```text
 lidar ●──────── a beam ────────▶ ✕ the road behind
            ╎ where they ╎
            ╎ would stand╎   through it, under the waist: nobody met
```

| The lidar | The warning |
|---|---|
| beams went through **all** of where they could stand, and hit what is behind | a quarter of its trust after 2 s, and the words "we see nobody there" |
| something stands in there | at once as strong as before |
| a truck in the way, no beam back, or over about 26 m away | as strong as before |

"Where they could stand" is two sigmas round: the other's doubt and the car's own. So
**it works only when both know well where they are.** With a plain GPS each says "I may be 5 m
off", and nothing fades: they may stand where the car didn't look. That is right, not a fault.

Ten drives in Ravensim. "Knows its place" is the simulator's own truth, 1 cm of doubt: as a good
RTK fix, or better.

| The van | Knows its place | Drives | The warning |
|---|---|---|---|
| sees somebody who isn't there | yes | 3 | faded as the place came into view |
| sees somebody who isn't there | plain GPS | 1 | never faded: 14 s at full strength |
| right: they are behind the truck | yes | 2 | **never faded**, warned 18 to 19 s sooner |
| right: they are behind the truck | plain GPS | 1 | the same |
| 5 m off, and sure of its place | says so | 2 | faded, but **about 3 s too soon**: the real person was still hidden |
| 2 m off, and sure of its place | says so | 1 | faded half a second after the place came into view; the real person was in plain view too |

- **The price:** a vehicle that is wrong about its place and doesn't know it can make a true
  warning fade early. So it only fades, and the car drives the same either way.
- **Somebody lying down**, or a child behind a low wall, is under the beams.
- **On a slope** the heights are measured from the road under the car: not tried.
- What one car sees past, it doesn't tell the others.

Try it: `pixi run -e ml hidden-person --false-one --launch truth_pose:=true`.

**Found on the way:**

| Found | Now |
|---|---|
| An echo's stamp can seem a few ms newer than the original's (each vehicle moves it to its own clock), so it took the original's place and its trust | the same look within 0.4 s: the shorter way wins |
| Two vehicles each see an end of a truck, their middles over 2 m apart: a second vehicle was shown | long things are matched by their boxes. A person never is: somebody against the truck is still shown |
| The one behind me sees my car, and tells me | a vehicle of the world is never told of, nor shown |
| A thing that never moved is told only once a camera has named it, or every pole would be a warning | in the simulator that takes `things_names:=true` |

## Degrees of trust

Ben, 29 Dec: *"First person is me, second person is someone I am talking to that sees something
and third person is the next level. Each level gets less trusted but gives the car some
notification that something might be wrong."*

| Degree | Who saw it | The car |
|---|---|---|
| 1st | my own sensors | drives and stops on it |
| 2nd | somebody I hear | shows a warning |
| 3rd | somebody they heard | shows a fainter one, and passes it on no further |

- **Joining and leaving need no sign-up.** Whoever goes quiet fades in 5 s.
- **An echo is not a witness.** One sighting told by three vehicles is still one sighting.
- **A second witness adds trust**, if it saw the thing itself. One sender counts once, however
  many names it passes on.

The shares (0.7 for the 2nd degree, 0.4 for the 3rd) are guesses until the demos.

## The rules

| Rule | Why |
|---|---|
| **A hint is shown. It never moves or stops the car** (Ben, 28 Dec) | a wrong or fake hint must not cause a crash |
| **A hint never says "clear"** | silence means "nobody told me", not "nobody is there" |
| The first one to see it signs it: who, when, how sure | the same person, passed round, must not become three |
| A place the car sees past: the warning fades, and stays | its lidar can miss somebody low, and the other may be wrong about where |
| Old hints fade, then go | a person from 10 s ago has moved |
| No leader | each vehicle places the hints on its own map |
| Facts only: place, speed, size, name | nobody's intentions |

## What we have, and what is missing

| Part | Today | Missing |
|---|---|---|
| Vehicles share their own place | yes: `/world/bodies`, domain 101, 20 Hz | |
| A drone flies and joins the world | yes: `pixi run drone`; its camera looking down is built (29 Dec) | the detector not tried from above |
| Each car lists what it sees | yes: `/world/things`; the drone's `/world/people` | |
| Sharing that list | yes: `/world/hints` and `world_hints` (30 Dec) | two computers |
| Drawing it in the scene | yes: dashed, seen through walls, with who and how old (30 Dec) | SEE & HEAR's row; the car's own HUD |
| A plane | | its physics; later, when somebody needs one |
| The real moving things, played again | the street: `map-drive`, `twin-world` | tracks from a bag into the crowd's paths |

## The message

One `Hints` message for each vehicle, on domain 101, 5 times a second: at most the nearest
100 things it sees now and is sure of, that a camera named or that really moved. Each hint:

| Field | Means |
|---|---|
| `observer` | who saw it first, with their own eyes |
| `number` | the observer's number for it: with `observer`, one of a kind |
| `kind` | person, car, stop sign, animal, unknown |
| `seen_at` | when it was last seen (the wall clock) |
| `pose`, `twist`, `size` | on the shared map |
| `position_sigma`, `confidence` | how sure: its own doubt plus the observer's doubt about where it is itself |
| `hops` | 0: from the observer (2nd degree); 1: passed on once (3rd). More is dropped |

## How a vehicle merges them

1. **Drop** its own hints come back, another map's, and any over 5 s old.
2. **Move** each to now at its speed; its doubt grows with its age.
3. **Match** it to what I see myself. The same thing: mine wins, and the hint is not drawn.
4. **Join** two observers' hints of one thing with covariance intersection: it stays honest
   when we can't tell whether they are independent. With a round doubt that is the surer
   one's place.
5. **Draw** the rest: dashed, with who and how old.

A shared curb or sign can later line up two vehicles whose GPS is poor. The first version uses
the shared map.

## The drone's eyes: from a pixel to the world

Ben, 28 Dec: *"if it's tilted so is the camera ... we have to relate the model space to world
space."* The camera is bolted on, so every picture is read with the drone's tilt **at the
moment it was taken**:

```text
pixel ─lens─▶ a ray from the camera ─mount─▶ from the drone ─roll, pitch, yaw─▶ in the world
      ─from the drone's place─▶ where it meets the ground = the target
```

| Without the tilt | At 10 m up, 10° over | the target is **1.8 m** from where it seems |
|---|---|---|

The same steps place a person it sees (demo 1) and a landing target. For landing:

| Part | Today | To build |
|---|---|---|
| Mass, gravity, thrust, drag, momentum | yes (`sim-core` `drone.rs`); wind and gusts (29 Dec) | |
| Turning | built 29 Dec: torque from four rotors against the URDF's `inertia` | |
| The camera | built 29 Dec: a downward one on the quad, drawn with its full roll, pitch and yaw | |
| The target | built 29 Dec: `models/landing_pad`, an AprilTag marker; its corners give its place **and** its turn (`aav_drone`) | |
| The landing | built and flown in Ravensim 29 Dec: over the target, down only while it is in view, up again if it is lost | |

## The demos

| # | Story | Passes when |
|---|---|---|
| 1 | **The hidden person.** Someone stands behind a parked truck. The drone sees them; the car can't | the car draws the hint before its own camera sees them; we write down **how many seconds** |
| 2 | **The blind hill.** Stopped cars past the top; the car in front tells the one behind | the same, in seconds |
| 3 | **The red light.** A car comes from behind a building at 50 km/h, its light red | the car is drawn; the hint says whether it still has room to stop (speed and distance only) |
| 4 | **It really happened.** A recorded person walks again, at the same time, in the rebuilt street | their path is within 0.3 m of the recording |

Each is one command, ends PASS or FAIL, and opens in Rerun with both vehicles' views on one
timeline. Every demo also runs with the hints **off**: the car must drive exactly the same.

## Steps

| Step | Build | Test |
|---|---|---|
| 1 | The drone's eyes: a camera looking down on the quad, the detector, its things on the map | it names a person standing in the open, within 1 m, hovering and tilted |
| 1b | Land on a target: the marker, the landing, rotational inertia, then wind | 20 landings from 10 m, each within 0.2 m of the middle |
| 2 ✅ | `Hint.msg`, `Hints.msg`; the merge, in Rust with no ROS | the rules above, one test each; a hint that comes back is dropped |
| 3 🟡 | The node `world_hints` | two peers on one laptop ✅, then two laptops |
| 4 🟡 | The viewer draws hints ✅; SEE & HEAR gets a row for them | seen |
| 5 🟡 | Demo 1 ✅ (a van in the drone's place), then 2; then demo 1 with poor GPS, late hints and a false one ✅ (31 Dec, made wrong on purpose) | PASS, and the number |
| 6 | Tracks from a bag into the crowd: demo 4 | 0.3 m |
| 7 | A virtual traffic light that says its colour: demo 3 | PASS |

## Libraries

| Library | Licence | Where | When |
|---|---|---|---|
| `rerun` | MIT or Apache-2.0 | both views on one timeline, beside the bags (they stay the record) | step 5 |
| `postcard` | MIT or Apache-2.0 | small hints over a slow radio | real radios |
| `ed25519-dalek` | BSD-3-Clause | signed hints: no invented people | before any road |
| `factrs` | MIT | lining up several vehicles on shared landmarks | after step 5 |
| `kiddo` | MIT or Apache-2.0 | the nearest things, quickly | hundreds of things |
| `zenoh` | Apache-2.0 or EPL-2.0 | many vehicles on poor WiFi | only if Cyclone's static peer list fails |

## Questions

| # | Question | Suggested |
|---|---|---|
| HQ1 | May "it has no room left to stop" be said? It is braking arithmetic, not a guess at what a driver will do | yes, for demo 3 only |
| HQ2 | May a hint ever slow the car? | no (Ben, 28 Dec: hints only) |
| HQ3 | The real car: does it send hints on car day? | receive and draw only, at first |
| HQ4 | Planes? | when somebody has one to fly |
| HQ5 | News that stays true for minutes (an accident 10 cars ahead) must live longer and go further than 5 s and one hop. How? | its own kind of hint, after demo 1 |
