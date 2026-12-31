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
- **Poor GPS:** the places agreed to 0.3 m here, though each car said it was sure of its own
  only to about 5 m (the ring in the picture). Next: the same drive with the van's GPS off by 1, 2 and
  5 m, with late hints, and with a false one.
- **Second-hand hints on the road:** tested with a pretend third vehicle. On one network
  everybody hears everybody, so nobody needs passing on yet.
- **The drone:** it shares through the same node, but nobody has shown that the detector knows
  a person from above.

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
| 5 🟡 | Demo 1 ✅ (a van in the drone's place), then 2; then demo 1 with poor GPS, late hints and a false one | PASS, and the number |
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
