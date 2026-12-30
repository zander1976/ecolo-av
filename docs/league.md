# What the car runs, and why

One algorithm for each job. The real car and the virtual car run the same ones (Ben,
13 Dec: "Car = ours"). None of it has driven the real car by itself yet.

| Looking for | Page |
|---|---|
| the switches you give when you start | [Switches](switches.md) |
| how we got to these: the kinds of test, and the surprises | [How we chose](how-we-chose.md) |
| what we tried and took out, with its last score | [Lessons learned](history/lessons-learned.md) |
| the rules for trying something new | [Trials](trials.md) |

## The picks

The file is `ros/bringup/aav_description/config/stacks.yaml`: the stack `ours` (the
simulator) and `car` (a copy of it).

| Job | What runs | Why it was picked |
|---|---|---|
| **Where am I** | two EKFs (wheels, IMU, GPS), corrected sideways by the painted lanes; the lidar's map (NDT) joins in where the place has one | NDT took the error from 17 cm to 1.8 cm in the simulator; without a map, GPS alone still works |
| **What is in the way** | our costmap, from the map's 64 m squares round the car | the same drive as the whole map, for a third of the memory |
| **Which way** | the right lane's centre, from the map's lane layer. Off the lanes (a lot), the lattice planner | 0 % of the time over the centre line, where other planners spent 45-74 % |
| **How fast** | one trajectory: a speed for each moment ahead, with a jerk limit | smooth, and it sees a stop coming |
| **Follow it** | the one MPC | the calmest we scored: 30 of 30 legs, and half the CPU of the one before |
| **The road's rules** | the behaviour planner: stop signs, people, anything moving, parked things | one state machine, one reason on the screen for each wait |
| **Kerbs** | the lidar's step finder, with a memory | a 0.3 m kerb stops the car 0.8 m before it; before, it drove into it |
| **Gentle commands** | our smoother | it knows how fast the steering can turn |
| **The safety locks** | the stop zone, the watchdog, the geofence, the e-stop, the heartbeat | **never swapped**: [RavenSafety](arch-safety.md) |

With no lane map on the car's computer, the lane parts step back by themselves: the EKFs
without the lanes, and the lattice for the path.

## The scores behind the picks

In our simulator, never the car.

| When | What was scored | Page |
|---|---|---|
| 20 Dec | the map's lane layer: sway within 10 % of the file it replaced, and in its lane more | [the lane layer](history/trials-2026-12.md#the-lane-layer-gate-2-the-third-time-20-dec) |
| 13 Dec | the MPC: sway 0.021 on the lot, 0.038 on University Drive, 0.093 on the campus | [13 Dec](history/league-results-2026-12-13.md) |
| 12 Dec | the GPS drift, with the lidar's map and without | [12 Dec](history/league-results-2026-12-12.md) |
| 3 Dec | the full stack: 196 of 196 legs | [3 Dec](history/league-results-2026-12-03.md) |
| 2 Dec | everything we had then, one swap at a time, with comfort | [2 Dec](history/league-results-2026-12-02.md) |

**Sway** is the sideways push a passenger feels, in m/s², without the steady push of a
corner. Lower is calmer.

These are the baseline now: `pixi run nightly` runs the same drives again and draws the
graph ([Nightly](nightly.md)).

## Change a pick

1. Score the new one the way [Trials](trials.md) says.
2. A person says yes. A number alone never changes the car.
3. Change it in `stacks.yaml`, and here.
4. The old one goes: its score to [Lessons learned](history/lessons-learned.md), its code to
   a `save/` tag.

The page as it was while many algorithms competed, with every challenger's score:
[the league, December](history/league-2026-12.md).
