# Test courses on campus parking lots

* **Author:** Ben Woodhead
* **Status:** Decided (Ben, 10 Dec), in the simulator first (TODO 332). Steps 1 and 3 built 10 Dec: `pixi run course s-course`
* **Date:** 2026-12-10
* **Builds on:** [the digital twin](2026-12-03_digital-twin.md), the test ladder
  ([proving it](../proving-it.md)), `tools/campus_routes.yaml`

---

## 1. The idea

Ben, 10 Dec, looking at the map's demo: "use parking lots and draw our own plan on top".

A **course** is a small file: which lot, where the cones stand, which points to pass. The same
file is used four times:

```text
                        one course file (lot P5, the S)
                                     |
        +----------------+-----------+-----------+------------------+
        v                v                       v                  v
   the street map   the simulator          the car's planner   the score
   draws it on      stands cones at        drives it, as it    passed, or why
   the real lot     the same places        drives any goal     not, in Tests
```

Today's demo on P5 looks like this but tests nothing: its car is pretend, and it follows a fixed
line with no planner.

## 2. Which lots

Sizes from OpenStreetMap (© OpenStreetMap contributors), m² of the whole lot:

| Lot | Size | Good for |
|---|---|---|
| **P5** | 14,700 | the first one: big, and near the middle of our map |
| P7 | 36,800 | longer courses and higher speed; the far north of the campus |
| P6 | 19,500 | a spare |
| P4 | 2,900 | tight turns and parking; the car already starts there in the twin |

Painted bays, islands and lamp posts are not all on the map. **A lot must be walked and measured
before the car drives a course on it.**

## 3. The course file

`tools/courses/<name>.yaml`. Positions are metres from the course's own corner, so one course can
move to another lot by changing one line.

```yaml
name: s-course
about: an S round two rows of cones
lot: P5
corner: {x: 199.3, y: 121.7, deg: 22.6}   # where the course's own (0, 0) is, map frame
area: [60, 36]                            # m; nothing of the course is outside it
start: {x: 5, y: 6, deg: 0}
gates:                                    # passed in this order, the last is the stop
  - {at: the first straight, x: 28, y: 6, deg: 0, width: 6}
  - {at: the first turn, x: 52, y: 12, deg: 90, width: 8}
  # ...
cones:
  - [16, 12]
  # ...
speed: 1.5                                # m/s at most; the car's own limits still hold
```

The whole file: [`s-course.yaml`](../../tools/courses/s-course.yaml). It lies between P5's two
lamp posts, as OpenStreetMap has them: nobody has measured the lot yet. The lots' outlines are in
[`lots.yaml`](../../tools/courses/lots.yaml).

## 4. What already exists

| Need | Use | New work |
|---|---|---|
| the real lot's outline and name | `map-core`'s `campus.rs` | none |
| cones in the simulator | `/vehicle/sim/spawn_entity`, the proving ground's cone | a cone as its own model (done) |
| the goals, one after another | `tools/campus_routes.py`'s `Tour` | read gates instead of a loop |
| the score | `tools/rung_measures.py` | gates passed, cones touched |
| Run and the result | the test ladder and the Tests tab | courses as one more list |
| a cone only the planner sees | [ghost obstacles](../ghost-obstacles.md) | more than one at a time |

## 5. The score

| Question | Pass |
|---|---|
| Through every gate, in order? | yes |
| Touched a cone? | never, with the car's whole outline, not its middle |
| Left the area? | never |
| Stopped at the end? | the car's usual goal tolerance |

Time, smoothness and the closest cone are numbers to watch, not pass marks.

## 6. Steps

| Step | What | Done when |
|---|---|---|
| 1 | the file, its reader and its checks: gates inside the area, area inside the lot, the car fits between the cones | tests pass on a good file and refuse bad ones |
| 2 | the street map draws a course on the real lot | a picture of the S on P5 |
| 3 | the simulator stands the cones; the real planner drives it; the score | the S passes, and fails when a cone is put in the way on purpose |
| 4 | courses in the Tests tab | Run on a laptop, the result on the page |
| 5 | the real lot: empty, coned off, a person at the e-stop | the same file, the same score |

| Step | State |
|---|---|
| 1 | **built** 10 Dec: `tools/courses.py`, 24 tests |
| 2 | not yet |
| 3 | **built** 10 Dec: `tools/course_run.py`, a cone model, 7 drives (below) |
| 4, 5 | not yet |

### The first drives (10 Dec, simulator, no cameras)

| Drive | Controller | Passed | Closest cone | Time |
|---|---|---|---|---|
| the S, twice | MPPI | yes, yes | 2.70 m, 2.90 m | 118 s, 118 s |
| the S, twice | the MPC | yes, yes | 3.11 m, 2.43 m | 114 s, 113 s |
| an extra cone in its way | MPPI | yes: went round it | 2.08 m | 120 s |
| an extra cone in its way | the MPC | yes: went round it | 2.44 m | 114 s |
| **blocked** by a fence of cones | MPPI | **no, as it must be**: drove round outside the area | 0.98 m | 162 s |

![An extra cone on the first straight: the car goes round it](../img/course-s-in-the-way.png)

![A fence across the course: the car leaves the area to get round, and fails](../img/course-s-blocked.png)

* It stops about **0.95 m short** of the last gate each time: the navigator's goal tolerance is
  1.0 m (`nav2.yaml`), so it is done as soon as it is inside that.
* The lanes are 12 m apart, wide for a 1 m car. A tighter course is the next one to draw.
* The simulator's cone is a 0.3 m square post, 0.7 m tall. Whether the real lidar sees a real
  cone is still question C3.

Step 5 waits for the steering and for autonomy on the car (#68), and for leave to use the lot.

**Safety:** a course sends ordinary goals. It never goes round the car's locks, never raises a
limit, and the Tests tab never starts one on the real car.

## 7. Questions

C1, C2 and C5 decided by Ben, 10 Dec. C3 and C4 wait for the real lot (step 5).

| # | Question | Answer |
|---|---|---|
| C1 | Draw courses by hand in the file, or by clicking on the map? | **Decided:** the file first; clicking once two or three courses exist |
| C2 | Does the car get the gates one at a time, or the whole course? | **Decided:** one at a time, as it gets any goal: it tests what we will really drive |
| C3 | Can the lidar see a real cone? The lowest beams may pass over a small one | Open: measure with the real lidar before step 5; tall cones or posts if not |
| C4 | Who asks Carleton for the lot, and for when? | Open: the team decides |
| C5 | Is a course a rung of the ladder? | **Decided:** beside it, not in it: the rungs stay the same for everyone |
