# Driving tests, 15 Dec

How reliably does the virtual car drive? The same test, run again and again.

- **Code:** 0.5, branch `next-13dec` (PR #83), at `79d15a1d1`.
- **Where:** Ravensim on a Mac, headless, no cameras, one simulator at a time.
- **How:** `pixi run course <course> --follower <mpc|mppi>` (`tools/course_run.py`).
- **Cut short:** the campaign stopped early (token budget). Rows marked *not run* wait
  for the next test phase.

## The answer

| Test | Follower | Runs | Passed | Note |
|---|---|---|---|---|
| s-course | MPC | 5 | **5 of 5** | steady: 112-123 s |
| s-course-walker | MPC | 5 | **3 of 5** | both fails: the planner's 1.0 s pose-age limit |
| s-course | MPPI | 1 | 1 of 1 | only one run |
| s-course-walker | MPPI | 0 | - | not run |
| Parked car | - | 0 | - | not run |
| Lot tour, MPC vs MPPI | - | 0 | - | not run |
| Campus routes | - | 0 | - | not run |
| Ladder, `all --sim --headless` | - | 0 | - | not run |
| Oncoming lane | - | 0 | - | not run |
| Crowd / walker P2P | - | 0 | - | not run |

One more start (s-course, MPC) gave no score: the test could not place its cones
(problem 3). It is not counted above.

## s-course, MPC

| Run | Gates | Closest cone | Stop, from last gate | Time |
|---|---|---|---|---|
| 2 | 5 of 5 | 3.57 m | 0.96 m short, 0.21 m aside | 113 s |
| 3 | 5 of 5 | 2.81 m | 0.96 m short, 0.33 m aside | 123 s |
| 4 | 5 of 5 | 3.66 m | 0.97 m short, 0.17 m aside | 113 s |
| 5 | 5 of 5 | 2.68 m | 1.00 m short, 0.11 m aside | 112 s |
| 6 | 5 of 5 | 3.91 m | 0.95 m short, 0.23 m aside | 115 s |

No cone touched, always inside the area, always stopped. Distance 142-145 m.

## s-course-walker, MPC

A walker paces back and forth across the first straight (`then: back`).

| Run | Result | Gates | Closest cone | Time | Wait at the walker |
|---|---|---|---|---|---|
| 1 | **fail** | 0 of 5 | 5.26 m | 332 s | stuck 5 min, then the planner's error 202 |
| 2 | pass | 5 of 5 | 2.86 m | 200 s | 107 s |
| 3 | **fail** | 4 of 5 | 2.92 m | 185 s | 110 s; then error 202 on the last leg |
| 4 | pass | 5 of 5 | 3.15 m | 191 s | 91 s |
| 5 | pass | 5 of 5 | 2.52 m | 147 s | 50 s |

The car never touched the walker or a cone. It waits a long time (50-110 s) for a gap.

## s-course, MPPI

| Run | Gates | Closest cone | Time |
|---|---|---|---|
| 1 | 5 of 5 | 3.62 m | 119 s |

## Problems found

| # | Problem | Repeats? | Where | Suggested fix |
|---|---|---|---|---|
| 1 | A goal is lost when `map -> odom -> base_link` is 1.2 s old: the planner answers 202, the navigator aborts | 2 of 5 walker runs | `ros/plan/aav_planner/crates/planner-node/src/lib.rs:658` | the navigator retries a 202 for a few seconds before it aborts (or the planner waits for a fresh transform) |
| 2 | The car waits 50-110 s, once over 5 min, for a walker pacing across its lane | every walker run | behaviour's WAIT (`cap 0.30 m/s`) | find out why the gap is not taken; a time limit, then plan round |
| 3 | The test could not place cone 1: Ravensim's answer to `spawn_entity` was lost (Fast DDS: "Error while sending service response ... Timeout") | 1 of 17 starts | `tools/course_run.py:250` | ask again, up to 3 times, before giving up |

## Not run yet

The parked car (5), the lot tour (3 + 3), three campus routes, the ladder (2), the
oncoming lane (3), the crowd P2P case (3), and the walker course with MPPI (3).
