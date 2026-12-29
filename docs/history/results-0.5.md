# Results 0.5: the full virtual run

15 Dec 2026, on a MacBook (16 cores, 48 GB), at `next-13dec` f5b5ddbeb plus the test fixes
below. The navigation group (`nav_group:=true`) is the default in the simulator and on the
car. Nothing else ran on the computer. **Everything here is the simulator: nothing ran on
the real car.**

## The tests (W9)

| What | Result |
|---|---|
| `pixi run build` | 76 packages |
| `pixi run test` | 2401 tests, 7 failed, 6 skipped |
| The 7 failures | `test_car_file_launch.py`: six tests looked for the follower as a program of its own. It now runs inside the navigation group. Fixed (each part as its own node in those tests; one new test checks the group holds it) |
| After the fix | aav_bringup: 326 tests, 0 failed; lint clean |

## Driving in the simulator (W10)

| Run | Result | Key numbers |
|---|---|---|
| Test ladder, `ladder all --sim --headless` | **6 of 6 built rungs pass** (1, 2, 3, 4, 5, 7) | rung 1: 230 s, rung 7: 141 s |
| Course `s-course`, 2 runs | **2 of 2 pass** | 5 of 5 gates, 119 s, 144 m, closest cone 3.4 m |
| Course `s-course-walker`, 2 runs | **2 of 2 pass** | 5 of 5 gates, 247-435 s, closest cone 2.8 m |
| Parked car, `sim-check --parked-car` | **pass** | seen at 17.8 m, went round it 1.18 m clear |
| Lot tour, 2 runs (reversing, the default now) | **8 of 8 legs** | turn back 30-32 s, backed up 4-7 m |
| One virtual car, `virtualcars mppi --loop` | **drives** | 2 goals reached in 5 min |
| Two virtual cars, `virtualcars mppi mpc --loop` | **drives** (after the fix; before it, failed 2 of 2) | 11 min: MPPI 6 goals reached, MPC 9 (1 lap), 0 failed; each car's Ravensim held the other |

## Peer-to-peer world

| Check | Result |
|---|---|
| One car, a person from `crowd` in front | the car went round: 1.99 m out, 1.88 m clear |
| The web page's VIRTUAL bar | shows "VIRTUAL: 1 person" (headless Chromium) |
| Two virtual cars see each other | **yes**, on the campus, 160 m to 720 m apart (see below) |

### Why two cars didn't see each other

| | |
|---|---|
| Cause | `world_link` passes on only bodies within 150 m of the car. On the campus the two cars start 160 m apart, so neither was placed, and each waited on "0 of 1 other cars placed" |
| Fix | a virtual car with `sim_bodies` sets `whole_map`: its Ravensim is the whole map, so it takes every body, near or far. The real car keeps 150 m |
| Test | `aav_peer/test/test_world_link.py`: a car 200 m away is passed on with `whole_map`, not without |

## The Places pages (W10)

| Page | Press | Result |
|---|---|---|
| Lab | RECORD | one room pass, 300 clouds, 734 cells |
| Lab | BAKE | baked: 734 still cells; the things node read it |
| Hall | LEARN | pass 1 recorded (61 s) |
| Hall | BAKE | refused, as designed: it needs 2 passes (not run further) |

## What it costs (W10)

| Run | Processes | CPU | Memory |
|---|---|---|---|
| One virtual car (campus, no cameras) | 41 | 1.7 cores | 2.2 GB |
| Two virtual cars | 83 | 3.0 cores | 4.4 GB |

The simulator takes about half a core. Each Python sensor node takes 12-22 % of a core.

## Ready for the car (W11)

| Check | Result |
|---|---|
| `virtualcar stack:=car` starts | yes, in one navigation group |
| `pixi run check virtual` | 121 topics ok; 9 fail, all the cameras and the stop-sign detector (started with `cameras:=false` on purpose) |
| Web page | ROS 57/57 OK, ESP32 CONNECTED, every sensor OK |
| `pixi run car-kit` | built: `car-kit/` in the worktree, 2.2 GB (Jazzy for linux-aarch64, the source and bundle, the Rust crates, models, maps); its biggest file fits FAT32 |

## Open

| What | Next |
|---|---|
| Forward-only has no back-up | a design (option 2): a short back-up where something sees behind |
| Hall BAKE | test with two real passes on the virtual car |
