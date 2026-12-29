# Every step, one at a time

From an unpacked car to driving on campus. **124 small jobs.** Each one says exactly what to
do, what it proves, and **what it does not prove**. Do them in order. Put your name on one.

```text
 0 LAPTOP ─▶ 1 SET UP ───▶ 2 BENCH ────▶ 3 HALL ─────▶ 4 LOT ───────▶ 5 ROADS
   learn it    computers,    on stands:    how does it   every driver,  watch traffic,
               sensors,      every sensor, move? where   every way of   then ride along,
               measure it    every STOP    is it?        knowing        then join it
```

| Go to | You will |
|---|---|
| [0 Your laptop](steps-0-laptop.md) | see what a healthy car looks like, break it, swap its parts. **No car needed** |
| [1 Set up the car](steps-1-setup.md) | find the Orin, update every computer, fit every sensor, measure the car |
| [2 The bench](steps-2-bench.md) | prove each sensor and **every way of stopping**, wheels in the air |
| [3 The hall](steps-3-hall.md) | measure how it moves, map the hall, find out where it gets lost |
| [4 The parking lot](steps-4-lot.md) | compare every driver and every way of knowing, then put things in its way |
| [5 The roads](steps-5-roads.md) | record, map, watch real traffic, and then, slowly, drive |

> **The short version**
> - **One change, one test, one number.** Then put it back.
> - **A test that fails is a good day.** It failed here, not with somebody in front of it.
> - **No person ever stands in front of a car that can move.** Pretend people first, then a dummy on a rope.
> - Everything is recorded. If we didn't write it down, it didn't happen.
> - **Almost nothing here has been done on the real car yet.** That is why we need you.

## How to read a card

| The card says | It means |
|---|---|
| **We want to know** | the one question. If you can't answer it at the end, it isn't done |
| **1, 2, 3...** | do exactly this, in this order |
| **It counts when** | the pass. A suggestion: agree on it **before** the test, never after |
| **It proves** | what we may now believe |
| **It does not prove** | what we still don't know. **The most important line** |
| **What can fool us** | a wrong answer that looks right |
| **📷 Take this photo** | we have no picture of it yet. Yours goes on this page |

## The addresses

Everything on the car's network starts with `192.168.1.` The logins: ask Ben. Never write one down.

| What | Address | Open or type |
|---|---|---|
| **The Orin**, the main computer | **192.168.1.140** | its website: <http://192.168.1.140:8780> · `ssh <user>@192.168.1.140` |
| The Motor Pi (the steering, brake and throttle go through it) | 192.168.1.145 | `ssh <user>@192.168.1.145` |
| The localization Pi (the IMU, the GPS and the radar plug in here) | 192.168.1.113 | `ssh <user>@192.168.1.113` |
| The dash (two screens) | 192.168.1.196 on WiFi, .195 by cable | `ssh <user>@192.168.1.196` |
| Camera Pi 1 (the two front cameras) | 192.168.1.108 | the picture: <http://192.168.1.108:8889/front_left> |
| Camera Pi 2 | 192.168.1.118 | |
| The lidar | 192.168.1.201 | its own page: <http://192.168.1.201> |
| The ESP32 (the motor board) | 192.168.1.132 | |
| Your virtual car | this laptop | <http://localhost:8780> · the Garage: <http://localhost:8770> |

Seen between 21 October and 28 November. **They can move**: the first job, [S1](steps-1-setup.md#s1),
finds them again. More about each machine: [Car day](car-day.md#the-machines).

![Which computer does what](img/car-boxes.svg)

*Picture: The car's computers, and what is joined to what.*

## Who does it

Each part needs **one person who leads it**: they don't do it all, they make sure it gets done
and written down. Put your name in `lead:` in [`jobs.yaml`](https://github.com/AAV-2025-2026/ecolo-av/blob/main/docs/jobs.yaml),
or tell Ben.

<!-- leads (made from docs/jobs.yaml by tools/gen_jobs.py: edit that) -->

| Part | Jobs | It takes | Leads it |
|---|---|---|---|
| [Your laptop](steps-0-laptop.md#part-l) | 0 of 11 done | a laptop; no car | ____ |
| [The car's computers](steps-1-setup.md#part-0a) | 0 of 17 done | the car, switched on; the hardware lead for the Orin; nothing moves | ____ |
| [Fit every sensor, one at a time](steps-1-setup.md#part-0b) | 0 of 8 done | the hardware lead; nothing moves | ____ |
| [Measure the car](steps-1-setup.md#part-0c) | 0 of 4 done | two or three people, a tape, string, a phone level, scales | ____ |
| [The sensors, one at a time](steps-2-bench.md#part-1a) | 0 of 11 done | that one sensor; nothing moves | ____ |
| [The real lidar on a virtual car](steps-2-bench.md#part-1b) | 0 of 5 done | the lidar and a laptop; nothing moves | ____ |
| [The actuators, on stands](steps-2-bench.md#part-1c) | 0 of 6 done | the hardware lead; wheels in the air | ____ |
| [Who drives](steps-2-bench.md#part-1d) | 0 of 3 done | the hardware lead; wheels in the air | ____ |
| [The stops, and everything that can fail](steps-2-bench.md#part-1e) | 0 of 8 done | the hardware lead, and a person on the e-stop | ____ |
| [The whole car, going nowhere](steps-2-bench.md#part-1f) | 0 of 1 done | the hardware lead; two parts we do not have yet | ____ |
| [The hall](steps-3-hall.md#part-h) | 0 of 21 done | the car, a spotter at each end, a person on the e-stop | ____ |
| [A parking lot](steps-4-lot.md#part-p) | 0 of 19 done | a closed lot, a safety driver, a person on the e-stop | ____ |
| [The roads](steps-5-roads.md#part-r) | 0 of 10 done | permission for the route, a safety driver | ____ |

<!-- /leads -->

**To take one job:** on any car's page, **Tests, Jobs, I'LL TAKE IT**. Always in a pair: one does,
one writes.

## The safety ladder: who may be in front of the car

Each step uses the **cheapest thing to hit**. Never skip one.

| Step | In front of the car | The car | What it tests | What it can't |
|---|---|---|---|---|
| 1 | a virtual person | virtual | the decision ([L10](steps-0-laptop.md#l10)) | eyes, brakes |
| 2 | **a real person** | virtual | the real eyes ([B16](steps-2-bench.md#b16)) | brakes |
| 3 | **a real person** | real, **wheels in the air** | eyes and decision, on the real computers ([B34](steps-2-bench.md#b34)) | the distance it needs |
| 4 | a virtual person | real, on the ground, slow | the decision and the brakes ([H21](steps-3-hall.md#h21), [P8](steps-4-lot.md#p8), [P16](steps-4-lot.md#p16)) | eyes |
| 5 | **a dummy on a rope** | real, on the ground | all of it ([H12](steps-3-hall.md#h12), [P10](steps-4-lot.md#p10)) | how real people behave |
| 6 | a car driven by one of us | real, closed lot | something big and fast ([P17](steps-4-lot.md#p17)) | strangers |
| 7 | real traffic | real, **parked** | its eyes on strangers ([R8](steps-5-roads.md#r8)) | what it does about them |
| 8 | real traffic | **a person drives**, it only says what it would do | its judgement ([R9](steps-5-roads.md#r9)) | how people react to it |
| 9 | real traffic | real, a safety driver | the end of the road ([R6](steps-5-roads.md#r6), [R10](steps-5-roads.md#r10)) | anywhere else |

**Steps 2 and 3 are the only ones with a person in front, because there the car can't move.**

### Taking over

| You use | The car | You let go |
|---|---|---|
| **The remote**, right stick down | full brake, it is yours | **it stays stopped**, until you drive or give it back |
| **The joystick**, ✕ held | it is yours | **it stays stopped**, until somebody presses **GIVE IT BACK** on the page (`pixi run clear hand`) |
| **Any e-stop** | full brake | it stays stopped, until a person clears it and arms it |
| **ONLY TALKS**, on the Drive tab | it is yours all the time: the computer plans, and can't drive | nothing changes, until you switch it off **and** give the car back |

**Not sure? Press the e-stop.** Everybody sees all three on stands first ([B26](steps-2-bench.md#b26)).

## What each sensor is good and bad at

What we expect, from how they work. **Our tests must find out how true it is for ours.**

| Sensor | Good at | Bad at | Bench | Hall | Lot | Roads | Prove it |
|---|---|---|---|---|---|---|---|
| **Wheels and gyro** (dead reckoning) | smooth, works anywhere, never jumps | drifts: worse every metre, much worse in turns | wheels in the air: **it says 0** | good for a few metres | too short | between two good fixes | [H14](steps-3-hall.md#h14), [H15](steps-3-hall.md#h15) |
| **GPS** | never drifts, knows where on earth | metres off, jumps near buildings | **nothing** | **nothing**, and wrong just after a door | good in the open | bad between tall buildings | [B12](steps-2-bench.md#b12), [H19](steps-3-hall.md#h19), [P15](steps-4-lot.md#p15) |
| **Lidar and a map** (NDT) | centimetres, no sky needed | needs a map; **can match the wrong place**; slides along a plain hall | good | good **with** things along the walls | poor in the empty middle | good, until the street changes | [H16](steps-3-hall.md#h16) to [H18](steps-3-hall.md#h18), [P13](steps-4-lot.md#p13) |
| **Lidar** (what is there) | exact distance, day and night | glass, black things, low things, close to the car; rain. No names | good | good | good | snow, spray | [B8](steps-2-bench.md#b8), [B37](steps-2-bench.md#b37), [P18](steps-4-lot.md#p18) |
| **Camera** | names: person, car, stop sign | no distance; dark, sun, dirt; **false alarms** | poor light | poor light | low sun | all weathers | [B9](steps-2-bench.md#b9), [B39](steps-2-bench.md#b39) |
| **Radar** | dark, rain, fog, and speed | few points, vague shapes, metal clutter | clutter | echoes | good | good | [B11](steps-2-bench.md#b11) |
| **IMU** (feels turning) | instant | drifts; hates vibration | good | good | good | bumps | [B13](steps-2-bench.md#b13) |

**The pattern: each one is weakest where another is strong.** That is why the car mixes them, and
why we test each one **alone** first, then together.

## Which way of knowing where we are

Fill this in as the tests are done. **The worst error, not the average**, against a tape measure.

| Way | 10 m straight, hall | A loop, hall | Furniture moved | Lot, open | Lot, by a building | Says when it's lost? |
|---|---|---|---|---|---|---|
| Wheels and gyro only | ____ | ____ | the same | ____ | the same | never does |
| GPS only | none | none | none | ____ | ____ | ____ |
| Lidar and a map (NDT) | ____ | ____ | ____ | ____ | ____ | ____ |
| Wheels, gyro **and** NDT | ____ | ____ | ____ | ____ | ____ | ____ |
| All of them | ____ | ____ | ____ | ____ | ____ | ____ |
| **What we use here** | ____ | ____ | ____ | ____ | ____ | |

How to read each one, on the Orin (`~/aav-jazzy/aav.sh` in front of each line):

| Way | Command |
|---|---|
| Wheels and gyro | `ros2 topic echo --once /localization/odom/local --field pose.pose.position` |
| GPS, in metres | `ros2 topic echo --once /localization/gps/odom --field pose.pose.position` |
| Lidar and a map | `ros2 topic echo --once /localization/ndt/pose --field pose.pose.position` |
| All of them | `ros2 topic echo --once /localization/odom/global --field pose.pose.position` |

They don't all start from the same zero. So read each **at the start mark** and at every other
mark, and compare **how far each says you moved**.

### Let the computer do the sums

1. Record. Stand **10 s** on each mark, the middle of the **rear axle** over it, the START mark first
2. Copy [`tape-marks.csv`](https://github.com/AAV-2025-2026/ecolo-av/blob/main/tools/examples/tape-marks.csv)
   and put your marks in: metres from the start, x **ahead**, y to the **left**
3. `pixi run measure where bags/<it> --stops` : did it find every stop?
4. `pixi run measure where bags/<it> --marks marks.csv`

| It gives | |
|---|---|
| `where/report.md` | each way's worst error, at which mark, and whether it **knew** it was wrong |
| `where/where.svg` | the marks from above, and where each way put them |

| Then | Add |
|---|---|
| The loop 3 times, or the other way round | `--laps 3`, `--other-way` |
| A straight line | `--turn heading`: the car stood exactly along the tape. Without it, pulling to one side is hidden |
| Somebody waited in between | a `stop` column in the file, to number the right ones |

## Which driver for which job

| Driver | Knows where it is by | Goes round things? | Expected weakness | Our answer (P14) |
|---|---|---|---|---|
| **A person** | looking | yes | gets tired, about a second late | ____ |
| **A pattern**: 5 s up, 10 s hold, 5 s down | nothing | no | curves away, if the steering's middle is off | ____ |
| **So many metres** | counting wheels | no | drifts sideways | ____ |
| **To a point** | GPS and the rest, mixed | no | as good as its GPS | ____ |
| **The map** | all of it | **yes** | needs a map, and a good place on it | ____ |

**They all stop by the same rules underneath**: the stop zone, the sensor watchdog, the fence, the
e-stop, and a person. We test the rules on the bench first, so any driver is safe to try.

![Who drives, on a virtual car's page](img/who-drives.png)

*Picture: Who drives, on a virtual car's page. On the real car these are still commands.*

## Swapping parts: the virtual car and the real one

| | On a virtual car | On the real car |
|---|---|---|
| **The sensors** | dropdowns in the Garage: virtual, real, from another laptop, off | **its own real ones, always.** On stands, a virtual world can feed it, once two parts are fitted ([B36](steps-2-bench.md#b36)) |
| **Who drives** | the Drive tab | the same drivers, by a command for now |
| **The controller** | any gamepad, from any laptop | its own remote and joystick only |
| **The world** | campus, road, lot | the one it is in, **plus** pretend people and cones |
| **What you learn** | does the software work? | does the **car** work? |

**The rule for a swap:** same start, same goal, same day. Change **one** thing. Three runs each. If
the three don't agree, you don't have an answer yet.

## When a test is done

| # | Do |
|---|---|
| 1 | Write what happened in the issue: the number, **and** what surprised you |
| 2 | Add the recording's name and the photos |
| 3 | Failed? Write what you think it was, and what you would try. Don't try it alone |
| 4 | Your name and the date in `jobs.yaml`. Then `pixi run python tools/gen_jobs.py` puts the tick on this site |
| 5 | Tell the next person what you wish you had known |

More: [From the bench to the road](bench-to-road.md) (the same jobs, in short tables),
[The walkthrough](walkthrough.md), [Words](glossary.md).
