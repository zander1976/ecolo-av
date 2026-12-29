# Step by step 4: The parking lot

<!-- Made from docs/jobs.yaml by tools/gen_jobs.py: edit that, never this. -->

Every way of knowing where we are, every driver, and every kind of thing in the way: pretend first, then a dummy. **Never a person.**

What the boxes mean, the addresses and the rules: [Every step](every-step.md).

| Part | Jobs | It takes |
|---|---|---|
| [A parking lot](#part-p) | [P1](#p1) [P2](#p2) [P3](#p3) [P13](#p13) [P15](#p15) [P4](#p4) [P5](#p5) [P6](#p6) [P7](#p7) [P14](#p14) [P8](#p8) [P16](#p16) [P9](#p9) [P10](#p10) [P17](#p17) [P18](#p18) [P11](#p11) [P19](#p19) [P12](#p12) | a closed lot, a safety driver, a person on the e-stop |

---

## A parking lot {#part-p}

**It takes:** a closed lot, a safety driver, a person on the e-stop. **Leads it:** ________

### P1 · **Map the lot**, by hand, 3 laps or more {#p1}

> **We want to know:** Can we map a big open place?

![A lot, in the simulator](img/proving-ground-lot.png)

*Picture: A lot, in the simulator*

**Time, people, things:** 2 h, by hand, a person driving

1. Ask for permission. A closed lot, or a Sunday
2. `pixi run record-drive --name lot`. 3 laps or more, both ways, not on the same line
3. Another day, with other cars parked. That is the point

| | |
|---|---|
| **It counts when** | "good for" the map |
| **It proves** | Material for a map without the parked cars |
| **It does not prove** | The map: P2 |
| **What can fool us** | In an empty lot the lidar has little to hold on to. Drive past the poles and the edges |
| **More** | `pixi run record-drive --name lot`; other days, other parked cars |
| **Name** | ________ |

### P2 · **Take out what moved** {#p2}

> **We want to know:** Is only what stays left in the map?

![A parked car taken out of a map: before and after. In the simulator](img/map-editor-parked-cars.png)

*Picture: A parked car taken out of a map: before and after. In the simulator*

**Time, people, things:** 2 h, on a laptop

1. `pixi run map-area lot bags/<1> bags/<2> bags/<3>`
2. `pixi run virtualcar`. In the Garage: **Edit a map**, then pick `maps/lot`
3. **Box**: drag it over a parked car that is left. **Delete what is in the box**. Label the poles
4. Your name, **Save as a new map**
5. A second person opens the new map, looks at all of it, and puts **their** name on it

| | |
|---|---|
| **It counts when** | no parked cars left in the map |
| **It proves** | The car won't stop for a car that left on Tuesday |
| **It does not prove** | That it is in the right place on the earth: P3 |
| **More** | `pixi run map-area lot bags/<1> bags/<2> bags/<3>`, then the Garage: [Edit a map](map-editor.md#in-the-browser) |
| **Name** | ________ |

### P3 · **Where am I?** GPS against the lidar {#p3}

> **We want to know:** Do the GPS and the lidar agree about where we are?

![Where the car thinks it is, two ways. In the simulator](img/release-0.4-localization.png)

*Picture: Where the car thinks it is, two ways. In the simulator*

**Time, people, things:** 1 h

1. Page: **Places, Test track, USE THIS PLACE'S MAPS**. Every row green
2. Drive one lap by hand, recording. The page shows both places
3. Stop at 6 marks. Write both at each
4. Always apart by the same amount, the same way? The **map** is shifted, not the car

| | |
|---|---|
| **It counts when** | within 0.2 m of each other |
| **It proves** | The map sits right on the earth, so a GPS goal means the right spot |
| **It does not prove** | Which of the two is right: P13 |
| **More** | drive a lap |
| **Name** | ________ |

### P13 · **Every way of knowing, one loop, measured** {#p13}

> **We want to know:** How good is dead reckoning, GPS, the lidar's map, and all of them mixed?

![How they are mixed](img/ekf.svg)

*Picture: How they are mixed*

**Time, people, things:** 3 h, three people

1. 6 marks. Measure each from the start, both directions, with a long tape. **The tape is the truth**
2. Drive the loop by hand, recording. Stop **10 s** on each mark, the middle of the **rear axle** over it. 3 loops, then 3 the other way, a recording for each way round
3. On a laptop: `pixi run measure where bags/<it> --marks marks.csv --laps 3` ([the file](every-step.md#let-the-computer-do-the-sums)). The other way round: add `--other-way`
4. It compares `/localization/odom/local` (wheels and gyro), `/localization/gps/odom` (GPS), `/localization/ndt/pose` (the lidar's map), `/localization/odom/global` (the mix): how far each says you went **from the start**
5. Then turn one off at a time and drive it again. What gets worse?

| | |
|---|---|
| **It counts when** | the table filled: the worst error of each way, and when it happened |
| **It proves** | What each one is worth, and whether mixing really helps |
| **It does not prove** | Every place: the answer changes beside a building: P15 |
| **What can fool us** | Two that agree can both be wrong. Only the tape knows |
| **Nobody has yet** | The tool has only been tried on a simulator's drive. |
| **More** | 6 tape marks round the lot; read every way at each |
| **Name** | ________ |

### P15 · **Where GPS goes bad** {#p15}

> **We want to know:** Where must we not trust it?

**Time, people, things:** 2 h

1. Stand still 5 min at each spot: the open, 3 m from a wall, under trees
2. Drive past each. Does the car's place on the map jump?
3. How long until it is good again?

| | |
|---|---|
| **It counts when** | a map of the lot with the bad spots coloured in |
| **It proves** | Where the lidar's map has to take over |
| **It does not prove** | Tomorrow: the satellites move. Go again at another hour |
| **What can fool us** | It says how sure it is. **It can be sure and wrong.** Compare with the tape, not with what it says |
| **📷 Take this photo** | each bad spot, with what is above it |
| **More** | P13's loop beside a tall building, under trees, and through a gate |
| **Name** | ________ |

### P4 · The car's numbers, faster {#p4}

> **We want to know:** Is the virtual car still like the real one, faster?

![The model beside the car: two lines that should lie together](img/vehicle-model-speed-loop.png)

*Picture: The model beside the car: two lines that should lie together*

**Time, people, things:** 1 h, a safety driver

1. `pixi run actuator-test coast` first, then `speed-up`, `brake --speeds 0.5 1.0`, `circles`
2. Run the same on the virtual car. Put both on one graph
3. More than 10 % apart? The number in `vehicle.yaml` is wrong. Change it by hand, in a pull request

| | |
|---|---|
| **It counts when** | the virtual car still matches |
| **It proves** | We can test at a desk and believe it |
| **It does not prove** | Rain |
| **More** | `pixi run actuator-test speed-up`, `coast`, `brake`, `circles` |
| **Name** | ________ |

### P5 · Hard stops, sharp turns {#p5}

> **We want to know:** How does it behave when it has to?

**Time, people, things:** 1 h, a safety driver, everything tied down

1. 3 full stops from 1 m/s. Measure each. Watch the front dip
2. The sharpest turn, each way, slowly. Does a wheel get light?
3. Again on wet ground, if it rains anyway

| | |
|---|---|
| **It counts when** | how the body leans |
| **It proves** | Our margins: the worst stop, the sharpest turn |
| **It does not prove** | Permission to go faster |
| **What can fool us** | When the nose dips, the lidar looks at the road and can see **a wall that isn't there** |
| **📷 Take this photo** | the front of the car dipping in a hard stop, from the side |
| **More** | 3 stops, a turn each way |
| **Name** | ________ |

### P6 · The course **on the virtual car** first {#p6}

> **We want to know:** Would it get round, before we put it there?

![The S-course in the simulator](img/course-s-in-the-way.png)

*Picture: The S-course in the simulator*

**Time, people, things:** 1 h, a laptop

1. `pixi run course s-course`: 5 times
2. Which gate is tightest? Start there in the real lot

| | |
|---|---|
| **It counts when** | every gate |
| **It proves** | The plan is possible |
| **It does not prove** | The real car's: P7 |
| **More** | `pixi run course s-course` |
| **Name** | ________ |

### P7 · The course for real, 0.3 then 0.5 m/s {#p7}

> **We want to know:** Does it drive a real course by itself?

**Time, people, things:** 2 h, all five people

1. Page: **Tests, Lot**: it says where each cone goes. Measure them out
2. 0.3 m/s, 5 times. Then 0.5
3. Write every cone it touched, and how close it came to the others

| | |
|---|---|
| **It counts when** | 5 of 5 |
| **It proves** | It plans, steers and knows where it is, all at once |
| **It does not prove** | Anything that **moves**: P8 to P10 |
| **📷 Take this photo** | the course from above, with the car on it |
| **More** | [the Lot page](car-day.md#lot-the-lot-page), cones out |
| **Name** | ________ |

### P14 · **Every driver, the same 30 metres** {#p14}

> **We want to know:** Which driver for which job?

![The drivers, on a virtual car's page](img/who-drives.png)

*Picture: The drivers, on a virtual car's page*

**Time, people, things:** 2 h, a safety driver, an **empty** lot

1. A line of 30 m, both ends marked. Always from the same mark
2. A person with the joystick: the one to beat
3. By wheels only: straight ([way 1](a-to-b.md#2-way-1-the-scripted-drive-today)), then with a turn, 10 m ahead and 5 m left ([how](a-to-b.md#by-the-wheels-alone-with-a-turn-29-dec)). To a GPS point: `pixi run drive-to-point --lat .. --lon ..`. The map: click the end
4. 3 times each. Tape-measure where it stopped. `pixi run measure atob bags/<each>`
5. Now a box in the middle of the line. Which go round, which stop, which need you?

| | |
|---|---|
| **It counts when** | a table: each driver's error at the end, its furthest from the line, how smooth |
| **It proves** | The strengths and weaknesses of each, in numbers |
| **It does not prove** | Which is **safest**: they all stop by the same rules, below them |
| **What can fool us** | Good weather for GPS. Try again near the building from P15 |
| **More** | the same start and end, once for each driver; score with `pixi run measure atob` |
| **Name** | ________ |

### P8 · **Virtual obstacles, real car** {#p8}

> **We want to know:** Outside and faster: does it stop for somebody who isn't there?

![A painted obstacle: real car, pretend thing](img/rung5-painted.svg)

*Picture: A painted obstacle: real car, pretend thing*

**Time, people, things:** 1 h, a safety driver, an empty lot

1. Start with `ghost:=true`. A goal 30 m ahead
2. `pixi run ghost ahead 10` while it drives. Measure the gap when it stops
3. 8 m, 6 m, 4 m. At 0.3, then 0.5, then 1.0 m/s
4. Compare with the stopping distance from H8: do they agree?

| | |
|---|---|
| **It counts when** | it stops for somebody who isn't there |
| **It proves** | How late is too late, at each speed |
| **It does not prove** | That it can **see**: P10 |
| **Nobody has yet** | Tried in the simulator only. |
| **More** | start with `ghost:=true`, then `pixi run ghost ahead 10` ([how](ghost-obstacles.md)) |
| **Name** | ________ |

### P16 · **Virtual people run out** in front of the real car {#p16}

> **We want to know:** People don't stand still. Does it cope with somebody **walking** out?

![A person at a crossing, in the simulator](img/proving-ground-crosswalk-live.png)

*Picture: A person at a crossing, in the simulator*

**Time, people, things:** 2 h, a safety driver, a really empty lot

1. In the car's file, `world:`, `accept`: the laptop's name. An empty list means it believes nobody
2. One person, slow, far. Then faster, then nearer, then from behind a (virtual) parked car
3. One who stops in the middle. One who turns back. Two at once
4. Write down the one it couldn't stop for, and why: seen late, decided late, braked late?

| | |
|---|---|
| **It counts when** | it stops or waits for every one, 10 times out of 10, and carries on after |
| **It proves** | How it deals with moving people, with **nobody at risk** |
| **It does not prove** | That real people move like ours, or that the lidar sees them |
| **What can fool us** | The laptop's WiFi drops: the car must stop, not carry on. Try that on purpose |
| **Nobody has yet** | Tried between virtual cars only. The car's file must first say whose people it believes (`accept`). |
| **More** | `world_peer:=true virtual_things:=true` on the car; `pixi run crowd s-course-walker --world SUBNET` on a laptop |
| **Name** | ________ |

### P9 · **A whole virtual course**: pretend cones and people walking {#p9}

> **We want to know:** Can we hold a whole test day with nothing real to hit?

![The course with something in the way, in the simulator](img/course-s-blocked.png)

*Picture: The course with something in the way, in the simulator*

**Time, people, things:** 2 h, a safety driver

1. As P16, with `--cones` too: a whole course that isn't there
2. Watch it on the page: the car goes round cones only it believes in
3. Add a virtual **car** from another laptop. Do they give way?

| | |
|---|---|
| **It counts when** | it drives round them all |
| **It proves** | Big, busy tests, for free, again and again the same |
| **It does not prove** | Real eyes. **Always also P10** |
| **Nobody has yet** | Built and tried between virtual cars only. |
| **More** | the real car joins the shared world: `world_peer:=true virtual_things:=true` ([how](join-the-world.md)) |
| **Name** | ________ |

### P10 · Real things: a box, a sign, then **a dummy on a rope**. Never a person {#p10}

> **We want to know:** Do the real eyes and the real brakes together match the pretend tests?

**Time, people, things:** 2 h, all five people

1. A big box. A small one, 30 cm. A stop sign on a pole
2. H12's dummy, pulled across from the side: 10 m ahead, then 8, 6, 5
3. At each speed. Compare every gap with P8's
4. Bigger gap needed than P8? The extra is **how late the eyes are**

| | |
|---|---|
| **It counts when** | it stops every time, 10 of 10 for each |
| **It proves** | What seeing costs: the most useful number of the day |
| **It does not prove** | That a person may stand in front of it. On the ground **nobody does, in any test, ever** |
| **What can fool us** | The sun behind the dummy. Rain. Do it again on a bad day |
| **📷 Take this photo** | the dummy in front of the stopped car, with the tape showing the gap |
| **More** | after P8 and P16 pass |
| **Name** | ________ |

### P17 · **A real car in the lot**, driven by one of us {#p17}

> **We want to know:** Does it understand something big, fast and made of metal?

![Another car crossing, in the simulator](img/proving-ground-crosswalk.png)

*Picture: Another car crossing, in the simulator*

**Time, people, things:** 3 h, a **closed** lot, both drivers and both e-stops briefed

1. Ours **parked**. The other drives past at 10, 20 and 30 m. Is it one thing, with the right speed?
2. Ours at 0.3 m/s. The other **parked** in its way: it goes round, or stops
3. Ours at 0.3 m/s. The other crosses, 20 m ahead, walking speed. Then 15 m
4. Never head-on. Never closer than 3 times the worst stopping distance

| | |
|---|---|
| **It counts when** | ours sees it every time, gives way, and nobody had to grab a stick |
| **It proves** | Real traffic, one car at a time, with people who know the plan |
| **It does not prove** | Drivers who **don't** know the plan: R8 |
| **What can fool us** | A shiny or black car can half disappear for the lidar |
| **Nobody has yet** | Nothing here has been tried. |
| **More** | first our car parked, then moving; radios; a safety driver in each |
| **Name** | ________ |

### P18 · **How far away does it see each thing?** {#p18}

> **We want to know:** How fast may we go and still stop in time?

![Kerbs found by the lidar, in the simulator](img/release-0.4-kerbs.png)

*Picture: Kerbs found by the lidar, in the simulator*

**Time, people, things:** 2 h. **Our car is parked, its brake on, for all of it**

1. Start at 5 m. Every 5 m, 10 looks. Until it is lost
2. Write which sensor saw it first
3. Do the sum: furthest distance, minus the worst stopping distance. That is what is left to think in

| | |
|---|---|
| **It counts when** | a table: each thing, its furthest distance, by lidar, camera and radar |
| **It proves** | **The speed limit**, from facts |
| **It does not prove** | Dusk and rain: do it again then |
| **What can fool us** | A kerb and a cone are low. The lidar on the roof looks over them |
| **More** | a person (car parked!), the dummy, a car, a bicycle, a cone, a kerb: walk them away until it loses them |
| **Name** | ________ |

### P11 · Point A to B {#p11}

> **We want to know:** Tell it where to go. Does it go?

![The map in the browser. Click where to go](img/web-map-campus.png)

*Picture: The map in the browser. Click where to go*

**Time, people, things:** 2 h, a safety driver

1. Click on the map 20 m away. Then 50, then round a corner
2. Start it facing the wrong way. Does it turn round safely?
3. Click somewhere it can't go: does it say so?

| | |
|---|---|
| **It counts when** | there, with no help |
| **It proves** | Our April goal, in a safe place |
| **It does not prove** | On a road with other people |
| **More** | click the map |
| **Name** | ________ |

### P19 · **The invisible fence** {#p19}

> **We want to know:** What if it decides to leave?

**Time, people, things:** 1 h, a safety driver

1. Draw the fence smaller than the lot. Send a goal **outside**: it must refuse
2. Drive at the edge by a program: it stops
3. With the joystick: a person may still drive out

| | |
|---|---|
| **It counts when** | it stops at the fence, every time, and says why |
| **It proves** | A mistake stays inside the lot |
| **It does not prove** | That the edge is exact: the GPS is metres off. Leave room |
| **What can fool us** | GPS that jumps outside for a moment stops the car. That is right, and annoying |
| **📷 Take this photo** | the edge of the fence, marked with cones |
| **More** | a small fence round the test area ([Geofence](geofence.md)); try to drive out |
| **Name** | ________ |

### P12 · The failures again, rolling slowly {#p12}

> **We want to know:** Is every failure still a stop when it is really moving?

**Time, people, things:** 2 h, all five people

1. 0.3 m/s. Then B28 to B32 again, one at a time
2. Measure how far it rolled for each. Longest one: on the wall

| | |
|---|---|
| **It counts when** | the same answers as on stands |
| **It proves** | The bench told the truth |
| **It does not prove** | Faster than we tested. **Never drive faster than the fastest stop we have measured** |
| **📷 Take this photo** | a tape from where it was told to stop to where it stopped |
| **More** | B28 to B32 |
| **Name** | ________ |

---

All of it passed? Next: [The roads](steps-5-roads.md).
