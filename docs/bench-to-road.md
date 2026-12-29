# From the bench to the road

Every job left before the car drives itself round campus, in order. **Each job stands on its
own**: one or two people can pick it, do it, and write down the answer. Put your name on one.

```text
 0 LAPTOP ──▶ 1 BENCH ────────▶ 2 HALL ───────▶ 3 LOT ────────▶ 4 ROADS
   no car       wheels in the     map it, then    map it, then    map them, then
                air. Prove        how does the    cones, real     "take me there"
                every part SAFE   car move?       and virtual
```

> **The short version**
> - **The software is written and passes its tests. The car has not driven on it yet.**
> - Every place works the same way: **map it, watch it, test it, record it.**
> - **We don't leave the bench until every stop works.** By then we should be sure we are safe.
> - Most jobs need no coding. Many need no car.
> - The "pass" numbers are **suggestions**: agree on them before the test, not after.

## Take a job

On any car's page: **Tests, Jobs**. Pick where, read what counts, press **I'LL TAKE IT**. It opens
a GitHub issue, filled in; you read it and send it.

![The Jobs list on the car's page: each job, how to do it, and when it counts](img/jobs.png)

The page and the tables below come from one file, `docs/jobs.yaml`. Edit that, never the tables;
then `pixi run python tools/gen_jobs.py`.

## The rules, every time

| Rule | Why |
|---|---|
| **The hardware lead decides about hardware.** Ask before you unplug anything | it is their system |
| **One person holds the e-stop and does nothing else** | whenever the car has power |
| **Wheels off the ground** until the bench is signed off | nothing to hit |
| **Record every session**, and write down what you saw | a problem we recorded can be fixed at home |
| **A stage starts only when the one before has passed** | each one leans on the last |

## The same five steps at every place

| Step | What it means | What we keep |
|---|---|---|
| **1. Map** | go round 3 times or more, people in different spots each time | what is always there = the map |
| **2. Watch** | stand still; people walk about | what is new = a person, a box |
| **3. Test** | this place's jobs, below | a number and a pass, or not |
| **4. Record** | everything, every time | one recording (a "bag") |
| **5. Process** | on a laptop, later | the map, the car's numbers, a fix |

![A map made from one drive, in the simulator: walls black, the car's path red](img/map-drive-lot.png)

*Picture: A map made from one drive, in the simulator: walls black, the car's path red. Not the real car.*

---

## What is true today

The questions people ask most, answered from the code (28 Dec).

| Question | Answer |
|---|---|
| Does one cube map do it all: finding things, knowing where we are, planning? | **Not all of it yet.** In the simulator, planning reads the new map: small cubes near the car, big ones far away. **On the car it is off until job B7.** Knowing where we are still uses its own cubes (4, 2 and 1 m), and finding things uses another set. The safety stop reads the raw lidar **on purpose**: it must not depend on a map |
| Are lanes and objects one thing? | **No: two finders.** They are meant to meet in the planner's map: a person is "never", the wrong lane is "costly". The camera's lanes are off there by default |
| Does the car know if it is in the lab, the hall or a lot? | **Not by itself.** A person picks the place's map at the start. See T4 |
| Can I put the real lidar on my virtual car? | **Yes**, and a camera. The GPS, IMU, radar and wheels: not yet, see [below](#a-virtual-car-with-real-sensors) |
| Can I watch from my laptop? | **Yes, in a browser**, the real car or a virtual one. Never tried on the real car |
| Is every tool on the Orin? | The code and the recorder are in its install kit; **the kit has not been put on the Orin**. Map making and Rerun run on a laptop only |

## Watch it, and work on it, from a browser

One address for each car. Nothing to install.

| Car | Address |
|---|---|
| A virtual car on your laptop | <http://localhost:8780> |
| The real car, on its network | <http://192.168.1.140:8780> |

![The Orin's page, here on a virtual car: every sensor, OK or not](img/web-orin-car.png)

*Picture: The Orin's page, here on a virtual car: every sensor, OK or not. Not the real car.*

![The Eyes tab on a virtual car: the camera with a box round a person, and the same from above](img/eyes.png)

*Picture: the Eyes tab, on a virtual car. The orange box is the lidar's. The person is a drawing, so the camera has no name for them. Not the real car.*

| In the browser now | Not in the browser yet |
|---|---|
| every sensor and actuator, live | the map editor (`pixi run map-edit`) |
| the 3D world, the lidar, the cubes, the map | |
| **Eyes**: the camera with its boxes, what is round the car, who says what | `car-test` and `actuator-test`: a terminal |
| Places: map the lab and the hall, record, process | making a campus map (`pixi run map-area`) |
| Tests: the bench, the hall, the lot, and their results | |
| **Copy a recording to your laptop** (Places, ⑤ Process) | |

**Too many commands?** Agreed. The plan is one command, then dropdowns in the browser: the design
`docs/designs/2026-12-28_the-garage.md`. Until it is built, the commands here are the way.

### How the data gets to you

```text
 ESP32 ──cable──▶ Motor Pi ──▶ ORIN ──▶ its web page ──▶ your laptop
 (steering, brake,             (sensors, recordings)     watch, press, process
  throttle, faults)
```

| What | Today |
|---|---|
| See what the hardware sees | on the Orin's page, once the ESP32 has our Rust firmware with its status link on |
| Let the steering go loose, mark its ends, run it lock to lock | on the Orin's page (Tests, Bench). The same firmware, and the hardware lead's yes |
| Let the brake go | BRAKE OFF on the ESP32's bench page (a special build: the hardware lead's call). A **loose** brake, as the steering has: not built |
| Get a recording onto a laptop | **DOWNLOAD** on the Orin's page: Places, ⑤ Process, only while the car is parked. No terminal, no password. Not yet tried on the Orin |

**Anything that moves the car goes by cable, not WiFi.** WiFi drops out, and the ESP32 brakes
when it hears nothing for 0.1 s. The browser asks the Orin; the Orin asks the ESP32.

![The steering's ends found and checked, on the hardware panel's pretend data](img/hw-panel-calibration.png)

*Picture: The steering's ends found and checked, on the hardware panel's pretend data. Not the real car.*

---

## Stage 0. Your laptop

No car, no hardware lead, no risk. **Start here today.** Install:
[Team tasks](team-tasks.md#start-here).

<!-- jobs: L (made from docs/jobs.yaml by tools/gen_jobs.py: edit that) -->

| # | Job | How | Pass | Name |
|---|---|---|---|---|
| L1 | Know what normal looks like | `pixi run virtualcar world:=road`, then `pixi run ravensim`; click a goal | it gets there, stops for the sign, and your e-stop works | ____ |
| L2 | Break every sensor | `pixi run sim-fault gps stop`, then the others ([how](simulation.md)) | each one is named, and the car stops | ____ |
| L3 | The camera knows a person | `pixi run cam-check`, <http://localhost:8791> | 9 pictures of 10 at 5 m, in good and poor light | ____ |
| L4 | The camera knows a stop sign | the same, a printed sign, near and far | the furthest distance, written down | ____ |
| L5 | Two laptops, one world | [card 6](team-tasks.md#6-two-virtual-cars-one-world) | each sees the other's car | ____ |
| L6 | Every web page | [card 8](team-tasks.md#8-web-page-tour), in Safari and Chrome | each tab opens and is right | ____ |
| L7 | How much data moves | `pixi run measure bandwidth --local --seconds 30 --markdown` | a table, biggest first | ____ |

<!-- /jobs -->

---

## Stage 1. The bench

The car on stands, or a sensor on a table. **This is the biggest stage**, and most of it
needs only two people. Full steps: [Car day](car-day.md).

### 1a. The computers

<!-- jobs: 1a (made from docs/jobs.yaml by tools/gen_jobs.py: edit that) -->

| # | Job | How | Pass | Name |
|---|---|---|---|---|
| B1 | Back up every computer on the car | [Car day A2](car-day.md#a2-back-up-every-machine) | one restored, to prove it | ____ |
| B2 | Our software on the Orin and the Motor Pi | [Car install](car-install.md) | `pixi run check car`: 0 failed | ____ |
| B3 | How busy is the Orin? | [card 25](team-tasks.md#25-the-orins-cpu-gpu-and-memory) | under half of its processor and memory | ____ |
| B4 | How full is the network? | [card 23](team-tasks.md#23-network-traffic-who-sends-how-much) | nothing over 1 MB/s on WiFi | ____ |
| B5 | Record 10 minutes, everything on | `pixi run record-drive --name bench` | no gaps; its size written down | ____ |

<!-- /jobs -->

### 1b. The sensors, one at a time

Nothing moves. Each needs only that one sensor.

<!-- jobs: 1b (made from docs/jobs.yaml by tools/gen_jobs.py: edit that) -->

| # | Job | How | Pass | Name |
|---|---|---|---|---|
| B6 | **Lidar: map the lab** | [card 2](team-tasks.md#2-lidar-bakes-the-lab): 3 passes, then BAKE | an empty room shows **nothing new** for a minute | ____ |
| B7 | **Lidar: the cubes** | the same page: SHOW VOXEL MAP, small and big cubes | walls stay put; a person clears within 3 s of leaving | ____ |
| B8 | **Lidar: walk round the car** | tape marks at 2, 5 and 10 m, every side | within 0.2 m; the blind spots drawn on paper | ____ |
| B9 | **Cameras on the car** | [card 15](team-tasks.md#15-the-cars-cameras) | person and stop sign named, both cameras | ____ |
| B10 | **Lidar and camera together** | `pixi run lab-mac camera:=1`; walk past | one thing, with a name **and** a distance | ____ |
| B11 | **Radar** | the page's Car tab; walk towards it | points at your distance, 10 a second | ____ |
| B12 | **GPS** | outside, still, then walking: [card 3](team-tasks.md#3-gps-walk-outside) | how far it wanders in 10 minutes | ____ |
| B13 | **IMU** | [card 4](team-tasks.md#4-imu-on-our-stack): still for 10 minutes | "same" as Betsi's measurement | ____ |
| B14 | **Wheel sensors** | turn each wheel by hand, 10 turns | 10 turns counted, the right wheel, the right way | ____ |

<!-- /jobs -->

### 1c. The real lidar on a virtual car

<!-- jobs: 1c (made from docs/jobs.yaml by tools/gen_jobs.py: edit that) -->

| # | Job | How | Pass | Name |
|---|---|---|---|---|
| B15 | The lidar alone | `pixi run virtualcar world:=road lidar:=real`; step in front | the virtual car stops | ____ |
| B16 | Lidar and camera | `pixi run real-sensors` ([how](real-sensors.md)) | 10 stops of 10, for "person" | ____ |
| B17 | A stop sign in your hand | the same | it stops for the sign, then goes on | ____ |
| B18 | Pull the lidar's cable while it drives | the same | it stops, and says why | ____ |

<!-- /jobs -->

### 1d. The actuators, on stands

**With the hardware lead.** Wheels in the air.

<!-- jobs: 1d (made from docs/jobs.yaml by tools/gen_jobs.py: edit that) -->

| # | Job | How | Pass | Name |
|---|---|---|---|---|
| B19 | The ESP32's first flash | `pixi run esp walk` ([bench](esp32-bench.md)) | every row, and the way back tried | ____ |
| B20 | The steering's ends and centre | [Car day A6](car-day.md#a6-the-steering-actuators-ends-way-a) | three marks; lock to lock PASSED | ____ |
| B21 | How far the wheels turn | [card 22](team-tasks.md#22-measuring-the-steering-angle) | degrees, left and right | ____ |
| B22 | The brake's limit | [Car day A7](car-day.md#a7-the-brake-on-stands) | full brake, within its safe limit | ____ |
| B23 | The throttle | Tests, Bench: ACCELERATE, held 2 s | the wheels turn, then stop; 15 % or less | ____ |
| B24 | How late the steering is | Tests, Bench: STEERING STEPS, 3 times | a number, and the page's verdict | ____ |

<!-- /jobs -->

![The ESP32's bench page, on the pretend ESP32: the car moves only while GO is held](img/web-esp32-bench.png)

*Picture: The ESP32's bench page, on the pretend ESP32: the car moves only while GO is held. Not the real car.*

### 1e. Who drives

<!-- jobs: 1e (made from docs/jobs.yaml by tools/gen_jobs.py: edit that) -->

| # | Job | How | Pass | Name |
|---|---|---|---|---|
| B25 | The remote, the joystick, the keyboard | each alone, on stands | the wheels do what the hands say, the right way round | ____ |
| B26 | A person beats the computer | [card 19](team-tasks.md#19-the-rc-takes-over-from-the-computer) | the person wins, 10 of 10 | ____ |
| B27 | Nothing moves until a person says so | `pixi run arm` | still before; still again after any stop | ____ |

<!-- /jobs -->

### 1f. The stops, and everything that can fail

**The most important page we have**: the [first-drive checklist](first-drive-checklist.md).

<!-- jobs: 1f (made from docs/jobs.yaml by tools/gen_jobs.py: edit that) -->

| # | Break this | The car must | Checklist | Name |
|---|---|---|---|---|
| B28 | press each e-stop: wireless, red button, joystick, screen, web page, laptop | stop, and stay stopped | 1 | ____ |
| B29 | the remote switched off | brake within 0.1 s | 2.3 | ____ |
| B30 | the joystick unplugged, then held still | slow to 0 | 2.5 to 2.7 | ____ |
| B31 | each sensor unplugged: lidar, IMU, GPS, camera | stop, and name it | 4 | ____ |
| B32 | the Motor Pi's program killed; the Orin's cable out | brake within 0.13 s, 10 of 10 | 6 | ____ |
| B33 | pretend data on the car's network | refuse to drive on it | 5.3 | ____ |
| B34 | a person in front | stop; go only when they are clear | 7.1 | ____ |
| B35 | all of it in one go: `pixi run car-test --stands` | one report, all PASS | all | ____ |

<!-- /jobs -->

### 1g. The whole car, going nowhere

<!-- jobs: 1g (made from docs/jobs.yaml by tools/gen_jobs.py: edit that) -->

| # | Job | How | Pass | Name |
|---|---|---|---|---|
| B36 | **The real car on stands drives the virtual campus** | [the stands model](../ros/sim/aav_stands/README.md): `target:=stands stands_twin:=true`. **It waits for two parts**, the hardware lead's choice: a switch that proves the car is on stands, and a speed sensor on the driven wheels | its real wheels turn and steer as the virtual one goes round; it stops for a real person | ____ |

<!-- /jobs -->

> **The gate. We leave the bench when:**
>
> - every row of the first-drive checklist is signed;
> - B1 to B5 are done, so we can go back, and we can record;
> - B16 passes 10 of 10: our real eyes stop a virtual car (B36 can come later);
> - the hardware lead, the e-stop person and the safety driver all say yes.

---

## Stage 2. The hall

Two maps, then: **how does this car move?** The simulator uses guesses today. No GPS indoors.

<!-- jobs: H (made from docs/jobs.yaml by tools/gen_jobs.py: edit that) -->

| # | Job | How | Pass | Name |
|---|---|---|---|---|
| H1 | **Map it, pushed by hand** | boxes along both walls, uneven gaps; `pixi run record-drive --name hall`, down and back, 3 times | no gaps in the recording | ____ |
| H2 | **Make the map**, on a laptop | the page's BAKE, or `pixi run map-drive bags/<name>` | both walls and every box, sharp | ____ |
| H3 | **Map it again** another day | the same | what moved between the days is left out | ____ |
| H4 | **Where am I?** | tape marks; push the car to each | within 0.5 m, with no GPS | ____ |
| H5 | First metres, by joystick | [Car day A10](car-day.md#a10-the-ground-at-walking-pace) | goes, turns and stops as asked | ____ |
| H6 | **Speeding up** | `pixi run car-test --hallway`: up to 1 m/s | how hard, how late | ____ |
| H7 | **Coasting** | the same run | how fast it slows by itself | ____ |
| H8 | **Braking** | the same run | **the stopping distance** | ____ |
| H9 | **Steering** on the ground | the same run | how late the wheels turn | ____ |
| H10 | All of it again, a person aboard | the same | the heavier car's numbers | ____ |
| H11 | **It drives the hall itself**, 0.3 m/s | the page's STRAIGHT, held | 5 of 5, nobody touches the joystick | ____ |
| H12 | A person steps in front | the same | it stops, every time | ____ |
| H13 | The Orin and the network again, moving | B3 and B4 | still under half | ____ |

<!-- /jobs -->

- Start indoors with `gps:=false geofence:=false`. A spotter at each end.
- In a plain hall the lidar can slide **along** the walls: that is what the boxes are for.
- The numbers go into `vehicle.yaml` by hand, only the trusted ones.

**Passed when** the virtual car's speed is within 10 % of the real car's, and its stop within
0.2 m. From then on, a test at a desk means something.

---

## Stage 3. A parking lot

A closed lot is a test track we can put anything on: real cones, or **pretend things the real
car believes in**, so the first crash is with nobody.

<!-- jobs: P (made from docs/jobs.yaml by tools/gen_jobs.py: edit that) -->

| # | Job | How | Pass | Name |
|---|---|---|---|---|
| P1 | **Map the lot**, by hand, 3 laps or more | `pixi run record-drive --name lot`; other days, other parked cars | "good for" the map | ____ |
| P2 | **Take out what moved** | `pixi run map-area lot bags/<1> bags/<2> bags/<3>`, then `pixi run map-edit` | no parked cars left in the map | ____ |
| P3 | **Where am I?** GPS against the lidar | drive a lap | within 0.2 m of each other | ____ |
| P4 | The car's numbers, faster | `pixi run actuator-test speed-up`, `coast`, `brake`, `circles` | the virtual car still matches | ____ |
| P5 | Hard stops, sharp turns | 3 stops, a turn each way | how the body leans | ____ |
| P6 | The course **on the virtual car** first | `pixi run course s-course` | every gate | ____ |
| P7 | The course for real, 0.3 then 0.5 m/s | [the Lot page](car-day.md#lot-the-lot-page), cones out | 5 of 5 | ____ |
| P8 | **Virtual obstacles, real car** | start with `ghost:=true`, then `pixi run ghost ahead 10` ([how](ghost-obstacles.md)) | it stops for somebody who isn't there | ____ |
| P9 | **A whole virtual course**: pretend cones and people walking | the real car joins the shared world: `world_peer:=true virtual_things:=true` ([how](join-the-world.md)) | it drives round them all | ____ |
| P10 | Real ones: a box, a sign, then a person **with a safety driver** | after P8 | it stops, every time | ____ |
| P11 | Point A to B | click the map | there, with no help | ____ |
| P12 | The failures again, rolling slowly | B28 to B32 | the same answers as on stands | ____ |

<!-- /jobs -->

![A parked car taken out of a map, in the simulator: before and after](img/map-editor-parked-cars.png)

*Picture: A parked car taken out of a map, in the simulator: before and after. Not the real car.*

---

## Stage 4. The roads

**Permission for the route first.** One stretch at a time, done well.

<!-- jobs: R (made from docs/jobs.yaml by tools/gen_jobs.py: edit that) -->

| # | Job | How | Pass | Name |
|---|---|---|---|---|
| R1 | Drive a stretch by hand, 3 times or more | `pixi run record-drive --name <stretch>`; different days and light | no gaps | ____ |
| R2 | Make its map | `pixi run map-area` | kerbs, walls and poles sharp | ____ |
| R3 | **Add the detail**: lanes, stop lines, signs, crossings | [Labelling](labelling.md), then the map editor | a second person has checked it | ____ |
| R4 | The camera's lanes against the map's | the recording, on a laptop | where they agree, and where the paint is gone | ____ |
| R5 | Drive it on the virtual car, on that map | [the twin](labelling.md#the-twin-todo-253) | 5 of 5, with people crossing | ____ |
| R6 | Drive it for real, a safety driver in the seat | the map: click where to go | it stops for people and signs; nobody has to grab the stick | ____ |
| R7 | Join two stretches | R5, then R6 | no jump where they meet | ____ |

<!-- /jobs -->

![The campus map in the browser, on a virtual car](img/web-map-campus.png)

*Picture: The campus map in the browser, on a virtual car. Not the real car.*

**The end: tell the car where to go, and it takes you there. A person can always take over.**

---

## The maps we end up with

| Place | Passes | The map shows | The car uses it to |
|---|---|---|---|
| **The lab** | 3, standing still | what is always in the room | notice who walks in |
| **The hall** | 3 or more, both ways, 2 days | walls, doors, boxes | know where it is with no GPS |
| **The lot** | 3 or more, different days | edges, poles, islands | the same, and check the GPS |
| **The roads** | 3 or more a stretch | all that, and lanes, signs and crossings | plan a trip |

A lab map the car can also **place itself** on: push the car in from the hall while
recording (H1), so both are one map.

## A virtual car with real sensors

"My virtual car should behave like the real one." There are four ways to test that, and we
need them all:

| Way | What is real | It answers | Today |
|---|---|---|---|
| **Live** | the lidar and a camera, on a desk | does it stop for me? | built; passes with a pretend lidar |
| **On stands** | the lidar, the motor, the steering, the brake; its GPS and IMU are worked out from its own wheels | does the whole car obey, safely? (B36) | built, never run on the car |
| **Played back** | **every sensor**, from a recorded drive | does it see the same, and know where it is? | `pixi run play <bag>`: built |
| **The same commands** | the real car's own commands, given to the virtual car | does it move the same? | built for steering, braking and lean; speed: in `car-test --hallway` |

**Why not simply plug in every real sensor?** The GPS, the IMU and the wheels sit still on
the desk while the virtual car drives. They would say "not moving", rightly, and it would
stop. They have to come from turning wheels (B36), or from a drive that really happened: **that is
what the recordings are for.** One at a time on a desk still helps, to test the sensor (B12 to B14).

### How to switch the sensors

The same car, the same software. Only where the sensors come from changes:

| You want | Command | The virtual car |
|---|---|---|
| all virtual | `pixi run virtualcar world:=road` | drives by the virtual world |
| the real camera | `pixi run virtualcar world:=road cameras:=real` | **stops for a real stop sign**. A person is shown, not stopped for: one camera can't measure how far |
| the real lidar | `pixi run virtualcar world:=road lidar:=real` | **stops for anything in front**, with no name |
| **both** | `pixi run real-sensors` | **stops for a person, by name and distance** |

- `real_camera:=1` is a USB camera; 0, the default, is a Mac's own.
- `real_lidar_height:=1.0` is the lidar's height above the floor, in metres. **Measure it.**

## Recording: once, on the Orin

| | Records | Opens in |
|---|---|---|
| **On the Orin** | one bag: every sensor, every command | - |
| **On a laptop** | nothing: it copies the bag | Rerun (`pixi run -e rerun view-bag <file>`), `pixi run play`, the map maker |

Rerun **reads** our bags, so we don't record twice. **The budget: up to 87 GB an hour** with
three cameras. That needs a big SSD on the Orin (the hardware lead).

## The Orin and the network, at every stage

Measure at B3, H13 and P7. It gets busier each time, so watch the trend.

| | Limit (a suggestion) | Look with |
|---|---|---|
| Processor and memory | under half | `tegrastats` |
| Graphics processor (the camera's detector) | keeps up with the camera | `tegrastats` |
| WiFi | nothing over 1 MB/s | `pixi run measure bandwidth --seconds 30` |
| Are messages late? | inside the contract's rates | `pixi run drop-in --measure` |

The lidar's points stay on the Orin; the cameras cross the network as video.
A browser with two cameras open took 0.5 to 0.7 MB/s on virtual cars.

---

## Tools still to build

What this plan wants and we don't have. Good first projects, and none touches the car's safety.

| # | Tool | Why | Holds up | Name |
|---|---|---|---|---|
| T1 | ✅ **Download a recording from the Orin's page** | built 29 Dec; **try it on the Orin**: how long does 1 GB take over the WiFi? | nothing | ____ |
| T2 | ✅ **SEE & HEAR, the camera box and the capsules, in the browser** | built 29 Dec, the **Eyes** tab; **try it with a real camera and a person** | nothing | ____ |
| T3 | **The one cube map for everything**: where am I, and finding things | one map, less work for the Orin | B7 first | ____ |
| T4 | **Pick the place on the page, and its maps load** | today it is typed at the start | nothing | ____ |
| T5 | **The map editor in the browser** | anyone can label, on any laptop | nothing | ____ |
| T6 | **`car-test` from the page** | the hall's tests with a button | nothing | ____ |
| T7 | **The lidar's place in the hall's speed tests** | a third check of distance | nothing | ____ |
| T8 | **A loose brake**, as the steering has | to feel its travel by hand | the hardware lead decides | ____ |

## We need you

| If you like | Start with | People |
|---|---|---|
| No car, no code, today | L1 to L7 | anyone, alone |
| Taking things apart | B14, B19 to B24, with the hardware lead | 2 or 3 |
| Computers and networks | B1 to B5 | 2 |
| Lidar and cameras | B6 to B10, B15 to B18 | 2 |
| Finding what breaks | B28 to B35 | 3, one on the e-stop |
| Maps | H1 to H4, P1 to P3, R1 to R4 | 2 a place |
| Writing software | T1 to T7 | 1 or 2 each |
| Film and pictures | every stage: **we need photos of the real tests** | 1 |

**How to take one:** put your name in the box, open an issue with its number, and say "I'm on
it". Stuck for an hour? Ask.

## What holds us up now

| # | What | Who |
|---|---|---|
| 1 | Review and merge pull request #87 | a teammate |
| 2 | A yes to take the lidar off the car for B6 | the hardware lead |
| 3 | B1, the backup: nothing on the car starts before it | laptop person, hardware lead |
| 4 | B19, the ESP32 | Ben, the hardware lead |
| 5 | JetPack 7.2 on the Orin, after B1: the detector's full speed | the hardware lead decides when |
| 6 | The stands switch and the driven wheels' speed sensor, for B36 | the hardware lead |
| 7 | Names for the e-stop person and the safety driver | the team |

More detail: [The testing plan](testing-plan.md), [Every test](tests.md), `TODO.md`.

## What we can build beside it

None of these is needed for A to B, and none touches the car's safety. Each one is a good
project for one or two people. The design for most:
`docs/designs/2026-12-28_hints-between-vehicles.md`.

| Feature | What it does | First step | Library to try |
|---|---|---|---|
| **The drone's eyes** | a camera under the virtual drone that names people | the camera on its model | none new |
| **Land on a target** | it finds a printed marker, tilted or not, and lands on it | the marker, in still air | an AprilTag reader |
| **Hints between vehicles** | a drone or a car says "person behind that truck". Shown, never obeyed | the message | none; then `postcard` for slow radios, `ed25519-dalek` to sign them |
| **Watch two cars at once** | both views on one timeline | open one bag: `pixi run -e rerun view-bag <file>` | `rerun` (here already) |
| **Play a real moment again** | the recorded person walks again in the rebuilt street | tracks from a bag into the crowd | none new |
| **Where is the road?** | roads with no painted lines | try it on our pictures | TwinLiteNet, once its licences are checked |
| **How far, with one camera** | a distance for what only the camera sees | compare with the lidar, in job B10 | Depth Anything V2 Small |
| **Maps that look real** | the camera's colours on the lidar's map | the camera's place on the car, measured | `gsplat`; GLIM for the map |
| **Line up on a shared kerb** | cars place each other with poor GPS | after hints work | `factrs` |
| **Hundreds of things** | a busy street, a swarm | only when it is slow | `kiddo` |
| **Many vehicles, poor WiFi** | a field day with cars and drones | only if today's way fails | `zenoh` |

**The rule for a new library:** it comes in with the feature that needs it, its licence is
checked, and it gets a row in [Acknowledgements](acknowledgements.md).
