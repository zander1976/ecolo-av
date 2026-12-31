# From the bench to the road

**New: exactly how to do each one, with pictures: [Every step](every-step.md).** This page is the
short version: the tables.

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
| Does the car know if it is in the lab, the hall or a lot? | **Not by itself.** A person picks it on the page (**Places**, USE THIS PLACE'S MAPS), and the car starts again on that place's maps only. See T4 |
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
| [L1](steps-0-laptop.md#l1) | Know what normal looks like | `pixi run virtualcar world:=road`, then `pixi run ravensim`; click a goal | it gets there, stops for the sign, and your e-stop works | ____ |
| [L2](steps-0-laptop.md#l2) | Break every sensor | `pixi run sim-fault gps stop`, then the others ([how](simulation.md)) | each one is named, and the car stops | ____ |
| [L3](steps-0-laptop.md#l3) | The camera knows a person | `pixi run cam-check`, <http://localhost:8791> | 9 pictures of 10 at 5 m, in good and poor light | ____ |
| [L4](steps-0-laptop.md#l4) | The camera knows a stop sign | the same, a printed sign, near and far | the furthest distance, written down | ____ |
| [L5](steps-0-laptop.md#l5) | Two laptops, one world | [card 6](team-tasks.md#6-two-virtual-cars-one-world) | each sees the other's car | ____ |
| [L6](steps-0-laptop.md#l6) | Every web page | [card 8](team-tasks.md#8-web-page-tour), in Safari and Chrome | each tab opens and is right | ____ |
| [L7](steps-0-laptop.md#l7) | How much data moves | `pixi run measure bandwidth --local --seconds 30 --markdown` | a table, biggest first | ____ |
| [L8](steps-0-laptop.md#l8) | Swap the car's parts in the Garage | the Garage: change one dropdown at a time, **Apply** | you can say what the car could no longer do after each swap | ____ |
| [L9](steps-0-laptop.md#l9) | Swap who drives, on the same road | the page's **Drive** tab, **Who drives** | a table: each driver, how far off it ended, how smooth | ____ |
| [L10](steps-0-laptop.md#l10) | Virtual people, and a whole virtual course | `pixi run course s-course-walker`, then `pixi run crowd` | every gate, and nobody touched, 5 times out of 5 | ____ |
| [L11](steps-0-laptop.md#l11) | Your gamepad on a virtual car | the Garage, **What this computer shares**; then the car's **Drive** tab, **Controller** | it drives, and stops within 1 s when the cable is pulled | ____ |

<!-- /jobs -->

---

## Set up the car

Every computer up to date, every sensor fitted, the car measured. Nothing moves. **The Orin is at
192.168.1.140**; the rest are in [the address table](every-step.md#the-addresses).

### 0a. The car's computers

<!-- jobs: 0a (made from docs/jobs.yaml by tools/gen_jobs.py: edit that) -->

| # | Job | How | Pass | Name |
|---|---|---|---|---|
| [S1](steps-1-setup.md#s1) | Find every computer on the car | the [address table](every-step.md#the-addresses); `ping`, then `pixi run doctor` | each one answers at its address, or its new address is written down | ____ |
| [S2](steps-1-setup.md#s2) | The people, and the stands | the [test card](test-card.md), filled in | a name in every box, and the car can't roll | ____ |
| [B1](steps-1-setup.md#b1) | Back up every computer on the car | [Car day A2](car-day.md#a2-back-up-every-machine) | one restored, to prove it | ____ |
| [S3](steps-1-setup.md#s3) | Prove one backup works | [Car day B1](car-day.md#day-b-upgrades-and-the-reflash) | the Pi starts from the copied card and works as before | ____ |
| [S4](steps-1-setup.md#s4) | Update the Ubuntu Pis (localization, dash) | [Car setup, step 2](car-setup.md#step-2-the-ubuntu-2204-pis-to-2404) | `lsb_release -d` says Ubuntu 24.04, and `car_setup.sh <role> check` has no STOP line | ____ |
| [S5](steps-1-setup.md#s5) | Update the camera Pis | [Car setup, step 3](car-setup.md#step-3-the-pis-on-raspberry-pi-os) | updated, rebooted, and `http://192.168.1.108:8889/front_left` still shows a picture | ____ |
| [S6](steps-1-setup.md#s6) | Update the Motor Pi, last of the Pis | [Car setup, step 2](car-setup.md#step-2-the-ubuntu-2204-pis-to-2404), with `--after-esp32` | Ubuntu 24.04, and the ESP32's `frames=` climbs again with `bad=0` | ____ |
| [S7](steps-1-setup.md#s7) | The Orin: check the facts before the update | [the runbook, part 0](car-computer-upgrade.md#0-check-the-facts-no-hardware) | four answers written down, and the hardware lead's yes | ____ |
| [S8](steps-1-setup.md#s8) | The Orin: a copy of its whole disk | [Car day 11b](car-day.md#11b-in-the-lab-the-orins-full-image) | every part copied, two copies kept, and the Orin starts as before | ____ |
| [S9](steps-1-setup.md#s9) | The Orin: update NVIDIA's software to JetPack 7.2 | [the runbook, part 4](car-computer-upgrade.md#4-the-orin-to-jetpack-72); [Car setup, step 6](car-setup.md#step-6-the-orin-to-jetpack-72) | `cat /etc/nv_tegra_release` says R39, `lsb_release -d` says 24.04, and it answers at 192.168.1.140 | ____ |
| [B2](steps-1-setup.md#b2) | Our software on the Orin and the Motor Pi | [Car install](car-install.md) | `pixi run check car`: 0 failed | ____ |
| [S10](steps-1-setup.md#s10) | It starts by itself, on time, on the right network | [Car setup, step 5](car-setup.md#step-5-start-at-boot); [Car day 4c](car-day.md#4c-cyclones-network-card-on-the-orin) | after a restart, `systemctl --user status aav-car` says running on each, and the clocks agree within 10 ms | ____ |
| [S11](steps-1-setup.md#s11) | The camera's detector on the Orin's graphics processor | [ONNX: the Jetson build](onnx.md#the-jetson-build-jetpack-72-no-download-yet), then [Car day 4d](car-day.md#4d-rf-detr-on-the-orins-gpu) | the detector's log says `on tensorrt`, and it keeps up with both cameras (15 pictures a second each) | ____ |
| [S12](steps-1-setup.md#s12) | Open the car's own page | <http://192.168.1.140:8780> | it opens on two laptops at once, and says REAL | ____ |
| [B3](steps-1-setup.md#b3) | How busy is the Orin? | [card 25](team-tasks.md#25-the-orins-cpu-gpu-and-memory) | under half of its processor and memory | ____ |
| [B4](steps-1-setup.md#b4) | How full is the network? | [card 23](team-tasks.md#23-network-traffic-who-sends-how-much) | nothing over 1 MB/s on WiFi | ____ |
| [B5](steps-1-setup.md#b5) | Record 10 minutes, everything on | `pixi run record-drive --name bench` | no gaps; its size written down | ____ |

<!-- /jobs -->

### 0b. Fit every sensor

<!-- jobs: 0b (made from docs/jobs.yaml by tools/gen_jobs.py: edit that) -->

| # | Job | How | Pass | Name |
|---|---|---|---|---|
| [S13](steps-1-setup.md#s13) | Fit the lidar | plug it in, check its address, look at its points | `/sensors/lidar/points` at about 10 a second, and "ahead" on the screen is ahead of the car | ____ |
| [S14](steps-1-setup.md#s14) | Fit the IMU (it feels turning and shaking) | the board by USB to the **localization Pi** (.113) | 200 messages a second, and turning the car **left** gives a **positive** number | ____ |
| [S15](steps-1-setup.md#s15) | Fit the GPS | the NEO-M9N by USB to the localization Pi, its antenna on the roof | outside, a fix within 2 minutes, 10 a second | ____ |
| [S16](steps-1-setup.md#s16) | Fit the radar | its USB (two ports) to the localization Pi; the part switched on there | points at 10 a second, at the right distance for a person ahead | ____ |
| [S17](steps-1-setup.md#s17) | Fit and tune the cameras | [Car day, session 5](car-day.md#session-5-the-camera-pi), ten steps; [Camera calibration](camera-calibration.md) | both at 15 pictures a second, under 150 ms late, and a lens file for each | ____ |
| [S18](steps-1-setup.md#s18) | Connect the wheel sensors | [Car day, session 7](car-day.md#session-7-can-read-only), read only | spin one front wheel by hand and only its number moves, about 100 messages a second | ____ |
| [S19](steps-1-setup.md#s19) | The screens, the remote and the joystick | [The two screens](car-screens.md); [the remote](car-day.md#the-rc-transmitter) | both screens come on by themselves, and the remote and joystick each show up on the page | ____ |
| [S20](steps-1-setup.md#s20) | The whole platform, all together | [After the install, part 3](after-install.md#3-the-car-together) | `pixi run check car`: 0 failed, and `pixi run drop-in` has no bad line | ____ |

<!-- /jobs -->

### 0c. Measure the car

<!-- jobs: 0c (made from docs/jobs.yaml by tools/gen_jobs.py: edit that) -->

| # | Job | How | Pass | Name |
|---|---|---|---|---|
| [M1](steps-1-setup.md#m1) | Mark the zero point | [Measure the car, 1](measure-the-car.md#1-the-zero-point) | an X on the floor, and two people agree within 5 mm | ____ |
| [M2](steps-1-setup.md#m2) | How big is the car? | [the measuring sheet](measure-the-car.md#the-route), steps 1 to 9 and 12 | every box filled, measured by two people, within 1 cm of each other | ____ |
| [M3](steps-1-setup.md#m3) | Where is each sensor? | [the sheet](measure-the-car.md#5-where-each-sensor-is), steps 8, 10, 11 and 13 to 16 | each one's place within 1 cm, and its tilt within 1 degree | ____ |
| [M4](steps-1-setup.md#m4) | What does it weigh, and where? | [the sheet](measure-the-car.md#6-weight), four bathroom scales | the four corners written down, twice, within 2 kg | ____ |

<!-- /jobs -->

---

## Stage 1. The bench

The car on stands, or a sensor on a table. **This is the biggest stage**, and most of it
needs only two people. Full steps: [Car day](car-day.md).

### 1a. The sensors, one at a time

Nothing moves. Each needs only that one sensor.

<!-- jobs: 1a (made from docs/jobs.yaml by tools/gen_jobs.py: edit that) -->

| # | Job | How | Pass | Name |
|---|---|---|---|---|
| [B6](steps-2-bench.md#b6) | **Lidar: map the lab** | [card 2](team-tasks.md#2-lidar-bakes-the-lab): 3 passes, then BAKE | an empty room shows **nothing new** for a minute | ____ |
| [B7](steps-2-bench.md#b7) | **Lidar: the cubes** | the same page: SHOW VOXEL MAP, small and big cubes | walls stay put; a person clears within 3 s of leaving | ____ |
| [B8](steps-2-bench.md#b8) | **Lidar: walk round the car** | tape marks at 2, 5 and 10 m, every side | within 0.2 m; the blind spots drawn on paper | ____ |
| [B37](steps-2-bench.md#b37) | Lidar: the things that trick it | glass, a mirror, black cloth, a chair's legs, a chain, a kerb: one at a time, at 3 m | a table: seen, half seen or not seen, for each | ____ |
| [B9](steps-2-bench.md#b9) | **Cameras on the car** | [card 15](team-tasks.md#15-the-cars-cameras) | person and stop sign named, both cameras | ____ |
| [B39](steps-2-bench.md#b39) | False alarms: nobody there for ten minutes | record 10 minutes of an empty room, everything on; then `pixi run play` it and count | every "person" and every "thing" that wasn't there, counted | ____ |
| [B10](steps-2-bench.md#b10) | **Lidar and camera together** | `pixi run lab-mac camera:=1`; walk past | one thing, with a name **and** a distance | ____ |
| [B11](steps-2-bench.md#b11) | **Radar** | the page's Car tab; walk towards it | points at your distance, 10 a second | ____ |
| [B12](steps-2-bench.md#b12) | **GPS** | outside, still, then walking: [card 3](team-tasks.md#3-gps-walk-outside) | how far it wanders in 10 minutes | ____ |
| [B13](steps-2-bench.md#b13) | **IMU** | [card 4](team-tasks.md#4-imu-on-our-stack): still for 10 minutes | "same" as Betsi's measurement | ____ |
| [B14](steps-2-bench.md#b14) | **Wheel sensors** | turn each wheel by hand, 10 turns | 10 turns counted, the right wheel, the right way | ____ |

<!-- /jobs -->

### 1b. The real lidar on a virtual car

<!-- jobs: 1b (made from docs/jobs.yaml by tools/gen_jobs.py: edit that) -->

| # | Job | How | Pass | Name |
|---|---|---|---|---|
| [B15](steps-2-bench.md#b15) | The lidar alone | `pixi run virtualcar world:=road lidar:=real`; step in front | the virtual car stops | ____ |
| [B16](steps-2-bench.md#b16) | Lidar and camera | `pixi run real-sensors` ([how](real-sensors.md)) | 10 stops of 10, for "person" | ____ |
| [B17](steps-2-bench.md#b17) | A stop sign in your hand | the same | it stops for the sign, then goes on | ____ |
| [B18](steps-2-bench.md#b18) | Pull the lidar's cable while it drives | the same | it stops, and says why | ____ |
| [B40](steps-2-bench.md#b40) | One car's real eyes on another computer | [Real sensors, on another computer](real-sensors.md#on-another-computer) | the car on laptop 2 stops for a person in front of laptop 1's camera and lidar | ____ |

<!-- /jobs -->

### 1c. The actuators, on stands

**With the hardware lead.** Wheels in the air.

<!-- jobs: 1c (made from docs/jobs.yaml by tools/gen_jobs.py: edit that) -->

| # | Job | How | Pass | Name |
|---|---|---|---|---|
| [B19](steps-2-bench.md#b19) | The ESP32's first flash | `pixi run esp walk` ([bench](esp32-bench.md)) | every row, and the way back tried | ____ |
| [B20](steps-2-bench.md#b20) | The steering's ends and centre | [Car day A6](car-day.md#a6-the-steering-actuators-ends-way-a) | three marks; lock to lock PASSED | ____ |
| [B21](steps-2-bench.md#b21) | How far the wheels turn | [card 22](team-tasks.md#22-measuring-the-steering-angle) | degrees, left and right | ____ |
| [B22](steps-2-bench.md#b22) | The brake's limit | [Car day A7](car-day.md#a7-the-brake-on-stands) | full brake, within its safe limit | ____ |
| [B23](steps-2-bench.md#b23) | The throttle | Tests, Bench: ACCELERATE, held 2 s | the wheels turn, then stop; 15 % or less | ____ |
| [B24](steps-2-bench.md#b24) | How late the steering is | Tests, Bench: STEERING STEPS, 3 times | a number, and the page's verdict | ____ |

<!-- /jobs -->

![The ESP32's bench page, on the pretend ESP32: the car moves only while GO is held](img/web-esp32-bench.png)

*Picture: The ESP32's bench page, on the pretend ESP32: the car moves only while GO is held. Not the real car.*

### 1d. Who drives

<!-- jobs: 1d (made from docs/jobs.yaml by tools/gen_jobs.py: edit that) -->

| # | Job | How | Pass | Name |
|---|---|---|---|---|
| [B25](steps-2-bench.md#b25) | The remote, the joystick, the keyboard | each alone, on stands | the wheels do what the hands say, the right way round | ____ |
| [B26](steps-2-bench.md#b26) | A person beats the computer | [card 19](team-tasks.md#19-the-rc-takes-over-from-the-computer) | the person wins, 10 of 10, with each, and it never starts again by itself | ____ |
| [B27](steps-2-bench.md#b27) | Nothing moves until a person says so | `pixi run arm` | still before; still again after any stop | ____ |

<!-- /jobs -->

### 1e. The stops, and everything that can fail

**The most important page we have**: the [first-drive checklist](first-drive-checklist.md).

<!-- jobs: 1e (made from docs/jobs.yaml by tools/gen_jobs.py: edit that) -->

| # | Break this | The car must | Checklist | Name |
|---|---|---|---|---|
| [B28](steps-2-bench.md#b28) | press each e-stop: wireless, red button, joystick, screen, web page, laptop | stop, and stay stopped | 1 | ____ |
| [B29](steps-2-bench.md#b29) | the remote switched off | brake within 0.1 s | 2.3 | ____ |
| [B30](steps-2-bench.md#b30) | the joystick unplugged, then held still | slow to 0 | 2.5 to 2.7 | ____ |
| [B31](steps-2-bench.md#b31) | each sensor unplugged: lidar, IMU, GPS, camera | stop, and name it | 4 | ____ |
| [B32](steps-2-bench.md#b32) | the Motor Pi's program killed; the Orin's cable out | brake within 0.13 s, 10 of 10 | 6 | ____ |
| [B33](steps-2-bench.md#b33) | pretend data on the car's network | refuse to drive on it | 5.3 | ____ |
| [B34](steps-2-bench.md#b34) | a person in front | stop; go only when they are clear | 7.1 | ____ |
| [B35](steps-2-bench.md#b35) | all of it in one go: `pixi run car-test --stands` | one report, all PASS | all | ____ |

<!-- /jobs -->

### 1f. The whole car, going nowhere

<!-- jobs: 1f (made from docs/jobs.yaml by tools/gen_jobs.py: edit that) -->

| # | Job | How | Pass | Name |
|---|---|---|---|---|
| [B36](steps-2-bench.md#b36) | **The real car on stands drives the virtual campus** | [the stands model](../ros/sim/aav_stands/README.md): `target:=stands stands_twin:=true`. **It waits for two parts**, the hardware lead's choice: a switch that proves the car is on stands, and a speed sensor on the driven wheels | its real wheels turn and steer as the virtual one goes round; it stops for a real person | ____ |

<!-- /jobs -->

> **The gate. We leave the bench when:**
>
> - every row of the first-drive checklist is signed;
> - S1 to S20 and B1 to B5 are done, so we can go back, and we can record;
> - B16 passes 10 of 10: our real eyes stop a virtual car (B36 can come later);
> - the hardware lead, the e-stop person and the safety driver all say yes.

---

## Stage 2. The hall

Two maps, then: **how does this car move?** The simulator uses guesses today. No GPS indoors.

<!-- jobs: H (made from docs/jobs.yaml by tools/gen_jobs.py: edit that) -->

| # | Job | How | Pass | Name |
|---|---|---|---|---|
| [H1](steps-3-hall.md#h1) | **Map it, pushed by hand** | boxes along both walls, uneven gaps; `pixi run record-drive --name hall`, down and back, 3 times | no gaps in the recording | ____ |
| [H2](steps-3-hall.md#h2) | **Make the map**, on a laptop | the page's BAKE, or `pixi run map-drive bags/<name>` | both walls and every box, sharp | ____ |
| [H3](steps-3-hall.md#h3) | **Map it again** another day | the same | what moved between the days is left out | ____ |
| [H4](steps-3-hall.md#h4) | **Where am I?** | tape marks; push the car to each | within 0.5 m, with no GPS | ____ |
| [H14](steps-3-hall.md#h14) | **Counting wheels only** (dead reckoning): how far off after 10 m? | push the car along a tape; read `/localization/odom/local`, or record and `pixi run measure where` | how many cm off per 10 m, straight, 3 times each way | ____ |
| [H15](steps-3-hall.md#h15) | **Dead reckoning with turns** | a loop that ends exactly where it began | how far from the start it thinks it is, after one loop and after three | ____ |
| [H16](steps-3-hall.md#h16) | **The lidar's map in a plain hall**: does it slide? | H4 again with the boxes taken away | how far wrong it was along the hall, and whether it **said so** | ____ |
| [H17](steps-3-hall.md#h17) | **The furniture moved**: does the map still work? | H4 again, with half the boxes moved 1 m | still within 0.5 m, or it says LOST. Never sure and wrong | ____ |
| [H18](steps-3-hall.md#h18) | **Start it in the wrong place** | tell it "you are at mark 1" while it stands at mark 3 | it says LOST, or finds the right place. It must not move | ____ |
| [H19](steps-3-hall.md#h19) | **GPS indoors**: prove we can't use it | the GPS on, in the hall; watch what it says | it says "no fix", and the car doesn't believe it | ____ |
| [H5](steps-3-hall.md#h5) | First metres, by joystick | [Car day A10](car-day.md#a10-the-ground-at-walking-pace) | goes, turns and stops as asked | ____ |
| [H6](steps-3-hall.md#h6) | **Speeding up** | the car's page, **Tests, Hall**: up to 1 m/s | how hard, how late | ____ |
| [H7](steps-3-hall.md#h7) | **Coasting** | the same run | how fast it slows by itself | ____ |
| [H8](steps-3-hall.md#h8) | **Braking** | the same run | **the stopping distance** | ____ |
| [H9](steps-3-hall.md#h9) | **Steering** on the ground | the same run | how late the wheels turn | ____ |
| [H10](steps-3-hall.md#h10) | All of it again, a person aboard | the same | the heavier car's numbers | ____ |
| [H11](steps-3-hall.md#h11) | **It drives the hall itself**, 0.3 m/s | the page's STRAIGHT, held | 5 of 5, nobody touches the joystick | ____ |
| [H21](steps-3-hall.md#h21) | **A virtual person** runs out in front of the real car | start with `ghost:=true`, then `pixi run ghost ahead 5` while it drives ([how](ghost-obstacles.md)) | it stops 0 to 2 m before the person who isn't there, 10 times out of 10 | ____ |
| [H12](steps-3-hall.md#h12) | **A dummy** crosses in front. Never a person | a cardboard figure on a rope, pulled across by somebody well to the side | it stops, 10 times out of 10, and never touches it | ____ |
| [H13](steps-3-hall.md#h13) | The Orin and the network again, moving | B3 and B4 | still under half | ____ |
| [H20](steps-3-hall.md#h20) | **The hall's answer**: which way of knowing is best here? | `pixi run measure where` on each recording, then fill in [the table](every-step.md#which-way-of-knowing-where-we-are) from H4, H14 to H19 | a number in every box, and one sentence: what do we use in a hall? | ____ |

<!-- /jobs -->

- Start indoors with `gps:=false geofence:=false`. A spotter at each end.
- In a plain hall the lidar can slide **along** the walls: that is what the boxes are for.
- The numbers go into `vehicle.yaml` by hand, only the trusted ones.

**Nobody stands in front of a moving car.** [The safety ladder](every-step.md#the-safety-ladder-who-may-be-in-front-of-the-car):
pretend people, then a dummy on a rope.

**Passed when** the virtual car's speed is within 10 % of the real car's, and its stop within
0.2 m. From then on, a test at a desk means something.

---

## Stage 3. A parking lot

A closed lot is a test track we can put anything on: real cones, or **pretend things the real
car believes in**, so the first crash is with nobody.

<!-- jobs: P (made from docs/jobs.yaml by tools/gen_jobs.py: edit that) -->

| # | Job | How | Pass | Name |
|---|---|---|---|---|
| [P1](steps-4-lot.md#p1) | **Map the lot**, by hand, 3 laps or more | `pixi run record-drive --name lot`; other days, other parked cars | "good for" the map | ____ |
| [P2](steps-4-lot.md#p2) | **Take out what moved** | `pixi run map-area lot bags/<1> bags/<2> bags/<3>`, then the Garage: [Edit a map](map-editor.md#in-the-browser) | no parked cars left in the map | ____ |
| [P3](steps-4-lot.md#p3) | **Where am I?** GPS against the lidar | drive a lap | within 0.2 m of each other | ____ |
| [P13](steps-4-lot.md#p13) | **Every way of knowing, one loop, measured** | 6 tape marks round the lot; read every way at each | the table filled: the worst error of each way, and when it happened | ____ |
| [P15](steps-4-lot.md#p15) | **Where GPS goes bad** | P13's loop beside a tall building, under trees, and through a gate | a map of the lot with the bad spots coloured in | ____ |
| [P4](steps-4-lot.md#p4) | The car's numbers, faster | `pixi run actuator-test speed-up`, `coast`, `brake`, `circles` | the virtual car still matches | ____ |
| [P5](steps-4-lot.md#p5) | Hard stops, sharp turns | 3 stops, a turn each way | how the body leans | ____ |
| [P6](steps-4-lot.md#p6) | The course **on the virtual car** first | `pixi run course s-course` | every gate | ____ |
| [P7](steps-4-lot.md#p7) | The course for real, 0.3 then 0.5 m/s | [the Lot page](car-day.md#lot-the-lot-page), cones out | 5 of 5 | ____ |
| [P14](steps-4-lot.md#p14) | **Every driver, the same 30 metres** | the same start and end, once for each driver; score with `pixi run measure atob` | a table: each driver's error at the end, its furthest from the line, how smooth | ____ |
| [P8](steps-4-lot.md#p8) | **Virtual obstacles, real car** | start with `ghost:=true`, then `pixi run ghost ahead 10` ([how](ghost-obstacles.md)) | it stops for somebody who isn't there | ____ |
| [P16](steps-4-lot.md#p16) | **Virtual people run out** in front of the real car | `world_peer:=true virtual_things:=true` on the car; `pixi run crowd s-course-walker --world SUBNET` on a laptop | it stops or waits for every one, 10 times out of 10, and carries on after | ____ |
| [P9](steps-4-lot.md#p9) | **A whole virtual course**: pretend cones and people walking | the real car joins the shared world: `world_peer:=true virtual_things:=true` ([how](join-the-world.md)) | it drives round them all | ____ |
| [P10](steps-4-lot.md#p10) | Real things: a box, a sign, then **a dummy on a rope**. Never a person | after P8 and P16 pass | it stops every time, 10 of 10 for each | ____ |
| [P17](steps-4-lot.md#p17) | **A real car in the lot**, driven by one of us | first our car parked, then moving; radios; a safety driver in each | ours sees it every time, gives way, and nobody had to grab a stick | ____ |
| [P18](steps-4-lot.md#p18) | **How far away does it see each thing?** | a person (car parked!), the dummy, a car, a bicycle, a cone, a kerb: walk them away until it loses them | a table: each thing, its furthest distance, by lidar, camera and radar | ____ |
| [P11](steps-4-lot.md#p11) | Point A to B | click the map | there, with no help | ____ |
| [P19](steps-4-lot.md#p19) | **The invisible fence** | a small fence round the test area ([Geofence](geofence.md)); try to drive out | it stops at the fence, every time, and says why | ____ |
| [P12](steps-4-lot.md#p12) | The failures again, rolling slowly | B28 to B32 | the same answers as on stands | ____ |

<!-- /jobs -->

![A parked car taken out of a map, in the simulator: before and after](img/map-editor-parked-cars.png)

*Picture: A parked car taken out of a map, in the simulator: before and after. Not the real car.*

---

## Stage 4. The roads

**Permission for the route first.** One stretch at a time, done well.

<!-- jobs: R (made from docs/jobs.yaml by tools/gen_jobs.py: edit that) -->

| # | Job | How | Pass | Name |
|---|---|---|---|---|
| [R1](steps-5-roads.md#r1) | Drive a stretch by hand, 3 times or more | `pixi run record-drive --name <stretch>`; different days and light | no gaps | ____ |
| [R2](steps-5-roads.md#r2) | Make its map | `pixi run map-area` | kerbs, walls and poles sharp | ____ |
| [R3](steps-5-roads.md#r3) | **Add the detail**: lanes, stop lines, signs, crossings | [Labelling](labelling.md), then [Edit a map](map-editor.md#in-the-browser) in the Garage | a second person has checked it | ____ |
| [R4](steps-5-roads.md#r4) | The camera's lanes against the map's | the recording, on a laptop | where they agree, and where the paint is gone | ____ |
| [R8](steps-5-roads.md#r8) | **Watch real traffic, parked** | the car beside the road, brake on, recording; count what it saw | for 100 real cars, people and bicycles: how many seen, named right, and with the right speed | ____ |
| [R9](steps-5-roads.md#r9) | **A person drives, the computer says what it would do** | the page's **ONLY TALKS**; a person drives, `pixi run measure would` lists the differences | every place where the two differ, looked at by two people | ____ |
| [R5](steps-5-roads.md#r5) | Drive it on the virtual car, on that map | [the twin](labelling.md#the-twin-todo-253) | 5 of 5, with people crossing | ____ |
| [R6](steps-5-roads.md#r6) | Drive it for real, a safety driver in the seat | the map: click where to go | it stops for people and signs; nobody has to grab the stick | ____ |
| [R10](steps-5-roads.md#r10) | **With real traffic**, a step at a time | R6 at busier hours; one new thing each time | 5 runs at each step with no hand on the stick | ____ |
| [R7](steps-5-roads.md#r7) | Join two stretches | R5, then R6 | no jump where they meet | ____ |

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
| T4 | ✅ **Pick the place on the page, and its maps load** | built 29 Dec, **Places**; **try it on the Orin**: does every row go green after the restart? | nothing | ____ |
| T5 | ✅ **The map editor in the browser** | built 29 Dec: parked cars out, lanes and stop lines in, a friend checks. **Try it on a real drive** ([how](map-editor.md#in-the-browser)) | nothing | ____ |
| T6 | ✅ **`car-test` from the page** | built 29 Dec: Tests, Bench and Hall. **Try it on the car**, on stands first: does every question make sense on a phone? | nothing | ____ |
| T7 | **The lidar's place in the hall's speed tests** | a third check of distance | nothing | ____ |
| T9 | ✅ **How far off is each way of knowing?** From one recording and the tape marks, the table for [P13](steps-4-lot.md#p13) | built 29 Dec: `pixi run measure where`; **try it on a real recording** | H14 or P13's recording | ____ |
| T8 | **A loose brake**, as the steering has | to feel its travel by hand | the hardware lead decides | ____ |

## We need you

| If you like | Start with | People |
|---|---|---|
| No car, no code, today | L1 to L11 | anyone, alone |
| Fitting and measuring | S13 to S20, M1 to M4, with the hardware lead | 2 or 3 |
| Taking things apart | B14, B19 to B24, with the hardware lead | 2 or 3 |
| Computers and networks | S1 to S12, B1 to B5 | 2 |
| Lidar and cameras | B6 to B10, B15 to B18 | 2 |
| Finding what breaks | B28 to B35 | 3, one on the e-stop |
| Maps | H1 to H4, P1 to P3, R1 to R4 | 2 a place |
| Writing software | T3 to T7 | 1 or 2 each |
| Film and pictures | every stage: **we need photos of the real tests** | 1 |

**How to take one:** put your name in the box, open an issue with its number, and say "I'm on
it". Stuck for an hour? Ask.

## What holds us up now

| # | What | Who |
|---|---|---|
| 1 | Review and merge pull request [#88](https://github.com/AAV-2025-2026/ecolo-av/pull/88) | a teammate |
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
| **Hints between vehicles** | a drone or a car says "person behind that truck". Shown, never obeyed. **Works between virtual cars** (`pixi run -e ml hidden-person`) | two laptops, then poor GPS | none; then `postcard` for slow radios, `ed25519-dalek` to sign them |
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
