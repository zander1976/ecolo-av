# Step by step 0: Your laptop

<!-- Made from docs/jobs.yaml by tools/gen_jobs.py: edit that, never this. -->

Learn what a healthy car looks like, break it, and swap its parts. No car, no risk. **Start here today.**

What the boxes mean, the addresses and the rules: [Every step](every-step.md).

| Part | Jobs | It takes |
|---|---|---|
| [Your laptop](#part-l) | [L1](#l1) [L2](#l2) [L3](#l3) [L4](#l4) [L5](#l5) [L6](#l6) [L7](#l7) [L8](#l8) [L9](#l9) [L10](#l10) [L11](#l11) | a laptop; no car |

---

## Your laptop {#part-l}

**It takes:** a laptop; no car. **Leads it:** ________

### L1 · Know what normal looks like {#l1}

> **We want to know:** What does a healthy car look like, so I notice when one isn't?

![The Garage: each virtual car, with its world and sensors in dropdowns](img/garage.png)

*Picture: The Garage: each virtual car, with its world and sensors in dropdowns*

**Time, people, things:** 30 min, alone

1. `pixi run virtualcar`. The Garage opens. Set **The world** to *a road*, press **Apply**
2. Press **Watch and drive**, open **Car**: every sensor should say OK
3. Second terminal: `pixi run ravensim`. Click on the road ahead of the car
4. Watch it drive, stop at the stop sign, and arrive
5. Press **E-STOP** on the page while it moves

| | |
|---|---|
| **It counts when** | it gets there, stops for the sign, and your e-stop works |
| **It proves** | The software drives, obeys a sign, and stops when told |
| **It does not prove** | Anything about the real car: its brakes, its sensors, its weight |
| **More** | `pixi run virtualcar world:=road`, then `pixi run ravensim`; click a goal |
| **Name** | ________ |

### L2 · Break every sensor {#l2}

> **We want to know:** Does the car notice a broken sensor, or drive on blind?

![The car's screen saying STOP, and why. In the simulator](img/hud-gate-stop.png)

*Picture: The car's screen saying STOP, and why. In the simulator*

**Time, people, things:** 45 min, alone

1. With the virtual car driving: `pixi run sim-fault gps stop`
2. Read what the page says. Time how long until it stops
3. `pixi run sim-fault gps ok`. Then the same for `imu`, `odom`, `radar`, `camera`
4. Try `freeze`, `nan` and `jump` too: a sensor that lies is worse than a silent one

| | |
|---|---|
| **It counts when** | each one is named, and the car stops |
| **It proves** | The watchdog names each fault and stops the car |
| **It does not prove** | How the real sensors fail: a loose plug, rain, glare |
| **What can fool us** | A slow drift (`gps drift`) is the hardest to notice. Write down how far off it got |
| **More** | `pixi run sim-fault gps stop`, then the others ([how](simulation.md)) |
| **Name** | ________ |

### L3 · The camera knows a person {#l3}

> **We want to know:** How far away does the camera still know a person?

**Time, people, things:** 1 h, two people

1. `pixi run get models` once, then `pixi run cam-check`; open <http://localhost:8791>
2. Tape on the floor at 2, 5, 10 and 15 m
3. At each: 10 looks. Write how many times it said **person**
4. Again in poor light, sitting down, with a coat on, half behind a door

| | |
|---|---|
| **It counts when** | 9 pictures of 10 at 5 m, in good and poor light |
| **It proves** | The distance where the camera starts to miss people |
| **It does not prove** | How far away the person is: one camera can't measure that |
| **What can fool us** | A chair with a coat on it. A photo of a person. Write down every wrong name |
| **📷 Take this photo** | the floor with its tape marks, and the box round the person |
| **More** | `pixi run cam-check`, <http://localhost:8791> |
| **Name** | ________ |

### L4 · The camera knows a stop sign {#l4}

> **We want to know:** How far away does it know a stop sign?

![The detector naming a stop sign, on pretend data](img/bench-stop-sign.png)

*Picture: The detector naming a stop sign, on pretend data*

**Time, people, things:** 30 min, two people

1. The same as L3, with a printed sign, full size if you can
2. Walk away until it loses the sign. Then try it tilted, and in shadow

| | |
|---|---|
| **It counts when** | the furthest distance, written down |
| **It proves** | The distance the car has left to brake in |
| **It does not prove** | That the car stops for it: that is B17 |
| **What can fool us** | Red round things. A sign on a shirt |
| **More** | the same, a printed sign, near and far |
| **Name** | ________ |

### L5 · Two laptops, one world {#l5}

> **We want to know:** Can two people drive in one world from two laptops?

![Several virtual cars in one world](img/world-sim-pretend.png)

*Picture: Several virtual cars in one world*

**Time, people, things:** 2 h, two people, two laptops, one WiFi

1. Both: `pixi run virtualcar`. In both Garages: **Who may see it**, *everyone on this network*, **Apply**
2. Each looks for the other's car on their own page
3. Drive one towards the other. Does it slow down?
4. Not seen? Turn the firewall off for a minute, or use a phone's hotspot. Write down which helped

| | |
|---|---|
| **It counts when** | each sees the other's car |
| **It proves** | Cars on different computers share one world |
| **It does not prove** | Anything about the car's own network |
| **What can fool us** | School WiFi often stops computers from seeing each other. That is the WiFi, not us |
| **Nobody has yet** | Nobody has ever tried it. |
| **More** | [card 6](team-tasks.md#6-two-virtual-cars-one-world) |
| **Name** | ________ |

### L6 · Every web page {#l6}

> **We want to know:** Does every page of the website work, on every browser?

![The car's page, here on a virtual car](img/web-orin-car.png)

*Picture: The car's page, here on a virtual car*

**Time, people, things:** 1 h, alone

1. Open each tab in Safari, then Chrome, then a phone
2. Press what can be pressed. Write down what looks broken or makes no sense

| | |
|---|---|
| **It counts when** | each tab opens and is right |
| **It proves** | Anyone can use it without help |
| **It does not prove** | That the numbers on it are true |
| **More** | [card 8](team-tasks.md#8-web-page-tour), in Safari and Chrome |
| **Name** | ________ |

### L7 · How much data moves {#l7}

> **We want to know:** Which messages are so big that WiFi can't carry them?

**Time, people, things:** 30 min, alone

1. With a virtual car running: `pixi run measure bandwidth --local --seconds 30 --markdown`
2. Mark every row over 1 MB/s

| | |
|---|---|
| **It counts when** | a table, biggest first |
| **It proves** | What must stay inside one computer |
| **It does not prove** | The real cameras' and lidar's sizes: that is B4 |
| **📷 Take this photo** | the table of the biggest messages |
| **More** | `pixi run measure bandwidth --local --seconds 30 --markdown` |
| **Name** | ________ |

### L8 · Swap the car's parts in the Garage {#l8}

> **We want to know:** What does each sensor give the car?

![The Garage: the sensors are dropdowns](img/garage.png)

*Picture: The Garage: the sensors are dropdowns*

**Time, people, things:** 45 min, alone

1. Turn the **Lidar** off, Apply. Send it to a goal with something in the way. Write what it did
2. Lidar back. **Cameras** off. Does it still stop for the sign?
3. Cameras back. **GPS** to *off*, then *perfect*. Watch the car's place on the map
4. Put everything back. That is the habit: **one change, one test, put it back**

| | |
|---|---|
| **It counts when** | you can say what the car could no longer do after each swap |
| **It proves** | What each sensor is for, and what the car does without it |
| **It does not prove** | How good the real sensor is |
| **More** | the Garage: change one dropdown at a time, **Apply** |
| **Name** | ________ |

### L9 · Swap who drives, on the same road {#l9}

> **We want to know:** Which driver is best at what?

![Who drives, on a virtual car](img/who-drives.png)

*Picture: Who drives, on a virtual car*

**Time, people, things:** 1 h, alone

1. A road, the car at its start. Pick **Straight, so many metres**: 20 m. Write where it stopped
2. Again with **To a point ahead**, then **The map**, each from the start
3. Press **STOP** at a bad moment, each time. Does it let go at once?
4. Put a box ahead (`pixi run ghost --local ahead 10` after starting with `ghost:=true`). Which drivers see it?

| | |
|---|---|
| **It counts when** | a table: each driver, how far off it ended, how smooth |
| **It proves** | Counting wheels, a GPS point and the map planner each fail in their own way |
| **It does not prove** | The real distances: P14 does this with the car |
| **What can fool us** | Only **the map** goes round things. The others drive straight at them, and the stop zone has to save them |
| **More** | the page's **Drive** tab, **Who drives** |
| **Name** | ________ |

### L10 · Virtual people, and a whole virtual course {#l10}

> **We want to know:** Does it stop for somebody who walks out, with nobody at risk?

![The S-course in the simulator, with something in the way](img/course-s-in-the-way.png)

*Picture: The S-course in the simulator, with something in the way*

**Time, people, things:** 1 h, alone

1. `pixi run course s-course` first: cones, no people
2. Then `pixi run course s-course-walker`: a person crosses 5 s after the start
3. Copy that course file and make the person faster, then later. Find the one it can't stop for

| | |
|---|---|
| **It counts when** | every gate, and nobody touched, 5 times out of 5 |
| **It proves** | The software's limit: how late is too late |
| **It does not prove** | That our lidar sees a real person, or that our brakes stop a real car |
| **What can fool us** | A person who appears closer than the stopping distance can't be saved by any software. Write that distance down |
| **More** | `pixi run course s-course-walker`, then `pixi run crowd` |
| **Name** | ________ |

### L11 · Your gamepad on a virtual car {#l11}

> **We want to know:** Is the stick right, and does a dead gamepad stop the car?

![The Drive tab, where a car picks its controller](img/who-drives.png)

*Picture: The Drive tab, where a car picks its controller*

**Time, people, things:** 30 min, alone, a PlayStation or Xbox pad

1. Plug it in. In the Garage: **Controller**, *cars on this computer*
2. On the car's page: **Drive**, **Controller**, pick your computer
3. Hold ✕ (or A) and push the left stick. Let go of ✕: it must stop
4. Drive, then pull the cable. Count the seconds
5. Plug it in while holding ✕: it must **not** move until you let go first

| | |
|---|---|
| **It counts when** | it drives, and stops within 1 s when the cable is pulled |
| **It proves** | A person can take a virtual car, and losing them stops it |
| **It does not prove** | The real car's remote: B25 |
| **What can fool us** | Hold the stick perfectly still for 2 s and it says FROZEN. That is on purpose: a dead pad looks like that |
| **Nobody has yet** | Tried only with a pretend gamepad. |
| **More** | the Garage, **What this computer shares**; then the car's **Drive** tab, **Controller** |
| **Name** | ________ |

---

All of it passed? Next: [Set up the car](steps-1-setup.md).
