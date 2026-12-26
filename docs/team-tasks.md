# Team tasks: pick a track, then a card

> **Pick a card.** Want to help? Choose one card below that fits your time and kit
> (the **Suits**, **Time** and **Needs** rows say). Open an issue named after the card,
> say "I'm on it", and do the card's steps. Stuck for more than an hour? Ask on the issue.
> One card at a time; no card needs the whole stack.

Jobs anyone on the team can pick up. Each card walks you through it: what to install,
where the code is, the exact commands, what "done" looks like, and how to tell the team.
No card needs you to know the whole stack.

```text
  Start here (once, 1 hour) ──▶ How we test ──▶ What hasn't been tested ──▶ pick a track
        │
        ├── a laptop only ────────▶ 8 web page · 9 driving tests · 10 Hall · 11 campus areas
        │                           13 Rust · 14 docs · 16 map editor · 23 network · 24 messages · 26 start-up
        ├── two laptops ──────────▶ 6 two virtual cars, one world
        ├── a sensor on your desk ▶ 1 camera · 2 lidar bake · 3 GPS walk · 4 IMU (already going)
        └── the car ──────────────▶ 5 Orin · 7 Pis and screens · 15 cameras · 17 first drives
                                    18 ESP32 link loss · 19 RC takeover · 20 Lab, Hall, Lot
                                    21 the car's numbers · 22 steering · 25 Orin load · 12 campus drive
```

## Start here

Do this once, on a Mac (macOS 14 or newer) or 64-bit Linux. About an hour, most of it the
first download. You need about 30 GB free and a GitHub account with an SSH key.

| # | Do | You should see |
|---|---|---|
| 1 | Mac only: `xcode-select --install` | Apple's git and compiler |
| 2 | `curl -fsSL https://pixi.sh/install.sh \| sh`, then open a new terminal | `pixi --version` works |
| 3 | On GitHub, fork `AAV-2025-2026/ecolo-av`; then clone your fork (below) | a folder `~/ecolo-av` |
| 4 | `pixi install` | ROS 2 Jazzy and everything else, about 7 GB, inside the repo only |
| 5 | `pixi run build` | `Summary: ... packages finished`, no `failed` |
| 6 | `pixi run doctor` | OK lines; a FIX line says what to change |
| 7 | `pixi run virtualcar` (leave it running) | no windows: the whole car, on a virtual Carleton |
| 8 | Open <http://localhost:8780> in a browser | the car's web page: every sensor OK |

```bash
git clone git@github.com:<you>/ecolo-av.git ~/ecolo-av && cd ~/ecolo-av
git remote add upstream git@github.com:AAV-2025-2026/ecolo-av.git
pixi install
pixi run build
pixi run doctor
pixi run virtualcar           # terminal 1; Ctrl-C stops it
pixi run check virtual        # terminal 2: 0 failed
```

No graphics card (a Linux laptop without one): `tools/software_gl.sh pixi run virtualcar`.

### Where help lives

| For | Read |
|---|---|
| Every command | [README.md](../README.md#every-command) |
| Your first hour, step by step | [Your first day](first-day.md) |
| How the parts fit | [How it fits](how-it-fits.md), then the `arch-*.md` pages ([Perception](arch-perception.md), [Pose](arch-pose.md), [Plan](arch-plan.md), [Control](arch-control.md), [Safety](arch-safety.md)) |
| Where the code is | [Code map](codemap.md) |
| How a change gets in | [CONTRIBUTING.md](../CONTRIBUTING.md): fork, branch, PR, one review |
| Working with Claude | `CLAUDE.md` holds the rules; a Claude session reads it by itself |
| When it breaks | [Your first day](first-day.md#when-something-doesnt-work), then the team chat |

### The rules that apply to every card

| Rule | Why |
|---|---|
| **Hardware choices are the hardware lead's.** Ask before you unplug, borrow or reconfigure anything on the car | it's their system |
| **No passwords in git, chat or docs.** The car's logins are kept in a password store (today Ben's Keychain; a team vault is Q34): ask for one, type it, never paste it into a file | the repo is public |
| **Say what you actually ran.** Not run = "untested" | so nobody trusts a guess |
| **The commands with "this computer only"** never reach the real car | try anything there |

## How we test: the method

Every card's test has the same five parts. Write them down before you start.

| Part | The question | Example (card 18) |
|---|---|---|
| **The theory** | what are we proving, and what could go wrong? | the ESP32 stops by itself when the link dies; it could stop late, or not stay stopped |
| **The safety setup** | what stops it if it goes wrong? | on stands, the e-stop in a hand, the hardware lead there |
| **The steps** | the same steps every time, so two runs compare | unplug, time, plug back; 10 times |
| **The record** | what is written down, and where | each stop in ms, from the ESP32's log |
| **Pass or fail** | a number decided **before** the test | under 130 ms, 10 of 10 |

**The ladder.** Every test climbs the same steps, and only climbs once the step below passes:

```text
 1 a laptop test ──▶ 2 the virtual car ──▶ 3 the bench / stands ──▶ 4 walking pace ──▶ 5 normal speed
  (cargo test,        (Ravensim: the        (wheels in the air:      (an empty lot,       (later)
   pytest)             same test, scored)    nothing can be hit)      max_speed:=0.3)
```

**The roles at the car**, every session that can move anything:

| Role | Does |
|---|---|
| Safety driver | the joystick or the RC: it outranks the computer |
| E-stop person | the red button in hand, eyes on the car, nothing else |
| Laptop person | runs the commands, reads the numbers out |
| Spotter (hall, lot) | keeps people away; shouts STOP |

A test that stops the car when it should is a pass for safety, even if the drive failed.
Write down every stop and why.

## What hasn't been tested yet

Everything below is built, and passes its tests on a laptop or in the simulator, but has
not been tried where it matters. Pick a row, then its card. From [Status](status.md),
[Results 0.5](results-0.5.md), the driving tests of 15 Dec (`docs/driving-tests-2026-12-15.md`
on the branch `testbed`, not yet merged), [TODO.md](../TODO.md) and each `arch-*.md` page's
"What is tested".

| Area | Where it stands | Card |
|---|---|---|
| **Our stack on the car's computers** (the car kit) | the kit builds (2.2 GB); never installed on the real Orin or the Pis | 5, 7 |
| **The Orin on JetPack 7.2** (Ubuntu 24.04) | planned; the Orin is still on JetPack 6. The reflash: hardware lead | 5 |
| **The real lidar** (VLP-16) through our stack | only a pretend lidar (`tools/fake_vlp16.py`) and Ravensim | 2 |
| **Perception on real cameras**: the camera Pi's stream and the detector | in Ravensim and on the bench; a laptop camera not yet tried | 1, 15 |
| Cameras naming a parked car | 3 of 4 runs in Ravensim | 9 |
| **The map editor** | its logic tested; the editing tools never tried by a person; no real drive | 16 |
| **Peer-to-peer across two computers** | two virtual cars on **one** computer only; two laptops on a router or campus WiFi "not measured yet" | 6 |
| The real car joining the shared world | built, switches off, untested | after 5 and 17 (card 6, part C) |
| **The Hall bake** | one pass on the virtual car; BAKE with 2+ passes never run; never on the car | 10, then after 5 |
| **Campus areas ticking ✓** | 1 of 448 areas from one virtual drive; never from a real drive | 11, then 12 |
| **The navigation group on the Orin** (default since 15 Dec) | Ravensim only | 17 |
| **The HUD on its screen** (the dash Pi, two monitors) | untested since the 0.5 changes | 7 |
| The trajectory line on the HUD | seen on the web views; no live HUD screenshot | 7, then 17 on the car |
| **Safari** for the browser views, and the views served by the Orin | Chrome and headless Chromium only | 8, then 5 |
| **The ESP32 bench route** (the Rust bench page) | the virtual ESP32 only. Flashing and the bench: **needs the hardware lead** | needs hardware lead ([ESP32 bench](esp32-bench.md)); then 20 (Lab) |
| The ESP32's stop when the link dies, timed on stands | 111-120 ms in QEMU only | 18 (with the hardware lead) |
| The RC taking the car from the computer | laptop (`rc-pad`) and QEMU; partly at the car | 19 |
| **RTK** (`aav_ntrip`) | built, off; needs an RTK receiver (the NEO-M9N is not one) and a caster | needs hardware lead (a receiver) |
| **The voxel map** (`voxel_map:=true`) on real data | Ravensim only; a challenger | after 2 (a real lidar bag) |
| The real GPS on our stack, outside | the car's own drive logged fixes; our driver and EKF never checked outside | 3 |
| The real IMU's noise and bias | guessed in the simulator | 4 |
| **Reverse and back-up on the real car** | Ravensim only; forward-only has no back-up yet | 17 |
| **The stop zone with real sensors** | Ravensim and the bench | 17, 20 |
| The MPC at walking pace, goals on the lot | Ravensim only | 17 |
| Driving tests not run yet: the walker course, the parked car, the lot tour, campus routes, the ladder, the oncoming lane, the crowd | not run (15 Dec) | 9 |
| The walker course with the MPC | 3 of 5: a goal lost to the planner's pose-age limit | 9 (more runs), then a fix (some coding) |
| A map of a real place | nobody has driven one yet | 12 |
| Lot tests, Real; the Lab's Bench cards; the Hall's STRAIGHT and profile | built; never on the car | 20 |
| The car's numbers: speed-up, braking, top speed, stopping distance | guesses in `vehicle.yaml`; the tests run only in Ravensim | 21 |
| The steering's real ends, centre and angles | guesses copied from the 2025-26 code | 22 |
| Network traffic on the car's WiFi; the campus costmap's 82 MB/s | October's simulator numbers only | 23 |
| ROS message rates and delays on the car | Ravensim only | 24 |
| The Orin's CPU, GPU and memory; the detector on TensorRT | measured on a Mac only | 25 |
| Start-up time on the car | about 150 s for a virtual car on a Mac; the car never timed | 26 |

## The tracks: pick an area

Each track is an area one or two people can own: learn it, run its tests, and become the
person the team asks. Start with its first three cards. **Who to ask:** Ben for the software;
the hardware lead for anything on the car's hardware; Arsh for GitHub, CI and pull requests.

| Track | Owns | Built | Untested | First 3 cards | Read |
|---|---|---|---|---|---|
| **Perception** | cameras, the detector, the lidar, voxels, things | the detector (Rust, Core ML), the lidar group, things, the voxel map (challenger) | the real lidar, the car's cameras, TensorRT on the Orin, voxels on real data | 1, 2, 15 | [RavenPerception](arch-perception.md), [Learn: lidar](learn-lidar.md) |
| **Localization** | the IMU, the GPS, the two EKFs, NDT, AMCL | all of it, in Ravensim; NDT in the EKF | the real IMU and GPS on our stack; NDT on a real map | 4, 3, 10 | [RavenPose](arch-pose.md), [Learn: GPS](learn-gps.md), [Learn: localization](learn-localization.md) |
| **Planning and control** | the MPC, behaviour, the courses | the navigation group, the MPC (default), courses | anything on the real car; the walker course's lost goals | 9, 21, 17 | [RavenPlan](arch-plan.md), [RavenControl](arch-control.md), [Control, explained](control-explained.md) |
| **Safety and firmware** (with the hardware lead) | the ESP32, the RC, the stop zone, the watchdog, the e-stops | the Rust ESP32, the RC rules, the locks | the stop timed on the car; the RC taking over; the stop zone with real sensors | 18, 19, 22 | [RavenSafety](arch-safety.md), [The ESP32's safety rules](esp32-safety.md), [Firmware](firmware.md) |
| **Car and computers** | the Orin's upgrade, the car kit, the Pis, the network | the car kit (2.2 GB), the setup script | every install on the car | 5, 7, 26 | [Car setup](car-setup.md), [Car install](car-install.md), [After the install](after-install.md) |
| **Maps and world** | the bakes, the map editor, campus areas, the map joiner | Lab, Hall and Campus pages; the editor; RavenTiles | every bake on real data; the editor by a person; the map joiner (designed, not built) | 2, 16, 11 | [RavenWorld](arch-world.md), [One world](arch-one-world.md), [Maps from drives](maps-from-drives.md) |
| **Screens** | the web page, the HUD, the views | 9 tabs, the HUD's new face, the views in a browser | Safari; the HUD on the dash's screens | 8, 7, 14 | [RavenView](arch-view.md), [Try the car, the web pages](try-the-car.md#the-web-pages) |
| **Simulation and P2P** | Ravensim, virtual cars, the shared world | up to 4 virtual cars on one computer; the world link | two computers; the real car joining | 6, 9, 11 | [RavenBody](arch-virtual.md), [The real car = the virtual car](arch-real-and-virtual.md), [aav_peer](../ros/sim/aav_peer/README.md) |
| **Profiling and performance** | network traffic, ROS message rates and delays, the Orin's load, start-up time | the tools: `measure bandwidth`, `measure timing`, `drop-in`, `check` | every number on the car; the campus costmap's 82 MB/s (TODO 320) | 23, 24, 25 (then 26) | [Bandwidth](bandwidth.md), [Load check](load-check-2026-12-13.md) |

Code too? Each track also has code to own: the [Code map](codemap.md) lists every package by
area. Card 13 is a first Rust change for anyone.

## The cards

| # | Card | Suits | Time | Needs |
|---|---|---|---|---|
| 1 | [Camera finds a person](#1-camera-finds-a-person) | no coding | 1 h | a laptop, a USB camera (or the laptop's own) |
| 2 | [Lidar bakes the Lab](#2-lidar-bakes-the-lab) | no coding | 2 h | a Mac, the lidar, a USB-C Ethernet adapter |
| 3 | [GPS walk outside](#3-gps-walk-outside) | no coding | 2 h | a laptop, a spare GPS board and antenna |
| 4 | [IMU check](#4-imu-check-already-going) | no coding | 1 h | the IMU |
| 5 | [The Orin: upgrade, car kit, tests](#5-the-orin-upgrade-car-kit-tests) | some Linux | 1-2 days | the Orin, the lab desktop, the hardware lead |
| 6 | [Two virtual cars, one world](#6-two-virtual-cars-one-world) | no coding | 2 h | two laptops, one person each |
| 7 | [The Pis and the dash screens](#7-the-pis-and-the-dash-screens) | some Linux | 1 day | the car's Pis, the hardware lead |
| 8 | [Web page tour](#8-web-page-tour) | no coding | 1 h | a laptop (a Mac for Safari) |
| 9 | [Driving tests on the virtual car](#9-driving-tests-on-the-virtual-car) | no coding | 3-6 h (mostly waiting) | a laptop |
| 10 | [Hall learn and bake, virtually](#10-hall-learn-and-bake-virtually) | no coding | 2 h | a laptop |
| 11 | [Campus areas, virtually](#11-campus-areas-virtually) | no coding | 2 h | a laptop |
| 12 | [Campus mapping drive](#12-campus-mapping-drive-later) | no coding | half a day | the car (later) |
| 13 | [First Rust change](#13-first-rust-change) | Rust | 1-3 days | a laptop |
| 14 | [Docs review](#14-docs-review) | no coding | 1 h a page | a laptop |
| 15 | [The car's cameras](#15-the-cars-cameras) | some Linux | 2 h | the camera Pi, after card 5 |
| 16 | [Map editor on a virtual drive](#16-map-editor-on-a-virtual-drive) | no coding | 2 h | a laptop |
| 17 | [First drives on our stack](#17-first-drives-on-our-stack) | no coding, at the car | several sessions | the car, after cards 5 and 7 |
| 18 | [The ESP32 loses the computer](#18-the-esp32-loses-the-computer) | no coding | 2 h + a stands session | QEMU at home; the car on stands, the hardware lead |
| 19 | [The RC takes over from the computer](#19-the-rc-takes-over-from-the-computer) | no coding | 1 h + a stands session | a PS4 gamepad at home; the car, the transmitter |
| 20 | [Testing the AI: Lab, Hall, Lot](#20-testing-the-ai-in-three-places-lab-hall-lot) | no coding | a session per place | the car, a team of 3-4 |
| 21 | [The car's numbers](#21-the-cars-numbers-speed-up-braking-top-speed-stopping-distance) | no coding | 3 sessions | the car, a tape, a hallway or lot |
| 22 | [Measuring the steering angle](#22-measuring-the-steering-angle) | no coding | 2 h | the car on stands, a protractor |
| 23 | [Network traffic](#23-network-traffic-who-sends-how-much) | no coding | 2 h | a laptop; later the car's network |
| 24 | [ROS messages: rates, delays, sizes](#24-ros-messages-rates-delays-sizes) | no coding | 2 h | a laptop |
| 25 | [The Orin's CPU, GPU and memory](#25-the-orins-cpu-gpu-and-memory) | some Linux | 2 h | the Orin |
| 26 | [Start-up time](#26-start-up-time) | no coding | 1 h | a laptop; later the car |

**Before you start a card:** open a GitHub issue on `AAV-2025-2026/ecolo-av` with the
card's name, and assign yourself, so two people don't do the same one.

**Reporting back**, for every card:

| What you have | Send it as |
|---|---|
| Numbers, a pass or fail | a comment on your issue: the table the card asks for, your laptop, the date, the commit (`git log -1 --oneline`) |
| Something broke | a new issue: what you ran, what you saw, the last 20 lines of output |
| A fix to code or docs | a pull request that says `Closes #<your issue>` |

---

## 1. Camera finds a person

| | |
|---|---|
| **Goal** | the camera and the detector name a person, live, and you measure how fast |
| **Why** | the car must see people; nobody has tried it with a real person in front of a real camera on a laptop |
| **Suits** | no coding |
| **Time** | 1 hour |
| **Needs** | a laptop (a Mac runs the model on Core ML); its own camera, or a USB camera |
| **Code** | the detector: `ros/perception/aav_detector` (Rust) |

**How we test it.** A detector can miss a person (a false negative: the worst case), name
a chair a person (a false positive: the car stops for nothing), or be too slow (the person
has moved before the box comes). So we count all three: misses, wrong names, and the ms
from picture to boxes. Pass: a person named in every step, under 100 ms a picture (a target; Ben's MacBook
measured 37 ms).

`cam-check` and `lab-mac` are on the branch `lab-mac` until it merges into main. Until then,
switch to it first; its guide is `docs/lab-on-the-mac.md` on that branch.

1. Get the branch: `git fetch origin && git switch lab-mac`, then `pixi run build`.
2. Start it (the laptop's camera is 0, a USB one 1):

   ```bash
   pixi run cam-check               # until lab-mac merges: on that branch
   pixi run cam-check --camera 1    # until lab-mac merges: a USB camera
   ```

3. Open <http://localhost:8791>. macOS asks for the camera once: OK.
4. Walk through the table:

   | Step | Do | You should see |
   |---|---|---|
   | 1 | stand in front | a box named **person** |
   | 2 | walk left, then right | the box follows you |
   | 3 | a second person steps in | **people now 2** |
   | 4 | hold up a phone, a cup, a bottle | **cell phone**, **cup**, **bottle** |
   | 5 | everyone leaves | **nothing**; people now 0 |

5. Read the line at the top: pictures a second, ms from picture to boxes.
6. Ctrl-C stops it; the camera closes. It saves no pictures.

**Done:** all five steps seen, and the numbers written down.
**Report:** on your issue, the table below.

| Laptop | Camera | Pictures a second | ms, picture to boxes | Steps passed (1-5) | Missed or wrong names |
|---|---|---|---|---|---|

Without the branch: `pixi run -e ml detect picture:=<a photo of a person>` runs the
Python detector on one picture.

---

## 2. Lidar bakes the Lab

| | |
|---|---|
| **Goal** | map the lab room with the real lidar, bake it, then see a person walk through it |
| **Why** | a baked room lets the car tell a new thing (a person) from the walls. Tested only with a pretend lidar so far |
| **Suits** | no coding |
| **Time** | 2 hours |
| **Needs** | a Mac, the Velodyne lidar on its own 12 V supply, a USB-C Ethernet adapter. **Ask the hardware lead first** before taking the lidar off the car network |
| **Code** | the launch: `ros/bringup/aav_bringup/launch/lab.launch.py` (on `lab-mac`); the things: `ros/perception/aav_things` |

**How we test it.** A bake is a picture of the empty room: every cube the lidar sees when
nothing moves. Later, any cube that is *not* in the bake is something new (a person). It goes
wrong if something moved during a pass (a ghost wall), or too few passes leave holes (the
real wall shows up as "new"). So: record with nobody in front, 2-3 passes, then check that an
empty room gives **no** things and a person gives **one**.

| A good bake | A bad bake |
|---|---|
| empty room after BAKE: 0 things for a minute | things appear with nobody there: bake again, more passes |
| "N still" in the hundreds or more | "no cubes came": the lidar isn't reaching the Mac |
| a person: one pill, within 1 s | a person: no pill (their place was baked in: someone moved during a pass) |

The full guide with pictures is `docs/lab-on-the-mac.md` on the branch `lab-mac` (not yet
merged). The short version:

1. Plug the lidar's Ethernet straight into the Mac. Set the adapter by hand:
   IP `192.168.1.140`, mask `255.255.255.0`, no router. Never with the Orin on the same cable.
2. Check packets arrive: `nc -ul 2368 | head -c 3000 | wc -c` prints 3000 (then Ctrl-C).
3. Start the Lab:

   ```bash
   git switch lab-mac && pixi run build      # once
   pixi run lab-mac camera:=1                 # until lab-mac merges: the lidar and a USB camera
   ```

4. Open <http://localhost:8780>, the **Places** tab, then **Lab**. Allow the network and
   camera when macOS asks.
5. Nobody in front, nothing moving: **RECORD** (30 s). Then **RECORD** again (2 or 3 passes).
6. **BAKE**: it says "room baked: N still". The room is saved in `maps/scenes/lab/`.
7. Walk in front, 2-4 m away. The **Monitor** card shows an orange pill where you are;
   with the camera pointing the same way, it says **person**.

**Done:** a baked room, and a pill that follows you and goes within 3 s when you leave.
**Report:** on your issue: the number of passes, "N still", how long the pill took to
appear and to go, and a copy of `maps/scenes/lab/session.log`. Nothing in `maps/` goes in git.

On the car instead (the Orin, on stands): [Car day, the Lab page](car-day.md#lab-the-lab-page-on-stands).

---

## 3. GPS walk outside

| | |
|---|---|
| **Goal** | a fix outside, its rate and how much it wanders when it stands still |
| **Why** | TODO 5.2: nobody has checked the GPS on our stack outside. TODO also wants "a parked GPS report" |
| **Suits** | no coding |
| **Time** | 2 hours, outside |
| **Needs** | a laptop, a spare NEO-M9N board with its antenna and lead (**the hardware lead's: ask to borrow one**), a USB cable |
| **Code** | `ros/sensors/aav_sensors/launch/gps_nmea.launch.py`; read [Learn: GPS](learn-gps.md) first |

**How we test it.** A GPS fix wanders even when it stands still, and more near buildings
(signals bounce: multipath). The EKF needs to know how much, so we measure the spread over
2 minutes standing still, in the open and near a building. Pass (targets, to agree with Ben): a fix in under 2 minutes
outside, about 10 Hz, spread under 3 m in the open.

1. Plug the board into the laptop. Find its port: Linux `ls /dev/ttyACM*`; Mac
   `ls /dev/cu.usbmodem*`.
2. Go outside, away from tall buildings. Start the driver (untested with a receiver: say
   what happened):

   ```bash
   pixi run tools/ros.sh --local ros2 launch aav_sensors gps_nmea.launch.py port:=<your port>
   ```

3. In a second terminal, check the fix:

   ```bash
   pixi run tools/ros.sh --local ros2 topic hz /sensors/gps/fix          # about 10 Hz
   pixi run tools/ros.sh --local ros2 topic echo --once /sensors/gps/fix # status 0 or more = a fix
   ```

4. Record 2 minutes standing still, then a walk round a car park:

   ```bash
   pixi run tools/ros.sh --local ros2 bag record -o bags/gps-parked /sensors/gps/fix
   pixi run tools/ros.sh --local ros2 bag record -o bags/gps-walk /sensors/gps/fix
   ```

5. Stuck? The symptom table: [Try the car, the GPS](try-the-car.md#when-the-gps-or-the-lidar-isnt-working).

**Done:** two bags, and the numbers below.
**Report:** on your issue:

| Where | Time to first fix | Rate (Hz) | Status | Spread parked, 2 min (m) | Notes (buildings, trees) |
|---|---|---|---|---|---|

Keep the bags (they are big: never in git); say where they are.

---

## 4. IMU check (already going)

People are already testing the IMU: **join them, don't start again.** Ask in the team chat
who has it.

| | |
|---|---|
| **Goal** | 10 minutes of the IMU standing still, to learn its real noise and bias |
| **Why** | TODO 337: the simulator guesses the IMU's bias, and the guess trips a safety check |
| **Where** | [Car day A14, row 2](car-day.md#a14-sim-only-12-dec); the sensor: [Learn: sensors, the IMU](learn-sensors.md#5-imu-yahboom-10-axis); the driver: `ros/sensors/aav_imu_yahboom` (Rust) |
| **Done** | a bag of about 30,000 readings at 50 Hz, nobody touching the car |

---

## 5. The Orin: upgrade, car kit, tests

| | |
|---|---|
| **Goal** | the car's main computer on JetPack 7.2 (Ubuntu 24.04) with our stack, and every check passing |
| **Why** | TODO 5.1: until then, our stack hasn't run on the real Orin |
| **Suits** | some Linux (ssh, a terminal) |
| **Time** | 1-2 days, with the hardware lead |
| **Needs** | the Orin, the lab desktop (the flashing host), a USB-C data cable, a USB stick, a laptop. **The reflash is the hardware lead's call**: it wipes the Orin |
| **Read** | [Car-computer upgrade](car-computer-upgrade.md) (the runbook), [Car setup, step 6](car-setup.md#step-6-the-orin-to-jetpack-72), [Car install](car-install.md), [After the install](after-install.md), [Car day](car-day.md) |

1. **Check first** (no hardware): fill the blanks in [Car setup, step 6](car-setup.md#step-6-the-orin-to-jetpack-72):
   does NVIDIA's JetPack 7.2 support our AGX Orin and its memory size? Which Ubuntu does
   the flashing host need? Put the answers in a PR to that page.
2. **The backup** comes before anything else: [Car day A2](car-day.md#a2-back-up-every-machine).
3. **Make the car kit** on a laptop with internet (about 2 GB, onto a stick):

   ```bash
   pixi run car-kit
   pixi run car-day-check        # until it says 0 missing
   ```

4. **The reflash** (with the hardware lead): [Car setup, step 6](car-setup.md#step-6-the-orin-to-jetpack-72), steps 1-5.
5. **Install from the stick**: `bash /media/$USER/<stick>/car-kit/car_install.sh --dry-run`,
   then without `--dry-run` ([Car install](car-install.md)).
6. **The tests**: tick every box of [After the install](after-install.md), parts 2 and 3.

**Done:** `bash ~/car-kit/car_setup.sh orin check` with no STOP line, and the After the
install page ticked for the Orin.
**Report:** a photo of the ticked page on your issue, and a PR for any step that was wrong.

---

## 6. Two virtual cars, one world

| | |
|---|---|
| **Goal** | two laptops each run a virtual car; each car sees the other in its own world |
| **Why** | the shared world (domain 101) is measured on one computer only. Two MacBooks on a router, and on campus WiFi, are "not measured yet" |
| **Suits** | no coding |
| **Time** | 2 hours, two people |
| **Needs** | two laptops, both set up (Start here), on the same network |
| **Read** | [One world](arch-one-world.md), [aav_peer's README](../ros/sim/aav_peer/README.md) |

**How we test it.** Each car sends only its body (where, how fast, how big) on the world
domain 101. It can go wrong three ways: the laptops never find each other (the network
blocks multicast), a body arrives late (a car sees the other where it *was*), or a body is
dropped. So we time how long the other car takes to appear, and watch for lag when it moves.

**A. On a router that allows multicast** (a home router, the car's router):

1. Both laptops: `pixi run virtualcar world_peer:=true`
2. Both: `pixi run ravensim` (the world view of your own car).
3. Drive one car (a click in the world view sends a goal; or `pixi run keyboard --sim`).

**B. On campus WiFi** (multicast blocked): tell each car the other laptop's name.

1. Each: `cp ros/bringup/aav_description/config/cars/virtual.yaml ~/my-car.yaml`. In the
   copy, change `name:` (yours) and add at the end:

   ```yaml
   world:
     peers: [<the other laptop's name>.local]
   ```

2. Each: `ROS_DOMAIN_ID=61 pixi run virtualcar car_file:=$HOME/my-car.yaml world_peer:=true`
3. As A, steps 2-3.

**C. Later: the real car joins** (after cards 5 and 17). The real car sends only its own
body; a laptop's virtual car sees it. The steps are the design's journeys 2 and 3
(`docs/designs/2026-12-14_p2p-world.md`). Never on the car without Ben and the hardware lead.

**Watch:** `pixi run world-record` records who saw whom (`/world/peers`).

**Done:** in your world view, the other laptop's car appears, moves when it moves, and your
car brakes if it drives at it.
**Report:** on your issue, this table, which fills in the design's "not measured yet" rows:

| Network | A or B | Each sees the other? | How long to appear | Lag you can see | What failed |
|---|---|---|---|---|---|

---

## 7. The Pis and the dash screens

| | |
|---|---|
| **Goal** | our stack on the Motor Pi, the localization Pi and the dash Pi; the HUD and the map on the dash's two monitors |
| **Why** | none of the car's computers runs our full stack yet; the HUD is untested on its screen since 0.5 |
| **Suits** | some Linux (ssh, a terminal) |
| **Time** | a day, with the hardware lead (the Pis' upgrades are their call) |
| **Needs** | the car kit on a stick (card 5, step 3), a laptop on the car's WiFi, the logins (ask; never paste them anywhere) |
| **Read** | [Car setup](car-setup.md), [Car install](car-install.md), [The car's two screens](car-screens.md), [After the install](after-install.md) |

1. Copy the setup script to one Pi and log in (the addresses: [Try the car](try-the-car.md#1-where-things-run-and-their-addresses)):

   ```bash
   scp tools/car_setup.sh <user>@<the Pi's address>:
   ssh -t <user>@<the Pi's address>
   tmux new -s setup
   bash car_setup.sh motor_pi            # a dry run: prints every step, changes nothing
   ```

   The roles: `motor_pi`, `localization`, `dash`, `camera_pi`.
2. With the hardware lead's OK: `bash car_setup.sh <role> backup --apply`, then the other
   steps one at a time, as [Car setup](car-setup.md#running-the-script) says.
3. **The dash only:** install with the screens:
   `bash /media/$USER/<stick>/car-kit/car_install.sh --screens`, then the 5 steps of
   [The car's two screens, Install](car-screens.md#install-on-the-car-computer-with-the-screens).
4. Reboot. Both screens come back on their own: the HUD shows the trajectory line when the
   car has a plan.
5. Tick [After the install](after-install.md), part 2, for each Pi.

**Done:** `bash car_setup.sh <role> check` has no STOP line on each Pi; both dash screens up after a reboot.
**Report:** a photo of each screen and of the ticked page, on your issue.

---

## 8. Web page tour

| | |
|---|---|
| **Goal** | know every tab of the car's web page, and find what is unclear |
| **Why** | the web page is how the team watches and tests the car; a fresh eye finds what confuses |
| **Suits** | no coding |
| **Time** | 1 hour |
| **Needs** | a laptop, set up |

1. `pixi run virtualcar places:=true`, then open <http://localhost:8780>.
2. Visit each tab and answer its question:

   | Tab | What it shows | Your question |
   |---|---|---|
   | **Car** | each sensor OK, STALE or NEVER | which sensors does the car have? |
   | **Hops** | what ROS asked, what the Motor Pi wrote, what the ESP32 got | does the command arrive at each hop? |
   | **Nodes** | every node running; a red line opens its likely cause | how many nodes run? |
   | **ROS** | every topic against the contract (`docs/interfaces.yaml`) | any topic missing? |
   | **Drive** | the hardware panel's buttons | which buttons work on a virtual car? |
   | **Parts** | which algorithm does each job; swaps on a virtual car | swap the GPS from real to world: what happens? |
   | **Views** | the world, the lidar, the map in the browser | WebGPU or WebGL2 (the bottom line)? |
   | **Tests** | the test ladder; Bench, Hall, Lot | which tests are greyed out, and why? |
   | **Places** | map a place: Lab, Hall, Campus | which places are mapped? |

3. Break a sensor and watch the page: `pixi run sim-fault gps stop`, then `pixi run sim-fault gps ok`.
4. **On a Mac, do it all again in Safari.** Nobody has tried Safari yet. The Views tab
   needs the views built once (`pixi run web-views`, a few minutes).

**Done:** every tab visited, in Chrome and Safari, your answers written down.
**Report:** a PR to [Try the car, the web pages](try-the-car.md#the-web-pages) for anything
that was unclear or wrong; an issue for anything broken.

---

## 9. Driving tests on the virtual car

| | |
|---|---|
| **Goal** | finish the driving tests of 15 Dec: each test's pass rate over several runs |
| **Why** | the campaign stopped early: the s-course with the MPC passed 5 of 5, the walker course 3 of 5, and seven tests were never run |
| **Suits** | no coding |
| **Time** | 3-6 hours, mostly waiting (2-7 min a run); one simulator at a time |
| **Needs** | a laptop |
| **Read** | the 15 Dec results: `docs/driving-tests-2026-12-15.md` on the branch `testbed` (`git show origin/testbed:docs/driving-tests-2026-12-15.md`); [Results 0.5](results-0.5.md) |
| **Code** | `tools/course_run.py`; the courses: `tools/courses/` (`s-course`, `s-course-walker`) |

1. One run, to learn it: `pixi run course s-course`. It prints each gate, then PASSED or
   NOT PASSED and why. Each run's folder is in `~/aav-tests/courses/`.
2. The rows not run yet, in this order:

   | Test | Command | Runs |
   |---|---|---|
   | Walker course, MPC | `pixi run course s-course-walker --follower mpc` | 5 more |
   | Parked car (the cameras name it?) | `pixi run sim-check --parked-car` | 5 |
   | Lot tour and campus routes, the MPC | `pixi run measure controllers --trackers mpc --tours lot campus --runs 3` | 3 each |
   | The test ladder | `pixi run ladder all --sim --headless` | 2 |
   | The oncoming lane (pass a parked car, a car coming) | `pixi run sim-check --pass-oncoming` | 3 |
   | The crowd: people walking, two cars sharing a world | `pixi run virtualcars mpc mpc --no-cameras`, then `pixi run crowd s-course-walker` in another terminal | 3 |

3. A run that fails: keep its folder, and write the last lines it printed.
4. The same course from the web page: `pixi run virtualcar places:=true`, **Tests**, **Lot**,
   **Virtual**, pick the course, RUN ([Car day, the Lot page](car-day.md#lot-the-lot-page)).

**Done:** each row run its number of times, and the table.
**Report:** a PR adding your table to [Results 0.5](results-0.5.md):

| Test | Follower | Runs | Passed | Gates (median) | Time (median, s) | Closest cone (m) | Why it failed |
|---|---|---|---|---|---|---|---|

---

## 10. Hall learn and bake, virtually

| | |
|---|---|
| **Goal** | the Hall page's LEARN and BAKE work end to end on the virtual car |
| **Why** | [Results 0.5](results-0.5.md) left it open: "test with two real passes on the virtual car" |
| **Suits** | no coding |
| **Time** | 2 hours |
| **Needs** | a laptop; `pixi install -e slam` once (the baking tool) |
| **Read** | [Car day, the Hall page](car-day.md#hall-the-hall-page-on-the-ground) |

**How we test it.** In a hall there is no GPS, so the car must find itself by matching the
lidar against a baked map (NDT). It goes wrong if the map has too few passes (NDT's fit stays
near its floor, 2.3, and the page refuses to move) or if NDT and AMCL disagree. Pass: NDT
TRACKING, a fit well above 2.3, AMCL within 0.5 m of NDT; and (a target) **the localizer's
stated uncertainty is within 20 % of its real error** (in the sim: against the truth).
`pixi run measure controllers --ndt` writes it in `results.md`, under "NDT: its spread
against its errors", as the NEES: 3 is honest, **2.1 to 4.7** is within 20 %.

1. `pixi run virtualcar places:=true`, then <http://localhost:8780/#places>, **Hall**.
2. **LEARN**, drive slowly 8 m along a road and back (`pixi run keyboard --sim` in another
   terminal), **STOP**. Do it **3 times, both ways**.
3. **BAKE**. Write down what it says.
4. If it baked: restart with the hall's maps, as the Car day page says, then the
   **Tests** tab, **Hall**: where am I, STRAIGHT.

**Done:** BAKE says "baked: N still cells", or you know exactly why it refuses.
**Report:** on your issue: the passes, the bake's lines, NDT's fit, what STRAIGHT did.

---

## 11. Campus areas, virtually

| | |
|---|---|
| **Goal** | drive the virtual campus and watch its areas tick green ✓ |
| **Why** | the campus is split into 448 areas; one drive ticked 1. How much does one drive map? |
| **Suits** | no coding |
| **Time** | 2 hours |
| **Needs** | a laptop |
| **Read** | [One world, the Places bakes](arch-one-world.md#the-places-bakes), [Car day, Campus](car-day.md#campus-record-the-drive) |

**How we test it.** An area is ✓ once a drive has covered it well enough to map. A slow
or missing tick means the drive data doesn't reach the area checker, or the rule is too
strict. We count ticks against the roads actually driven.

1. `pixi run virtualcar places:=true`; the page's **Places** tab, **Campus**.
2. **RECORD THE DRIVE**; send goals round the campus (`pixi run ravensim`, click); **STOP**.
3. Within 30 s, the areas you drove turn green ✓.

**Done:** a drive of 10 minutes or more, and the count of areas ticked.
**Report:** on your issue: minutes driven, metres driven, areas ticked, any area you drove
that stayed ✗ (its name).

---

## 12. Campus mapping drive (later)

| | |
|---|---|
| **Goal** | drive one campus area with the real car, recording every sensor, then make its map |
| **Why** | TODO 5.5: the campus map comes from real drives |
| **When** | after card 5 and the first drives on our stack (the [test ladder](try-the-car.md#2-the-ladder-from-a-mac-to-the-road)) |
| **Needs** | the car, a safety driver, the hardware lead's OK |
| **Read** | [Recording a mapping drive](recording.md), [Maps from drives](maps-from-drives.md) |

1. Do card 11 first, on the virtual car: same page, same buttons.
2. At the car: the Places tab, **Campus**, **RECORD THE DRIVE**, drive, **STOP**.
3. At home, from 2-3 drives of the same area: `pixi run map-area <area> <drive> <drive>`.

**Report:** where the bags are, and a PR with the area's `report.md` numbers on [Maps from drives](maps-from-drives.md).

---

## 13. First Rust change

| | |
|---|---|
| **Goal** | the battery monitor's text parser, in Rust, with its tests |
| **Why** | TODO 265: the battery driver is still Python, and new nodes are Rust. The parser is small and needs no hardware |
| **Suits** | Rust (or learning it) |
| **Time** | 1-3 days |
| **Needs** | a laptop |
| **Read** | [Conventions](conventions.md), CLAUDE.md's "Write each language its own way" |

1. Read the Python: `ros/sensors/aav_battery_victron/aav_battery_victron/VEDirect.py` and
   its tests `test/test_vedirect.py`.
2. Read a Rust example of the same shape: `ros/sensors/aav_imu_yahboom/crates/yahboom-protocol`
   (the device's bytes, no ROS).
3. Open an issue; ask Ben which folder and name the crate gets (`docs/conventions.md`, the layout).
4. Write the crate: no ROS, enums not number codes, `Result` not error values, no `unwrap`.
5. Port every Python test, then run:

   ```bash
   cargo test
   cargo fmt --check
   cargo clippy -- -D warnings
   ```

6. Add your crate's `cargo test` line to `tools/test.sh` (it lists each crate), then
   `pixi run tools/test.sh`.
7. A PR. The ROS node around it is the next card, after this one merges.

**Done:** the PR merged, the tests green in CI.

Other small ones: TODO.md, section 6 (screens) and section 10 (docs).

---

## 14. Docs review

| | |
|---|---|
| **Goal** | one architecture page that a new teammate understands on the first read |
| **Why** | the docs are written for a reader with dyslexia: short sections, tables, pictures. You are the test |
| **Suits** | no coding |
| **Time** | about an hour a page |
| **Needs** | a laptop |

1. Pick one: [Perception](arch-perception.md), [Pose](arch-pose.md), [World](arch-world.md),
   [Plan](arch-plan.md), [Control](arch-control.md), [Safety](arch-safety.md),
   [Spine](arch-spine.md), [View](arch-view.md), [One world](arch-one-world.md). Say which on your issue.
2. Read it once, and mark each place you stopped: a word not explained, a long paragraph, a
   missing picture, a broken link, a command that didn't work.
3. Fix what you can in the Markdown (`docs/*.md` only). Check:

   ```bash
   pixi run tools/test.sh      # the link and command checks
   pixi run docs               # the HTML, to look at: docs/html/index.html
   ```

4. A PR, one page per PR.

**Done:** the PR merged; what you couldn't fix listed in it.

---

## 15. The car's cameras

| | |
|---|---|
| **Goal** | the camera Pi streams both front cameras to the Orin, and the detector names things in them |
| **Why** | perception on the real cameras has never run; card 1 proves the detector, this proves the car's own cameras |
| **Suits** | some Linux |
| **Time** | 2 hours |
| **Needs** | the camera Pi, the Orin with our stack (card 5), a laptop, the printed checkerboard, two phones |
| **Read** | [Car day, session 5: the camera Pi](car-day.md#session-5-the-camera-pi), [Camera pipeline](camera-pipeline.md), [Camera calibration](camera-calibration.md) |

1. Follow session 5's ten steps in order; each says what you should see. Steps 1-8 only
   look and measure; step 4 changes the Pi's stream settings (keep theirs first: step 2).
2. Step 9 measures the delay (a stopwatch on one phone, filmed by the other).
3. Step 10 calibrates each camera: `pixi run calibrate-camera front_left --host <the camera Pi> --square <measured, in m>`.
4. Then the detector, on the Orin, with a person walking in front: the web page's
   **Nodes** tab must not say NO CAMERA.

**Done:** both cameras streaming at about 15 pictures a second, the delay measured, both
calibration files written.
**Report:** a PR with the two calibration files; the numbers (delay, CPU, temperature) on your issue.

---

## 16. Map editor on a virtual drive

| | |
|---|---|
| **Goal** | make a map from a recorded drive, then line it up, delete a parked car, label and approve it in the editor |
| **Why** | the editor's logic is tested, but no person has used its tools; it is how every real map will be checked |
| **Suits** | no coding |
| **Time** | 2 hours |
| **Needs** | a laptop; `pixi install -e slam` once (the map maker) |
| **Read** | [The map editor](map-editor.md), [Maps from drives](maps-from-drives.md) |

**How we test it.** A map from a drive is never perfect: it can sit a metre off the street
map, and it keeps whatever was parked that day. The editor is where a person fixes both and
**approves** the map; only an approved map should reach the car. We test that every tool does
what it says and that the saved folder is new (the old one untouched).

What to edit: line the map up with the street map (Align), delete parked cars and people
(Box, Delete), label what stays (buildings, poles, trees), then approve.

1. Record a short drive in Ravensim; it builds its NDT map too: `pixi run record-drive --sim`.
   It prints the drive's folder, `bags/<date>_mapping/`.
2. Make its maps: `pixi run map-drive bags/<drive>`. They go into `bags/<drive>/map/`.
3. Open the editor: `pixi run map-edit bags/<drive>/map`.
4. Try each tool, in order: **Align** (move it 1 m, then back), **Box** then **Delete**,
   **Box** then **Label**, **Undo**, **Approve and save**. It saves a new folder and never
   writes over the old one.
5. Also look at the campus's tiles: `pixi run campus` once, then `pixi run map-edit maps/campus/chunks`.

**Done:** a saved, approved folder, and a note for every tool: worked, confusing, or broken.
**Report:** on your issue: a screenshot of the editor (the window only), and your notes;
a PR to [The map editor](map-editor.md) for anything the page got wrong.

---

## 17. First drives on our stack

| | |
|---|---|
| **Goal** | the real car on our stack, rung by rung: stands, then walking pace on the lot |
| **Why** | everything that drives has run only in Ravensim: the navigation group on the Orin, the MPC, reverse and back-up, the stop zone with real sensors, the trajectory line on the HUD |
| **Suits** | no coding; a calm head. Roles: safety driver, e-stop person, laptop person |
| **Time** | several sessions |
| **Needs** | the car with our stack (cards 5 and 7), the hardware lead, Ben, the e-stop in a hand, the wheels off the ground first |
| **Read** | [Try the car, the ladder](try-the-car.md#2-the-ladder-from-a-mac-to-the-road), [Car day A15: car = ours](car-day.md#a15-car-equals-ours), [Every test](tests.md) |

**How we test it.** The ladder climbs one risk at a time: stands (wheels in the air,
nothing can hit anything), then walking pace in an empty lot, then faster. Each rung must
pass before the next. A rung fails safe if the car stops when it should; it fails badly if
it moves when it shouldn't. **Safety setup every time:** wheels off the ground first, the
e-stop in a hand, a safety driver on the joystick (it outranks the computer), spotters.

1. **At home, first:** the same rungs on the virtual car: `pixi run ladder all --sim`. Learn
   what each rung should look like.
2. **On stands:** `pixi run car-test --stands` (the preflight, every sensor, the steering,
   throttle on free wheels, faults on purpose). One report.
3. **A15, on stands:** the stack's checks, one row at a time. The navigation group must be
   running on the Orin (`ros2 node list`).
4. **The stop zone with real sensors:** a person (or a box) steps in front on stands: the
   car must refuse to go. Never a person in front of a car on the ground.
5. **On the ground, walking pace** (`max_speed:=0.3`), in an empty lot: a goal ahead, then
   one behind (reverse), as [Try the car, step 5](try-the-car.md#step-5-the-car-on-the-ground) says.
6. Watch the HUD: the trajectory line blue, orange when the car reacts. Take a photo.

**Done:** each rung passed, or stopped with the reason written down.
**Report:** `pixi run ladder record <rung> pass` (or `fail`) `--car` for each rung; the
report folders and bags on your issue.

---

## 18. The ESP32 loses the computer

| | |
|---|---|
| **Goal** | prove the ESP32 stops the car by itself, within 130 ms, when the link to the Orin or the Motor Pi dies |
| **Why** | the stop is measured only in the emulator (QEMU: 111-120 ms). On the car: never timed |
| **Suits** | no coding; careful hands |
| **Time** | 2 hours at home, then a stands session |
| **Needs** | at home, a laptop. At the car: the Rust ESP32 firmware on the car (**flashing is the hardware lead's**), the car on stands, the hardware lead |
| **Read** | [The ESP32's safety rules](esp32-safety.md) (sections 4 and 5), [Firmware, the stops](firmware.md#t36-the-stops-and-its-done-test), [Car day 6c](car-day.md#6c-the-checks-wheels-off-the-ground) |

**How we test it.** The output mux adds 1 to a counter (the heartbeat) with every command; the
ESP32 drives only while the counter keeps changing. If frames stop (the wire, the Pi or the
bridge dies), or frames keep coming with a frozen counter (the Orin dies), the ESP32 waits
100 ms, then sets the throttle to 0 and the brake full, and **stays braked** (latched) until a
person re-arms. What could go wrong: no stop, a stop that is too late, or a stop that lets go
by itself. We prove all three: unplug, time it, check it stays braked.

| Pass | Fail |
|---|---|
| throttle 0 and brake full within **130 ms** (the 100 ms timeout, two 10 ms ticks, a margin), 10 of 10 tries each way; still braked until a person arms it (`pixi run arm`) | any try over 130 ms; any try where it lets go by itself |

**At home (no car):** the same test in the emulator. Once: `pixi run esp tools` and
`pixi run esp qemu-tools`. Then `pixi run esp qemu-check`: six cycles (silence, a frozen
counter, bad CRC), each with its time ([First flash on the bench](esp32-bench.md#before-the-board-the-emulator)).

**At the car**, safety setup: on stands, all four wheels off the ground, the e-stop in a
hand, the hardware lead there. The ESP32's USB log on a laptop: every line has `t=` (ms since
boot), and an `EVENT` line at each change.

1. Drive slowly from the keyboard (wheels spinning on stands).
2. Ctrl-C the Motor Pi's bridge. Note the time of the last `LINK` line with a new counter,
   and the `EVENT` with fault 1. The difference is the stop time.
3. Start the bridge again: it stays braked until you arm it (`pixi run arm`), then drives.
4. Unplug the Orin's network cable, the bridge still running: the counter freezes; time it the same way.
5. Plug back: braked until ego stands still.
6. Repeat steps 1-5 ten times each. `pixi run estop` while driving: brake full at once.

**Record:** each try's stop time in ms, and "stayed braked: yes/no". **Report:** the table
on your issue, and a PR ticking test 3.9 in [Every test](tests.md).

---

## 19. The RC takes over from the computer

| | |
|---|---|
| **Goal** | prove the RC transmitter outranks the computer: the right stick down brakes and takes the car, whatever the computer asks |
| **Why** | the RC is the safety driver's hand. The rules (Arsh's RC rework, 21-22 Nov) are tested on a laptop and in QEMU; on the car only partly |
| **Suits** | no coding |
| **Time** | 1 hour at home, a stands session |
| **Needs** | at home: a PS4 gamepad. At the car: the Rust ESP32, the FS-i6X transmitter, the car on stands, the hardware lead |
| **Read** | [Firmware, the RC transmitter](firmware.md#the-rc-transmitter-arsh-21-nov), [Car day, the RC transmitter](car-day.md#the-rc-transmitter), [The ESP32's safety rules](esp32-safety.md) |

**How we test it.** The ESP32 decides between the RC and the computer itself, so it works
with the Orin dead. In normal mode (CH6 low) the right stick up for half a second gives the
car to the computer; the right stick down brakes at once and takes it back; losing the RC is
a hard stop. What could go wrong: the computer keeps driving after the stick goes down, the
left stick alone steals the car, or the car drives off again on its own after the brake.

| Pass | Fail |
|---|---|
| right stick down: brake full at once, `mode=Rc`; still braked after letting go, until the left stick moves | the wheels keep turning, or start again by themselves |
| left stick alone while the computer drives: nothing changes | the left stick takes the car |
| transmitter off: brake full within 0.1 s, `faults` has 256 | no stop |

**At home:** `pixi run rc-pad` drives a model car through the firmware's own RC rules with a
PS4 gamepad (left stick the pedal, right stick stop and give, R1 the mode switch, L1 held =
radio lost). Try every row of the table.

**At the car** (on stands, the e-stop in a hand, the transmitter on, CH6 low), car day 6c rows 12 to 12c, then 11:

1. The right stick up for half a second; drive slowly from the keyboard: the computer drives.
2. Push the left stick: nothing changes.
3. The right stick down: brake full, `mode=Rc`. Let go: still braked.
4. The right stick up for half a second: the computer drives again.
5. Transmitter off: brake full, fault 256.

**Record:** each row pass or fail, and the ESP32 log lines. **Report:** on your issue.

---

## 20. Testing the AI in three places: Lab, Hall, Lot

| | |
|---|---|
| **Goal** | the driving software (the AI) tested on the real car, from the safest place to the least safe |
| **Why** | the Places and Tests tabs were built for this (14 Dec), and tested only on the virtual car |
| **Suits** | no coding; a team of 3-4 |
| **Time** | one session per place |
| **Needs** | the car with our stack (cards 5, 7), the hardware lead, Ben |
| **Read** | [Car day: Lab](car-day.md#lab-the-lab-page-on-stands), [Hall](car-day.md#hall-the-hall-page-on-the-ground), [Lot](car-day.md#lot-the-lot-page) |

**How we test it.** Each place adds one risk. The **Lab**: the car on stands, so the software
can steer and press pedals but the car can't move. The **Hall**: on the ground, very slow, no
GPS, the car finds itself by its lidar. The **Lot**: outside, GPS, a real course with cones. A
test stays greyed out on the page until its place is mapped (card 2, card 10).

| Place | Safety setup | Tests (the Tests tab) | Pass |
|---|---|---|---|
| **Lab** | on stands, chocked, e-stop in a hand; WHEELS IN THE AIR pressed | **Bench**: sensors, steering, ACCELERATE (at most 0.3 m/s, 2 s), BRAKE, Monitor | each card PASSED; the throttle's peak at most 0.15 |
| **Hall** | hall cleared, a spotter at each end, a person on the joystick, another at the e-stop, 8 m clear plus 3 m | **Hall**: where am I, STRAIGHT (0.3 m/s, 3-4 s), SPEED UP / HOLD / SLOW DOWN | NDT within 0.1 m/s of 0.5 over the hold's last 2 s; the tape marks agree with NDT |
| **Lot** | an empty lot, the cones placed by the table, a safety driver, `max_speed:=0.3` first | **Lot**, **Real**: RECORD, drive the gates, STOP | every gate, no cone touched |

1. Do the place's test on the virtual car first (`pixi run virtualcar places:=true`, the same tab).
2. At the car: start as the Car day section for that place says; open `http://aav-orin:8780/#tests`.
3. Follow the cards in order; stop at the first fail.

**Record:** each card's line, `session.log` from the scene's folder, the bag.
**Report:** on your issue; the bags' place.

---

## 21. The car's numbers: speed-up, braking, top speed, stopping distance

| | |
|---|---|
| **Goal** | measure how the real car speeds up, coasts, brakes and steers, and put the numbers in `vehicle.yaml` |
| **Why** | the planner, the MPC and the simulator all use `vehicle.yaml`. Its driving numbers are guesses until measured |
| **Suits** | no coding |
| **Time** | a stands session, a hallway session, a lot session |
| **Needs** | the car with our stack, a tape measure, a hallway or an empty lot, the hardware lead |
| **Read** | [Actuator tests](actuator-tests.md), [Testing plan, phase B](testing-plan.md#phase-b-the-transfer-functions-in-the-hallway), [Measure the car](measure-the-car.md) |

**How we test it.** A car is a slow, delayed system: you press the pedal, nothing happens for
a moment (the dead time), then the speed rises along a curve (the lag), up to the most the
motor gives (`max_accel`). Braking is the same in reverse. Each test drives one simple move
and fits these numbers, **with an error bar**: a number with a wide bar is not trusted. The
IMU and the wheels measure the same move, so they check each other.

| Number in `vehicle.yaml` | Test | Where |
|---|---|---|
| `drag` | `coast` (run it first) | lot, or `hall-coast` |
| `max_accel`, `throttle_lag`, `throttle_dead_time` | `speed-up` | lot, or `hall-speed-up` |
| `max_brake`, `brake_lag`, the stopping distance | `brake` | lot, or `hall-brake` |
| top speed (never above 1.0 m/s today) | `speed-up` to the cap | lot |
| `steer_lag`, `steer_dead_time` | `hall-steer`, `steer-rate` | hall, stands |

**At home:** `pixi run car-test --hallway --sim --no-manual` (a pretend 15 m hallway) and
`pixi run car-test --lot --sim`. Read the report: which numbers are trusted.

**At the car**, in order (each needs the one before):

1. Stands: `pixi run car-test --stands` (phase A). Wheels in the air, e-stop in a hand.
2. Hallway: measure it with a tape; clear it; a spotter at each end; a safety driver on the
   joystick. Start indoors: `pixi run car <machine> gps:=false geofence:=false`. Then
   `pixi run car-test --hallway --length <metres>`. Type each pass's name when asked.
3. Lot (later): `pixi run actuator-test coast`, then `speed-up`, `brake --speeds 0.5 1.0`.
   Start at walking pace: `--max-speed 0.5`.
4. Read `report.md`; copy only the **trusted** lines from `vehicle-yaml.txt` into
   `ros/bringup/aav_description/config/vehicle.yaml`, by hand, in a PR.

**Pass:** each number's error bar (how far the passes disagree) is under 20 % of the
number itself (a target), and the number is the same both ways down the hall. **Report:** the PR, with the report folder named in it.

---

## 22. Measuring the steering angle

| | |
|---|---|
| **Goal** | the real wheel angles at full left, centre and full right, and the steering actuator's counts at each |
| **Why** | the car steers a little to the right; the centre and the ends are guesses copied from the 2025-26 code, which disagrees with itself |
| **Suits** | no coding; a protractor or a phone angle app |
| **Time** | 2 hours |
| **Needs** | the car on stands, the hardware lead (the actuator's current limit is theirs to set, low, first) |
| **Read** | [Actuator tests, the steering actuator's ends](actuator-tests.md#find-the-steering-actuators-ends-and-centre), [Measure the car, 4. Steering](measure-the-car.md#4-steering) |

**How we test it.** The software sends a number (counts); the wheel turns to an angle. We
need the map between them: the counts at each end, the centre, and the counts per radian.
Each front wheel turns a different amount (the inside one more), so the car's one number,
`max_steering_angle`, is the middle of the axle, worked out from both. What could go wrong:
the actuator pushing past the wheel's real end (it strains), or a centre that is off (the car
drifts). So we measure by hand, with the motor gentle.

1. **The ends, by hand.** The Lab page's card 1 (Slacken, save; [Car day, the Lab page](car-day.md#lab-the-lab-page-on-stands)):
   LIMP, turn the wheels by hand, MARK LEFT, CENTRE, RIGHT, SAVE. Needs the Rust ESP32 with
   the uplink (the hardware lead's settings); without it, Way A in Actuator tests.
2. **The real angles.** At each end, a protractor on the floor against each front tyre (or
   the phone on the wheel's face). Write inside and outside, left and right (M5, M5b).
3. **Centre check.** Wheels straight by eye; a tape from each front tyre's edge to the same
   rear tyre: equal both sides.
4. **The sweep.** `pixi run actuator-test steer-sweep --stands`: it stops at each point and
   asks the angle you read.
5. The middle angle: `vehicle.centre_angle(v, inside, outside)` in `aav_description/vehicle.py`;
   the smaller of left and right goes into `vehicle.yaml`.

**At home:** `pixi run virtualcar`, then `pixi run jacks up --sim` and `pixi run actuator-test steer-sweep --sim`.

**Record:** the filled sheet ([Measure the car](measure-the-car.md#4-steering)), the
`steering-<time>.txt` file. **Pass:** left and right ends within 2° of each other (a target).
**Report:** a PR with the measured values in the sheet and in `vehicle.yaml`.

---

## 23. Network traffic: who sends how much

| | |
|---|---|
| **Goal** | megabytes a second per topic, and whether the WiFi between the Orin, the Pis and the laptops has room |
| **Why** | the campus's global costmap alone is 82 MB/s (TODO 320): more than WiFi carries. The page's numbers are from October's simulator |
| **Suits** | no coding |
| **Time** | 2 hours |
| **Needs** | a laptop; later, the car's network |
| **Read** | [Bandwidth](bandwidth.md) |

**How we test it.** Every topic that crosses a wire costs its rate times its size. A cable
carries about 100 MB/s, WiFi much less, and shared. If a big topic crosses WiFi, every other
message on it waits: the car's commands arrive late. So we list every topic's MB/s, biggest
first, and ask for each big one: does it need to leave the computer that makes it?

1. `pixi run virtualcar world:=campus`; in a second terminal:
   `pixi run measure bandwidth --local --seconds 30 --markdown`.
2. Note the top 10 topics. Which are over 1 MB/s?
3. On the car's network (later, read-only): `pixi run measure bandwidth --seconds 30 --markdown`.

**Pass:** nothing over 1 MB/s crosses WiFi (a target). **Report:** a PR updating [Bandwidth](bandwidth.md) with your table.

---

## 24. ROS messages: rates, delays, sizes

| | |
|---|---|
| **Goal** | every topic at its promised rate, on time, as the contract says |
| **Why** | a topic that comes late or slow makes the car react late; `docs/interfaces.yaml` promises each rate |
| **Suits** | no coding |
| **Time** | 2 hours |
| **Needs** | a laptop |
| **Read** | [Interfaces](interfaces.md), [ROS 2](ros2.md) |

**How we test it.** Three questions per topic: is it there (the contract check), is it as fast
as promised (the rate), and is it on time (the delay from its stamp to now). A topic can pass
the first and fail the third.

1. `pixi run virtualcar`; then `pixi run check virtual`: every topic there.
2. `pixi run drop-in --measure`: each stream's rate and frame against the contract.
3. `pixi run measure timing`: are messages on time, parked then driving (about 10 min).
4. One topic by hand: `pixi run tools/ros.sh --local ros2 topic hz /sensors/lidar/points`,
   `... ros2 topic bw ...`, `... ros2 topic delay ...`.

**Pass:** `0 failed`; every rate within the contract. **Report:** the failing topics on your issue.

---

## 25. The Orin's CPU, GPU and memory

| | |
|---|---|
| **Goal** | how busy the Orin is with the whole stack, and the detector on its GPU |
| **Why** | measured only on a Mac (13 Dec: about 1 core, 2.2 GB); "the Orin is still to measure". The Rust detector on TensorRT is untested |
| **Suits** | some Linux |
| **Time** | 2 hours |
| **Needs** | the Orin with our stack (card 5) |
| **Read** | [Load check, 13 Dec](load-check-2026-12-13.md), [Results 0.5](results-0.5.md), [Car day 4d: RF-DETR on the GPU](car-day.md#4d-rf-detr-on-the-orins-gpu) |

**How we test it.** A computer that is too busy runs every loop late: the controller, the
stop zone. We want headroom: under half of every resource, so a busy moment never starves the
safety parts. The detector is the biggest part; on the Orin it should run on the GPU.

1. On the Mac first: repeat the load check's run and compare your numbers with the page's.
2. On the Orin, the stack running: `tegrastats` (CPU per core, GPU, memory) for 5 minutes,
   parked, then driving on stands.
3. `nvidia-smi` or `tegrastats`: the GPU busy while the detector runs.
4. The detector on TensorRT: Ben's branch `detector-test` (in progress: ask Ben first).

**Pass:** CPU and memory under 50 % (a target). **Report:** a PR adding an "On the Orin" table to the load check page.

---

## 26. Start-up time

| | |
|---|---|
| **Goal** | how long from "start" to "ready to drive", on a laptop and on the car |
| **Why** | on a Mac a virtual car takes about 150 s to start; on the car, a slow start means waiting at every session. Nobody has timed the car |
| **Suits** | no coding |
| **Time** | 1 hour |
| **Needs** | a laptop; later the car |

**How we test it.** Start-up is the slowest part starting plus anything that waits for
another. We time the whole, then find the slowest part in the launch log.

1. Terminal 1: `pixi run virtualcar`; note the time. Terminal 2: run `pixi run check virtual`
   until it says `0 failed`; note the time.
2. Do it 3 times; the first after a reboot.
3. In the launch log, which node printed "ready" last?
4. On the car (later): from power on until the web page's Car tab is all OK.

**Report:** the three times, the slowest node, on your issue.

## What is needed to make everything work

The order is Ben's (13 Dec): software first, then the bench, then point to point, then a
test course, then the campus. Record everything along the way.

```text
 software ──▶ bench ──▶ point to point ──▶ test course ──▶ campus
 (laptops,    (stands:    (the lot,          (cones,         (mapping drives,
  Ravensim)    Lab page)   one goal)          the Lot page)   areas ✓)
```

| Step | Hardware | Software | People | Cards |
|---|---|---|---|---|
| Software | laptops | `pixi run test` green; the driving tests | anyone | 8, 9, 13, 14, 23, 24, 26 |
| Bench | the car on stands, the Orin on JetPack 7.2, the Rust ESP32 | the car kit installed | the hardware lead, Ben, 2-3 of the team | 5, 7, 18, 19, 20 (Lab), 22 |
| Point to point | an empty lot, a working GPS | the stack's checks (A15) | safety driver, e-stop person, laptop person | 3, 17, 21 |
| Test course | cones, a lot | the Lot page | as above, plus a spotter | 9, 20 (Lot) |
| Campus | the car, a full day | the Places tab, map-area, the map editor | as above | 11, 12, 16 |

### What blocks it

| Blocker | Who | What it holds up |
|---|---|---|
| The Orin's upgrade to JetPack 7.2 (a reflash) | the hardware lead decides when | everything on the car: cards 5, 15, 17, 20, 25 |
| Flashing the Rust ESP32 for the bench page and the uplink | the hardware lead | the steering read-back, card 18 at the car, the Lab page's steering and pedal cards |
| An RTK receiver (ZED-F9P or F9R) | the hardware lead | centimetre GPS; `aav_ntrip` waits for it |
| A wheel speed on the ESP32 (frame version 4) | the hardware lead and the Rust firmware | the ESP32's own speed limit; small speeds that are really small. On stands the front wheel sensors read 0 (TODO 49b) |
| A shared password vault for the car's logins (Q34) | the team | anyone but Ben logging in to the car |
