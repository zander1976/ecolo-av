# Team tasks: pick a track, then a card

> **Pick a card.** Want to help? Choose one card below that fits your time and kit
> (the **Suits**, **Time** and **Needs** rows say). Open an issue named after the card,
> say "I'm on it", and do the card's steps. Stuck for more than an hour? Ask on the issue.
> One card at a time; no card needs the whole stack.

**27 December: the software is ready to go on the car.** From here the work is putting it on the
car, testing it one step at a time, and fixing what the car shows us. Every card below
was checked against that version.

**Every job in order, step by step:** [Every step](every-step.md). As one table, with a box for your name: [From the bench to the road](bench-to-road.md).

Jobs anyone on the team can pick up. Each card walks you through it: what to install,
where the code is, the exact commands, what "done" looks like, and how to tell the team.
No card needs you to know the whole stack.

```text
  Start here (once, 1 hour) ──▶ How we test ──▶ What hasn't been tested ──▶ pick a track
        │
        ├── a laptop only ────────▶ 8 web page · 9 driving tests · 10 Hall · 11 campus areas
        │                           13 Rust · 14 docs · 16 map editor · 23 network · 24 messages
        │                           26 start-up · 27 tests that fail in CI
        ├── two laptops ──────────▶ 6 two virtual cars, one world
        ├── a sensor on your desk ▶ 1 camera · 2 lidar bake · 3 GPS standing still
        └── the car ──────────────▶ first: 5 Orin · 7 Pis and screens
                                    then: 4 IMU · 15 cameras · 17 first drives
                                    18 ESP32 link loss · 19 RC takeover
                                    20 Lab, Hall, Lot · 21 the car's numbers
                                    22 steering · 25 Orin load · 12 campus drive

  Something went wrong on the car? ──▶ "From a problem on the car to a fix", below
```

## Start here

Do this once, on a Mac (macOS 14 or newer) or 64-bit Linux. About an hour, most of it the
first download. You need about 30 GB free and a GitHub account with an SSH key.

| # | Do | You should see |
|---|---|---|
| 1 | Mac only: `xcode-select --install` | Apple's git and compiler |
| 2 | Pixi: the first line below, then open a new terminal | `pixi --version` works |
| 3 | On GitHub, fork `AAV-2025-2026/ecolo-av`; then clone your fork (below) | a folder `~/ecolo-av` |
| 4 | `pixi install` | ROS 2 Jazzy and everything else, about 7 GB, inside the repo only |
| 5 | `pixi run build` | `Summary: ... packages finished`, no `failed` |
| 6 | `pixi run doctor` | OK lines; a FIX line says what to change |
| 7 | `pixi run virtualcar` (leave it running) | no windows: the whole car, on a virtual Carleton |
| 8 | In the page it opens, the Garage: **Watch and drive** (or <http://localhost:8780>) | the car's web page: every sensor OK |

```bash
curl -fsSL https://pixi.sh/install.sh | sh      # then a new terminal
git clone git@github.com:<you>/ecolo-av.git ~/ecolo-av && cd ~/ecolo-av
git remote add upstream git@github.com:AAV-2025-2026/ecolo-av.git
pixi install
pixi run build
pixi run doctor
pixi run virtualcar           # terminal 1; Ctrl-C stops it
pixi run check virtual        # terminal 2: 0 failed
```

**Until pull request [#87](https://github.com/AAV-2025-2026/ecolo-av/pull/87) is merged**,
the cards need its code, not `main`'s. After the clone, before `pixi install`:

```bash
git fetch upstream pull/87/head:next-09 && git switch next-09
```

No graphics card (a Linux laptop without one): `tools/software_gl.sh pixi run virtualcar`.

### Where help lives

| For | Read |
|---|---|
| Every command | [README.md](commands.md) |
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

## From a problem on the car to a fix

The car will do things the simulator never did. That is what the car sessions are for. Each
problem goes the same way, and each step can be a different person:

```text
 1 record it ──▶ 2 an issue ──▶ 3 make it happen again ──▶ 4 fix it, with a test ──▶ 5 back on the car
   (at the car)    (same day)     (a laptop: the bag,          (a pull request)          (the same step
                                   or the virtual car)                                    again)
```

| # | Do | How |
|---|---|---|
| 1 | **Stop, then keep the evidence** | the web page's **Places** tab: **REC** before you drive, **MARK** when it happens ("turned too early"). Without the page: `pixi run tools/record.sh --lidar <name>`. Write down the time |
| 2 | **Open an issue the same day** | the four lines below. One problem, one issue. Don't guess the cause in the title |
| 3 | **Make it happen again** | play the bag on a laptop: `pixi run play <bag>` (it never commands a car). Or the same place and goal in `pixi run virtualcar`; a broken sensor: `pixi run sim-fault` |
| 4 | **Fix it, with a test that fails without the fix** | find the code in the [code map](codemap.md); the page's **Nodes** tab names the node and its likely cause. Then a pull request ([CONTRIBUTING](../CONTRIBUTING.md)) |
| 5 | **Try the same step on the car again** | only then is the issue closed |

What to write in the issue:

```text
What we did:      Lab, step 4, ACCELERATE, on stands
What we expected: the wheels turn slowly forward
What happened:    nothing moved; the page's card stayed grey
Evidence:         bag <name> (where it is), the time, the commit (git log -1 --oneline)
```

**If it could hurt someone** (it moved when it shouldn't, or didn't stop): the session ends
there. Tell Ben and the hardware lead the same day. Nobody drives on the ground until it is
found.

### Problems already known

The team's [open issues](https://github.com/AAV-2025-2026/ecolo-av/issues), as of 27 December:

| Issue | What is left | Who can take it |
|---|---|---|
| [#53](https://github.com/AAV-2025-2026/ecolo-av/issues/53) the ESP32's log was scrambled, its tick late | the fix is merged (#64); look at the log on the car once more, then close it | anyone at the car, in card 18 |
| [#68](https://github.com/AAV-2025-2026/ecolo-av/issues/68) the steering actuator sits off-centre: little left lock | a mechanical fix | the hardware lead; the angles: card 22 |
| [#77](https://github.com/AAV-2025-2026/ecolo-av/issues/77) two measurements of the lidar's height differ by 20 cm | measure again, two people | taken: ask on the issue |
| [#78](https://github.com/AAV-2025-2026/ecolo-av/issues/78) tests that sometimes fail in CI | the two that stopped pull requests are fixed (27 Dec); the Mac's nightly run is left | **free**: card 27 |
| [#50](https://github.com/AAV-2025-2026/ecolo-av/issues/50) publish the docs as a website | done: <https://aav-2025-2026.github.io/ecolo-av/>. Look, then close it | Arsh |

And what the simulator still shows: [Known issues](release-0.9.md#known-issues). The rest of
the work, with who can move it: [TODO](../TODO.md); the longer software jobs, with where to start:
[Bigger jobs](#bigger-jobs-and-where-to-start).

## What hasn't been tested yet

Everything below is built, and passes its tests on a laptop or in the simulator, but has
not been tried where it matters. Pick a row, then its card. From [Status](status.md),
[Release 0.9](release-0.9.md), [TODO.md](../TODO.md) and each `arch-*.md` page's
"What is tested".

| Area | Where it stands | Card |
|---|---|---|
| **Our stack on the car's computers** (the car kit) | the kit builds (3.1 GB); never installed on the real Orin or the Pis | 5, 7 |
| **The Orin on JetPack 7.2** (Ubuntu 24.04) | planned; the Orin is still on JetPack 6. The reflash: hardware lead | 5 |
| **The real lidar** (VLP-16) through our stack | only a pretend lidar (`tools/fake_vlp16.py`) and Ravensim | 2 |
| **Perception on real cameras**: the camera Pi's stream and the detector | in Ravensim and on the bench; a laptop camera not yet tried | 1, 15 |
| Cameras naming a parked car | 3 of 4 runs in Ravensim | 9 |
| **The map editor** | its logic tested; every tool still to be tried by a person; no real drive | 16 |
| **Peer-to-peer across two computers** | two virtual cars on **one** computer only; two laptops on a router or campus WiFi "not measured yet" | 6 |
| The real car joining the shared world | built, switches off, untested | after 5 and 17 (card 6, part C) |
| **The Hall bake** | passes recorded on the virtual car; BAKE from 2 or more passes, then driving on it, not seen end to end; never on the car | 10, then after 5 |
| **Campus areas**, from a drive to ✓ | one virtual drive; never a real one. ✓ now needs a bake and a person's Approve | 11, then 12 |
| **The navigation group on the Orin** (default since 15 Dec) | Ravensim only | 17 |
| **The HUD on its screen** (the dash Pi, two monitors) | the new face, never on the dash | 7 |
| The trajectory line on the HUD | seen on the web views; no live HUD screenshot | 7, then 17 on the car |
| **Safari** for the browser views, and the views served by the Orin | Chrome and headless Chromium only | 8, then 5 |
| **The ESP32 bench route** (the Rust bench page) | the virtual ESP32 only. Flashing and the bench: **needs the hardware lead** | needs hardware lead ([ESP32 bench](esp32-bench.md)); then 20 (Lab) |
| The ESP32's stop when the link dies, timed on stands | 111-120 ms in QEMU only | 18 (with the hardware lead) |
| The RC taking the car from the computer | laptop (`rc-pad`) and QEMU; partly at the car | 19 |
| **RTK** (`aav_ntrip`) | built, off; needs an RTK receiver (the NEO-M9N is not one) and a caster | needs hardware lead (a receiver) |
| **The voxel map** (`voxel_map:=true`) on real data | the simulator's default; on the car a challenger, off | after 2 (a real lidar bag) |
| The real GPS on our stack, outside | a fix in every one of 13,449 readings on the RC drive of 4 Dec; how far it wanders standing still: not measured | 3 |
| The real IMU | its noise measured (Betsi, 17 Dec, 2 hours); its drift on our stack, with the car's other parts on: not yet | 4 |
| **Reverse and back-up on the real car** | Ravensim only. It waits 20 s before it backs up | 17 |
| **Arming**: nothing drives until a person says so (`pixi run arm`) | tests and QEMU; no board yet | 18, 19 |
| **Passing a parked car** on the road | Ravensim only, and **off on the real car** on purpose ([why](stopping.md)) | later, after 17 |
| **The stop zone with real sensors** | Ravensim and the bench | 17, 20 |
| The MPC at walking pace, goals on the lot | Ravensim only | 17 |
| Driving in cases nobody wrote down: random people, a car with hidden differences | Ravensim: 34 random people and nine hidden cars (26-27 Dec): the people all fine, passing on hidden cars not yet ([known issues](release-0.9.md#known-issues)). Every new seed is a new test | 9 |
| A map of a real place | nobody has driven one yet | 12 |
| The Lab's checklist, the Hall's runs, the Test track with real cones | rehearsed in Ravensim; never on the car | 20 |
| The car's numbers: speed-up, braking, top speed, stopping distance | sizes measured (5 Dec); the driving numbers are guesses in `vehicle.yaml` | 21 |
| The steering's real ends, centre and angles | guesses copied from the 2025-26 code | 22 |
| Network traffic on the car's WiFi; the campus costmap's 82 MB/s | October's simulator numbers only | 23 |
| ROS message rates and delays on the car | Ravensim only | 24 |
| The Orin's CPU, GPU and memory; the detector on its GPU (TensorRT) | measured on a Mac only | 25 |
| Start-up time on the car | about 150 s for a virtual car on a Mac; the car never timed | 26 |

## The tracks: pick an area

Each track is an area one or two people can own: learn it, run its tests, and become the
person the team asks. Start with its first three cards. **Who to ask:** Ben for the software;
the hardware lead for anything on the car's hardware; Arsh for GitHub, CI and pull requests.

| Track | Owns | Built | Untested | First 3 cards | Read |
|---|---|---|---|---|---|
| **Perception** | cameras, the detector, the lidar, voxels, things | the detector (Rust, Core ML), the lidar group, things, the voxel map | the real lidar, the car's cameras, TensorRT on the Orin, voxels on real data | 1, 2, 15 | [RavenPerception](arch-perception.md), [Learn: lidar](learn-lidar.md) |
| **Localization** | the IMU, the GPS, the two EKFs, NDT, AMCL | all of it, in Ravensim; the IMU's noise measured | the real GPS standing still; the gyro's drift; NDT on a real map | 3, 4, 10 | [RavenPose](arch-pose.md), [Learn: GPS](learn-gps.md), [Learn: localization](learn-localization.md) |
| **Planning and control** | the MPC, behaviour, the courses | the navigation group, the MPC, pass or wait, the courses | anything on the real car | 9, 21, 17 | [RavenPlan](arch-plan.md), [RavenControl](arch-control.md), [Control, explained](control-explained.md), [Stopping](stopping.md) |
| **Safety and firmware** (with the hardware lead) | the ESP32, the RC, the stop zone, the watchdog, the e-stops | the Rust ESP32, the RC rules, the locks | the stop timed on the car; the RC taking over; the stop zone with real sensors | 18, 19, 22 | [RavenSafety](arch-safety.md), [The ESP32's safety rules](esp32-safety.md), [Firmware](firmware.md) |
| **Car and computers** | the Orin's upgrade, the car kit, the Pis, the network | the car kit (3.1 GB), the setup script | every install on the car | 5, 7, 26 | [Car setup](car-setup.md), [Car install](car-install.md), [After the install](after-install.md) |
| **Maps and world** | the bakes, the map editor, campus areas, the map joiner | the Places tab; the editor; RavenTiles; the map joiner's steps 1-7 | every bake on real data; the editor by a person | 2, 16, 11 | [RavenWorld](arch-world.md), [Map tiles](map-tiles.md), [Maps from drives](maps-from-drives.md) |
| **Screens** | the web page, the HUD, the views | the web page, the HUD's new face, the views in a browser, the little robot | Safari; the HUD on the dash's screens | 8, 7, 14 | [RavenView](arch-view.md), [HUD](hud.md), [Try the car, the web pages](try-the-car.md#the-web-pages) |
| **Simulation and P2P** | Ravensim, virtual cars, the shared world | up to 4 virtual cars on one computer; the world link | two computers; the real car joining | 6, 9, 11 | [RavenBody](arch-virtual.md), [The real car = the virtual car](arch-real-and-virtual.md), [aav_peer](../ros/sim/aav_peer/README.md) |
| **Profiling and performance** | network traffic, ROS message rates and delays, the Orin's load, start-up time | the tools: `measure bandwidth`, `measure timing`, `profile`, `latency`, `drop-in` | every number on the car | 23, 24, 25 (then 26) | [Bandwidth](bandwidth.md), [Load check](history/load-check-2026-12-13.md) |

Code too? Each track also has code to own: the [Code map](codemap.md) lists every package by
area. Card 13 is a first Rust change for anyone.

## The cards

| # | Card | Suits | Time | Needs |
|---|---|---|---|---|
| 1 | [Camera finds a person](#1-camera-finds-a-person) | no coding | 1 h | a laptop, a USB camera (or the laptop's own) |
| 2 | [Lidar bakes the Lab](#2-lidar-bakes-the-lab) | no coding | 2 h | a Mac, the lidar, a USB-C Ethernet adapter |
| 3 | [GPS walk outside](#3-gps-walk-outside) | no coding | 2 h | a laptop, a spare GPS board and antenna |
| 4 | [IMU on our stack](#4-imu-on-our-stack) | no coding | 30 min | the car on stands, after card 5 |
| 5 | [The Orin: upgrade, car kit, tests](#5-the-orin-upgrade-car-kit-tests) | some Linux | 1-2 days | the Orin, the lab desktop, the hardware lead |
| 6 | [Two virtual cars, one world](#6-two-virtual-cars-one-world) | no coding | 2 h | two laptops, one person each |
| 7 | [The Pis and the dash screens](#7-the-pis-and-the-dash-screens) | some Linux | 1 day | the car's Pis, the hardware lead |
| 8 | [Web page tour](#8-web-page-tour) | no coding | 1 h | a laptop (a Mac for Safari) |
| 9 | [Driving tests on the virtual car](#9-driving-tests-on-the-virtual-car) | no coding | 1 h or a night (mostly waiting) | a laptop |
| 10 | [Hall learn and bake, virtually](#10-hall-learn-and-bake-virtually) | no coding | 2 h | a laptop |
| 11 | [Campus areas, virtually](#11-campus-areas-virtually) | no coding | 2 h | a laptop |
| 12 | [Campus mapping drive](#12-campus-mapping-drive-later) | no coding | half a day | the car (later) |
| 13 | [First Rust change](#13-first-rust-change) | Rust | half a day | a laptop |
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
| 27 | [Tests that fail in CI](#27-tests-that-fail-in-ci) | Python | 1-2 days | a laptop |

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
| **Why** | the car must see people. Every laptop, room and person tried makes the numbers more honest |
| **Suits** | no coding |
| **Time** | 1 hour |
| **Needs** | a laptop (a Mac runs the model on Core ML); its own camera, or a USB camera |
| **Code** | the detector: `ros/perception/aav_detector` (Rust) |

**How we test it.** A detector can miss a person (a false negative: the worst case), name
a chair a person (a false positive: the car stops for nothing), or be too slow (the person
has moved before the box comes). So we count all three: misses, wrong names, and the ms
from picture to boxes. Pass: a person named in every step, under 100 ms a picture (a target; Ben's MacBook
measured 37 ms).

1. Get the detector's model, once: `pixi run get models`.
2. Start it (the laptop's camera is 0, a USB one 1):

   ```bash
   pixi run cam-check
   pixi run cam-check --camera 1    # a USB camera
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

---

## 2. Lidar bakes the Lab

| | |
|---|---|
| **Goal** | map the lab room with the real lidar, bake it, then see a person walk through it |
| **Why** | a baked room lets the car tell a new thing (a person) from the walls. Tried once on a Mac (16 Dec); not yet scored |
| **Suits** | no coding |
| **Time** | 2 hours |
| **Needs** | a Mac, the Velodyne lidar on its own 12 V supply, a USB-C Ethernet adapter. **Ask the hardware lead first** before taking the lidar off the car network |
| **Code** | the launch: `ros/bringup/aav_bringup/launch/lab.launch.py` ; the things: `ros/perception/aav_things` |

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

The full guide with pictures: [The Lab on the Mac](lab-on-the-mac.md). The short version:

1. Plug the lidar's Ethernet straight into the Mac. Set the adapter by hand:
   IP `192.168.1.140`, mask `255.255.255.0`, no router. Never with the Orin on the same cable.
2. Check packets arrive: `nc -ul 2368 | head -c 3000 | wc -c` prints 3000 (then Ctrl-C).
3. Start the Lab:

   ```bash
   pixi run lab-mac camera:=1                 # the lidar and a USB camera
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
| **Why** | the car trusts its GPS by a number we chose in the simulator ([why](learn-localization.md#why-the-filter-trusts-the-gps-3-times-less-26-dec)). How far the real one wanders, standing still, is not measured |
| **Suits** | no coding |
| **Time** | 2 hours, outside |
| **Needs** | a laptop, a spare NEO-M9N board with its antenna and lead (**the hardware lead's: ask to borrow one**), a USB cable |
| **Code** | `ros/sensors/aav_sensors/launch/gps_nmea.launch.py`; read [Learn: GPS](learn-gps.md) first |

**How we test it.** A GPS fix wanders even when it stands still, and more near buildings
(signals bounce: multipath). The EKF needs to know how much, so we measure the spread over
10 minutes standing still, in the open and near a building. Pass (targets, to agree with Ben): a fix in under 2 minutes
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

4. Record 10 minutes standing still (it drifts slowly: 2 minutes hides it), then a walk round a car park:

   ```bash
   pixi run tools/ros.sh --local ros2 bag record -o bags/gps-parked /sensors/gps/fix
   pixi run tools/ros.sh --local ros2 bag record -o bags/gps-walk /sensors/gps/fix
   ```

5. Stuck? The symptom table: [Try the car, the GPS](try-the-car.md#when-the-gps-or-the-lidar-isnt-working).

**Done:** two bags, and the numbers below.
**Report:** on your issue:

| Where | Time to first fix | Rate (Hz) | Status | Spread parked, 10 min (m) | Notes (buildings, trees) |
|---|---|---|---|---|---|

Keep the bags (they are big: never in git); say where they are.

---

## 4. IMU on our stack

**Done already:** the sensor's own noise, over 2 hours parked (Betsi, 17 Dec:
[IMU noise](imu-noise.md)). Don't measure that again. What is left is the short check on the
car itself.

| | |
|---|---|
| **Goal** | 10 minutes of the IMU standing still, on our stack, with the car's other parts switched on |
| **Why** | a gyro that drifts turns the car's heading while it waits: up to 20° wrong for a moment in the simulator ([TODO](../TODO.md#safety-and-driving)). We need the real drift |
| **Needs** | the car on stands, after card 5; the web page |

**Steps:** the page's **Places → Lab**, the checklist's **IMU STANDING STILL** ([step 9](car-day.md#step-9-the-imu-standing-still)).
Nobody touches the car. It records, fits and prints the verdict by itself.

**Try it first** on the virtual car: `pixi run lab-sim`.

**Done:** the page's verdict against `imu_yahboom.yaml`. **Report:** its lines and picture on
your issue, and where the bag is.

---

## 5. The Orin: upgrade, car kit, tests

| | |
|---|---|
| **Goal** | the car's main computer on JetPack 7.2 (Ubuntu 24.04) with our stack, and every check passing |
| **Why** | everything at the car waits for this: our stack hasn't run on the real Orin |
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
   then without `--dry-run` ([Car install](car-install.md)). It keeps the version before:
   `car_install.sh --back` goes back to it.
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

   | On the side | What it shows | Your question |
   |---|---|---|
   | **Places** (Lab, Hall, Test track, Campus) | each place: map it, watch it, test it, look at the recordings | which steps are greyed out, and does it say why? |
   | **Drive** | the hardware panel's buttons, and E-STOP | which buttons work on a virtual car? |
   | **Car** | everything the car senses and does, live | can you find the steering asked for and the steering it got? |
   | **Tests** | every test run's results; Bench, Hall, Lot | which number got worse last time? |
   | **System → Nodes** | every node running; a red line opens its likely cause | how many nodes run? |
   | **System → ROS** | every topic against the contract | any topic missing? |
   | **System → Hops** | what ROS asked, what the Motor Pi wrote, what the ESP32 got | does the command arrive at each hop? |
   | **System → Parts** | which algorithm does each job; swaps on a virtual car | swap one: what happens? |
   | **System → Views** | the world, the lidar and the map in the browser | WebGPU or WebGL2 (the bottom line)? |

3. Break a sensor and watch the page: `pixi run sim-fault gps stop`, then `pixi run sim-fault gps ok`.
4. **On a Mac, do it all again in Safari.** Nobody has tried Safari yet. The Views tab
   needs the views built once (`pixi run web-views`, a few minutes).

5. Leave it alone and quiet for a minute. Somebody small may look in.

**Done:** every tab visited, in Chrome and Safari, your answers written down.
**Report:** a PR to [Try the car, the web pages](try-the-car.md#the-web-pages) for anything
that was unclear or wrong; an issue for anything broken.

---

## 9. Driving tests on the virtual car

| | |
|---|---|
| **Goal** | find a case where the virtual car does the wrong thing, before the real car does |
| **Why** | the tests we wrote pass. So now the simulator makes up its own: people of any height and speed, sensors with their real noise, a car whose brakes and steering are a little different. Each **seed** (a number) is a new case, and most have never been run |
| **Suits** | no coding |
| **Time** | an hour, or leave it running overnight; one simulator at a time |
| **Needs** | a laptop; nothing else heavy running |
| **Read** | [An honest car](simulation.md#an-honest-car-26-dec), [Stopping](stopping.md) |

1. One run, to see how it looks: `pixi run course s-course`. It prints each gate, then PASSED
   or NOT PASSED and why.
2. Then pick a row, and run it as often as you like. Each run is different:

   | Test | Command |
   |---|---|
   | People nobody planned: six of them, one run each | `pixi run sim-check --people-drawn 6` |
   | A car nobody was told about | `AAV_HIDDEN_CAR=draw pixi run sim-check --legs-only --obstacle --plan-around` |
   | Pass it, or wait behind it (six cases) | `pixi run sim-check --pass-wait` |
   | The walker course | `pixi run course s-course-walker` |
   | A parked car, named by the cameras | `pixi run sim-check --parked-car` |

3. A `FAIL`? **Keep the seeds it printed**, and run it again with them:
   `--people-seed <n>`, `AAV_NOISE_SEED=<n>`, `AAV_HIDDEN_CAR=<n>`. A slow or busy laptop fails
   too: close everything and try again before you report it.

**Done:** 20 runs or more, or one failure that happens again with its seed.
**Report:** on your issue, this table. A failure that repeats gets an issue of its own.

| Test | Runs | Passed | Seeds that failed | What the line said |
|---|---|---|---|---|

---

## 10. Hall learn and bake, virtually

| | |
|---|---|
| **Goal** | the Hall page's LEARN and BAKE work end to end on the virtual car |
| **Why** | the real hall comes soon, and nobody has yet gone from the first pass to a car driving on the baked map |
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
4. If it baked: restart with the hall's maps, as the Car day page says, then **Tests →
   Hall**: where am I, STRAIGHT.

**Done:** BAKE says "baked: N still cells", or you know exactly why it refuses.
**Report:** on your issue: the passes, the bake's lines, NDT's fit, what STRAIGHT did.

---

## 11. Campus areas, virtually

| | |
|---|---|
| **Goal** | take one piece of the virtual campus from a drive to a finished map (✓) |
| **Why** | the campus is split into 448 areas. The real map will be made this way, one area at a time, by whoever is free |
| **Suits** | no coding |
| **Time** | 2 hours |
| **Needs** | a laptop; `pixi run campus` once; `pixi install -e slam` once (the map maker) |
| **Read** | [Car day, Campus](car-day.md#campus-record-the-drive), [the map editor](map-editor.md), [Map tiles](map-tiles.md) |

| Mark | Means |
|---|---|
| ✗ | nobody has driven it |
| ◐ 2 | two drives have covered it |
| ⏳ | baked; it waits for a person to look and approve |
| ✓ | in the map |

1. `pixi run virtualcar places:=true`; on the page: **Places → Campus**.
2. **RECORD THE DRIVE**; send goals along one road and back (`pixi run ravensim`, click); **STOP**.
   Do it **twice**: a bake needs two drives.
3. The areas you drove turn ◐ 2. Press **BAKE** on one: it makes a new folder,
   `maps/campus/chunks-<n>`, and leaves the old one alone.
4. Open that folder: `pixi run map-edit maps/campus/chunks-<n>`. Look for doubled walls and
   parked cars; then **Approve**.

**Done:** one area at ✓, or the step where it stopped and what it said.
**Report:** on your issue: minutes and metres driven, areas at ◐, how long the bake took, and
any area you drove that stayed ✗ (its name).

---

## 12. Campus mapping drive (later)

| | |
|---|---|
| **Goal** | drive one campus area with the real car, recording every sensor, then make its map |
| **Why** | the campus map comes from real drives |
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
| **Goal** | one more test for the code that stops the car |
| **Why** | a tool breaks our safety code on purpose, one small change at a time (a `<` becomes `<=`), and runs the tests. On 26 Dec it made 835 changes, and our tests missed **49**. Each miss is a line nobody would notice breaking |
| **Suits** | Rust, or learning it: you read a few lines of real code and write one small test |
| **Time** | half a day for the first one |
| **Needs** | a laptop |
| **Read** | [Conventions](conventions.md), CLAUDE.md's "Write each language its own way" |

1. Get the tool, once: `pixi run cargo install cargo-mutants --locked`.
2. Run it on the stop zone, the smallest (under a minute):

   ```bash
   cd ros/safety/aav_stop_zone
   pixi run cargo mutants -p stop-zone -o /tmp/mutants
   ```

   | It says | Means |
   |---|---|
   | `caught` | a test failed when the code was broken: good |
   | `MISSED` | nothing noticed: **pick one of these** |

3. Say on your issue which one you took. Open the file at that line, and ask: what would the
   car do wrong with that change?
4. Write a test that fails with the change and passes without it, beside the crate's other
   tests. Run step 2 again: yours now says `caught`.
5. Check, then a pull request:

   ```bash
   pixi run rust-lint
   pixi run tools/test.sh
   ```

| Where the 49 are | Missed |
|---|---|
| `safety-core` (`ros/safety/aav_safety`): the geofence, the leash, printing numbers | 37 of 588 |
| `stop-zone` | 5 of 103 |
| `self-test-core` (`aav_self_test`) | 5 of 76 |
| `joy-alive-core` (`aav_joy_alive`) | 2 of 68 |

Some can't be caught, because the change makes no difference. Saying so, and why, counts too.
The other crates in `ros/safety` don't build under the tool yet: finding out why is a second
card for whoever likes a puzzle.

**Done:** the pull request merged, one `MISSED` fewer.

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
| **First** | the [first-drive checklist](first-drive-checklist.md), every row signed, on stands. No signature, no ground |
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
   Nothing drives until a person arms it: `pixi run arm`, again after every stop.
3. **A15, on stands:** the stack's checks, one row at a time. The navigation group must be
   running on the Orin (`ros2 node list`).
4. **The stop zone with real sensors:** a person (or a box) steps in front on stands: the
   car must refuse to go. Never a person in front of a car on the ground.
5. **On the ground, walking pace** (0.3 m/s: what the stack starts at), in an empty lot: a goal ahead, then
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
| **Lab** | on stands, chocked, e-stop in a hand; WHEELS IN THE AIR pressed | **Places → Lab**'s checklist, eleven steps ([the list](car-day.md#the-lab-checklist)); at home first: `pixi run lab-sim` | every step ticked; the throttle's peak at most 0.15 |
| **Hall** | hall cleared, a spotter at each end, a person on the joystick, another at the e-stop, 8 m clear plus 3 m | **Hall**: where am I, STRAIGHT (0.3 m/s, 3-4 s), SPEED UP / HOLD / SLOW DOWN | NDT within 0.1 m/s of 0.5 over the hold's last 2 s; the tape marks agree with NDT |
| **Lot** | an empty lot, the cones placed by the table, a safety driver, `max_speed:=0.3` first | the **Test track**, **Real**: RECORD, drive the gates, STOP | every gate, no cone touched |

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
| **Why** | the campus's global costmap alone was 82 MB/s (30 Nov): more than WiFi carries. The page's numbers are from October's simulator |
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
| **Read** | [Load check, 13 Dec](history/load-check-2026-12-13.md), [Results 0.5](history/results-0.5.md), [Car day 4d: RF-DETR on the GPU](car-day.md#4d-rf-detr-on-the-orins-gpu) |

**How we test it.** A computer that is too busy runs every loop late: the controller, the
stop zone. We want headroom: under half of every resource, so a busy moment never starves the
safety parts. The detector is the biggest part; on the Orin it should run on the GPU.

1. On the Mac first: repeat the load check's run and compare your numbers with the page's.
2. On the Orin, the stack running: `tegrastats` (CPU per core, GPU, memory) for 5 minutes,
   parked, then driving on stands.
3. `nvidia-smi` or `tegrastats`: the GPU busy while the detector runs.
4. The detector on TensorRT: `tools/detector_test.sh orin` ([the detector test](detector-test.md)).
   It needs the Jetson's own ONNX Runtime first ([the steps](onnx.md#the-jetson-build-jetpack-72-no-download-yet)).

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

---

## 27. Tests that fail in CI

| | |
|---|---|
| **Goal** | the nightly run on GitHub's Mac passes, ten nights in a row |
| **Why** | GitHub's computers are slow and shared; a test that only passes on a fast laptop hides the day something really breaks ([#78](https://github.com/AAV-2025-2026/ecolo-av/issues/78)) |
| **Suits** | Python, and some patience |
| **Time** | 1-2 days |
| **Needs** | a laptop |
| **Code** | `aav_legacy`'s `test_uplink_chain.py`, `test_steering_calibration_chain.py`, `test_heartbeat_chain.py` ([code map](codemap.md)) |

**Done already (27 Dec):** the two tests that threw pull requests out of the merge queue
(`test_heartbeat_chain.py`, `test_pose_check_node.py`): 20 of 20 on a Mac with twice the work
it can do. Read them first: they are the pattern (`until`, `arm_once_heard`).

**How we test it.** The tests are right about the car; they are wrong about time. On a slow
computer a message comes later than the test expects. The fix is to wait **for the thing
itself**, never for a number of seconds.

1. On GitHub, **Actions → test**, the runs started by the schedule: which tests failed on the
   Mac, and what they said.
2. Make one fail at home, on a busy laptop: run its package's tests in a loop
   (`pixi run tools/colcon_test.sh --packages-select aav_legacy`) while something heavy
   runs beside it, such as `pixi run build` in another clone.
3. Find the wait that is too short, or the message sent before anybody listens.
4. Fix it, then run it 20 times on the busy laptop.

**Pass:** 20 of 20 on a busy laptop. **Not a fix:** a longer timeout alone, a retry, or
switching the test off. **Report:** a pull request that says `Closes #78`.

## Bigger jobs, and where to start

Longer than a card: a week or more each. Nothing here holds up the car. Take one once you have
done a card or two; open an issue first, so we can talk about it. The row names are
[TODO](../TODO.md#after-car-day)'s.

**Once there are recordings from the car** (they answer most of these):

| Job | Why | Start here | First step | Done when |
|---|---|---|---|---|
| **The watchdog's limits from a real drive** (At the car, row 9) | they come from the simulator. Too tight stops a good car; too loose misses a bad sensor | `ros/safety/aav_safety/config/sensor_watchdog.yaml` (`cross_*`); [how the wheels are checked](simulation.md#sensor-failures-on-purpose) | after a normal drive: `ros2 topic echo /diagnostics`, and read the `worst_*` gaps | each limit is about twice the worst gap of a good drive, and `pixi run sim-check --faults` still passes |
| **The gyro's drift while the car waits** | after 30 s standing, the heading can be 20° wrong for a moment in Ravensim | [why](learn-localization.md#why-the-filter-trusts-the-gps-3-times-less-26-dec); `ros/pose/aav_localization` | measure the real drift: card 4 | the car sets off straight after a 60 s wait, in Ravensim and on the lot |
| **Passing on the real car** (A30) | off today: the car doesn't know how far it can see, and can't give a pass up | [Stopping](stopping.md); `ros/plan/aav_behaviour/crates/behaviour-core/src/traffic.rs` and `lanes.rs` | see it go wrong: `AAV_HIDDEN_CAR=42915 AAV_NOISE_SEED=81494 pixi run sim-check --pass-wait` (it pulls out behind a queue; [known issues](release-0.9.md#known-issues)) | that passes, on 10 cars drawn at random; and it gives up a pass when a car appears, 20 of 20 in Ravensim, before anyone tries it outside |
| **A person beside a long thing** (A22) | a person next to a wall can be seen as part of the wall. The fix is built (`split_gap`), off | `ros/perception/aav_things/crates/things-core/src/groups.rs` | record someone standing beside a car (card 2's setup) | found in every recording, and nothing new made up |
| **Parked cars that seem to move** (row 6) | 30 m away, one can read 1 m/s for a few looks | `ros/perception/aav_things/crates/things-core/src/tracker.rs` | record a parked car from 40 m to 10 m | under 0.3 m/s all the way in |
| **Perception scored on real pictures** (row 7) | the scores we have are the simulator's | `tools/label_drive.py` (`pixi run label-drive`), [ONNX](onnx.md) | label 50 frames by hand | a few hundred frames, and how many people were found and missed |
| **The map joiner on real drives** (row 2) | proven on virtual drives only | [the design](designs/2026-12-15_map-joiner.md), step 8; [Maps from drives](maps-from-drives.md) | card 11, then card 12 | two real drives join into one map a person approves |

**Any time, on a laptop:**

| Job | Why | Start here | First step | Done when |
|---|---|---|---|---|
| **One map of the lanes, not two** (row 1) | the lanes are in the map tiles and again in `lanes.yaml`; two copies drift apart. The simulator's cameras already read the tiles (27 Dec) | [what still reads `lanes.yaml`](designs/2026-12-15_lane-layer-plan.md#step-11-what-blocks-it-22-dec); how the cameras did it: `ros/sim/aav_sim_cameras/crates/camera-core/src/paint_source.rs` | the HUD's street map: `ros/hud/aav_hud/crates/map-core/src/campus.rs` | nothing reads `lanes.yaml`, and it is gone |
| **A more honest simulator** (A55) | no slopes, no sensor delay, a lidar that sees all round in one instant, and a speed that changes in 50 small jumps a second, so the IMU's reading comes in spikes | `ros/sim/aav_simulator/crates/sim-core/src/sim.rs` and `lidar.rs`; [Simulation](simulation.md) | the jumps: print the IMU's forward reading while the car speeds up | each one has a switch and a test, and the driving scores are still good |
| **Watching ROS: the safety programs** (row 5) | we time every program but the safety ones | [the design](designs/2026-12-21_watching-ros.md), W10; `ros/bringup/aav_watch` (an example: `ros/pose/aav_localization_health`) | read W10 and ask Ben: they are safety programs | they show on the page's Health tab, no slower |
| **Another team's robot in our simulator** (row 4) | RavenBody can drive bodies that are not our car | `pixi run robot`; [step 14](designs/2026-12-15_raven-body.md#step-14-plan-the-rest-of-a-robots-parts-for-pq6) | get their robot's URDF | it drives a square in our world with its own sensors |
| **Recording always on** (A63) | built 29 Dec: KEEP on the Places tab. The drive you didn't record is the one that goes wrong | [Always recording](drive-and-record.md#always-recording); `tools/rolling_record.py` | on the Orin: GB an hour, and `top` with it on and off | the last 30 minutes are there after any drive, and nobody noticed it running |
| **A simulated drive in CI** (A50) | GitHub runs our tests, never a drive | [Infrastructure](infrastructure.md); `.github/workflows/test.yml` (its `sim` job) | ask Arsh: it needs a computer with a graphics card | a pull request that breaks driving turns red |
| **Our tools as open source** | some parts would help other teams | [TODO, Give back](../TODO.md#at-the-end-give-back-and-open-source) | the licence: the team, the supervisor and Carleton's rules decide | the first crate published |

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
| Software | laptops | `pixi run test` green; the driving tests | anyone | 8, 9, 10, 13, 14, 23, 24, 26, 27 |
| Bench | the car on stands, the Orin on JetPack 7.2, the Rust ESP32 | the car kit installed | the hardware lead, Ben, 2-3 of the team | 5, 7, 4, 18, 19, 20 (Lab), 22 |
| Point to point | an empty lot, a working GPS | the stack's checks (A15) | safety driver, e-stop person, laptop person | 3, 17, 21 |
| Test course | cones, a lot | the Test track page | as above, plus a spotter | 9, 20 (Lot) |
| Campus | the car, a full day | the Places tab, map-area, the map editor | as above | 11, 12, 16 |

### What blocks it

| Blocker | Who | What it holds up |
|---|---|---|
| The Orin's upgrade to JetPack 7.2 (a reflash) | the hardware lead decides when | everything on the car: cards 5, 15, 17, 20, 25 |
| Flashing the ESP32 with this version (arming, its own speed limit, full brake) | the hardware lead | cards 18, 19 and 22 at the car, the Lab's steering and pedal steps |
| An RTK receiver (ZED-F9P or F9R) | the hardware lead | centimetre GPS; `aav_ntrip` waits for it |
| A wheel speed on the ESP32 (frame version 4) | the hardware lead and the Rust firmware | the ESP32's own speed limit; small speeds that are really small. On stands the front wheel sensors read 0 (TODO 49b) |
| A shared password vault for the car's logins (Q34) | the team | anyone but Ben logging in to the car |
