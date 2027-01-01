# TODO

**30 Dec: the software for the first car days is written.** What is left needs a person, or
the car. Most of it is testing.

Only what is left (Ben, 17 Dec). Finished work is in git and in
[features](docs/features.md); the list as it was before, with every audit row and what was
done for it: [todo-done](docs/history/todo-done.md#the-whole-list-as-it-was-on-26-dec-before-the-finish).
How we chose what runs: [how we chose](docs/how-we-chose.md); what we tried and removed:
[lessons learned](docs/history/lessons-learned.md).

- Ben's messages, word for word: `docs/history/messages-*.md`.
- Status: ⬜ not started · 🔧 started · 🟡 built, not yet proven · ✅ done (then the row goes).

| Who can move it | Section |
|---|---|
| **new here** | [How to help](#how-to-help-start-here), then [the walkthrough](docs/walkthrough.md): try everything, then pick your piece |
| **everyone: what exactly do I do?** | [Every step](docs/every-step.md): 124 jobs, from an unpacked car to the roads. The steps, pictures, addresses, what each proves and **what it doesn't** |
| the same, on one page | [From the bench to the road](docs/bench-to-road.md): every job as a table, with a box for a name |
| anyone, any time | [Team tasks](docs/team-tasks.md): pick a card |
| a teammate, at a desk | [Before car day](#before-car-day) |
| whoever is at the car | [At the car](#at-the-car), [the testing ladder](#the-real-car-testing-ladder) |
| the hardware lead | [The hardware lead's items](#the-hardware-leads-items) |
| software, later | [After car day](#after-car-day), [Give back](#at-the-end-give-back-and-open-source); where to start on each: [Bigger jobs](docs/team-tasks.md#bigger-jobs-and-where-to-start) |

## How to help: start here

**You need no code for most of it, and no car for the first two.** Pick one row, do it this week.

| You have | Do this | Time | Then |
|---|---|---|---|
| **An hour and a laptop** | install it, run `pixi run virtualcar`, drive it from the page that opens ([start here](docs/team-tasks.md#start-here)) | 1 h | tell us where you got stuck: that is a real job |
| **A laptop with a camera** | how far away does it still know a person? ([card 1](docs/team-tasks.md#1-camera-finds-a-person)) | 1 h | a table in your issue |
| **A GitHub account** | **review pull request [#88](https://github.com/AAV-2025-2026/ecolo-av/pull/88).** Everybody waits for it | an evening | approve it, or say what is wrong |
| **A friend with a laptop** | two cars from two laptops in one world. **Never been tried** ([card 6](docs/team-tasks.md#6-two-virtual-cars-one-world)) | 2 h | did each see the other? |
| **You like being in charge** | **lead a part**: the computers, the sensors, measuring, the bench, the hall, the lot, the roads ([the empty boxes](docs/every-step.md#who-does-it)) | a few evenings | your name in the box |
| **An evening at the car** | one job from [Set up the car](docs/steps-1-setup.md) or [the bench](docs/steps-2-bench.md), with the hardware lead | 2 to 3 h | your name on its row |
| **Some Rust or Python** | a row marked **anyone** in [The Garage](#the-garage-everything-in-the-browser) | a week | a pull request |
| **A phone** | film and photograph every real test. Each card with **📷 Take this photo** has no picture yet | any time | the team's folder |

**Taking a job:** on any car's page, **Tests, Jobs**, press **I'LL TAKE IT**: it opens an issue,
filled in, for you to send. Your name then goes on the job's row in
[`docs/jobs.yaml`](docs/jobs.yaml) (`who:`), and
`pixi run python tools/gen_jobs.py` puts it in [the document](docs/bench-to-road.md). In a pair is better: one does, one writes it down.
**A test that fails is a result.** Stuck for an hour? Ask.

## The Garage: everything in the browser

Ben, 28 Dec: one command, then dropdowns. [The design](docs/designs/2026-12-28_the-garage.md).

| # | What | Who | Status |
|---|---|---|---|
| 1 | Run `virtualcar` again for another car | Ben | 🟡 in [#88](https://github.com/AAV-2025-2026/ecolo-av/pull/88), waiting for review ([row 1](#before-car-day)) |
| 2 | One page: every car, its world and sensors in dropdowns | Ben | 🟡 the same |
| 2b | **Try it**: three and four cars; a real camera; a real lidar; Windows and Linux laptops | **anyone** | ⬜ |
| 3a | Download a recording from the car's page: built. **Try it on the Orin**, over the car's WiFi | **anyone** at the car | ⬜ |
| 3b | The **Eyes** tab: the camera's boxes, the wireframes and SEE & HEAR: built. **Stand in front of a real camera with it open**: is the capsule where you are? | **anyone** with a laptop camera | ⬜ |
| 4 | **Who drives**, as a dropdown on the Drive tab: built, six drivers. **Try each one, and try to break it**: STOP at a bad moment, close the page, touch the joystick | **anyone** | ⬜ |
| 4b | A to B with a **turn**, by counting wheels only: built ([how](docs/a-to-b.md#by-the-wheels-alone-with-a-turn-29-dec)), on the Drive tab's list. **Try it in the hall**: tape where it stops, 5 times. How far off is it? | **anyone** at the car | ⬜ |
| 5 | The Tests page (Tests, **Jobs**): built, all 124 jobs, each with its steps, what it proves and what it doesn't, I'LL TAKE IT and TRY IT. **Take one** | **everybody** | ⬜ |
| 5b | **Read ten jobs in [`docs/jobs.yaml`](docs/jobs.yaml)**: would *it counts when* convince you? What is left (`left:`)? Say it better | **anyone**, no code | ⬜ |
| 5c | **Score every way of knowing** (wheels, GPS, the lidar's map, the mix) from one recording and a list of tape marks: built, `pixi run measure where` ([P13](docs/steps-4-lot.md#p13)). Tried on a simulator's drive. **Try it on a real one**: a straight 10 m is enough ([H14](docs/steps-3-hall.md#h14)) | **anyone** at the car | ⬜ |
| 5d | **The map editor in the browser**: built, tried on a simulated drive. **Tidy a real drive's map** ([how](docs/map-editor.md#in-the-browser)): was anything hard to find? | **anyone** with a recording | ⬜ |
| 5e | The map editor, next: warn of a bend too tight for the car; lanes side by side; the lanes drawn into the campus map (`tile-join` takes points and labels only); crossings read by the planner | **anyone**, Rust | ⬜ |
| 6a | A controller on any computer drives any virtual car: share it in the Garage, pick it on the car's Drive tab. Built, tried only with a pretend controller. **Plug in a real PlayStation or Xbox pad**: is ✕ (or A) and the left stick right? Pull its cable: does the car stop? | **anyone** with a gamepad | ⬜ |
| 6b | The same from a **second laptop**: both say *everyone on this network* | **two people**, two laptops | ⬜ |
| 6c | A camera or a lidar on another computer: share it in that computer's Garage, *look for other sensors* in yours, pick it under Cameras or Lidar. Built, tried on one computer with a video file and a pretend lidar. **Two laptops**: does the picture keep up over WiFi (it is sent as JPEG, 10 a second)? | **two people**, two laptops, a camera | ⬜ |
| 7 | The real car's sensors on a virtual car; the real car on stands in a virtual world | Ben, the hardware lead | ⬜ waits for the parts below |

## Before car day

| # | What | Who | Status |
|---|---|---|---|
| 1 | Pull request [#88](https://github.com/AAV-2025-2026/ecolo-av/pull/88) reviewed and merged. It is everything: all of #87 (0.5 to 0.9), and the Garage, Eyes, always recording, the map editor and every step. Merging it merges #87 too | a teammate | ⬜ |
| 2 | The car kit made from the newest `main` of Ben's fork (`pixi run car-kit`), then `pixi run car-day-check` | Ben | ⬜ last, after any change |
| 3 | Once #88 is merged: each laptop that drives the campus runs `pixi run campus` once, from the merged code (true metres, the lane layer). Ben's Mac: ✅ 27 Dec. On the older `main` it makes the old map | everyone | ⬜ |
| 4 | The ESP32 flashed on the bench: arming, the speed limit, open mode's brake, full brake at 3200 ([the bench](docs/esp32-bench.md)). QEMU passes; no board has run it | Ben, the hardware lead | ⬜ |

## At the car

The steps: [car day](docs/car-day.md). Rows 4, 5 and 7 follow the **Lab's checklist** on the
page (Places → Lab), rehearsed whole in Ravensim with `pixi run lab-sim`.

| # | What | Status |
|---|---|---|
| 1 | Back up every car computer ([A2](docs/car-day.md#a2-back-up-every-machine)) | ⬜ |
| 2 | The kit on the Orin and the Motor Pi, beside the old software ([from a USB stick](docs/car-install.md)): first time on both | ⬜ |
| 3 | The Rust nodes are the ones running ([4f](docs/car-day.md#4f-the-rust-nodes-are-the-ones-running)) | ⬜ |
| 4 | The Lab, on stands: the checklist's steps 1-7 and 10 ([Lab](docs/car-day.md#the-lab-checklist)) | ⬜ |
| 5 | The IMU standing still, 10 min ([step 9](docs/car-day.md#step-9-the-imu-standing-still)) | ⬜ |
| 6 | From the recordings: the level body's `wheels_lag`, the springs and pivots (`car-fit`) | ⬜ |
| 7 | The steering's lag, from the Lab's steering steps ([step 8](docs/car-day.md#step-8-the-steerings-lag)). At 0.2-0.3 s, slower steering sweeps in RUN ALL's turn-arounds; slower than that is the steering itself | ⬜ |
| 8 | On the Orin, after JetPack 7.2: the Jetson ONNX Runtime built ([steps](docs/onnx.md#the-jetson-build-jetpack-72-no-download-yet)), the Rust detector on TensorRT, `perf` flame graphs, `tegrastats` in a drive | ⬜ |
| 9 | After a normal drive: read the watchdog's `worst_*` gaps and set its limits from them, and how late the wheels' speed really is (`cross_wheel_delay`, 0.25 s is worked out, not measured); NDT's poor-fit floor on the lot | ⬜ |
| 10 | The navigation's real `max_speed`: the stack starts at 0.3 m/s | ⬜ |
| 11 | Scripts and RUN ALL at 0.5 m/s at most until the brake is measured on the ground: at 1 m/s the guard stops 0.11 m short of a box in Ravensim (0.77 m at 0.5; [why](docs/safety-case.md)). Then the zone's 1 m (`vehicle.py` `STOP_ZONE_AHEAD`) from the measured stop | ⬜ |

## The real-car testing ladder

Each rung on the virtual car first, then the real one ([try the car](docs/try-the-car.md),
[test card](docs/test-card.md)). Record every drive.

| Rung | Where | What | Status |
|---|---|---|---|
| 1 | **The Lab, on a Mac** | the real lidar and a USB camera on a Mac, no Orin: record, bake the room, walk in front ([Lab on the Mac](docs/lab-on-the-mac.md)) | 🟡 tried 16 Dec |
| 2a | **The first-drive checklist, on stands** | every stop proved and signed before the car drives itself: e-stops, RC and joystick, speed cap, watchdogs, one backend, link loss ([first-drive checklist](docs/first-drive-checklist.md)) | ⬜ |
| 2b | **The car on stands** | wheels off the ground: the pedals, the steering's ends, every stop, the watchdogs; needs 2a signed | ⬜ |
| 3 | **The Hall** | point to point indoors, no GPS: learn the hall, NDT with AMCL as a check, slow | ⬜ |
| 4 | **The Lot** | a test course (`pixi run course s-course`) on a closed parking lot; the stop at B; three hard stops from 3 m/s and a step steer each way, recorded, for the body's springs (`tools/fit_springs.py`) | ⬜ |
| 5 | **The campus** | record a drive with the lidar and cameras; the campus map in time | ⬜ |

## The hardware lead's items

Hardware choices are the hardware lead's ([hardware layer](docs/hardware-layer.md)).

| What | Status |
|---|---|
| The Orin on JetPack 7.2, after every car computer is backed up and a restore proven ([the runbook](docs/car-computer-upgrade.md)) | ⬜ |
| The ESP32 on a fixed address on the router | ⬜ |
| The ESP32 firmware on esp-hal 1.3 (20 Dec) on the bench before its next flash on the car: QEMU passes, no board yet ([the bench](docs/esp32-bench.md), [why](docs/rust-firmware.md#the-toolchain-installed-15-oct)) | 🟡 |
| What each stop cuts; the brake on power loss; the e-stop input (B3, B4, Q3, Q6) | ⬜ |
| CAN: U7 fitted, the actuators' wire counts, the rotors ([CAN plan](docs/can-plan.md)) | ⬜ |
| Power: 5 V for the Pis, the 12 V rail, the Orin's supply, a wiring diagram, a 1 h soak | ⬜ |
| **A switch that proves the wheels are off the ground**, so the real car on stands may live in a virtual world | ⬜ |
| A speed sensor on the driven wheels (the same test needs it); steering and brake position sensors | ⬜ |
| Weigh the car; the wheel diameter; the tracks; the sensors' positions on tape ([car numbers](docs/car_measurements.md)) | ⬜ |
| The steering actuator's ends and centre; then brake and throttle | ⬜ |
| Cameras on the Orin and the Pi, and their calibration | ⬜ |
| An RTK receiver (ZED-F9P or F9R), if wanted: the NEO-M9N is not one | ⬜ |
| A big SSD for recording (87 GB an hour) | ⬜ |
| The people named for car days: e-stop person, safety driver | ⬜ |
| **A1**: low things near the bumpers. The stop zone can't see under the roof lidar's lowest beam close in: the radar on, or a near sensor; measured with a 0.8 m box | ⬜ |
| **A8**: the ESP32's I2C bus. A hang must end in the brake, with a way out | ⬜ |
| **A40**: RC direct's failsafe seen on the bench (the transmitter off once) | ⬜ |
| **A42**: full brake within `safe_max` (3200 counts until measured), and how long it holds | ⬜ |
| **A45**: the steering's limits measured (Q1, Q2) | ⬜ |
| The wheel sensors' Arduino counts its frames (`aav.dbc`): a repeated counter now counts for nothing | ⬜ |
| Each Jrk's serial timeout above 0 (Pololu's utility) | ⬜ |

## After car day

### Safety and driving

| # | What | Status |
|---|---|---|
| A30 | Passing on the real car (`go_round:=true`): the car must know how far it sees, and be able to give a pass up. Off until then ([stopping](docs/stopping.md)). On cars with hidden differences it still pulls out behind a queue at a stop line, 2 runs of 4 (27 Dec, [the seeds](docs/release-0.9.md#known-issues)) | ⬜ |
| - | The heading as the car sets off after a long wait (30 s and more) with a gyro that drifts: up to 20° wrong for a moment in Ravensim ([why](docs/learn-localization.md#why-the-filter-trusts-the-gps-3-times-less-26-dec)). Measure the real gyro standing (step 5), then learn its offset while the car stands | ⬜ |
| A22 | `split_gap`: a person beside a long thing seen as a thing. Built, off; try it on recorded clouds | 🟡 |
| A63 | Recording always on, with the commit and the launch arguments: built 29 Dec ([how](docs/drive-and-record.md#always-recording)). **On the Orin**: how many GB an hour, and how much processor? Then press KEEP after something odd | 🟡 |
| A68 | **A person only the camera sees**: built, on by default ([how](docs/stopping.md#only-the-camera-sees-them-30-dec)); passes with a photo as the camera. **Try it with a real camera**: in the Garage pick your camera and leave the lidar virtual, then step in front. Does it slow, then stop? How often does it stop for nobody? | 🟡 anyone with a laptop camera |
| A69 | **A parked box taken for a person**, once in 23 drives past it (30 Dec, `sim-check --people-only`, the lidar alone): the car slowed about 1 s, then went on. The behaviour's log now names what it slows for (`slowing for a person: ...`): if you see it again, keep the launch log. The other false stop, the oncoming lane's, is [fixed](docs/stopping.md#a-pass-waits-for-the-oncoming-lane-14-dec) | 🟡 anyone with a laptop |
| A71 | **The simulator latches STOP at start-up on a busy computer** (31 Dec, 1 start in 10): the output mux met a program ROS had not named yet (`_NODE_NAME_UNKNOWN_`) and took it for a real driver. It fails safe: clear it with `pixi run clear gate --sim`, or start again. It's a safety lock, so change it only with the safety lead's yes: how long may it wait for a name? | ⬜ |
| A72 | **A shared warning fades only when both vehicles know their place** (31 Dec, [measured](docs/designs/2026-12-28_hints-between-vehicles.md#i-can-see-that-spot-and-nobody-is-there-31-dec)): with a plain GPS each says it may be 5 m off, so a wrong warning stays at full strength, and from 2 m off the driver sees the person twice. Line two vehicles up on what both see (a kerb, a pole, the truck) instead of each one's GPS. And one that is 5 m off without knowing it makes a true warning fade about 3 s too soon | ⬜ |
| A73 | **A detector that never starts looking** (31 Dec, 1 of over 40 `hidden-person` drives, on a Mac): it loaded its model, then answered no picture for the whole drive, and logged nothing. Not yet known: did Core ML hang, or did no picture reach it? The demo now says so and stops. On the car the sensor watchdog watches the streamed cameras' detections (silent 1 s locks navigation); a virtual car has no such check. Not the network's full inboxes: 24 drives in a row passed, 12 with inboxes of 6 to 7 MB, and both kinds dropped as many messages (about 28,000 a drive). Next: log a line when no picture has come, or one takes over 5 s | ⬜ |
| A64 | The web page's heartbeat off WiFi, or with priority (the hardware lead) | ⬜ |
| A65 | The rclrs fork mirrored in the team's org (Arsh) | ⬜ |
| A66 | Less to review: fewer switches, smaller pull requests, one "what runs where" table | ⬜ |
| A67 | **The last Python on the running car.** Every ROS node of ours is Rust. Still Python: `tools/rolling_record.py` (always recording, with `places:=true`); ROS's own `joint_state_publisher` (a small node) and the one-line "NO CAMERA" message (one publisher in a node we have). Launch files, tests and the tools a person starts stay Python | ⬜ |

### The simulator's evidence

| # | What | Status |
|---|---|---|
| A50 | A simulated drive in CI: needs a runner with a GPU (Arsh) | ⬜ |
| A53 | Mutation tests on the safety cores: tried 26 Dec on four crates, 49 of 835 changes missed. Now a card for anyone ([card 13](docs/team-tasks.md#13-first-rust-change)); three crates don't build under the tool yet | 🔧 |
| A55 | Slopes, the sensors' delay, the lidar's skew within a sweep; and the car's speed in small steps, not 50 jumps a second (the IMU's forward reading comes in spikes, 27 Dec) | ⬜ |

### Maps, the page, the tools

| # | What | Status |
|---|---|---|
| 1 | The lane layer's step 11: the street maps and the tiles' stops off `lanes.yaml`, then `lanes.yaml` goes ([what blocks it](docs/designs/2026-12-15_lane-layer-plan.md#step-11-what-blocks-it-22-dec)). ✅ the cameras' paint (27 Dec) | 🔧 |
| 2 | The [map joiner](docs/designs/2026-12-15_map-joiner.md)'s step 8, on real drives; its kerbs (step 9) checked in Ravensim | ⬜ |
| 3 | RUN ALL on the real car, from the Test track's page; its pivots, and the replay through the whole car model ([places](docs/designs/2026-12-18_places-home.md#sim-against-real)) | ⬜ |
| 4 | [RavenBody](docs/designs/2026-12-15_raven-body.md): a partner team's robot (PQ6) and its last sensor nodes (step 14) | ⬜ |
| 5 | [Watching ROS](docs/designs/2026-12-21_watching-ros.md): the safety locks and the screens (W10, Ben), its step 8 | 🔧 |
| 6 | The things tracker: a parked car 30 m off read at 0.7-1.15 m/s for 3-4 looks. Needs its cubes recorded | ⬜ |
| 6b | **The algorithm tests again, on the real car** ([how we chose](docs/how-we-chose.md)): the same routes, 3 runs each, first with the car's measured numbers in the simulator, then on the lot. Is our choice still the best one? | ⬜ |
| 7 | Perception scored on the real car: a few hundred hand-labelled frames | ⬜ |

### Beside the car: seeing further

Ben, 28 Dec. None is needed for A to B; each library comes in with the feature that needs it
([the list](docs/bench-to-road.md#what-we-can-build-beside-it),
[the design](docs/designs/2026-12-28_hints-between-vehicles.md)).

| # | What | Library | Status |
|---|---|---|---|
| 1 | The drone's eyes: a camera under it, people named, the tilt taken out. **Built and flown in Ravensim 29 Dec**; left: does the detector name people from above? | - | 🟡 |
| 3 | Hints between vehicles. **Works between virtual cars** (30 Dec, `pixi run -e ml hidden-person`): warned of somebody behind a truck 19 to 22 s before its own sensors ([how well, and what it doesn't show](docs/designs/2026-12-28_hints-between-vehicles.md#how-well-it-works-30-dec)). Only ever shown: a warning, not a fact. **Try it on two laptops** (`world_range:=SUBNET`). Left: the same drive with poor GPS, late hints and a false one; the blind hill; the red light | - | 🟡 anyone with two laptops |
| 4 | Two vehicles' recordings on one timeline | `rerun` | ⬜ |
| 5 | A recorded moment played again in the rebuilt street | - | ⬜ |
| 6 | The road with no painted lines; a distance from one camera | TwinLiteNet, Depth Anything V2 Small (licences first) | ⬜ |
| 7 | Maps that look real: the camera's colours on the lidar's map | `gsplat`, GLIM | ⬜ |
| 8 | Hints over a slow radio, signed; lined up on shared landmarks | `postcard`, `ed25519-dalek`, `factrs` | ⬜ later |

**Watch list:** Alpamayo 2 Edge Robotics (NVIDIA, waypoints from cameras): no Orin support,
research-only weights. Look again if the car moves to a Thor.

## At the end: give back and open source

Ben, 19 Dec: "Do we have any patches to go back to the ros2 rust implementation and do we have stuff to breakout as individual ros2 modules. Something we can open source".

| # | Work | Status |
|---|---|---|
| 1 | **A licence first**: the repo has none (public, but all rights reserved); the crates say `license = "TODO"`. The team, the supervisor and Carleton's rules decide; inherited code keeps its own (`PROVENANCE.md`) | ⬜ |
| 2 | **Back to ros2-rust (rclrs)** ([every issue and us](docs/rclrs-upstream.md)): four pull requests open. [#753](https://github.com/ros2-rust/ros2_rust/pull/753), only the ready entities run: approved, waiting for a second look. Waiting for a first: [#755](https://github.com/ros2-rust/ros2_rust/pull/755), the wait that ends early; [#756](https://github.com/ros2-rust/ros2_rust/pull/756), the order of parameter overrides; [#757](https://github.com/ros2-rust/ros2_rust/pull/757), read-only parameters that stay. Not posted: forgetting a request nobody waits for. Then: 0.9's tracing hooks | 🔧 |
| 3 | **Crates and packages to break out** (each no-ROS core its own crate, its node beside it): `lanelet-map` (Lanelet2 read in Rust), `car-fit` (Allan deviation, the car's fits; Betsi's method), `voxel-map-core`, `ndt-core`, `things-core` (the tracker), `lattice-planner`, `detector-core` (ONNX, Core ML), `spine-core` and the CAN contract, Ravensim and RavenBody, RavenTiles, 0.9's tracing crate. Each: its own README, docs, tests, examples, a version; crates.io | ⬜ |
