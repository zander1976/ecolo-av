# The walkthrough: see it, try it, own a piece

New here, or lost? Do this page from the top. It shows what the car can already do, lets you
try each part on your own laptop, and ends with **a piece that is yours**.

```text
 1 SEE IT ────▶ 2 DRIVE IT ──▶ 3 ITS SENSES
   10 minutes     every way      real or virtual
                                      │
 4 MANY CARS ─▶ 5 MAPS ──────▶ 6 PICK YOUR PIECE
   one world      from drives    your name on it
```

> **The short version**
> - **Where we want to be in April: tell the car where to go on campus, and it drives there safely.**
> - In the simulator it does that today. **On the real car, almost nothing is proven yet.** That is the work left, and it needs people more than code.
> - You can't break anything from sections 1 to 5: they run on your laptop only.
> - You need no coding for most of it.
> - Stuck for an hour? Ask. That is the rule, not a failure.

## Before you start

About an hour, most of it a download: [Team tasks, start here](team-tasks.md#start-here).
Once, for the campus: `pixi run campus`. Then keep two terminals open.

---

## 1. See it

| Do | You see |
|---|---|
| `pixi run showcase` | a guided tour: it keeps its lane, goes round a box, waits for a car, stops for a person |
| `pixi run virtualcar`, wait for it, then `pixi run ravensim` | your own car on a virtual Carleton |
| open <http://localhost:8780> | the page we use at the real car, too |

**The Garage** opens by itself: every car on your laptop, and its sensors in dropdowns. **+ Another
car** adds one. **Watch and drive** opens a car's own page.

![The Garage, with two virtual cars](img/garage.png)

**The three views, and when to use each:**

| View | Shows | Use it to ask |
|---|---|---|
| **The world** | the 3D scene | what is really there? |
| **Debug** | what the sensors picked up | what does the car *think* is there? |
| **The map** | where it is, and its plan | where is it going? |

When the first two disagree, you have found something.

## 2. Drive it: every way there is

**A person always beats the computer.** The remote can also take the car straight at the motor
board, past every computer.

| Who drives | Try it on a laptop | On the real car |
|---|---|---|
| **The remote (RC)** | `pixi run rc-pad`, with a PS4 gamepad | partly tried |
| **The joystick** | a gamepad plugged in | tried by the 2025-26 team; ours waits for the stands |
| **The keyboard** | `pixi run keyboard --sim` | waits for the stands |
| **Point A to B, a straight line** | `pixi run drive-to-point --sim --ahead 20` | not yet |
| **The map: click where to go** | the page's **Drive** tab, or a click in `pixi run ravensim` | not yet. **This is the April one** |
| **Plain English** | `pixi run talk` | never: the simulator only |

**How it knows where it is.** Each has a weakness, so the car mixes them:

| Way | Good | Bad |
|---|---|---|
| **GPS** | never drifts | jumps by metres; none indoors |
| **Counting wheels and turns** (dead reckoning) | smooth, works anywhere | drifts, more every metre |
| **Matching the lidar to a map** | works indoors, to centimetres | needs a map first |

**Try:** `pixi run sim-fault gps stop` while it drives. It says so, and stops. Then
`pixi run sim-fault gps ok`.

**Try to beat it:** `pixi run ghost --local ahead 10` puts a pretend person 10 m in front.
`pixi run ghost --local off` takes them away. (Start the car with `ghost:=true`.)

## 3. Its senses: real or virtual

| Sensor | Tells the car | If it fails while the car drives itself |
|---|---|---|
| Lidar | how far everything is | it stops |
| Cameras | **what** it is: person, car, stop sign | it stops |
| Radar | how fast things come | it stops |
| GPS | where on Earth | it stops (indoors it drives without) |
| IMU | turning and speeding up | it stops |
| Wheels | how fast it goes | it stops |

A person with the joystick can still drive it home.

**Mix them.** The driving software can't tell a real sensor from a virtual one:

| Command | What is real |
|---|---|
| `pixi run virtualcar world:=road` | nothing |
| `pixi run virtualcar world:=road cameras:=real` | your camera. Stand in front of it |
| `pixi run virtualcar world:=road lidar:=real` | the lidar |
| `pixi run real-sensors` | both: **the virtual car stops for you** |

`pixi run ravensim` shows your picture, a box on you that says "person", and a capsule
where the car thinks you are. Its **SEE & HEAR** tab picks what you watch.

## 4. Many cars, one world

| Do | You see |
|---|---|
| `pixi run virtualcar`, then **the same again** in a second terminal | two cars, each with its own page. Drive one past the other |
| `pixi run twin-demo` | two cars round the campus; they meet, and wait for each other |
| `pixi run twin-demo --cars 4` | four. It needs a strong laptop |
| `pixi run drone --watch` | a drone takes off, flies and lands, in the same world |
| two laptops: `pixi run virtualcar world_peer:=true` on both | each sees the other's car. **Never tried on two laptops: be the first** ([card 6](team-tasks.md#6-two-virtual-cars-one-world)) |

There is no main computer. Each car runs itself, and tells the others only where it is.

**Next:** they also tell each other what they *see*. "There is a person behind that truck."

## 5. Maps from real drives

The car needs to know what never moves, so it can notice what does.

```text
 lap 1: a parked car, a wall ─┐
 lap 2: the wall              ├─▶ the wall is in every lap: it is the map
 lap 3: the wall, a person ───┘   the rest moved: it is taken out
```

| Step | Command |
|---|---|
| Drive a stretch by hand, recording everything | `pixi run record-drive --name <place>` |
| Do it **three times or more**, on different days | the same |
| Make the map, with what moved taken out | `pixi run map-area <place> bags/<1> bags/<2> bags/<3>` |
| Look at it and fix it | `pixi run map-edit` |
| Drive that place in the simulator, once it is labelled | `pixi run twin-world` ([how](labelling.md#the-twin-todo-253)) |

**Try it with no car:** `pixi run record-drive --sim`. We don't need the whole campus at once:
one stretch of road, done well, is worth more.

---

## 6. Pick your piece

**Nobody else will do these. They are waiting for you**, and Ben leaves them alone.
Put your name in the box, open an issue with its title, and say "I'm on it".

| # | The piece | Coding? | You start with | Done when | Name |
|---|---|---|---|---|---|
| 1 | **Eyes: camera.** How far away does it still know a person? In the dark? | no | [card 1](team-tasks.md#1-camera-finds-a-person) | a table of distance against light | ____ |
| 2 | **Eyes: lidar, and both together.** The virtual car stops for you | no | [Real sensors](real-sensors.md) | 10 stops of 10 | ____ |
| 3 | **Where am I?** The GPS and the IMU, standing still and walking | no | [card 3](team-tasks.md#3-gps-walk-outside), [card 4](team-tasks.md#4-imu-on-our-stack) | how far each one drifts | ____ |
| 4 | **Every stop.** Each e-stop and lost sensor, on stands | no | [First-drive checklist](first-drive-checklist.md) | every row signed | ____ |
| 5 | **The car's character.** Speeding up, braking, steering, in a hallway | no | [card 21](team-tasks.md#21-the-cars-numbers-speed-up-braking-top-speed-stopping-distance) | the simulator stops where the car stops | ____ |
| 6 | **Recording and maps.** One stretch of road, three laps | no | `pixi run record-drive --sim`, then [card 16](team-tasks.md#16-map-editor-on-a-virtual-drive) | a clean map of a real place | ____ |
| 7 | **Many cars.** Two laptops, one world | no | [card 6](team-tasks.md#6-two-virtual-cars-one-world) | each sees the other | ____ |
| 8 | **The car's computers.** Our software on the Orin and the Pis | a little Linux | [card 5](team-tasks.md#5-the-orin-upgrade-car-kit-tests) | `check car`: 0 failed | ____ |
| 9 | **Show it.** The video, the poster, the story | no | film sections 1 to 5 | April's demo, with a backup video | ____ |

**What Ben is working on**, so you don't: the drone's camera and landing, hints between
vehicles, and the simulator itself. **Hardware choices are the hardware lead's.**

**In a pair is better.** One runs it, one writes it down. If a test fails, that is a result:
[from a problem to a fix](team-tasks.md#from-a-problem-on-the-car-to-a-fix).

## The road to April

Every job, with exactly how to do it: [Every step](every-step.md). The same in short tables:
[From the bench to the road](bench-to-road.md).

| When (a proposal: the team decides) | The car | The team |
|---|---|---|
| **January** | the sensors on a desk; the car on stands; every stop signed | **explain what is built**: this page's sections 1 to 5, live. Everyone picks a piece |
| **February** | the hallway: its real numbers; then the hall, by itself | the first real recordings and maps |
| **March** | the lot: cones, a sign, a dummy on a rope; then one stretch of campus | the April demo rehearsed on the virtual car |
| **April** | **tell it where to go, and it drives there** | show it |

### What we show in April

Plan three, so one bad day can't spoil it:

| | We show | If the car or the weather says no |
|---|---|---|
| **A. The best** | the real car drives a stretch of campus to where it is told, and stops for a person | go to B |
| **B. The safe one** | the real sensors on a table: **a visitor steps in front, and the virtual car stops for them** | go to C |
| **C. Always works** | four virtual cars and a drone on the campus, and the video of A | |

**B is a good show by itself, needs no car, and can be ready first.** Film A the first day it
works: that film is the backup.

## Words you will hear

| Word | Means |
|---|---|
| **Ravensim** | our simulator: the virtual world |
| **Topic** | a named stream of messages, such as "the lidar's points" |
| **Bag** | a recording of every topic |
| **On stands** | the real car with its wheels in the air |
| **The Orin** | the main computer on the car |
| **ego** | the last step before the wheels: it keeps every command inside the car's limits |

The rest: [Glossary](glossary.md). [Every command](commands.md). Every test: [Tests](tests.md).
