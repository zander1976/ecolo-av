# From the bench to the road

What is left to get the car driving itself, in order. Each stage says **what to do**, **what
it gives us**, and **when it is passed**. Nobody needs to know the whole stack: pick a stage.

```text
 AT A DESK    1 laptop ───▶ 2 camera ───▶ 3 lidar + camera
              nothing       it names      a virtual car
              needed        you           stops for YOU
                                                │
 AT THE CAR   4 stands ───▶ 5 hallway ──▶ 6 hall ───▶ 7 lot ───▶ 8 campus
              wheels in     how the       drives      cones,     A to B
              the air       car moves     itself      stops
```

> **The short version**
> - **The software is written and passes its tests. The car has not driven on it yet.**
> - Stages 1 to 3 need no car. **Start there today.**
> - A stage starts only when the one before it has passed.
> - Most of what is left is measuring and testing, not programming.
> - The "passed when" numbers in stages 2, 3, 6 and 7 are **suggestions**: agree on them first.

## Where we are

| Stage | Needs | Today |
|---|---|---|
| 1. The virtual car | a laptop | [[works]] |
| 2. A real camera | a laptop's camera | [[works]] a person named at 96 %, 28 Dec |
| 3. The real lidar, then both | the Velodyne on a desk | [[untested]] passes with a pretend lidar |
| 4. The car on stands | the car, five people | [[untested]] with our stack |
| 5. The hallway: how the car moves | stage 4 passed | [[untested]] works in Ravensim |
| 6. The hall: it drives itself, slowly | stage 5's numbers | [[untested]] works in Ravensim |
| 7. A closed parking lot | stage 6 passed | [[untested]] works in Ravensim |
| 8. The campus, A to B | stage 7 passed | [[untested]] works in Ravensim |

## The rules, every time

| Rule | Why |
|---|---|
| **The hardware lead decides about hardware.** Ask before you unplug anything | it is their system |
| **One person holds the e-stop and does nothing else** | whenever the car has power |
| **Wheels off the ground** until stage 4 is signed | nothing to hit |
| **Record every session**, and write down what you saw | a problem we recorded can be fixed at home |
| **Decide what "pass" means before the test** | or every result looks like a pass |

---

## Stage 1. The virtual car

**You need:** a Mac or a Linux laptop. Install: [Team tasks, start here](team-tasks.md#start-here).

| Do | You should see |
|---|---|
| `pixi run virtualcar world:=road` | the car starts, in this terminal |
| `pixi run ravensim`, in another | the road, the car, what each sensor sees |
| click the map ahead of the car, then CONFIRM | it drives there, and stops for the stop sign |
| `pixi run check virtual` | 0 failed |

**It gives us:** you know what "normal" looks like before you touch hardware.

**Passed when** you have driven it to a goal and stopped it with the e-stop.

## Stage 2. A real camera

**You need:** the laptop's own camera, or a USB one.

| Do | You should see |
|---|---|
| `pixi run cam-check`, then <http://localhost:8791> | a box on you: **person** |
| hold up a printed stop sign, near and far | **stop sign**. Write down how far it still works |
| `pixi run virtualcar world:=road cameras:=real` | the virtual car now sees through your camera |
| `pixi run ravensim` | your picture in the corner; you, as a yellow capsule in front of the car |

**It gives us:** how far, how dark and at what angle the camera still knows a person or a sign.

**Passed when** a person is named in 9 pictures of 10 at 5 m, in good light and in poor light.

## Stage 3. The real lidar, then both together

**You need:** the Velodyne, its 12 V supply, a USB-C Ethernet adapter, a camera. The wiring:
[The Lab on the Mac](lab-on-the-mac.md). The whole test: [Real sensors](real-sensors.md).

**Nothing real can move.** Everything ends at the virtual car.

| # | Do | What it tests |
|---|---|---|
| 1 | **The lidar alone.** Walk in front | is something there, and how far? Check with a tape |
| 2 | **The camera alone.** The same walk | what is it? |
| 3 | **Both.** The same walk | one thing, with a name **and** a distance |
| 4 | Send the virtual car ahead, then step in front | it stops for you; it goes on when you leave |
| 5 | The same, holding a stop sign | it stops for the sign |
| 6 | Pull the lidar's cable while it drives | it stops: it never drives on half its eyes |

**It gives us:** proof that our real eyes and our driving software work together, before the
car can hurt anyone.

**Passed when** it stops for a person 10 times of 10, and the distance is within 0.2 m of the tape.

### How to switch the sensors

The same car, the same software. Only where the sensors come from changes:

| You want to test | Command | What the virtual car does |
|---|---|---|
| all virtual | `pixi run virtualcar world:=road` | drives by the virtual world |
| the camera (perception) | `pixi run virtualcar world:=road cameras:=real` | **stops for a real stop sign**. A person is shown, not stopped for: a camera alone can't measure how far |
| the lidar | `pixi run virtualcar world:=road lidar:=real` | **stops for anything in front**, with no name |
| **both** | `pixi run real-sensors` | **stops for a person, by name and distance** |
| one sensor failing | unplug it | stops, and says which one |

- Checked so far (28 Dec, a pretend lidar): both together, the sign by the camera alone, a
  sensor unplugged. **The lidar by itself: not run yet.**
- `real_camera:=1` is a USB camera; 0, the default, is a Mac's own.
- `real_lidar_height:=1.0` is the lidar's height above the floor, in metres. **Measure it.**
- In the viewer, the **SEE & HEAR** tab picks which sensors you watch and listen to. That
  changes your screen only.
- On the real car the parts are in its car file, and change only at a restart
  ([switches](switches.md)).

---

## Stage 4. The car on stands

**You need:** the car, stands, the hardware lead, an e-stop person, a safety driver, a laptop
person. The full steps: [Car day](car-day.md), A0 to A9.

| # | Do | What it gives us |
|---|---|---|
| 1 | Back up every computer on the car | a way back |
| 2 | Put our software on the Orin and the Motor Pi, beside the old one | first time on the real computers |
| 3 | Every sensor on, nothing moving: `pixi run check car` | each one's rate, on the real car |
| 4 | The steering's ends and centre; the brake's limit | the car can't push past its own stops |
| 5 | The ESP32's safety tests | it brakes by itself when the computer goes quiet |
| 6 | Every stop, one at a time: [first-drive checklist](first-drive-checklist.md) | **the permission to touch the ground** |
| 7 | `pixi run car-test --stands` | one report: speed, steering, and every sensor unplugged |

**Passed when** every row of the first-drive checklist is signed.

## Stage 5. The hallway: the car's character

How does *this* car speed up, slow down and steer? The simulator uses guesses today.

**You need:** stage 4 signed; a hallway measured with a tape; a spotter at each end; the
joystick and the e-stop in two different hands.

| # | Do |
|---|---|
| 1 | A10 of [Car day](car-day.md#a10-the-ground-at-walking-pace): the joystick, at walking pace |
| 2 | Start the car indoors: `pixi run car <machine> gps:=false geofence:=false` |
| 3 | `pixi run car-test --hallway` : type the length; it works out a safe top speed, never over 1 m/s |
| 4 | Turn the car round between runs, so a sloping floor cancels out |

| Run | We learn | Used for |
|---|---|---|
| speed up | how hard, and how late, the throttle acts | smooth starts |
| coast | how fast it slows by itself | stopping without power |
| brake | **the stopping distance** | how far away it must see you |
| steer | how late the wheels turn | staying in the lane |

**It gives us:** a virtual car that moves like the real one, so later tests at a desk mean
something. The numbers go into `vehicle.yaml` by hand, only the trusted ones.

**Passed when** the model's speed is within 10 % of the car's, and its stop within 0.2 m.

## Stage 6. The hall: it drives itself

**You need:** stage 5's numbers in `vehicle.yaml` (the page won't move the car without them).
The page: [Hall](car-day.md#hall-the-hall-page-on-the-ground).

| # | Do | You should see |
|---|---|---|
| 1 | Learn: drive the hall by hand, 3 times or more, both ways | the passes kept |
| 2 | Bake the map on a laptop | "baked" |
| 3 | Where am I | the car within 0.5 m of your tape marks |
| 4 | Hold STRAIGHT at 0.3 m/s; let go | it drives; it stops when you let go |
| 5 | A person steps in front | it stops |

**Passed when** it drives the hall 5 times of 5, stops for a person every time, and nobody
touches the joystick.

## Stage 7. A closed parking lot

**You need:** stage 6 passed; a closed lot; GPS with a fix; cones.

| # | Do | What it gives us |
|---|---|---|
| 1 | The test course by hand, recorded | the real path to compare with |
| 2 | Three hard stops; a sharp turn each way | how the body leans |
| 3 | The course by itself, at 0.3, then 0.5 m/s | driving with GPS |
| 4 | A stop sign; a box; a person walking across, **with a safety driver** | the whole chain, outside |
| 5 | The same course on the virtual car: `pixi run course s-course` | is the simulator honest? |

**No faster than 0.5 m/s until the real stopping distance is measured.**

**Passed when** it does the course 5 times of 5, and stops at every sign and person.

## Stage 8. The campus, A to B

**You need:** stage 7 passed, and permission for the route.

| # | Do |
|---|---|
| 1 | Drive the route by hand, recording everything: `pixi run record-drive` |
| 2 | Make the map from it: [maps from drives](maps-from-drives.md) |
| 3 | Drive it on the virtual car, on that map |
| 4 | Drive it for real, a safety driver in the seat |

**The end: the car takes itself from A to B, stops for people and signs, and a person can
always take over.**

---

## What really is left

| # | What | Who | Holds up |
|---|---|---|---|
| 1 | Review and merge pull request #87 | a teammate | everyone else's copy |
| 2 | The real lidar and camera on a desk (stage 3) | anyone, with the hardware lead's yes | nothing: **start now** |
| 3 | Flash and test the ESP32 on the bench | Ben, the hardware lead | stage 4 |
| 4 | Back up the car; install our software | laptop person, hardware lead | stage 4 |
| 5 | The steering's ends, the brake, what each stop cuts | hardware lead | stage 4 |
| 6 | The Orin on JetPack 7.2, after its backup is proven | the hardware lead decides when | the camera's detector at full speed on the car |
| 7 | Sign the first-drive checklist | five people | stage 5 |
| 8 | Measure the car in the hallway | the car team | stage 6 |
| 9 | Fix what the car shows us | everyone | the rest |
| 10 | The hall, the lot, the campus | the car team | |

The full list, with every small row: `TODO.md` in the repository. Jobs with their steps
written out: [Team tasks](team-tasks.md).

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
| **How far, with one camera** | a distance for what only the camera sees | compare with the lidar in stage 3 | Depth Anything V2 Small |
| **Maps that look real** | the camera's colours on the lidar's map | the camera's place on the car, measured | `gsplat`; GLIM for the map |
| **Line up on a shared kerb** | cars place each other with poor GPS | after hints work | `factrs` |
| **Hundreds of things** | a busy street, a swarm | only when it is slow | `kiddo` |
| **Many vehicles, poor WiFi** | a field day with cars and drones | only if today's way fails | `zenoh` |

**The rule for a new library:** it comes in with the feature that needs it, its licence is
checked, and it gets a row in [Acknowledgements](acknowledgements.md).
