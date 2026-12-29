# The Garage: one command, everything in the browser

**Status: agreed (Ben, 28 Dec: "yes" to GQ1-GQ3). Step 1 built 29 Dec;** the rest to build. It
joins parts we have: the web page, the car files, the parts swap, the shared world.

Ben, 28 Dec: "there is a lot of commands. I think they all need to just be dropdowns that
allow you to edit the vehicle itself. we should just have `pixi run virtualcar` and if you
want a second one then run it again."

## The idea

```text
 pixi run virtualcar ──▶ your browser opens THE GARAGE
                          ┌───────────────────────────────────────────────┐
                          │ CARS   ● ben-mbp / red      [watch] [edit]    │
                          │        ● ben-mbp / green    [watch] [edit]    │
                          │        ● arsh-mbp / blue    [watch]           │
                          │        ● orin / the real car [watch]          │
                          │ [+ another car]                               │
                          └───────────────────────────────────────────────┘
 pixi run virtualcar again ──▶ one more car in the same Garage
```

The command starts a car. **Everything after that is a click.** Tests and scripts keep their
own commands; people don't need them.

## The one idea under it: sources and components

Ben, 28 Dec: "the sensor component is attached to a ros sensor either real or virtual in any
namespace ... My virtual car can attach a real camera component and then my virtual car can
see the real world."

```text
 SOURCES (anywhere)                         COMPONENTS (on a car)
 ben-mbp   real camera ──────────┐          red    camera   ◀─ ben-mbp's real camera
           PS4 pad ────────────┐ └────────▶        lidar    ◀─ its own, virtual
 red       virtual lidar ──┐   └──────────▶        controls ◀─ the PS4 pad
 orin      real lidar      └──────────────▶        driver   ◀─ the map planner
           real cameras, GPS, IMU           orin   camera   ◀─ its own, real
```

- **A source** is anything that sends: a camera, a lidar, a GPS, a gamepad, a driver, a
  recording. Real or virtual, on any computer. Each one is **listed** in the shared world:
  its name, its kind, real or virtual, how fast, and where it sits.
- **A component** is a place on a car: "front camera", "lidar", "controls", "driver". It
  **attaches to one source**. A car is just its list of components.
- **The real car and a virtual car are the same list.** Only the sources differ.
- The driving software never knows. It reads `/sensors/lidar/points` in its own room, as now;
  the component puts the chosen source there.

| Attaching must also carry | Because |
|---|---|
| **Where the sensor sits** (height, direction) | a lidar on a desk is not on the roof |
| **REAL or SIM**, all the way through | the safety locks decide by it |
| **The time it was measured** | two computers' clocks differ: more than 0.25 s apart is refused |
| **A small picture, not a raw one** | one raw camera fills the network ([bandwidth](../bandwidth.md)); a camera travels as video |

| Rule | |
|---|---|
| A source may feed many cars | yes: ten virtual cars can watch one real camera |
| A component has one source | two would argue: the second is refused |
| A source goes quiet | the car stops, as for a broken sensor today |
| **The real car, on the ground, takes only its own real sensors** | never a virtual one, never one from another computer |
| GPS, IMU and wheels must come from the **same** moving body | a GPS from the desk and wheels from the simulator disagree, and the car stops. The page offers them as one choice: **"how I move"** |

**Built already, one at a time:** a real lidar and camera on a virtual car (`lidar:=real`); the
car file's slots; the shared world that would carry the list. **New:** the list of sources, and
attaching across rooms and computers.

## 1. Numbers, and who is in charge

**Nobody is, on purpose.** DDS (what ROS talks through) has no master: every program finds the
others by itself. A ROS number is a **room**: only programs in the same room hear each other.

| Room | Who is in it | Leaves the computer? |
|---|---|---|
| 42 | the real car | yes, on the car's network |
| 61 to 80 | one virtual car each | **no** |
| 101 | the shared world: every car says where it is | yes |

- **Two laptops can both use 61.** Their rooms never meet, so nothing needs sharing out.
- **On one computer**, a new car takes the first empty room. `virtualcars` does this already.
- **What must differ is the name**, and it does: `<computer>/<car>`. A second car with the same
  name is refused while the first still talks. Built.
- **No chosen leader** (first the Orin, then the strongest laptop): if the leader's computer
  sleeps, everyone stops. This way anyone can leave.

| Still to do | Why |
|---|---|
| ✅ A single `virtualcar` joins room 101 by itself | 29 Dec, on this computer only: SHARE opens it to others |
| Each source listed in room 101, beside each car | so any car can attach to it |
| Try it on two laptops | **never done.** Some WiFi blocks the way cars find each other; then the others' addresses go in the car file (built) |

## 2. Which website do I open?

| You are | You open |
|---|---|
| at your laptop | your own Garage: it opens by itself |
| at the real car | the Orin's: <http://192.168.1.140:8780> |

Each computer serves its own page. **Every page lists every car** in the shared world.
Click one and you go to the page of the computer it runs on.

**Watch anybody's car. Change only your own**, unless its owner ticks SHARE.

## 3. Edit the car

`world:=road` meant "which world to drive in", and `cameras:=real` meant "use my own camera
instead of the pretend one". Nobody should have to know that. They become this:

| Dropdown | Choices |
|---|---|
| World | the campus · a road · a parking lot · the test track · a map we drove |
| Lidar | virtual · **real, on this computer** · a recording · off |
| Cameras | the same |
| GPS | virtual · perfect · a recording · off |
| IMU, wheels, radar | virtual · a recording · off |
| Who drives | section 5 |
| Controller | section 4 |

- Each dropdown lists the sources found, by name. They fill the car file's slots, which exist.
  What is new is the list, the page, and saving the file.
- **First version: APPLY restarts the car**, about 2 minutes. The GPS swaps live today; the
  others live inside the simulator, so live swaps come later.
- "A recording" is how a virtual car gets **all** the real sensors at once. It plays them
  without driving: the car can't turn left if the recording turned right.
- So the car can be restarted, the page can't be part of it. A small program, **the Garage**,
  starts and stops cars and serves the page.

**The real car:** the page shows its parts. Changing one needs the car parked, not armed and
restarted. It never takes a pretend sensor on the ground: the safety locks stay as they are.

## 4. Controllers: plug in anywhere, drive any car

`pixi run rc-pad` was a PlayStation pad pretending to be the remote (RC), to try the real
firmware's rules with no car. It becomes one choice in a list.

```text
 PS4 pad on Ben's laptop ──▶ room 101: "ben-mbp/pad is here" ──▶ ANY car can pick it
                                                                  red: Controller = ben-mbp/pad
```

A controller is a source like any other. **The car picks its controller**, not the other way
round. It is broadcast, as Ben asked, but
only the cars that chose it listen: one bump of a stick must not move every car in the room.

| Rule | |
|---|---|
| One controller, many virtual cars | yes |
| One controller, the real car | yes, and then **only** the real car |
| The controller goes quiet for 0.5 s | that car stops. The joystick's rule today |
| Priorities | as today: a person beats every program |

**The remote (RC) stays wired to the real car. Always.** Its receiver goes straight into the
motor board. It is the one way to stop the car when every computer has died, so no menu may
take it away.

| Can the real remote drive a virtual car? | |
|---|---|
| Can it be read? | yes: its sticks already come up the cable, on `/vehicle/rc` |
| The danger | those sticks move the real car too |
| So | only while the real car's motor power is off, or on stands with the hardware lead |

## 5. Who drives: a dropdown

| Driver | Today |
|---|---|
| A person, with the controller above | built |
| **A pattern**: speed up 5 s, hold 10 s, slow down 5 s | built (`aav_scripted`), no page for it |
| **A to B in a straight line**, by GPS and the other sensors | built (`aav_drive_to_point`) |
| **A to B by counting wheels and turns only** | small: the same driver, on the smooth position that never uses GPS |
| **The map**: plan a way, stop for things | built |
| **Lanes** | the planner can follow the lane map. Following only the camera's lines went on 19 Nov: it did worse |
| A round of the campus, again and again | built, in a terminal |

The same list on every car, virtual or real. The Test track runs any of them on the virtual
car first. **The real car unlocks a driver only after it passed there.**

## 6. What you see

```text
 ┌────────────────────────────────────────────────┐
 │ THE WORLD: what never moves (the map), where    │
 │ the car thinks it is, and where it is going     │
 ├───────────────────────┬────────────────────────┤
 │ ITS EYES: the cameras,│ THE LIDAR, live:        │
 │ boxes and names       │ new things in orange    │
 └───────────────────────┴────────────────────────┘
   CAR ▾ red    SENSORS ▾    CONTROLLER ▾    DRIVER ▾    ● REC    STOP
```

The 3D world, the lidar and the camera pictures are in the browser already, on separate pages.
To bring over from the desktop viewer: the boxes, the capsules, SEE & HEAR.

## 7. The Tests page: what, where, proof, who

The jobs in [From the bench to the road](../bench-to-road.md) become **one file**
(`docs/jobs.yaml`). The page and the document are both made from it, so they can't disagree.

| Column | Example |
|---|---|
| **Test** | B16: the real lidar and camera stop a virtual car |
| **Where** | Bench |
| **Run** | a button: it sets the dropdowns and starts |
| **Accomplished when** | 10 stops of 10 |
| **Proof** | the runs, their dates and their recordings (the results store, built) |
| **The code** | a link to the folder |
| **Left** | the real lidar has never been tried |
| **Who** | a name, or **I'LL TAKE IT**: opens a GitHub issue, already filled in |

A pass in the simulator never ticks the real car's box. That is the ladder's rule now.

**Onboarding is the same page:** a first visit walks you through watching, driving, breaking a
sensor, and taking a job.

## The order

Each step works by itself, and today's commands work until it does.

| # | Step | You get |
|---|---|---|
| 1 | ✅ **Run it again**: `virtualcar` finds an empty room, names itself, joins the world, opens the page | many cars, no numbers to learn |
| 2 | **The Garage**: every car on one page; start, stop and edit one, from the sources on this computer | dropdowns, not commands |
| 3 | **Its eyes in the browser**, and downloading a recording | the bench needs these first |
| 4 | **Who drives**: the dropdown, and patterns | the hall's tests with a button |
| 5 | **The Tests page** from one file | everyone sees what is left |
| 6 | **Sources from other computers**: controllers first, then cameras and lidars; virtual cars only | plug in and play |
| 7 | **The real car**: watching, then parts while parked, then controllers | with the hardware lead |

## Proof it works

| Check | Pass |
|---|---|
| `pixi run virtualcar` twice on one laptop | ✅ 29 Dec: each sees the other, both reach a goal, 3 runs of 3 |
| Three and four times | not tried yet |
| The same on two laptops | each page lists every car |
| Someone who has never seen it | a car driving with their own camera in 10 minutes, no help |
| Pull the controller's cable | that car stops within 1 s; the others drive on |
| Kill the Garage | the cars keep running, and still stop safely |

## Questions

**Answered: Ben took all three suggestions, 28 Dec.**

| # | Question | Answer |
|---|---|---|
| GQ1 | May others change your car? | no: watch only, until you tick SHARE |
| GQ2 | Before the drone's camera? | yes: the team needs steps 1 to 5 for the bench |
| GQ3 | May a controller on a laptop drive the real car over WiFi? | not until step 7, on stands first. Losing the WiFi is a hard stop |
