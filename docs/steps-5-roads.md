# Step by step 5: The roads

<!-- Made from docs/jobs.yaml by tools/gen_jobs.py: edit that, never this. -->

Watch real traffic, then ride along with it, then join it. **Only with permission, and a safety driver.**

What the boxes mean, the addresses and the rules: [Every step](every-step.md).

| Part | Jobs | It takes |
|---|---|---|
| [The roads](#part-r) | [R1](#r1) [R2](#r2) [R3](#r3) [R4](#r4) [R8](#r8) [R9](#r9) [R5](#r5) [R6](#r6) [R10](#r10) [R7](#r7) | permission for the route, a safety driver |

---

## The roads {#part-r}

**It takes:** permission for the route, a safety driver. **Leads it:** ________

### R1 · Drive a stretch by hand, 3 times or more {#r1}

> **We want to know:** Can we record a real street?

![The campus map we drive on. The recordings make it better](img/map-tiles-campus.jpg)

*Picture: The campus map we drive on. The recordings make it better*

**Time, people, things:** 1 h a stretch, **a person drives**

1. Permission for the route first. Two people in or beside the car
2. `pixi run record-drive --name <stretch>`. 3 times or more, both ways
3. Morning, evening, another day. Rain once
4. Write down what was odd: a delivery van, road works

| | |
|---|---|
| **It counts when** | no gaps |
| **It proves** | Real light, real people, real traffic, in a file we can use forever |
| **It does not prove** | Driving |
| **What can fool us** | Faces and number plates are in the pictures. The recordings stay with the team, never public |
| **More** | `pixi run record-drive --name <stretch>`; different days and light |
| **Name** | ________ |

### R2 · Make its map {#r2}

> **We want to know:** Is the map sharp enough to drive by?

![Closing a loop: how a long map stays straight](img/teach/slam-loop.svg)

*Picture: Closing a loop: how a long map stays straight*

**Time, people, things:** 2 h a stretch, a laptop

1. `pixi run map-area <stretch> bags/<...>`
2. Kerbs thin, poles round, one wall and not two
3. Lay it over the street map: does it sit on the road?

| | |
|---|---|
| **It counts when** | kerbs, walls and poles sharp |
| **It proves** | The street, without the traffic |
| **It does not prove** | What the paint means: R3 |
| **More** | `pixi run map-area` |
| **Name** | ________ |

### R3 · **Add the detail**: lanes, stop lines, signs, crossings {#r3}

> **We want to know:** Does the map know the rules of the road?

![A road drawn on a map. On a simulated drive](img/map-editor-browser.png)

*Picture: A road drawn on a map. On a simulated drive*

**Time, people, things:** 2 h a stretch, two people

1. `pixi run virtualcar`. In the Garage: **Edit a map**, pick the stretch
2. **Lane**: click along it, the way cars drive. A two-way street: tick *Both ways*, draw its middle
3. **Stop line**: click on the lane where cars must stop. Then the signs and the crossings
4. Your name, **Save as a new map**
5. **Somebody else** checks it, standing in the street with it, and puts their name on it

| | |
|---|---|
| **It counts when** | a second person has checked it |
| **It proves** | The car knows where it must stop, even when the paint is under snow |
| **It does not prove** | Changes: a new sign needs a new check. And the car reads lanes and stop lines only: a **sign** or a **crossing** drawn here does nothing yet |
| **Nobody has yet** | Nobody has driven on a map drawn in the browser yet, and its lanes don't go into the campus map yet. |
| **More** | [Labelling](labelling.md), then [Edit a map](map-editor.md#in-the-browser) in the Garage |
| **Name** | ________ |

### R4 · The camera's lanes against the map's {#r4}

> **We want to know:** Does the camera see the same lanes as the map?

![The lanes the camera finds](img/lane-finder.png)

*Picture: The lanes the camera finds*

**Time, people, things:** 2 h, a laptop

1. `pixi run play bags/<stretch>` and look at the lanes it finds
2. Mark on the map where they agree, and where the paint is gone

| | |
|---|---|
| **It counts when** | where they agree, and where the paint is gone |
| **It proves** | Where the camera can help, and where only the map can |
| **It does not prove** | Night, or snow |
| **More** | the recording, on a laptop |
| **Name** | ________ |

### R8 · **Watch real traffic, parked** {#r8}

> **We want to know:** Does it understand strangers, before it ever drives near them?

![Cars and people it found, in the simulator](img/release-0.4-things.jpg)

*Picture: Cars and people it found, in the simulator*

**Time, people, things:** 2 h, two people, a safe spot off the road

1. Park where it can see a crossing. Brake on, wheels chocked, **not armed**
2. Record 1 hour. One person counts by hand: cars, people, bicycles
3. At home, play it back and count what the car saw. Compare
4. Look hardest at the ones it **missed**. What did they have in common?

| | |
|---|---|
| **It counts when** | for 100 real cars, people and bicycles: how many seen, named right, and with the right speed |
| **It proves** | Its eyes on real life, with no risk |
| **It does not prove** | What it would **do** about them: R9 |
| **What can fool us** | Counting only what it found. The misses are the point |
| **Nobody has yet** | Nothing here has been tried. |
| **More** | the car beside the road, brake on, recording; count what it saw |
| **Name** | ________ |

### R9 · **A person drives, the computer says what it would do** {#r9}

> **We want to know:** Would it have made the right choice?

![The computer's plan on the map, in the simulator](img/nav-view.png)

*Picture: The computer's plan on the map, in the simulator*

**Time, people, things:** 2 h a stretch, a person driving

1. The remote on **manual** (CH6 high): the motor board then ignores the computer. **Not the joystick**: let go of that, and the computer drives
2. Prove it first, wheels in the air: the computer has a goal, and the wheels do only what the remote says
3. On the road: give it the goal, and drive there yourself with the remote
4. Record. At home, find each moment it wanted to go and you stopped, or the other way round
5. Sort them: it was right, you were right, or both fine

| | |
|---|---|
| **It counts when** | every place where the two differ, looked at by two people |
| **It proves** | Its judgement, in real traffic, with a person in charge |
| **It does not prove** | What happens when people react to **it** |
| **What can fool us** | Its plans look worse than they are: the car never follows them, so each starts in the wrong place |
| **Nobody has yet** | Nothing here has been tried. The computer may give up its goal when the car doesn't follow: find that out on the bench. |
| **More** | the remote drives, on manual; the computer has the same goal, and is recorded but never obeyed |
| **Name** | ________ |

### R5 · Drive it on the virtual car, on that map {#r5}

> **We want to know:** Has it done this street 100 times before it goes?

![The campus in the simulator](img/ravensim-campus-after.png)

*Picture: The campus in the simulator*

**Time, people, things:** 2 h, a laptop

1. `pixi run twin-world <map>`, then drive that world with the virtual car
2. Add people (`pixi run crowd`), a parked car, a car coming
3. Put R8's and R9's worst moments in. 5 out of 5

| | |
|---|---|
| **It counts when** | 5 of 5, with people crossing |
| **It proves** | The plan for this street works |
| **It does not prove** | That the street will do as we planned |
| **More** | [the twin](labelling.md#the-twin-todo-253) |
| **Name** | ________ |

### R6 · Drive it for real, a safety driver in the seat {#r6}

> **We want to know:** Does it do it, safely, among people?

**Time, people, things:** half a day a stretch. **Only with permission, and everything above passed**

1. Early on a Sunday first. A person with a radio walks **beside** the road, well to the side, never in front
2. Slower than anyone walks: 0.5 m/s. The safety driver's foot over the brake
3. Every time they had to act: stop, write it down, find out why before going on
4. **Nobody steps out to test it.** Real people will be there anyway. The safety driver acts first
5. 5 clean runs before a busier hour

| | |
|---|---|
| **It counts when** | it stops for people and signs; nobody has to grab the stick |
| **It proves** | It works, here, at this speed, in this weather |
| **It does not prove** | Anywhere else, or faster |
| **📷 Take this photo** | film the whole run. This is April |
| **More** | the map: click where to go |
| **Name** | ________ |

### R10 · **With real traffic**, a step at a time {#r10}

> **We want to know:** How busy can it be before it needs help?

**Time, people, things:** many short sessions

1. People walking, no cars. Then one parked car. Then one car following slowly. Then a normal hour
2. After each: what was the closest anybody came? Was it our choice or luck?
3. Any grab of the stick: back one step

| | |
|---|---|
| **It counts when** | 5 runs at each step with no hand on the stick |
| **It proves** | Our honest limit: "this busy, and no busier" |
| **It does not prove** | That it can do a city street |
| **What can fool us** | A quiet day feels like success. Write down **how busy** it was |
| **Nobody has yet** | Not before the university agrees, in writing. |
| **📷 Take this photo** | how busy it was |
| **More** | R6 at busier hours; one new thing each time |
| **Name** | ________ |

### R7 · Join two stretches {#r7}

> **We want to know:** Can two good streets make one trip?

**Time, people, things:** 2 h

1. The virtual car first, across the join. Then the real one, slowly
2. Watch its place on the map at the join: does it jump?

| | |
|---|---|
| **It counts when** | no jump where they meet |
| **It proves** | The way to the whole campus: one stretch at a time |
| **It does not prove** | The next stretch |
| **📷 Take this photo** | the join, with the car on it |
| **More** | R5, then R6 |
| **Name** | ________ |
