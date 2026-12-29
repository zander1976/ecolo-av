# Step by step 3: The hall

<!-- Made from docs/jobs.yaml by tools/gen_jobs.py: edit that, never this. -->

How does this car move, and does it know where it is with no GPS? **Nobody stands in front of a moving car: we use a dummy.**

What the boxes mean, the addresses and the rules: [Every step](every-step.md).

| Part | Jobs | It takes |
|---|---|---|
| [The hall](#part-h) | [H1](#h1) [H2](#h2) [H3](#h3) [H4](#h4) [H14](#h14) [H15](#h15) [H16](#h16) [H17](#h17) [H18](#h18) [H19](#h19) [H5](#h5) [H6](#h6) [H7](#h7) [H8](#h8) [H9](#h9) [H10](#h10) [H11](#h11) [H21](#h21) [H12](#h12) [H13](#h13) [H20](#h20) | the car, a spotter at each end, a person on the e-stop |

---

## The hall {#part-h}

**It takes:** the car, a spotter at each end, a person on the e-stop. **Leads it:** ________

### H1 · **Map it, pushed by hand** {#h1}

> **We want to know:** Can we record a hall well enough to make a map?

**Time, people, things:** 1 h, three people, 8 or more boxes

1. Boxes along both walls, **uneven** gaps. In a plain hall the lidar can't tell how far along it is
2. The motor off. Push the car. `pixi run record-drive --name hall`
3. Down and back, 3 times. People may walk about, but in different spots each time
4. Read `summary.md`: no gaps

| | |
|---|---|
| **It counts when** | no gaps in the recording |
| **It proves** | The raw material for a map |
| **It does not prove** | The map is good: H2 |
| **What can fool us** | Pushed too fast, or a person walking right beside it all the way: they end up in the map |
| **📷 Take this photo** | the hall with its boxes, and the car being pushed |
| **More** | boxes along both walls, uneven gaps; `pixi run record-drive --name hall`, down and back, 3 times |
| **Name** | ________ |

### H2 · **Make the map**, on a laptop {#h2}

> **We want to know:** Is the map the same as the hall?

![A map made from one drive, in the simulator](img/map-drive-lot.png)

*Picture: A map made from one drive, in the simulator*

**Time, people, things:** 1 h, on a laptop

1. `pixi install -e slam` once, then `pixi run map-drive bags/<it>`
2. Open it: both walls straight? One wall, not two? Every box there?
3. Measure the hall's width with a tape, and on the map

| | |
|---|---|
| **It counts when** | both walls and every box, sharp |
| **It proves** | A map we can find ourselves on |
| **It does not prove** | That it stays true tomorrow: H3 |
| **What can fool us** | A **double wall** means it got lost halfway. A bent hall means the turns were wrong |
| **More** | the page's BAKE, or `pixi run map-drive bags/<name>` |
| **Name** | ________ |

### H3 · **Map it again** another day {#h3}

> **We want to know:** What was only there that day?

![Many drives: what only one saw is taken out](img/teach/multi-drive.svg)

*Picture: Many drives: what only one saw is taken out*

**Time, people, things:** 2 h, another day

1. Record again (H1). Move some boxes first, and write down which
2. `pixi run map-area hall bags/<day 1> bags/<day 2>`
3. The moved boxes should be gone; the walls should stay

| | |
|---|---|
| **It counts when** | what moved between the days is left out |
| **It proves** | The map keeps what stays, and drops what moves |
| **It does not prove** | Slow changes: a door that is always open, then closed |
| **More** | the same |
| **Name** | ________ |

### H4 · **Where am I?** {#h4}

> **We want to know:** Indoors, with no GPS: where am I, to how many centimetres?

![How NDT fits the lidar's points to the map](img/learn-ndt.png)

*Picture: How NDT fits the lidar's points to the map*

**Time, people, things:** 1 h, two people, tape

1. 5 tape marks, their places measured from the start
2. The car on the map's first mark. Page: **Places, Hall, USE THIS PLACE'S MAPS**. It starts again: a minute
3. Every row of **The car's maps** green, then NDT TRACKING. A red row: stop, it is on another map
4. Push the car to each mark. Write the tape's number and the page's number
5. The furthest apart is your answer. Not the average

| | |
|---|---|
| **It counts when** | within 0.5 m, with no GPS |
| **It proves** | How close to a wall we may drive |
| **It does not prove** | The same while it drives itself, or with a crowd around it |
| **What can fool us** | It can be wrong by exactly one door, and look sure: H18 |
| **More** | tape marks; push the car to each |
| **Name** | ________ |

### H14 · **Counting wheels only** (dead reckoning): how far off after 10 m? {#h14}

> **We want to know:** If everything else fails, how long can it trust its wheels?

![How the wheels, the IMU and the rest are mixed](img/ekf.svg)

*Picture: How the wheels, the IMU and the rest are mixed*

**Time, people, things:** 1 h, two people, a 10 m tape

1. On the start mark, on the Orin: `~/aav-jazzy/aav.sh ros2 topic echo --once /localization/odom/local --field pose.pose.position`
2. Push it exactly 10 m, straight. Read it again. Take one from the other
3. 3 times down, 3 times back. Then 20 m
4. Or record it all: stand 10 s on each mark, write the marks in a file, and `pixi run measure where bags/<it> --marks marks.csv --turn heading` does the sums ([the file](every-step.md#let-the-computer-do-the-sums))
5. Too short every time by the same amount? The wheel's size is wrong (M2). Different every time? Slip, or lost counts

| | |
|---|---|
| **It counts when** | how many cm off per 10 m, straight, 3 times each way |
| **It proves** | The error **per metre**: it only ever grows |
| **It does not prove** | Turning: that is much worse: H15 |
| **What can fool us** | Ending on the right metre but 30 cm to the side. Write down sideways too |
| **More** | push the car along a tape; read `/localization/odom/local`, or record and `pixi run measure where` |
| **Name** | ________ |

### H15 · **Dead reckoning with turns** {#h15}

> **We want to know:** How quickly do turns spoil it?

**Time, people, things:** 1 h, a wide place

1. Mark the start with an L of tape, so the car comes back to the same spot **and** direction
2. Read `/localization/odom/local`. Push one loop. Read it again: it should be the same
3. Three loops. Then three the other way

| | |
|---|---|
| **It counts when** | how far from the start it thinks it is, after one loop and after three |
| **It proves** | The gyro's and steering's part of the error |
| **It does not prove** | A fast turn, with the tyres slipping |
| **What can fool us** | Left and right errors can cancel. **Always do both ways** |
| **📷 Take this photo** | the L of tape, and where the car really came back to |
| **More** | a loop that ends exactly where it began |
| **Name** | ________ |

### H16 · **The lidar's map in a plain hall**: does it slide? {#h16}

> **We want to know:** Where does matching to a map stop working?

![NDT pulled to a wrong answer, in the simulator](img/ndt-ghost.png)

*Picture: NDT pulled to a wrong answer, in the simulator*

**Time, people, things:** 1 h

1. The map was made with boxes. Take them all out of the hall
2. Push to each mark. Write the tape's, NDT's and the wheels' number
3. Read NDT's score at each. Did it drop?

| | |
|---|---|
| **It counts when** | how far wrong it was along the hall, and whether it **said so** |
| **It proves** | Why we need two ways of knowing: across the hall NDT is exact, **along** it, it may guess |
| **It does not prove** | That it fails in every hall: doors and pillars help |
| **What can fool us** | Its sideways number stays perfect, so it looks fine |
| **More** | H4 again with the boxes taken away |
| **Name** | ________ |

### H17 · **The furniture moved**: does the map still work? {#h17}

> **We want to know:** How much may change before the map lies?

![A good-looking match in the wrong place](img/teach/ndt-wrong-place.svg)

*Picture: A good-looking match in the wrong place*

**Time, people, things:** 1 h

1. Move a quarter of the boxes. Push to the marks. Then half. Then all
2. Three people stand round the car. Then walk with it
3. Write down where it first went wrong, and what it said

| | |
|---|---|
| **It counts when** | still within 0.5 m, or it says LOST. Never sure and wrong |
| **It proves** | How often we must map a place again |
| **It does not prove** | Snow, leaves and parked cars: P1 on different days |
| **What can fool us** | **A false match.** It finds a place that looks like the right one |
| **More** | H4 again, with half the boxes moved 1 m |
| **Name** | ________ |

### H18 · **Start it in the wrong place** {#h18}

> **We want to know:** Does it know when it is wrong?

**Time, people, things:** 45 min

1. The car on mark 3. Page: **USE THIS PLACE'S MAPS**, with mark 1's x and y typed in
2. Try to drive: the page must refuse
3. 1 m wrong, 3 m, 10 m, and facing backwards

| | |
|---|---|
| **It counts when** | it says LOST, or finds the right place. It must not move |
| **It proves** | How close our first guess has to be |
| **It does not prove** | Getting lost slowly while driving |
| **What can fool us** | A hall looks the same both ways round |
| **📷 Take this photo** | the page saying LOST |
| **More** | tell it "you are at mark 1" while it stands at mark 3 |
| **Name** | ________ |

### H19 · **GPS indoors**: prove we can't use it {#h19}

> **We want to know:** What does the GPS do to us when it has no sky?

**Time, people, things:** 30 min

1. Start with the GPS **on**. Page: what does it say?
2. Does the car's place on the map jump? Does a program refuse to drive?
3. Push it out of the door. How long until it has a fix? How far off is the first one?
4. Push it back in. How long does it keep an old fix?

| | |
|---|---|
| **It counts when** | it says "no fix", and the car doesn't believe it |
| **It proves** | When to ignore it: doors, bridges, tall buildings |
| **It does not prove** | That it is a bad sensor. Outside it is the only one that never drifts |
| **What can fool us** | **The first minute after a door** is the worst: a fix that is there, and wrong |
| **📷 Take this photo** | the page with no fix, in the hall |
| **More** | the GPS on, in the hall; watch what it says |
| **Name** | ________ |

### H5 · First metres, by joystick {#h5}

> **We want to know:** Do the first real metres go as the bench said?

**Time, people, things:** 1 h, all five people. **The first time on the ground**

1. Every row of the [first-drive checklist](first-drive-checklist.md) signed. Speed limit 0.3 m/s
2. The safety driver in the seat, the e-stop person walking beside it
3. Forward 2 m by joystick, let go. It stops
4. The wireless stop while it rolls. Measure how far it went
5. 10 m straight. Does it pull to one side?

| | |
|---|---|
| **It counts when** | goes, turns and stops as asked |
| **It proves** | The car obeys on the ground |
| **It does not prove** | Anything it does by itself |
| **What can fool us** | Free wheels stopped at once. **181 kg does not.** Leave 3 m |
| **📷 Take this photo** | the first metre. Film it: April needs it |
| **More** | [Car day A10](car-day.md#a10-the-ground-at-walking-pace) |
| **Name** | ________ |

### H6 · **Speeding up** {#h6}

> **We want to know:** Ask for speed: how hard and how late does it come?

![What "how hard, how late" looks like](img/vehicle-model-steps.png)

*Picture: What "how hard, how late" looks like*

**Time, people, things:** with H7 to H9: 1 h, a spotter at each end

1. Tape the free length of the hall
2. The car's page, **Tests, Hall**, *The hall's speed tests*: **START**. Type the length you taped
3. It asks before each pass, and nothing moves until you press. Down and back count as two
4. Keep that page open: closed, or its WiFi gone for 2 seconds, and the car stops
5. Read *The report* under it: only the lines marked **trusted**

| | |
|---|---|
| **It counts when** | how hard, how late |
| **It proves** | Two numbers: the pull, and the delay before it |
| **It does not prove** | Uphill, or a low battery |
| **What can fool us** | Down the hall and back differ? The floor slopes |
| **More** | the car's page, **Tests, Hall**: up to 1 m/s |
| **Name** | ________ |

### H7 · **Coasting** {#h7}

> **We want to know:** Let go of everything: how far does it roll?

![Speeding up and slowing down, as curves](img/vehicle-model-steps.png)

*Picture: Speeding up and slowing down, as curves*

**Time, people, things:** in H6's run

1. The same command. It speeds up, then asks for nothing

| | |
|---|---|
| **It counts when** | how fast it slows by itself |
| **It proves** | The car's own drag, and how early it must let go |
| **It does not prove** | The brakes |
| **What can fool us** | A soft tyre. Write the pressures down |
| **More** | the same run |
| **Name** | ________ |

### H8 · **Braking** {#h8}

> **We want to know:** **From "stop" to standing still: how many metres?**

![A straight test in the simulator](img/proving-ground-straight-live.png)

*Picture: A straight test in the simulator*

**Time, people, things:** in H6's run

1. The same command. Then measure one stop with a tape, from the mark where it was told
2. At 0.3, 0.5 and 1.0 m/s
3. Write the worst one on the wall. Every later distance is built on it

| | |
|---|---|
| **It counts when** | **the stopping distance** |
| **It proves** | How far ahead the car must look |
| **It does not prove** | Wet ground, or a hill: P5 |
| **What can fool us** | The computer's delay counts too. Measure from the **button**, not from the brake |
| **More** | the same run |
| **Name** | ________ |

### H9 · **Steering** on the ground {#h9}

> **We want to know:** How late do the wheels turn with the car's weight on them?

**Time, people, things:** in H6's run

1. The same command. Compare with B24, wheels in the air

| | |
|---|---|
| **It counts when** | how late the wheels turn |
| **It proves** | How early to start a turn |
| **It does not prove** | Turning while going fast |
| **📷 Take this photo** | the front tyres at full turn, on the ground |
| **More** | the same run |
| **Name** | ________ |

### H10 · All of it again, a person aboard {#h10}

> **We want to know:** How much does a person aboard change?

**Time, people, things:** 1 h

1. H6 to H9 again with the driver in the seat. Weigh them (they may say no: use sandbags)
2. Put both tables side by side. What changed most?

| | |
|---|---|
| **It counts when** | the heavier car's numbers |
| **It proves** | One set of numbers isn't enough: which to use when |
| **It does not prove** | A full load |
| **📷 Take this photo** | the driver in the seat |
| **More** | the same |
| **Name** | ________ |

### H11 · **It drives the hall itself**, 0.3 m/s {#h11}

> **We want to know:** Does it do it **by itself**, on the ground?

![The same test in the simulator](img/proving-ground-straight-live.png)

*Picture: The same test in the simulator*

**Time, people, things:** 1 h, a person on the joystick, one on the e-stop

1. The hall empty: 8 m, and 3 m more. **Nobody** in it
2. Page: hold **STRAIGHT**, 0.3 m/s. Let go: it stops
3. 5 times. Did anyone have to touch the joystick? Then that one doesn't count
4. Then **SPEED UP, HOLD, SLOW DOWN**

| | |
|---|---|
| **It counts when** | 5 of 5, nobody touches the joystick |
| **It proves** | It knows where it is and steers by it |
| **It does not prove** | That it copes with anything in the way: H21, then H12 |
| **More** | the page's STRAIGHT, held |
| **Name** | ________ |

### H21 · **A virtual person** runs out in front of the real car {#h21}

> **We want to know:** Do the real brakes and the real decision work, with nobody there to hurt?

![A painted obstacle: real car, pretend thing](img/rung5-painted.svg)

*Picture: A painted obstacle: real car, pretend thing*

**Time, people, things:** 1 h, a person on the joystick, one on the e-stop

1. The hall empty. The car drives at 0.3 m/s
2. From a laptop: `pixi run ghost ahead 5`. It stops? Measure the gap
3. `pixi run ghost off`: it goes on
4. Closer: 4 m, 3 m, 2 m. Where does it run out of room? **That is the number we want**

| | |
|---|---|
| **It counts when** | it stops 0 to 2 m before the person who isn't there, 10 times out of 10 |
| **It proves** | The decision, the brakes and the delay, together |
| **It does not prove** | That the lidar would have **seen** a real person: H12 |
| **What can fool us** | A pretend person never surprises the sensors |
| **Nobody has yet** | Tried in the simulator only. |
| **More** | start with `ghost:=true`, then `pixi run ghost ahead 5` while it drives ([how](ghost-obstacles.md)) |
| **Name** | ________ |

### H12 · **A dummy** crosses in front. Never a person {#h12}

> **We want to know:** Real eyes and real brakes together: does it stop in time?

**Time, people, things:** 1 h, all five people. After H21 passes

1. A cardboard person, 1.7 m, on a skateboard. A rope to each side. The puller stands **5 m to the side**, not in front
2. The car at 0.3 m/s. Pull it across, 5 m ahead. Then 4 m, then 3 m
3. Fast, slow, stopped in the middle. Then a small one, 1 m high
4. Write for each: how far away it was seen, and the gap left

| | |
|---|---|
| **It counts when** | it stops, 10 times out of 10, and never touches it |
| **It proves** | See, decide and brake: the whole chain, on the ground |
| **It does not prove** | A real person's clothes, or somebody who stops and turns back |
| **What can fool us** | Cardboard is easy to see. Put a **black coat** on it and do it again |
| **📷 Take this photo** | the dummy, its rope, and where the puller stands |
| **More** | a cardboard figure on a rope, pulled across by somebody well to the side |
| **Name** | ________ |

### H13 · The Orin and the network again, moving {#h13}

> **We want to know:** Does moving make the computers or the network worse?

**Time, people, things:** in H11's runs

1. B3 and B4 again, while it drives
2. Walk the laptop to the end of the hall: does the page lag?

| | |
|---|---|
| **It counts when** | still under half |
| **It proves** | The numbers when it matters |
| **It does not prove** | Outside: P7 |
| **📷 Take this photo** | the laptop at the far end of the hall |
| **More** | B3 and B4 |
| **Name** | ________ |

### H20 · **The hall's answer**: which way of knowing is best here? {#h20}

> **We want to know:** What do we trust, and when?

**Time, people, things:** 1 h, at a desk

1. The same 5 marks, every way: wheels only, lidar's map, both, GPS. A recording? `pixi run measure where bags/<it> --marks marks.csv` ([how](every-step.md#let-the-computer-do-the-sums))
2. The worst number of each, not the average
3. Write the rule: "In a hall we use ..., because ..."

| | |
|---|---|
| **It counts when** | a number in every box, and one sentence: what do we use in a hall? |
| **It proves** | A decision with a reason |
| **It does not prove** | That it holds outside: P13 |
| **📷 Take this photo** | the finished table |
| **More** | `pixi run measure where` on each recording, then fill in [the table](every-step.md#which-way-of-knowing-where-we-are) from H4, H14 to H19 |
| **Name** | ________ |

---

All of it passed? Next: [The parking lot](steps-4-lot.md).
