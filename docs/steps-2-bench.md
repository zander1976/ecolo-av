# Step by step 2: The bench

<!-- Made from docs/jobs.yaml by tools/gen_jobs.py: edit that, never this. -->

The car on stands. Is each sensor right? Does every stop work? **Nobody leaves the bench until all of it passes.**

What the boxes mean, the addresses and the rules: [Every step](every-step.md).

| Part | Jobs | It takes |
|---|---|---|
| [The sensors, one at a time](#part-1a) | [B6](#b6) [B7](#b7) [B8](#b8) [B37](#b37) [B9](#b9) [B39](#b39) [B10](#b10) [B11](#b11) [B12](#b12) [B13](#b13) [B14](#b14) | that one sensor; nothing moves |
| [The real lidar on a virtual car](#part-1b) | [B15](#b15) [B16](#b16) [B17](#b17) [B18](#b18) [B40](#b40) | the lidar and a laptop; nothing moves |
| [The actuators, on stands](#part-1c) | [B19](#b19) [B20](#b20) [B21](#b21) [B22](#b22) [B23](#b23) [B24](#b24) | the hardware lead; wheels in the air |
| [Who drives](#part-1d) | [B25](#b25) [B26](#b26) [B27](#b27) | the hardware lead; wheels in the air |
| [The stops, and everything that can fail](#part-1e) | [B28](#b28) [B29](#b29) [B30](#b30) [B31](#b31) [B32](#b32) [B33](#b33) [B34](#b34) [B35](#b35) | the hardware lead, and a person on the e-stop |
| [The whole car, going nowhere](#part-1f) | [B36](#b36) | the hardware lead; two parts we do not have yet |

---

## The sensors, one at a time {#part-1a}

**It takes:** that one sensor; nothing moves. **Leads it:** ________

### B6 · **Lidar: map the lab** {#b6}

> **We want to know:** Can the lidar learn an empty room, so anything new stands out?

![Things the lidar found that are not in the map. In the simulator](img/release-0.4-things.jpg)

*Picture: Things the lidar found that are not in the map. In the simulator*

**Time, people, things:** 1 h, two people

1. The car (or the lidar on a table) stays still. Page: **Places, Lab**
2. Everyone out of sight. **RECORD** 30 s. Do it 3 times
3. **BAKE**: it says how many cubes are "still". Hundreds is good
4. Watch the empty room for one full minute. Then walk in: one orange shape, where you are

| | |
|---|---|
| **It counts when** | an empty room shows **nothing new** for a minute |
| **It proves** | The car can tell "the wall" from "somebody" |
| **It does not prove** | Anything while the car **moves**: H1 |
| **What can fool us** | A person standing still during the recording is baked **into the wall**, and is then invisible. Move, or leave |
| **More** | [card 2](team-tasks.md#2-lidar-bakes-the-lab): 3 passes, then BAKE |
| **Name** | ________ |

### B7 · **Lidar: the cubes** {#b7}

> **We want to know:** Does its memory of the room stay true?

![The lidar's cubes on a screen](img/debug-hud-seeing.png)

*Picture: The lidar's cubes on a screen*

**Time, people, things:** 45 min

1. **SHOW VOXEL MAP**. Small cubes near, big ones far
2. Look at a wall for a minute: does it flicker?
3. Walk through. Count how long your trail stays
4. Put a box down. Take it away. Is it gone within 3 s?

| | |
|---|---|
| **It counts when** | walls stay put; a person clears within 3 s of leaving |
| **It proves** | The map the planner drives by forgets people and keeps walls |
| **It does not prove** | That the planner uses it on the car: it is **off** until this passes |
| **What can fool us** | Glass and shiny floors make holes and ghosts |
| **More** | the same page: SHOW VOXEL MAP, small and big cubes |
| **Name** | ________ |

### B8 · **Lidar: walk round the car** {#b8}

> **We want to know:** Are its distances right, and where is it blind?

**Time, people, things:** 1 h, two people, a tape

1. Tape marks at 2, 5 and 10 m: ahead, behind, left and right
2. Stand on each. Write what the page says
3. Now crouch, close to the car. Walk round it and mark where you **disappear**
4. Put a 20 cm box there. Can it see that?

| | |
|---|---|
| **It counts when** | within 0.2 m; the blind spots drawn on paper |
| **It proves** | A number for "how exact", and a drawing of the blind spots |
| **It does not prove** | Moving things, or outside in the sun |
| **What can fool us** | **A small child close to the car can be in the blind spot.** That drawing goes on the wall |
| **📷 Take this photo** | the blind spots, drawn in tape on the floor, from above |
| **More** | tape marks at 2, 5 and 10 m, every side |
| **Name** | ________ |

### B37 · Lidar: the things that trick it {#b37}

> **We want to know:** What can stand in front of us and not be seen?

**Time, people, things:** 1 h, two people

1. Each thing at 3 m, then 6 m, straight ahead. Look at **Eyes**
2. Write: seen? right distance? what shape?
3. A glass door: does it see **you** behind it?
4. Spray a little water in the air in front of it (never on it): what does rain look like?

| | |
|---|---|
| **It counts when** | a table: seen, half seen or not seen, for each |
| **It proves** | The lidar's weak spots, by name |
| **It does not prove** | That the camera or radar covers them: try the bad ones again in B10 and B11 |
| **What can fool us** | Thin things show up only when a beam happens to hit them: **move them a little and look again** |
| **📷 Take this photo** | each thing that tricked it, in front of the lidar |
| **More** | glass, a mirror, black cloth, a chair's legs, a chain, a kerb: one at a time, at 3 m |
| **Name** | ________ |

### B9 · **Cameras on the car** {#b9}

> **We want to know:** Do the car's own cameras know a person and a sign?

![The Eyes tab, on a virtual car](img/eyes.png)

*Picture: The Eyes tab, on a virtual car*

**Time, people, things:** 1 h, two people

1. After S11 and S17. Page, **Eyes**
2. Walk at 3, 5, 10 and 15 m, in front of each camera. 10 looks at each
3. A printed stop sign, the same
4. Lights off. Then into the sun or a bright window

| | |
|---|---|
| **It counts when** | person and stop sign named, both cameras |
| **It proves** | How far each camera can be trusted, in good and bad light |
| **It does not prove** | How far away they are: only the lidar knows |
| **What can fool us** | A camera facing low sun sees nothing, and says nothing. Note the time of day |
| **More** | [card 15](team-tasks.md#15-the-cars-cameras) |
| **Name** | ________ |

### B39 · False alarms: nobody there for ten minutes {#b39}

> **We want to know:** How often would the car stop for nothing?

**Time, people, things:** 45 min

1. Everybody out. Page: **REC**, 10 minutes
2. On a laptop: `pixi run play bags/<it>`, watch **Eyes**, count each wrong thing
3. What was it? A coat? A reflection? A poster? Photograph it

| | |
|---|---|
| **It counts when** | every "person" and every "thing" that wasn't there, counted |
| **It proves** | How much we can believe "there is a person" |
| **It does not prove** | Misses, the more dangerous mistake: B8, B9 |
| **What can fool us** | Making it quieter also makes it miss more. **Always change both numbers together, and test both** |
| **📷 Take this photo** | every false alarm: what was really there |
| **More** | record 10 minutes of an empty room, everything on; then `pixi run play` it and count |
| **Name** | ________ |

### B10 · **Lidar and camera together** {#b10}

> **We want to know:** Do two sensors agree it is one person, in one place?

![One thing, a name and a distance. In the simulator](img/release-0.4-things.jpg)

*Picture: One thing, a name and a distance. In the simulator*

**Time, people, things:** 1 h, two people

1. Lidar and camera pointing the same way
2. Walk across at 3 m, then 6 m. Page: **one** shape, with the word *person* **and** a distance
3. Two people, crossing. Does it swap their names?
4. One hides behind the other. One leaves

| | |
|---|---|
| **It counts when** | one thing, with a name **and** a distance |
| **It proves** | "A person, 4 m ahead": what the car needs to decide with |
| **It does not prove** | That it reacts: B16 |
| **What can fool us** | The camera's name can land on the post behind you, if S17 or M3 is off |
| **More** | `pixi run lab-mac camera:=1`; walk past |
| **Name** | ________ |

### B11 · **Radar** {#b11}

> **We want to know:** What does radar add?

**Time, people, things:** 45 min

1. Walk towards it from 8 m, then away. Compare the distance with the tape
2. Do it in the dark. Do it behind a sheet of cardboard
3. Stand still for a minute: does it lose you?

| | |
|---|---|
| **It counts when** | points at your distance, 10 a second |
| **It proves** | Eyes that work when the camera's don't |
| **It does not prove** | What the thing **is**, or its exact shape |
| **What can fool us** | It is best at **moving** things and at metal. A person standing still can fade |
| **📷 Take this photo** | the person walking up to the radar, and the page beside it |
| **More** | the page's Car tab; walk towards it |
| **Name** | ________ |

### B12 · **GPS** {#b12}

> **We want to know:** How far does it wander when it isn't moving?

![The GPS receiver is on the ceiling panel](img/car/ceiling-panel.jpg)

*Picture: The GPS receiver is on the ceiling panel*

**Time, people, things:** 1 h, **outside**

1. In the open, still, 10 minutes: record `/sensors/gps/fix`
2. Beside a tall building, the same
3. Under trees, the same. Then walk round the lot
4. Write the spread of each: how far apart its furthest two points are

| | |
|---|---|
| **It counts when** | how far it wanders in 10 minutes |
| **It proves** | How much to believe it, and **where not to** |
| **It does not prove** | Whether it is off by the same amount all day: go back another day, to the same mark |
| **What can fool us** | It can sit still and be 5 m wrong, **very calmly**. Steady is not right |
| **More** | outside, still, then walking: [card 3](team-tasks.md#3-gps-walk-outside) |
| **Name** | ________ |

### B13 · **IMU** {#b13}

> **We want to know:** How fast does it lose its sense of direction?

![Our IMU's noise, measured for two hours (Betsi, December)](img/imu-allan-still-2h.png)

*Picture: Our IMU's noise, measured for two hours (Betsi, December)*

**Time, people, things:** 15 min of quiet

1. Page: **Places, Lab, IMU STANDING STILL**. 10 minutes. Nobody touches anything
2. Read the verdict: *same*, *noisier* or *quieter*
3. Again with every fan and motor driver switched on

| | |
|---|---|
| **It counts when** | "same" as Betsi's measurement |
| **It proves** | The gyro's drift: how long the car can trust a turn without help |
| **It does not prove** | Drift while driving, warm, on a rough road |
| **What can fool us** | A door slamming. A loose mount looks like a bad sensor |
| **More** | [card 4](team-tasks.md#4-imu-on-our-stack): still for 10 minutes |
| **Name** | ________ |

### B14 · **Wheel sensors** {#b14}

> **We want to know:** Is one turn of the wheel one turn in the computer?

**Time, people, things:** 45 min, two people

1. Chalk on the tyre. Turn it exactly 10 times forward, by hand
2. `ros2 topic echo --once /vehicle/odom` before and after: 10 x the wheel's circumference?
3. The other wheel. Then backwards: does the number go **down**?

| | |
|---|---|
| **It counts when** | 10 turns counted, the right wheel, the right way |
| **It proves** | The wheel's size and count are right |
| **It does not prove** | Metres on the ground, with weight and slip: H14 |
| **What can fool us** | These sensors may not know **backwards** from forwards. Write down what they say |
| **📷 Take this photo** | the chalk mark on the tyre |
| **More** | turn each wheel by hand, 10 turns |
| **Name** | ________ |

---

## The real lidar on a virtual car {#part-1b}

**It takes:** the lidar and a laptop; nothing moves. **Leads it:** ________

### B15 · The lidar alone {#b15}

> **We want to know:** Does a real thing in front of the real lidar stop a car?

![The lidar, on the car](img/car/roof-lidar-antennas.jpg)

*Picture: The lidar, on the car*

**Time, people, things:** 1 h, two people

1. The lidar on a table or the car, **nothing can move**: every command ends in the simulator
2. The Garage: the world *a road*, **Lidar**: *REAL*. Apply
3. Drive it with **The map**. Step 3 m in front of the lidar
4. Step away. It goes on. 10 times

| | |
|---|---|
| **It counts when** | the virtual car stops |
| **It proves** | Real eyes, real decision, no danger |
| **It does not prove** | That the real car stops in that distance |
| **What can fool us** | You move along with the car: it creeps up to you. That is the set-up, not a fault |
| **Nobody has yet** | The real lidar has never been tried on it. |
| **More** | `pixi run virtualcar world:=road lidar:=real`; step in front |
| **Name** | ________ |

### B16 · Lidar and camera {#b16}

> **We want to know:** Does it stop for a **person**, by name, every time?

![What the car thinks it sees](img/eyes.png)

*Picture: What the car thinks it sees*

**Time, people, things:** 1 h, two people

1. The Garage: **Cameras** and **Lidar** both *REAL*. Apply
2. Step in, step out: 10 times. Slow, fast, from the left, from the right
3. Write each: stopped? called you a person? how far away?

| | |
|---|---|
| **It counts when** | 10 stops of 10, for "person" |
| **It proves** | The whole chain: see, name, decide, stop |
| **It does not prove** | The brakes, or the car's real speed |
| **What can fool us** | 9 of 10 is a **fail**. Find out what was different about the tenth |
| **Nobody has yet** | The camera half has been tried, with a laptop camera; the lidar half never. |
| **More** | `pixi run real-sensors` ([how](real-sensors.md)) |
| **Name** | ________ |

### B17 · A stop sign in your hand {#b17}

> **We want to know:** Does it obey a sign?

![A stop sign on the road. In the simulator](img/sim-road-stop-sign.png)

*Picture: A stop sign on the road. In the simulator*

**Time, people, things:** 30 min

1. As B16, a printed sign in your hand, 4 m ahead
2. It stops, waits, goes on. Then the sign sideways: it should ignore it

| | |
|---|---|
| **It counts when** | it stops for the sign, then goes on |
| **It proves** | The camera's word is enough to stop |
| **It does not prove** | Real signs in real light: R6 |
| **What can fool us** | You hold the sign: did it stop for the sign, or for **you**? Put it on a stand and step away |
| **More** | the same |
| **Name** | ________ |

### B18 · Pull the lidar's cable while it drives {#b18}

> **We want to know:** What does it do when its eyes go out?

**Time, people, things:** 20 min

1. As B15, driving. Pull the lidar's network cable
2. Count: how long until it stops? What does the page say?
3. Plug it in. It must wait for a person, not just drive off

| | |
|---|---|
| **It counts when** | it stops, and says why |
| **It proves** | Losing a sensor is a stop, not a guess |
| **It does not prove** | A sensor that **lies**: L2 |
| **📷 Take this photo** | the cable, out, and what the page said |
| **More** | the same |
| **Name** | ________ |

### B40 · One car's real eyes on another computer {#b40}

> **We want to know:** Can anybody test with the one real lidar, from their own seat?

**Time, people, things:** 1 h, two laptops

1. On the laptop with the sensors: the Garage, **What this computer shares**, *any virtual car on this network*
2. On the other: **Look for other sensors**, *on this network*. Then pick them under the car's **Lidar** and **Cameras**
3. Step in front. Then switch the sharing off while it drives: it must stop

| | |
|---|---|
| **It counts when** | the car on laptop 2 stops for a person in front of laptop 1's camera and lidar |
| **It proves** | One real sensor, many cars, many people learning |
| **It does not prove** | Anything on the real car: it refuses other computers' sensors, on purpose |
| **What can fool us** | **Everyone on that network can see the camera.** Say so in the room first |
| **Nobody has yet** | Tried only on one computer, with pretend sensors. |
| **📷 Take this photo** | both laptops: the sensors at one, the car on the other |
| **More** | [Real sensors, on another computer](real-sensors.md#on-another-computer) |
| **Name** | ________ |

---

## The actuators, on stands {#part-1c}

**It takes:** the hardware lead; wheels in the air. **Leads it:** ________

### B19 · The ESP32's first flash {#b19}

> **We want to know:** Does the motor board brake by itself when everything else dies?

![The motor board's own page, on a pretend board](img/web-esp32-bench.png)

*Picture: The motor board's own page, on a pretend board*

**Time, people, things:** 2 h, Ben on a call, the hardware lead, the e-stop person

1. B1 has the board's old program saved: 4194304 bytes
2. `pixi run esp walk`: it shows and says each step. Do them one at a time
3. The first that fails: **stop, and put the old program back** (it shows how; try the way back once, on purpose)
4. After it: the checks on stands, in the same walk, wheels off the ground

| | |
|---|---|
| **It counts when** | every row, and the way back tried |
| **It proves** | The last line of defence is in place |
| **It does not prove** | That it stops a **moving** car: H8 |
| **More** | `pixi run esp walk` ([bench](esp32-bench.md)) |
| **Name** | ________ |

### B20 · The steering's ends and centre {#b20}

> **We want to know:** Where does the steering really end?

![The ends found and checked, on pretend data](img/hw-panel-calibration.png)

*Picture: The ends found and checked, on pretend data*

**Time, people, things:** 45 min, the hardware lead

1. The motor's current limit **low** first: the hardware lead's number
2. Loose (LIMP). Turn the wheels by hand: full left, straight, full right. **MARK** each
3. SAVE, then CHECK: it goes from end to end slowly, by itself

| | |
|---|---|
| **It counts when** | three marks; lock to lock PASSED |
| **It proves** | The motor will never push against a hard stop |
| **It does not prove** | The angle in degrees: B21 |
| **What can fool us** | Straight by eye is not straight. Check it with a string along both wheels |
| **More** | [Car day A6](car-day.md#a6-the-steering-actuators-ends-way-a) |
| **Name** | ________ |

### B21 · How far the wheels turn {#b21}

> **We want to know:** How sharply can it turn, each way?

**Time, people, things:** 1 h, a protractor or a phone level

1. At each end from B20: the angle of **both** front wheels
2. Straight again: is it the same straight as before?
3. `pixi run actuator-test steer-sweep --stands`: type the angle it asks for
4. On the ground later: one slow full circle each way, and measure it across

| | |
|---|---|
| **It counts when** | degrees, left and right |
| **It proves** | The planner won't ask for a turn the car can't make |
| **It does not prove** | That it gets there quickly: B24 |
| **What can fool us** | The inside wheel turns more than the outside one. Write down both |
| **📷 Take this photo** | the protractor against the wheel at full left and full right |
| **More** | [card 22](team-tasks.md#22-measuring-the-steering-angle) |
| **Name** | ________ |

### B22 · The brake's limit {#b22}

> **We want to know:** How hard may we brake, and does it hold?

**Time, people, things:** 45 min, the hardware lead, the e-stop person

1. Power on, nothing driving: the brake must already be **full**. Try to turn a rear wheel: it won't
2. With the hardware lead: where the pads first touch, and the most it may ever push
3. Hold full for 5 minutes. Does the motor get hot?
4. Power off: does the brake stay on, or let go? **Write it down. It matters**

| | |
|---|---|
| **It counts when** | full brake, within its safe limit |
| **It proves** | The brake grips, and we know its limits |
| **It does not prove** | The stopping distance: H8 |
| **📷 Take this photo** | the brake actuator at "released" and at "full" |
| **More** | [Car day A7](car-day.md#a7-the-brake-on-stands) |
| **Name** | ________ |

### B23 · The throttle {#b23}

> **We want to know:** Does a little throttle turn the wheels a little?

![The bench page: it moves only while GO is held](img/web-esp32-bench.png)

*Picture: The bench page: it moves only while GO is held*

**Time, people, things:** 30 min, the hardware lead, the e-stop person

1. Wheels in the air, nobody near them. Page: **Tests, Bench**: WHEELS IN THE AIR, ARM
2. **ACCELERATE**, hold 2 s, let go
3. Read the peak: 15 % or less. Do the wheels go **forward**?

| | |
|---|---|
| **It counts when** | the wheels turn, then stop; 15 % or less |
| **It proves** | The motor obeys, gently, and stops |
| **It does not prove** | How it pulls 181 kg: H6 |
| **What can fool us** | Free wheels spin about nine times easier than the car moves |
| **More** | Tests, Bench: ACCELERATE, held 2 s |
| **Name** | ________ |

### B24 · How late the steering is {#b24}

> **We want to know:** How late is the steering?

![What was asked, and what happened. On pretend data](img/hw-panel-graphs.png)

*Picture: What was asked, and what happened. On pretend data*

**Time, people, things:** 20 min

1. **STEERING STEPS**, hold about 20 s. Three times
2. Read the verdict: up to 0.15 s is fine; over 0.35 s is a hardware job

| | |
|---|---|
| **It counts when** | a number, and the page's verdict |
| **It proves** | How far ahead the car must think |
| **It does not prove** | The same with weight on the tyres: H9 |
| **What can fool us** | One run is a guess. **Three runs that agree** are a number |
| **More** | Tests, Bench: STEERING STEPS, 3 times |
| **Name** | ________ |

---

## Who drives {#part-1d}

**It takes:** the hardware lead; wheels in the air. **Leads it:** ________

### B25 · The remote, the joystick, the keyboard {#b25}

> **We want to know:** Does each person's control do what the hand says?

**Time, people, things:** 1 h, the hardware lead, the e-stop person

1. One at a time: the remote, the joystick, the keyboard
2. Forward, stop, left, right, back. Is left **left**?
3. Let go of everything: it must slow to 0

| | |
|---|---|
| **It counts when** | the wheels do what the hands say, the right way round |
| **It proves** | A person can always drive it |
| **It does not prove** | Who wins when two ask: B26 |
| **What can fool us** | Our software and the board disagree today about which way is left. **Check this first** ([3.0](first-drive-checklist.md#3-the-speed-cap)) |
| **📷 Take this photo** | the remote, the joystick and the keyboard, side by side |
| **More** | each alone, on stands |
| **Name** | ________ |

### B26 · A person beats the computer {#b26}

> **We want to know:** Does the person always win?

**Time, people, things:** 45 min

1. The computer drives the wheels. The remote's **right stick down**: full brake. Let go: still braked. 10 times
2. Give the car back: the right stick **up** for half a second
3. Now the joystick: hold ✕, the person has it. Let go: the wheels stay still, and the page says **A PERSON HAS THE CAR**. 10 times
4. Press **GIVE IT BACK**: it drives on. Everybody sees it once
5. To stop it for good: any e-stop button. Try that too

| | |
|---|---|
| **It counts when** | the person wins, 10 of 10, with each, and it never starts again by itself |
| **It proves** | Nobody has to fight the car |
| **It does not prove** | That a person reacts in time. A person needs about a second |
| **What can fool us** | An older version drove on half a second after the joystick was let go. If you see that, the wrong software is on the car: stop |
| **📷 Take this photo** | a hand on the remote while the computer drives the wheels |
| **More** | [card 19](team-tasks.md#19-the-rc-takes-over-from-the-computer) |
| **Name** | ________ |

### B27 · Nothing moves until a person says so {#b27}

> **We want to know:** Can it ever move when nobody said yes?

**Time, people, things:** 30 min

1. Everything on. Push the joystick: nothing
2. `pixi run arm`: now it may
3. Any stop, then try again: nothing, until somebody arms it again

| | |
|---|---|
| **It counts when** | still before; still again after any stop |
| **It proves** | Moving is always somebody's decision |
| **It does not prove** | That the somebody is looking |
| **📷 Take this photo** | the page saying NOT ARMED |
| **More** | `pixi run arm` |
| **Name** | ________ |

---

## The stops, and everything that can fail {#part-1e}

**It takes:** the hardware lead, and a person on the e-stop. **Leads it:** ________

### B28 · Press each e-stop: wireless, red button, joystick, screen, web page, laptop {#b28}

> **We want to know:** Does **every** stop button stop it?

![The e-stop board](img/car/estop-board.jpg)

*Picture: The e-stop board*

**Time, people, things:** 1 h, the e-stop person

1. Wheels turning slowly. Press the wireless one. Write how long it took, and what it switched off
2. Clear it, arm it, and do the next: red button, joystick, screen, web page, laptop
3. After each: let go of the button and try to drive. **It must stay stopped**

| | |
|---|---|
| **It counts when** | stop, and stay stopped |
| **It proves** | Six ways to stop, each proved |
| **It does not prove** | The stopping distance on the ground |
| **What can fool us** | A stop from the web page needs the WiFi. **The wireless one and the red button come first, always** |
| **More** | [First-drive checklist](first-drive-checklist.md), 1 |
| **Name** | ________ |

### B29 · The remote switched off {#b29}

> **We want to know:** The remote's battery dies. What then?

**Time, people, things:** 20 min

1. The computer drives. Switch the remote off
2. Read the ESP32's log: full brake within 0.1 s
3. Switch it on: still braked until a person decides

| | |
|---|---|
| **It counts when** | brake within 0.1 s |
| **It proves** | Losing the remote is a stop |
| **It does not prove** | A weak signal that comes and goes: walk 50 m away in the lot and look again |
| **📷 Take this photo** | the remote, off, and the ESP32's log |
| **More** | [First-drive checklist](first-drive-checklist.md), 2.3 |
| **Name** | ________ |

### B30 · The joystick unplugged, then held still {#b30}

> **We want to know:** The joystick dies, or its stick gets stuck. What then?

**Time, people, things:** 20 min

1. Driving with it: pull its cable. 1 s, and it is slowing
2. Hold the stick perfectly still for 3 s: it says FROZEN and slows

| | |
|---|---|
| **It counts when** | slow to 0 |
| **It proves** | A dead stick can't keep driving |
| **It does not prove** | A stick a person is **holding** wrong: that is what the e-stop person is for |
| **📷 Take this photo** | the joystick, unplugged, and the page |
| **More** | [First-drive checklist](first-drive-checklist.md), 2.5 to 2.7 |
| **Name** | ________ |

### B31 · Each sensor unplugged: lidar, IMU, GPS, camera {#b31}

> **We want to know:** Does it stop when a sensor goes, and say which?

![STOP, and why, on the car's screen. In the simulator](img/hud-gate-stop.png)

*Picture: STOP, and why, on the car's screen. In the simulator*

**Time, people, things:** 1 h, the hardware lead unplugs

1. A program drives the wheels. Unplug the lidar. Wait. Plug it in
2. The IMU, the GPS, a camera, then the localization Pi's whole network
3. Write for each: seconds, and the words on the screen

| | |
|---|---|
| **It counts when** | stop, and name it |
| **It proves** | It never drives blind, and tells us what to fix |
| **It does not prove** | A dirty or foggy sensor that still answers |
| **What can fool us** | It must **stay** held until a person clears it. If it drives off by itself when the plug goes in: fail |
| **More** | [First-drive checklist](first-drive-checklist.md), 4 |
| **Name** | ________ |

### B32 · The Motor Pi's program killed; the Orin's cable out {#b32}

> **We want to know:** The computers crash. Does the car still stop?

![What is joined to what: cut any line, and it must brake](img/car-boxes.svg)

*Picture: What is joined to what: cut any line, and it must brake*

**Time, people, things:** 1 h

1. Kill the Motor Pi's program (`kill -9`), 10 times. Read the ESP32's log: under 130 ms
2. Pull the Orin's network cable, 10 times
3. The hardware lead pulls the serial wire

| | |
|---|---|
| **It counts when** | brake within 0.13 s, 10 of 10 |
| **It proves** | The brakes don't need a computer that works |
| **It does not prove** | That the motor board itself can't crash. The red button is for that |
| **More** | [First-drive checklist](first-drive-checklist.md), 6 |
| **Name** | ________ |

### B33 · Pretend data on the car's network {#b33}

> **We want to know:** Could a laptop's pretend car fool the real one?

**Time, people, things:** 30 min, the hardware lead says yes first

1. The wheels turn. On a laptop **on the car's network**, start a pretend sensor on purpose ([5.3](first-drive-checklist.md#5-one-backend-and-the-real-car-only-on-real-data))
2. The car must stop, and say why
3. Stop the pretend one: still stopped, until a person clears it

| | |
|---|---|
| **It counts when** | refuse to drive on it |
| **It proves** | Our own tools can't hurt anyone |
| **It does not prove** | A stranger who tries to: the network's password is for that |
| **📷 Take this photo** | the page saying why it refused |
| **More** | [First-drive checklist](first-drive-checklist.md), 5.3 |
| **Name** | ________ |

### B34 · A person in front {#b34}

> **We want to know:** Does the real car on stands stop for a real person?

![It stopped by itself: the car's screen, in the simulator](img/hud-gate-autostop.png)

*Picture: It stopped by itself: the car's screen, in the simulator*

**Time, people, things:** 30 min. **Wheels in the air: this is the only stage where a person may stand in front**

1. It drives the wheels to a goal ahead. Step in front of the lidar, 2 m away
2. The wheels stop. Step out: they wait 1 s, then go on
3. From the left, the right, crouching. 10 times

| | |
|---|---|
| **It counts when** | stop; go only when they are clear |
| **It proves** | Real eyes stop real wheels |
| **It does not prove** | The distance: wheels in the air stop at once, 181 kg doesn't |
| **What can fool us** | It stops for anything, not only people. That is right |
| **More** | [First-drive checklist](first-drive-checklist.md), 7.1 |
| **Name** | ________ |

### B35 · All of it in one go: `pixi run car-test --stands` {#b35}

> **We want to know:** Is all of it still true, today?

![A test's report on a screen](img/hw-panel-ladder.png)

*Picture: A test's report on a screen*

**Time, people, things:** 45 min

1. The car's page, **Tests, Bench**, *The whole test, on stands*: **START**. Read each question, then press
2. Read the report: every line PASS
3. **After any change** to the car or its software: do it again

| | |
|---|---|
| **It counts when** | one report, all PASS |
| **It proves** | One page we can sign |
| **It does not prove** | Anything on the ground |
| **More** | [First-drive checklist](first-drive-checklist.md), all |
| **Name** | ________ |

---

## The whole car, going nowhere {#part-1f}

**It takes:** the hardware lead; two parts we do not have yet. **Leads it:** ________

### B36 · **The real car on stands drives the virtual campus** {#b36}

> **We want to know:** Can the real car drive the whole campus, going nowhere?

**Time, people, things:** a day, once the parts are there

1. The hardware lead fits the two parts
2. Start it with a virtual campus as its world
3. Its wheels turn and steer as the virtual one drives. Stand in front of the lidar: both stop
4. Run it for an hour. What got hot? What came loose? What crashed?

| | |
|---|---|
| **It counts when** | its real wheels turn and steer as the virtual one goes round; it stops for a real person |
| **It proves** | Every real computer, wire and motor does the whole trip, with nowhere to crash |
| **It does not prove** | Real grip, real bumps, real light |
| **Nobody has yet** | The switch and the speed sensor: neither is chosen yet. |
| **📷 Take this photo** | the car on stands beside the virtual campus |
| **More** | [the stands model](../ros/sim/aav_stands/README.md): `target:=stands stands_twin:=true`. **It waits for two parts**, the hardware lead's choice: a switch that proves the car is on stands, and a speed sensor on the driven wheels |
| **Name** | ________ |

---

All of it passed? Next: [The hall](steps-3-hall.md).
