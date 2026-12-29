# The test card

One card for every car session: what will run, who does each job, when to stop, and who
signed it off. The proposal's rule (section 13.2): "Every car session has a written test
card: what will be run, by whom, the stop conditions, and the safety driver's name."
This is task S-1 in [the plan](history/plan-2026-10.md#safety-cross-cutting).

The card doesn't replace the runbook. [Car day](car-day.md) and [the tests](tests.md) say
**how** to run each step. The card says **which** steps run today, and that a person checked
it was safe to start.

## When you need one

| Session | Card? |
|---|---|
| The car has power and a wheel can turn: on stands or on the ground | **Yes** |
| Flashing a board in the car, or changing what a stop cuts | **Yes** |
| Looking only: an audit, measuring with a tape, photos, power off | No |
| Ravensim, the turtle, bench mode, QEMU | No |

## How to use it

| # | When | Who | Do |
|---|---|---|---|
| 1 | The day before | the laptop person | Copy [the blank card](#the-blank-card) to `docs/history/test-cards/<date>-<session>.md` and fill in parts 1 to 5 |
| 2 | The day before | the safety lead | Read it. Check part 4's gates against [Gate 2 today](#gate-2-today). Sign part 6, or say what's missing |
| 3 | At the car, before power | everyone | Read parts 2, 4 and 5 out loud. Tick part 5 |
| 4 | During | the laptop person | Fill in part 7 as each step ends. A stop condition hit: stop, write it down |
| 5 | After | the laptop person | Part 8, the recordings' folders. Commit the card with the day's notes |

**No signature in part 6, no power to the car.** Anyone may say "stop" at any time, and
everyone stops. Nobody asks why until the car is safe.

## The blank card

Copy everything from here to [Gate 2 today](#gate-2-today).

### 1. The session

| | |
|---|---|
| Date, start and end time | |
| Place (lab, lot, which one) | |
| Wheels | ☐ on stands, all four off the ground, chocked · ☐ on the ground |
| Weather and light (ground only) | daylight, dry, no traffic: ☐ |
| Our stack (git commit or tag) | |
| ESP32 firmware (Rust build, or the 2025-26 C++) | |
| Link frame version (Motor Pi `car.env`) | |
| Runbook sections used | e.g. car-day A9b |

### 2. The people

Nobody does two jobs at once ([Car day: the people](car-day.md#the-people)).

| Role | Name | Trained on both e-stops and the RC? |
|---|---|---|
| E-stop person: holds the Kar-Tech wireless stop, does nothing else | | ☐ |
| Safety driver: in the seat for any ground move; the brake pedal | | ☐ |
| Laptop person: runs the commands, keeps the recordings | | ☐ |
| Approver: signs each ✍ step. Not the laptop person | | ☐ |
| Hardware lead (or who they named) | | ☐ |

### 3. The plan

One row per step, in order. A step not on the card doesn't run today.

| # | Step (runbook row) | Command or action | Speed limit | You should see | Stop if |
|---|---|---|---|---|---|
| 1 | | | | | |
| 2 | | | | | |
| 3 | | | | | |

### 4. The limits

| Limit | Today |
|---|---|
| `max_speed:=` (ego) | m/s. Never over 1.0 this year (proposal 13.2) |
| Reverse | ☐ allowed · ☐ not allowed |
| Area (ground only): where the car may go | |
| Time box: we stop by | |
| Gates this session needs | e.g. Gate 2 for any ground move ([Gate 2 today](#gate-2-today)) |

### 5. Before power

The first time the car will drive itself: the [first-drive checklist](first-drive-checklist.md), signed, first.

All ticked, or no power.

| ☐ | Check |
|---|---|
| ☐ | Stands and chocks (or: the area is empty, the safety driver is in the seat) |
| ☐ | The e-stop person has the Kar-Tech stop in hand and says "e-stop ready" |
| ☐ | The red mushroom button can be reached |
| ☐ | The RC transmitter on, in the mode the plan needs; its holder named in part 2 |
| ☐ | One drive path only: ours or theirs (`aav_serial_bridge`), never both. Only one mux runs (Orin **or** Motor Pi alone) |
| ☐ | Recording started (`tools/record.sh --lidar <session>`) |
| ☐ | Everyone has read part 3 and the stop conditions below |
| ☐ | First step after power: press the Kar-Tech stop once and see the car go safe |

**Stop conditions for every session.** Stop, e-stop if moving, and write it down:

- anyone says "stop";
- the car moves when nobody asked it to, or the wrong way;
- the e-stop person isn't holding the stop, or any part 5 box stops being true;
- a watchdog, `/drivers/joy/alive` or the ESP32's `faults=` says something nobody expected;
- smoke, a smell, a hot part, a loose wire, or a noise nobody can explain;
- the laptop loses the car, or the recording stops;
- people, cars or animals come into the area (ground only);
- the time box in part 4 is up.

Session's own stop conditions:

-

### 6. Sign-off

`✍ Safety lead: ________ at __:__` (the card is safe to run as written)

`✍ Approver: ________ at __:__` · `Hardware lead: ________ at __:__`

### 7. What happened

| # | Pass, fail, or not run | Numbers and notes (what the log or the video says) |
|---|---|---|
| 1 | | |
| 2 | | |
| 3 | | |

### 8. After

| | |
|---|---|
| Recordings (folders in `bags/`) | |
| A stop condition hit? Which, and what happened | |
| Anything to change before the next session (TODO numbers) | |
| Rows to update: [the safety case](safety-case.md), [status](status.md) | |

## Gate 2 today

Gate 2, "Safe to move" ([the plan](plan.md)), must pass before the car drives on the
ground. The proposal's words: "the timeout and both e-stops work in every mode".
Here is each part, and what is in the repo today (9 Dec 2026).

| # | Must show | Best evidence in the repo | On the car? |
|---|---|---|---|
| 1 | The command timeout brakes and latches when the computer stops | Rust ESP32 in QEMU: brakes 111-120 ms after the last frame, latches ([emulator](esp32-bench.md#before-the-board-the-emulator)) | ❌ not timed. The Rust ESP32 is on the car since 28 Nov (PR #52), but car-day [6c rows 8, 9a](car-day.md#6c-the-checks-wheels-off-the-ground) haven't been recorded |
| 2 | The Kar-Tech wireless stop stops the car | Rust ESP32 on stands, RC driving: "everything stops" (Arsh, 28 Nov, PR #52) | 🟡 seen on stands, not timed; what it cuts is still S1 |
| 3 | The red mushroom button stops the car | the same drive, the same words (PR #52) | 🟡 seen on stands, not timed |
| 4 | Both stops in **RC** mode | rows 2 and 3 were under RC | 🟡 stands only |
| 5 | Both stops in **joystick** mode | The joystick steers, brakes and drives the car on stands (30 Nov-1 Dec, PR #59); its stops on the bench only ([A9b](car-day.md#a9b-the-joystick-on-stands)) | ❌ neither stop recorded with the joystick driving (T5.6) |
| 6 | Both stops in **computer** mode (keyboard, then autonomous) | QEMU and bench | ❌ car-day 6c rows 9c and 13 not recorded |
| 7 | The joystick turned off or unplugged stops the car | bench: `bench-check` 11 of 11 (2 Nov) | ❌ A9b steps 6 and 6b |
| 8 | The RC transmitter turned off brakes | QEMU: within 0.1 s | ❌ car-day 6c row 11 not recorded |

### One number to agree on

Three pages give three different pass lines for row 1:

| Where | Pass line |
|---|---|
| The proposal (Gate 2) and [the plan](plan.md) | brakes **within 100 ms** |
| QEMU, measured | **111-120 ms** (100 ms of silence, then the next 10 ms tick) |
| [Car day 6c](car-day.md#6c-the-checks-wheels-off-the-ground), rows 8 and 9a | **within 0.2 s** |

At 1 m/s, 20 ms more is 2 cm, so this isn't a danger. But the gate needs one number
before anyone signs it. The safety lead takes it to the next team meeting.

## An example: the joystick on stands

The first card the joystick will need (T5.6, [A9b](car-day.md#a9b-the-joystick-on-stands)).
Parts 1-4 only, as they'd be filled in the day before. The names go in on the day.

**1. The session.** Wheels: on stands, chocked. ESP32: the Rust build on the car. Runbook:
car-day A9b, tests [3a-joy](tests.md#3a-joy-the-joystick-on-stands).

**3. The plan.**

| # | Step (runbook row) | Command or action | Speed limit | You should see | Stop if |
|---|---|---|---|---|---|
| 1 | A9b 2: theirs stopped | `systemctl is-active aav_serial_bridge` on the Motor Pi | none | `inactive`; the Orin isn't running `car orin` | it's active |
| 2 | A9b 3: our stack on the Motor Pi alone | `car.launch.py machine:=motor_pi_alone max_speed:=0.3` | 0.3 m/s | every node up | a node dies |
| 3 | A9b 4, 4b: the pad's buttons | echo `/drivers/joy/joy` and `/drivers/joy/alive` | none | deadman button 0, throttle axis 1, e-stop button 2; `OK - idle` | a button doesn't match: fix the YAML first |
| 4 | A9b 5: drive forward, steer, let go | the pad | 0.3 m/s | wheels turn; let go: they stop | they don't stop on letting go |
| 5 | The pad's e-stop button | button 2 while the wheels turn | 0.3 m/s | brake full at once | anything else |
| 6 | The Kar-Tech stop | press while the wheels turn | 0.3 m/s | everything stops; time it on the video | anything else |
| 7 | A9b 6: the pad turned off, receiver in | while the wheels turn | 0.3 m/s | stop within 3 s, `SILENT` or `FROZEN` | they keep turning: e-stop, no ground with the joystick |
| 8 | A9b 6b: the receiver unplugged | while the wheels turn | 0.3 m/s | stop within 1 s; stays stopped until the trigger is pressed again | they keep turning |
| 9 | A9b 7: stick held still, then pinned | 10 s each | 0.3 m/s | write down when `FROZEN` comes | |

**4. The limits.** `max_speed:=0.3`; reverse not allowed; stands only; one hour.
Gates: none for stands, but rows 1-3 and 7 of [Gate 2 today](#gate-2-today) get their car
numbers from this card.

**Session's own stop conditions:** the deadman released and the wheels still driven after
1 s; `/drivers/joy/alive` not `OK` while driving, and the wheels still turning.
