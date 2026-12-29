# The plan

Where the project is going, on one page. The day's work is in `TODO.md`; each step is a job
anyone can take in [Every step](every-step.md).

> **The short version:** the software is ahead, the car is behind. What is left is to prove
> it on the real car, one place at a time.

## The road ahead

```text
 a laptop ──▶ the car's computers ──▶ the bench ──▶ the hall ──▶ the lot ──▶ the roads
   works           next                 next          later        later        later
```

A place starts only when the one before has passed
([From the bench to the road](bench-to-road.md)).

## The gates

From the team's proposal (October). The dates are the proposal's.

| Gate | Date | It passes when | On 29 December |
|---|---|---|---|
| 1. Know the car | 30 Oct | the audit is written; every measurement taken | **late**: the audits are done and 18 numbers are in `vehicle.yaml`; the steering's limits and the weight are not ([the sheet](measure-the-car.md)) |
| 2. Safe to move | 27 Nov | the car brakes within 100 ms of silence, and stays stopped; both e-stops work | **late**: the firmware brakes 111-120 ms after the last message in an emulator; not timed on the car ([Gate 2 today](test-card.md#gate-2-today)) |
| 3. Closed loop | 18 Dec | steering, wheel speed and brake are read back and followed | **late**: needs the sensors fitted, then the stands |
| 4. Drives itself | 26 Feb | from A to B by GPS, within 1 m, five times, nobody touching it | works in the simulator |
| 5. Handover | 2 Apr | a scorecard; every layer written down; the simulator in 30 minutes | the pages and the first day exist; the scorecard waits for the car |

## Who decides what

| What | Who |
|---|---|
| Anything about the hardware | the hardware lead |
| The architecture, and the open questions | the team ([Decisions](decisions.md)) |
| What goes into `main` | a teammate reviews every change ([how](../CONTRIBUTING.md)) |

## The task numbers (T1.1 to T9.8)

Other pages and issues use the proposal's numbers. The first digit is the area:

| | | | |
|---|---|---|---|
| **T1** the platform | **T2** the simulator | **T3** the car's hardware | **T4** power |
| **T5** control | **T6** where am I | **T7** driving | **T8** seeing |
| **T9** screens and tools | | | |

Every task, its date and how far it was in October and November:
[the plan, October](history/plan-2026-10.md).
