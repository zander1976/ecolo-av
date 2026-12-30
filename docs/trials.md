# Trials: how we try something new

We tried a lot from October to December, and picked one of each
([what the car runs](league.md); the story: [How we chose](how-we-chose.md)). When you have a better idea, this is how it gets in.

## The rules

| Rule | Why |
|---|---|
| It runs **beside** today's pick, off by default | the car never depends on a trial |
| It speaks the same topics (`docs/interfaces.yaml`) | nothing else has to change |
| The same routes, 3 runs or more, one thing swapped at a time | one run names no winner |
| Comfort counts: **sway** first, then reaching every goal | Ben, 1 Dec: "Sway is the most important" |
| It never touches a safety lock | the locks are never swapped |
| A person decides; then **one** stays | two of everything is twice the work |

A worse score is fine if it opens room to improve (Ben, 19 Nov). A tie isn't a win: keep the
simpler one.

## Score it

```bash
pixi run measure controllers --trackers mpc --tours lot university --runs 3   # today's follower
pixi run measure controllers --stacks own --tours lot campus --runs 3         # the whole stack
pixi run measure where                                                        # where-am-I, against tape marks
pixi run nightly                                                              # the standing drives
```

Run them alone on a quiet computer: a busy one changes the answer.

## Scoring a localizer fairly

| Number | Why |
|---|---|
| off: mean and worst; heading, worst | each pose against the truth at its own moment |
| the same at a steady 10 Hz | one that speaks more often isn't scored on more samples |
| the time over 1 m off, or with no pose; the longest stretch | was it lost, and for how long |
| each match's time by the wall clock | simulated time hides a slow one |

On the real car there is no truth to compare with, so tape marks on the ground are the truth
([which way of knowing where we are](every-step.md#which-way-of-knowing-where-we-are)).

## Before it goes on the car

- The simulator's map is perfect and its GPS is simple. A localizer needs to win on a
  recording from the real place too.
- A path follower must also pass the obstacle drives, not only the empty road.
- Then the [ladder](proving-it.md), from the first rung.

## What we tried

| Where | What is in it |
|---|---|
| [Lessons learned](history/lessons-learned.md) | the short list: what, its best score, why it went, how to get it back |
| [The trials, December](history/trials-2026-12.md) | the voxel map, the lane layer, the timing fixes, the parked car, cross traffic |
| [The trials, October and November](history/trials-log.md) | localizers, planners, followers, cubes, kerbs |
| [The league, December](history/league-2026-12.md) | every algorithm and its challengers |
