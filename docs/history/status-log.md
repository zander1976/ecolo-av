# Status: the old "Next" lists

Moved from [Status](../status.md) on 18 Nov, word for word, when its "Next" was brought
up to date. Newest first.

## Next, as of 15 Nov

From the top of `TODO.md` (15 Nov). The night of 14-15 Nov fixed two stalls in the
simulator (TODO 193: the car stood still after an obstacle was taken away; 194: the
behaviour missed a walker 1 time in 3) and built the trials above.

| # | Next | TODO |
|---|---|---|
| 1 | Look at the screens' new layers (HUD `--demo`, `pixi run dev-window`); a sim with the detector and `things_names:=true` | 192 |
| 2 | Ravensim's software cameras on Linux (oirp-spss, CI's nightly job) | 183 |
| 3 | The slow map correction against the default in the league | 186 |
| 4 | The planner's sideways swing on a replan, near things it can't see | 177, 193 |
| 5 | The car's blockers, with the hardware lead | 157, 158, 173 |
| 6 | Measure the car: the "Know the car" tests replace the guesses in `vehicle.yaml` | 60, 61 |

## Next, as it was on 18 Nov (moved 2 Dec)

From the top of `TODO.md` (18 Nov) and [the testing plan](../testing-plan.md).

| # | Next | TODO |
|---|---|---|
| 1 | ~~`nav2_amcl` out of `pixi.toml`~~ done 20 Nov (TODO 232); the one-option switches kept as hooks | 231, 232 |
| 2 | The sim car's 14 % overshoot: which speed loop is the default | 163 |
| 3 | Count CI's nightly `sim` job after the navigator's fix; then drop `continue-on-error` | 240, 23 |
| 4 | Ours against stock, 3 runs each, the lot and the campus | 167 |
| 5 | Our planner faster; reverse in a narrow street | 152, 174 |
| 6 | The testing plan's phase A: `pixi run car-test --stands`; the debug screen | 246, 247 |
| waits | The car (the hardware lead; being upgraded 18 Nov): the seven blockers, one drive recorded and scored | 157, 158, 173 |

## Next, as it was on 30 Nov (moved 12 Dec)

The work list is [TODO.md](../../TODO.md): first the plan "A clean slate, then one stack"
(Ben, 2 Dec), one phase a pull request. The "Next" of 18 Nov is in
[the status log](status-log.md).

| # | Next | TODO |
|---|---|---|
| 0 | The docs: one TODO, snapshots to history, [Try the car](../try-the-car.md) | Phase 0 |
| 1 | The coasting bug: a command of almost zero must brake (the watchdog's OVERSPEED) | Phase 1 |
| 2 | Two designs: the one MPC; one lane map, ours | Phase 2 |
| 3 | The trajectory, `replan_from:=path` and the smooth lane join the defaults; the one MPC built | Phase 3 |
| 4 | One map: our lane format in the tiles; the Pi reads them from its own disk | Phase 4 |
| waits | The car: the Orin on JetPack 7.2, then the ladder rung by rung | Phase 5 |
