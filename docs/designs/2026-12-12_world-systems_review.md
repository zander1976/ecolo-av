# Review: world systems (12 Dec)

The EGM review of [the world systems design](2026-12-12_world-systems.md), consolidated mode,
run the night of 12 Dec at Ben's request ("After you build the report actually implement it").
Five stages, nine reviewers, each in a fresh context with only the design and the files it links.

| Stage | Reviewers | Verdict |
|---|---|---|
| 5. Zoom out | simplicity | approve with changes: step 1 is the design; steps 2-5 build what nothing uses yet |
| 6. Comprehension | a new reader | revise: 11 major (numbers, undefined terms, the stream's edge cases) |
| 7. Critic | design, structure, style | 20 major across the three |
| 8. Zoom out again | simplicity | two steps, not five; some earlier fixes would over-build |
| 9. Readiness | readiness, code details, style | not ready: 6 blockers (the league, G1's tests, the seeds, the guard) |

## What changed

| Priority | Finding | Where from | Now |
|---|---|---|---|
| 🔴 | League choice C undefined (formula, cap, where, switch) | 7, 9 | `gps_guard`'s `cov_scale` (default 1.0), `gps_cov_scale:=3`, tests in `gps-guard-core` |
| 🔴 | The league couldn't be run (routes, metric, B's switch, runner) | 9 | `pixi run measure controllers --tours campus university --runs 5`, B = `--ndt-leads`, scored from `results.json`; `pixi run campus` first |
| 🔴 | G1 untestable, and passed by construction | 5, 6, 7, 9 | three checks that can fail: parked 2D radius, sigma p95/median, no NO_FIX on two tours |
| 🔴 | Every virtual car had the same GPS seed | 9 | `virtual_cars.py`: car n gets seed 12 + n (G4) |
| 🔴 | The shared drift's API, key and draw order undefined | 9 | `SharedDrift` in `noise.rs`, `Simulator::set_sky`, own sigma formula; no new forks |
| 🔴 | The world sim's guard can't publish, and `aav_web` would inherit | 9 | `SKY` for virtual domains only; `watch_only_for_kind` clears publishers |
| 🟡 | A 1 Hz stream: lag, jumps, not repeatable, truth under `/world` | 5, 6, 7, 8 | one latched sky seed on `/vehicle/sim/sky`; counts only before the first fix at real time |
| 🟡 | Steps 3-5 (gravity, physics plugin, vehicle kinds) build what exists or isn't needed | 5, 8 | cut: gravity is already one field; physics = one rule in the 6 Dec step 5; `vehicle:` = a non-goal |
| 🟡 | Numbers: 0.65 not √(0.69² − 0.1²); 2D vs per axis; dropout contradicts the drive; `cov_gain` unexplained; G3's threshold above its own formula | 6, 7, 9 | white 0.08, drift 0.48 (`h_acc` as 2D, WQ6), dropout off, `cov_gain` 1.0 from p95/median, G3 = 0.68 ± 0.1 |
| 🟡 | The league favours its own tau guess | 7 | winner and A rerun at tau 60 and 900 s |
| 🟡 | Rename breaks unlisted tests and docs | 9 | W1b lists every file and line |
| 🟡 | Risks missed domain 42, the EKF, the first publisher | 7 | Risks table |
| 🟡 | Source of the 4 Dec numbers wrong (the branch predated #80) | 5, 7 | main merged; linked to the guide's section |
| 🟢 | "kind" meant two things; "step N" named two plans; ECS wording; empty table header; bold pseudo-headings; "Open Questions" all decided; walls of text in cells | 6, 7, 9 | W1/W2 names; "a field on `World`"; "Decisions"; short cells |

## Declined

| Finding | Why |
|---|---|
| A glossary of about 25 more terms (6, 7) | linked [the project glossary](../glossary.md) and the 6 Dec one; only the new words defined (stage 8) |
| A per-step file table for steps now cut (6) | those steps are gone |
| The full tau × seed × choice grid (7) | 5 runs per choice, then the winner and A at two other taus (stage 8) |
| Rules for losing and regaining the stream (6, 7) | no stream any more |

The stage reports (not in git) were in the worktree's `egm-reports/`.
