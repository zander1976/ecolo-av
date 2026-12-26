# Results on the debug website (0.9)

**Status: 0.9, steps 1-6 built (21 Dec); step 7 left.** TODO 0.9 row 1.

Ben, 19 Dec: "maybe we can make the results of all of this be on the debug website";
"run everything on my computer and if we see changes then we can start asking questions
like why".

## The problem

Every test tool keeps its own results, in its own shape, in its own folder.
Nothing puts them side by side, and nothing keeps a history except the nightly's CSV.

| Tool | Writes | Where | History? |
|---|---|---|---|
| `tools/benchmark.sh` | criterion's `estimates.json` per benchmark | `target/bench/criterion/` (benchmark.sh:47) | **no**: criterion keeps only `new` and `base` |
| `benchmark.sh --flame` | samply profiles `.json.gz` | `~/aav-tests/flame/` (benchmark.sh:50) | files only |
| `tools/profile_run.py` | `profile.md`, `samples.csv` | `~/aav-tests/profile/<time>-<course>/` (profile_run.py:18) | folders only |
| `tools/latency_chain.py` | `latency.md` | `~/aav-tests/latency/<time>/` (latency_chain.py:37) | folders only |
| `tools/nightly.py` | `scores.csv`, `scores.png` | `~/aav-tests/nightly/` (nightly.py:24) | **yes**, a row a run |
| `tools/perception_score.py` | `perception.md` | the course's folder, `~/aav-tests/perception/<time>/` (perception_score.py:49) | folders only |
| `tools/hard_stop.py` | `hard_stop.json`, `summary.json` | `~/aav-tests/hard-stop/<time>/` (hard_stop.py:236, 266) | folders only |
| `tools/run_all.py` | `plan.yaml`, `hidden-vs-found.txt` | `bags/<time>_run-all/` (run_all.py:487, 586) | folders only |
| `tools/course_run.py` | `result.yaml` | `~/aav-tests/courses/<time>-<name>/` (course_run.py:32) | folders only |
| `tools/sim_check.py` | its print only | stdout | **no** |
| `tools/ladder.py` | `ladder.yaml`, a line a result | `~/aav-tests/ladder.yaml` (ladder.py:37) | **yes** |

Three tools (`nightly.py:58`, `profile_run.py:52`, `ladder.py:251`) each have their own copy
of "which commit am I on".

## Goals

- **One store** of every run: when, which commit, which computer, how busy, its numbers.
- **Every tool writes to it** with one call; old folders are read in once (a backfill).
- **The Tests tab** shows it all: Ladder, Scores, Perception, Safety, Car fits, Performance.
- **Performance**: the last N runs, CPU and memory stacked by program, what changed, and a
  drill-down package ▸ file ▸ function, each with its graph over time.
- **Scores, not gates** (Ben, 19 Nov): a worse number is a question ("why?"), never a
  failed build.

## Non-goals

- No server, no database to run. A file a computer.
- No writes from the page: the results API only reads.
- Not the ROS health page (row 2): it will write into the same store later.

## The one store

```
~/aav-tests/results/
  ├── bens-mbp.jsonl      ← this Mac's runs, one line a run, only ever added to
  ├── oirp-spss.jsonl     ← copied over from the workstation (scp): just another file
  └── aav-orin.jsonl
```

- **JSON Lines**, one file a computer (its short host name, or `AAV_MACHINE`).
- Only added to, never rewritten (like `ladder.yaml`): two computers never write the same
  file, so copying files between them is the whole "sync".
- `AAV_RESULTS_DIR` moves it (tests use a temp folder).

### A record

```json
{"v": 1,
 "id": "2026-12-21T171811-perception-bens-mbp",
 "tool": "perception", "test": "perception",
 "time": "2026-12-21T17:18:11-05:00",
 "commit": "117eb7255", "dirty": false, "machine": "bens-mbp",
 "load": 1.4, "wall_s": 312.0, "passed": true,
 "numbers": [
   {"name": "person/named", "value": 0.93, "unit": "share", "better": "higher"},
   {"name": "car/off", "value": 0.41, "unit": "m", "better": "lower"}],
 "files": ["~/aav-tests/perception/2026-12-21-171811/run-1/perception.md"],
 "note": ""}
```

| Field | Means |
|---|---|
| `id` | unique: time, tool, test, computer; a backfill skips an `id` already there |
| `tool`, `test` | the tool (`benchmark`, `profile`, `nightly`...) and what it ran (`s-course`, `ndt-core`) |
| `commit`, `dirty` | `git rev-parse --short=9 HEAD`; `dirty`: changes not committed |
| `load` | the 1-minute load as it began ("how busy") |
| `passed` | `true`, `false`, or `null` (a measurement, nothing to pass) |
| `numbers` | each a `name` (a path with `/`), `value`, `unit`, `better` (`lower`, `higher`, or `none`) |
| `files` | the run's own reports, to open from the page |

### Names in `numbers`

The `/` path is the drill-down.

| Tool | `name` | Example |
|---|---|---|
| benchmark | `<package>/<bench file>/<benchmark id>` | `ndt-core/align/ndt match, yard, 0.5 m and 4 degrees off` (ns) |
| profile | `cpu/<program>`, `mem/<program>` | `cpu/ndt_node` (% of a core), `mem/ndt_node` (MB) |
| hot functions (step 7) | `hot/<package>/<module>/<function>` | its own share of samples |
| nightly, courses | `time_s`, `closest_m`, `gates` | |
| latency | `<stage>_s` | `costmap_s` |
| perception | `<kind>/<column>` | `person/named` |
| hard stop | the score's keys | `level/pitch_err_deg` |
| RUN ALL | `<check>/found`, `<check>/hidden` | `steer/lag_s` |

### Who writes

```
 tool ──▶ tools/results.py ──▶ ~/aav-tests/results/<machine>.jsonl ──▶ results-core (Rust) ──▶ aav_web /api/results/*
            add(tool, test, numbers, passed, files)                      reads, groups, flags
```

| Part | Language | Does |
|---|---|---|
| `tools/results.py` | Python, no ROS | `Number`, `Record`, `add()`, `read()`, the commit, the machine, the load |
| `tools/results_import.py` | Python, no ROS | turns each tool's own files into records: criterion, `samples.csv`, `scores.csv`, `perception.md`, `hard_stop.json`, `hidden-vs-found.txt`, `latency.md`, `ladder.yaml`, `result.yaml`; `pixi run results-import` backfills them all |
| each tool | | one `results.add(...)` at its end; `benchmark.sh` runs the criterion import after `cargo bench` |
| `results-core` | Rust, no ROS | reads every `*.jsonl`, the series of one name, the last N runs, the stacked CPU, the tree, the flags |

A tool that fails to write the record says so and carries on: the store never breaks a run.

## The web page

The Tests tab gets sub-tabs. Each asks only when it is open, and only once (no polling):
a **Refresh** button, and the page asks again on its own only after a run it started ends.

| Sub-tab | Shows |
|---|---|
| Ladder | today's rungs (as now) |
| Scores | nightly and course runs: a line a test, filled dot = passed |
| Perception | each kind's found, kept, named over time |
| Safety | hard stop, sim-check's stop cases, the stop zone |
| Car fits | RUN ALL's hidden against found; the Lab's fits |
| **Performance** | below |

### Performance

```
 ┌ last 20 runs ────────────────────────────────────────────┐
 │ CPU % ▇▇▇▇▇ stacked by program; a new program = a new band │
 │ ▲ commit marks under the bars                               │
 ├ what changed since the last run ─────────────────────────┤
 │ new programs · the 5 biggest moves · the commits between   │
 ├ drill-down ──────────────────────────────────────────────┤
 │ ndt-core ▸ align ▸ ndt match …   ── graph over time, ? on a flag │
 └──────────────────────────────────────────────────────────┘
```

### The APIs (GET only)

| Route | Gives |
|---|---|
| `/api/results/runs?tool=&n=20` | the last N records (light: names and numbers, no files) |
| `/api/results/series?name=<path>&machine=` | one number's history: time, commit, value, flag |
| `/api/results/tree?tool=benchmark` | package ▸ file ▸ function, each with its last value and flag |
| `/api/results/changed?from=<id>&to=<id>` | biggest moves, new and gone names, `git log --oneline from..to` |

Light: the files are read once and kept until one changes (its size and time). One answer
is a few kB. The snapshot's 780 kB/s is another fix (not this design's).

## Flags: a worse number is a question

A number is flagged **?** when, on the **same computer**:

- it moved more than **10 %** from the median of its last **5** runs, and
- the move is bigger than **2 ×** those 5 runs' spread (their max minus min);
- the way it moved is the `better` way's opposite (a better move gets a green ✓ "faster?").

Fewer than 3 earlier runs: no flag. A flag never fails anything; it's shown with the
commits between, to ask "why?". `dirty` runs are drawn hollow.

## Steps

| Step | What | Tested by | Release | Built |
|---|---|---|---|---|
| 1 | this design | read | 0.9 | ✅ 21 Dec |
| 2 | `tools/results.py`: the record, `add`, `read` | `test_results.py` | 0.9 | ✅ 21 Dec |
| 3 | `tools/results_import.py`: every tool's files into records; `pixi run results-import` backfill | `test_results_import.py` (small fixtures) | 0.9 | ✅ 21 Dec: run on this Mac, 1 run found (the perception run of 21 Dec) |
| 4 | each tool writes its record at its end: benchmark, profile, nightly, perception, hard stop, RUN ALL, latency, sim-check, ladder | each tool's unit tests; the record built by a no-ROS function | 0.9 | ✅ 21 Dec: code and unit tests; **no tool run yet** (no simulator) |
| 5 | `results-core` (Rust): read, series, last N, stacked CPU, tree, flags, changed | `cargo test -p results-core` | 0.9 | ✅ 21 Dec: 12 tests, clippy clean |
| 6 | `aav_web`: `/api/results/*` and the Tests sub-tabs (after the snapshot fix lands) | `web-app` tests; the page in a browser | 0.9 | ✅ 21 Dec: `results.rs`, `web/results.js`; checked in headless Chromium on made-up answers, **not yet on a real store with runs** |
| 7 | hot functions from samply's profiles (`--flame`) as `hot/...` numbers | a small profile fixture | 0.9 if time | ✅ 26 Dec: samply saves the names beside the profile (`--unstable-presymbolicate`); `benchmark --flame` stores each function's own share (1 % or more) |
| 8 | row 2's ROS health numbers into the same store | row 2's design | later | ⬜ |

## How it was built

| Part | Where |
|---|---|
| the store | `tools/results.py`: `record`, `add`, `keep` (makes the record inside its guard), `read` |
| the readers | `tools/results_import.py`: `criterion_record`, `profile_folder`, `nightly_record`, `perception_record`, `hard_stop_record`, `latency_record`, `run_all_record`, `sim_check_record`, `ladder_record`; `backfill` |
| the tools | one `results.keep(...)` at each one's end; `benchmark.sh` calls `results_import.py criterion` after each package |
| the web side | `ros/hud/aav_hud/crates/results-core`: `Store`, `Cached`, `flag`, `changed`; `web-app/src/results.rs` (`/api/results/tests`, `runs`, `series`, `stacked`, `tree`, `changed`); `web-app/web/results.js` (the sub-tabs) |
| the Ladder | stays under the Tests tab's Lot (where it was): not moved into a sub-tab of its own |
| tests | each tool's tests write to a store of their own (`tools/tests/conftest.py`), never `~/aav-tests` |

## Decided for now (21 Dec, Ben to check)

Ben, 21 Dec: build 0.9 now; take the recommended answers, list them here.

| # | Question | Choices | Taken |
|---|---|---|---|
| R1 | The store's format | (a) JSON Lines a computer; (b) SQLite; (c) the nightly's CSV, widened | **(a)**: added to only, copied as files, read by any tool and by eye |
| R2 | Results from the Orin and oirp-spss | (a) copy the files over by hand (scp); (b) the page fetches from each; (c) a shared folder | **(a)** now; (b) later if wanted |
| R3 | Keep the old folders and `scores.csv`? | (a) keep both, the store beside them; (b) the store only | **(a)**: the reports stay where people look today |
| R4 | The flag rule | (a) 10 % and 2 × spread over the last 5; (b) criterion's own "regressed"; (c) a fixed % per number | **(a)**, one rule for every tool |
| R5 | How many runs on Performance | (a) 20; (b) 50; (c) a slider | **(a)** 20, with a "more" button |
| R6 | Compare across computers? | (a) never, each its own line; (b) together | **(a)**: a Mac and the Orin are not the same yardstick |
| R7 | Where `results-core` lives | (a) `ros/hud/aav_hud/crates/results-core`, beside the web app; (b) its own workspace under `tools/` | **(a)** |

## Open questions

| # | Question |
|---|---|
| R8 | Should the nightly also run `benchmark` and `profile`? **Taken 21 Dec:** yes: the benchmarks every night, the profile on Sundays (`nightly.py --no-extras`: neither) |
