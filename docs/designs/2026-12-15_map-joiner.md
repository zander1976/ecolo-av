# The map joiner: drives baked into the campus tiles

* **Author:** Ben Woodhead
* **Status:** Proposed (15 Dec). Reviewed 17 Dec ([review](2026-12-15_map-joiner_review.md)); its fixes are in. Steps 1-2 built 17 Dec (`tile-join`, lining up); steps 3-7 18 Dec (`voxels/`, the link and `map-current`, Approve, the readers, the Campus page); step 9 (kerbs, `kerb-bake`) 22 Dec. Step 8 (real drives) is left.
* **Date:** 2026-12-15
* **Request:** TODO row 13: "Map joiner: bake drives (NDT, cells, kerbs) into the campus
  tiles, design first". Ben, 9 Dec: OpenStreetMap is the input; drives add detail, drive by drive.
* **Builds on:** [map tiles](../map-tiles.md) (RavenTiles), [maps from drives](../maps-from-drives.md)
  (`map-drive`, `map-area`), [the map editor](../map-editor.md), [the Places tab](2026-12-13_places-tab.md)
  (the Hall bake, the Campus page's areas), [one voxel map](2026-12-14_one-voxel-map.md),
  [the lane map](2026-12-03_lane-map.md), [kerbs](../kerbs.md)

---

## Overview

Today the campus tiles are a **guess** made from OpenStreetMap (`pixi run campus`). A
recorded drive becomes its **own** map folder (`map-area`), beside the campus, never in it.
The joiner puts a drive's detail **into** the campus tiles, one area at a time, and only
after a person approves it.

```text
 OpenStreetMap ──▶ pixi run campus ──▶ maps/campus/chunks/      (the guess: every layer)
                                              │
 drives of one area ──▶ map-area ──▶ the area's map               (NDT, 2D map, labels)
   (Campus page:          (the Hall bake,     (then kerb-bake)
    RECORD THE DRIVE)      bigger)                 │
                                                   ▼
                              tile-join ──▶ maps/campus/chunks-<n>/   (a NEW folder)
                                                   │
                              map editor: the change, drawn ──▶ Approve
                                                   │
                              maps/campus/chunks ──▶ a link to the newest approved folder
                                                   │
                              Campus page: that area ✓
```

| Ben's idea | This design |
|---|---|
| "OpenStreetMap is the input" | `pixi run campus` stays the first layer of every chunk; nothing is lost if no one drives |
| "drives add detail, drive by drive" | one **area** at a time; each join is a new folder, and its record says which drives made it |
| "the same bake code as the Places bakes" | the Hall's bake (`map-area`) is the campus's bake; `tile-join` only cuts it into chunks |
| "with editor approval" | the editor shows what changes; nothing reaches a car until **Approve** |
| "the Campus page's areas ✓ come from it" | ✓ means **joined and approved**, not just driven past |

**Kerbs came later** (review, 17 Dec): `kerb-bake` and the `kerbs/` layer waited for a
reader. The lane layer's kerb check is that reader; step 9 was built on 22 Dec
([what it decided](#built-22-dec-step-9-kerbs)).

---

## Glossary

| Word | Means |
|---|---|
| **area** | one road stretch between two junctions, or one parking lot (`tools/campus_areas.py`; ids such as `lot:P4`, `road:<name>:<n>`) |
| **footprint** | an area's outline (a road's line buffered by its width), widened by 12 m (the lidar's useful reach): the only place a join may change |
| **area map** | what `map-area` writes for one area from its drives: `ndt.pcd`, `map2d.pgm`, `chunks/`, `labels.yaml` |
| **join** | putting one area map into a copy of the campus tiles, inside its footprint |
| **approve** | a named person checks the join in the editor and accepts it |
| **the guess** | the tiles made from OpenStreetMap alone |
| **the link** | `maps/campus/chunks`, now a symlink to the approved `chunks-<n>/`: every reader already opens this name |

---

## Problem Statement

| Today | Why it hurts |
|---|---|
| The campus NDT map and cells are **made up** from OpenStreetMap's buildings and trees | NDT matches real walls against guessed walls: the GPS drift fix (TODO 5) leans on a guess |
| A drive's map is its **own** folder (`maps/<area>/`) | the car can load the campus **or** a drive's map, never both |
| Kerbs are only seen live (the step finder and its memory) | the planner learns a kerb only when it is near: 4.7 m for a 0.15 m kerb, 8.6 m for 0.3 m (`aav_voxels` README) |
| The Campus page's ✓ says "a drive passed within 12 m of 70 % of it" | driven is not mapped: nobody checked the result |

---

## Goals

| # | Goal | Done when |
|---|---|---|
| G1 | **One map** | the car loads one tiles folder: the guess where nobody drove, the drives where they did (`ndt_chunks` defaults to the link on the car) |
| G2 | **Area by area** | joining area B never changes a chunk outside B's footprint (a test compares every other file byte for byte) |
| G3 | **Approved before used** | with the launch files' defaults, no reader opens a join that is not approved; the link moves only on **Approve** |
| G4 | **Kerbs from drives** (later, step 9) | a `kerbs/` layer: each kerb a line, from 2 drives or more |
| G5 | **One bake code** | the Hall and the campus run the same `map-area`; the joiner adds only the cut |
| G6 | **✓ from the join** | the Campus page shows ✗ not driven, ◐ driven, ✓ joined and approved |
| G7 | **Undo** | every join is a new folder; going back is pointing the link at the one before |

## Non-Goals

* **Joining while the car drives.** A map is read once at start-up (the lane map's rule).
* **Lanes from drives.** The lane layer's own plan ([lane layer plan](2026-12-15_lane-layer-plan.md))
  reads the kerbs this design writes; it does not draw lanes from paint.
* **The Hall's folders** (`maps/scenes/<place>/`) stay as they are.
* **A new SLAM.** `map-drive` (KISS-SLAM) and `map-area` stay as they are.
* **The voxels/ layer now.** The one voxel map has not won yet (below).
* **Running on the Orin.** The bake needs the `slam` environment: a laptop does it.

---

## Critical User Journeys (CUJs)

### CUJ 1: Map lot P4

1. On the Campus page, P4 shows ◐ (driven once). The team drives it twice more: **RECORD THE DRIVE**.
2. P4 shows ◐ with "3 drives". The bags are copied to a laptop. On the laptop's own page
   (`aav_web` on the laptop, not the Orin's) someone presses **BAKE P4**.
3. The laptop runs `map-area`, then `tile-join` into `maps/campus/chunks-7/`.
4. The page says "ready to check". A person opens it in the editor: P4's new walls in blue,
   removed guessed points in red, the footprint outlined.
5. They press **Approve**, with their name. The link `maps/campus/chunks` now points at
   `chunks-7`. P4 shows ✓. `pixi run campus --to-orin` copies it to the car.

### CUJ 2: A join that doesn't line up

The drives' GPS was poor. `tile-join` lines the area map up on an older join beside it;
the move it needs is 3.4 m. Over the 2 m gate: the join is refused, the page says why,
and nothing is written.

### CUJ 3: Undo

The car drives P4 badly the next day. Someone runs `pixi run map-current chunks-6` (and `--to-orin`).
The next start-up reads the tiles from before P4's join. P4 goes back to ◐.

### CUJ 4: A virtual car on the joined campus

`pixi run virtualcar world:=campus` reads the link too. Ravensim's world is still drawn
from the scene layer (OpenStreetMap); its NDT and costmap layers now hold the real P4. The
virtual car localizes against the real walls (as the real car would) in a world drawn from
the guess: a gap the league shows.

---

## Technical Plan

### 1. The pieces, and what is new

| Step | Code | New? |
|---|---|---|
| record | the Campus page's RECORD THE DRIVE (`bags/*_campus*`) | exists |
| coverage | `tools/campus_areas.py` (`maps/campus/coverage.json`) | exists; gains ✓ from the joins |
| bake an area | `tools/map_area.py` (KISS-SLAM, ICP, passes) | exists: the Hall's bake (`web-app` `places.rs`) |
| cut into tiles | `tile-join` in `map-tiles`: cuts from the area's `ndt.pcd` and `map2d.pgm` (not its own `chunks/`, which are cut on its own origin) | **new** bin, Rust, no ROS |
| cells | `tools/map_cells.py --points`, given an `--out` folder and the chunks to remake | gains `--out` and a chunk list |
| check and approve | the map editor opens a tiles folder (exists); a **join view** and an **Approve** action | **new** view |
| point readers at it | `maps/campus/chunks` becomes a symlink to `chunks-<n>/` | **new** link; no reader changes |
| kerbs (later, step 9) | `kerb-bake`: the step finder (`aav_voxels` `voxels` crate) run on the area's clouds | **new** bin, no ROS |

### 2. `tile-join`: what changes inside the footprint

```text
   chunk 3_2, inside P4's footprint (shaded)
   ┌──────────────────────┐
   │ guess   ░░░░░░░░░░░░ │   ndt/:    guessed points out where the drives saw; the drives' points in
   │ guess   ░░ P4 ░░░░░░ │   cells/:  made again from the new ndt/ (map_cells.py --points)
   │ guess   ░░░░░░░░░░░░ │   fine/, coarse/: the area's 2D map in ░; the guess outside
   └──────────────────────┘   voxels/: made again from the new ndt/ in ░ (DQ11)
                              objects/: labels a person checked added (source: passes)
                              lanes, lanemap, stops, scene, lamps: untouched
```

| Layer | Inside the footprint | Outside |
|---|---|---|
| `ndt/` | the area map's points; a guessed point goes **only where the drives saw** (the area map has points there, or free space it saw through). Elsewhere the guess stays, drawn in the join view | the guess's (or an older join's) |
| `cells/` | remade from the new `ndt/` by `map_cells.py --points --out`, only the chunks the footprint touches | unchanged |
| `fine/`, `coarse/` | the area's 2D map (0.25 m; 1 m by the same rule `chunk-map` uses) | unchanged |
| `voxels/` | remade from the new `ndt/` (`voxel-bake`), or marked stale: DQ11 | unchanged |
| `objects/` | OpenStreetMap's kept; labels from `labels.yaml` that **a person relabelled** added, `source: passes`, renumbered from the folder's highest id | unchanged |
| `lanes/`, `lanemap/`, `stops/`, `scene/`, `lamps/` | **unchanged**: a person edits them | unchanged |

* A chunk half in the footprint is cut by the footprint's outline, not at its edge.
* The seam: when the fit (§3) is under 0.1 m, points within 1 m each side of the outline are
  kept from both, so NDT has no hole. Over 0.1 m it cuts hard at the outline (two copies of a
  wall 0.3 m apart would blur NDT's cells).
* A second join of the same area replaces the first one's points and its `source: passes`
  objects there (the newest drives win). OpenStreetMap's objects stay.
* Chunk files the join leaves alone are **hard links** to the folder it came from; only the
  changed ones are written. G2 then holds by construction, and a join costs megabytes, not 400 MB.
* The whole-campus files (`campus.pgm`, `campus.yaml`, `maps/ndt/campus.pcd`) and the web's
  `.gz`/`.br` copies beside changed chunk files: `tile-join` deletes the stale `.gz`/`.br` copies
  (`views_assets.py` remakes them); the whole-campus files stay the guess, and step 6 lists their
  readers.

### 3. Lining up

The drives are fitted to GPS by `map-drive`. GPS can be metres off. So before the cut, the
area map is fitted onto the **joined** areas in a 30 m ring outside its footprint. The
OpenStreetMap guess is not a reference: its buildings are often metres off themselves.

The fit is `ndt-core`'s NDT matcher (`matcher.rs` `align`), which exists and is Rust; there is
no ICP in `ndt-core`. Its result is a move and a score per point; the fit check below is the
mean distance from each moved point to its nearest ring point, worked out after the match.

| Check | Rule | If it fails |
|---|---|---|
| move | the NDT match of the area map onto the joined areas' `ndt/` points in the ring | over **2 m** or **3°**: refused |
| fit | mean point distance after the move | over 0.3 m: refused |
| nothing joined in the ring (the first areas) | the GPS fit alone; the match onto the guess is worked out and **recorded, not applied**; a yellow warning in the join view | - |

The move is **applied** to the points and written in the join's record (`moved:`), never silent.

### 4. Kerbs (step 9, built 22 Dec)

Its inputs, named before it was built: `/sensors/lidar/points` from each drive's MCAP (read
without ROS); each drive's poses (`map-area`'s `drives/<name>/poses.tum`, and its move onto
the first drive in `passes.yaml`); the lidar mount from `vehicle.yaml`. The choices made:
[Built 22 Dec: step 9](#built-22-dec-step-9-kerbs).

```text
 the area's clouds, on map-area's poses ──▶ the step finder (voxels::steps) ──▶ steps per drive
        ──▶ kept if 2 drives or more saw a step within 0.2 m ──▶ joined into lines ──▶ kerbs/i_j.yaml
```

```yaml
# kerbs/3_2.yaml
version: 1
kerbs:
- id: 4                       # kerbs' own ids, per layer (not the lane map's id space)
  height_m: 0.14              # median step
  drives: 3                   # how many saw it
  points: [[-708.0, -768.2], [-660.0, -768.3]]
```

| Reader | Uses |
|---|---|
| our costmap (later, a switch) | a kerb line as `kerb` cost, before the lidar sees it |
| the lane map's validator (lane layer plan) | warns when a lane's `kerb` line is over 0.3 m from a measured kerb |
| the map editor | draws them; "snap a lane line to this kerb" |
| the safety locks | **never**: the live step finder and its memory stay theirs |

### 5. The record in `chunks.yaml`

```yaml
version: 3
layers: {...}
joined:
- area: lot:P4
  drives: [2026-12-20_campus_1, 2026-12-20_campus_2, 2026-12-21_campus_1]
  moved: {x_m: 0.41, y_m: -0.22, yaw_deg: 0.3}
  fit_m: 0.12
  baked: 2026-12-21T15:02
  from: chunks-6                     # the folder it was joined into
```

* `joined:` is a new key. The manifest reader ignores keys it doesn't know (serde's default; no
  `deny_unknown_fields` in `manifest.rs`).
* **The writer drops what it doesn't know**: unknown keys, and every layer name it skips
  (`manifest.rs:146`). Today that already loses `cells`, `lamps` and `voxels`, which
  `map_cells.py` and `campus_world.py` write. Step 1 makes the writer keep skipped layers and
  unknown keys, with a test.
* Approval is **not** in `chunks.yaml`: a join's tiles are never written over. It is a small
  `approval.yaml` beside them (§6).

### 6. Approval

| Rule | Why |
|---|---|
| `tile-join` always writes `chunks-<n+1>/`, never over a folder | the editor's rule: the map opened is never written over |
| the join view draws the footprint, points added (blue) and removed (red), the kept guess, the move | a person sees the change, not the whole campus |
| **Approve** is its own action, not the editor's save (that writes a new drive-shaped folder): it writes `approval.yaml` (`approved_by`, the time) into the folder, then points the link `maps/campus/chunks` at it | one act; a symlink works on Linux and macOS |
| **Approve refuses** unless the join's `from:` is the folder the link names now; otherwise "re-join on the current map" | two joins baked from the same folder would drop the first |
| readers resolve the link **once** at start-up (`canonicalize`) and keep that path | readers that load chunks as the car moves never mix two folders |
| the first join moves today's real `chunks/` to `chunks-0/` and makes the link; `pixi run campus` then writes `chunks-<n+1>/` and asks for Approve too | one shape from the first join on |
| `maps/campus/chunks` keeps its name, so no reader changes | every reader (sim, navigation, things, costmap, NDT, the editor, the web page) already opens it |
| an unapproved folder is never opened by a launch file's defaults (a test) | G3 |
| approval happens on the laptop; `pixi run campus --to-orin` copies the folder the link names, as a real folder named `chunks` | the car gets only approved maps; the Orin needs no link |

### 7. The Campus page's areas

| Mark | Means | From |
|---|---|---|
| ✗ | no drive | `coverage.json` |
| ◐ n | driven, n drives, not joined | `coverage.json` |
| ⏳ | baked, waiting for approval | the newest folder's `joined:`, no `approval.yaml` |
| ✓ | joined and approved in the linked folder | its `joined:` |

A lot's **Real** test on the Tests tab waits for ✓ (today it waits for "driven").

### 8. One bake code, honestly

| Place | Bake today | After this design |
|---|---|---|
| Lab (on stands) | `scene-core`'s still passes | the same |
| Hall | `map-area`, then `scene-core` bakes the 2D walls | the same |
| Campus area | none | `map-area`, then `tile-join`, then `kerb-bake` (step 9) |

So the Hall and the campus share the bake (`map-area`); the Lab keeps `scene-core` because
the car doesn't move. When the one voxel map wins as NDT's map, `voxel-bake` takes all
three, and the joiner writes `voxels/` from it in the same footprint (the voxel design's step 7).
Today it has **not** won: as the costmap's lidar input it drove the s-course 5 of 5 but
slower, nearer the cones, at 320-430 MB ([trials](../history/trials-2026-12.md#the-one-voxel-map-feeds-the-costmap-15-dec)).
NDT from `voxels/` is not scored yet. So the joiner writes `ndt/` and `cells/`, and stays
ready for `voxels/`.

---

## Alternatives Considered

| Alternative | Why not |
|---|---|
| Join chunk by chunk | a chunk holds parts of several areas; nobody drives "a chunk" |
| Join a whole drive at once | one bad drive spoils many areas; approval gets too big to check |
| Write into `maps/campus/chunks/` in place | no undo; a car could read a half-written folder |
| SLAM the whole campus in one run (all drives) | hours each time; one bad drive moves everything |
| Approve in the web page, not the editor | the editor already draws NDT, cells and labels; the page shows only the result |
| Drop OpenStreetMap once areas are driven | Ravensim still draws from it, and the areas nobody drove still need it |

---

## Risks & Mitigations

| Risk | Mitigation |
|---|---|
| A seam: NDT jumps where the guess meets a drive | the 1 m seam keeps both when the fit is under 0.1 m; the league drives across an area's edge |
| Guess and drive disagree by metres near the edge | the lining-up gate (2 m) on joined areas; the yellow warning for the first areas |
| A hole where the drives saw nothing (a wall hidden by a parked van) | the guess is removed only where the drives saw |
| A parked car baked in as a wall | `map-area` removes what another drive saw through; 3 drives at different times |
| Kerbs from the step finder see grass edges (step 9) | 2 drives must agree; the finder only finds steps of 0.10-0.5 m; the editor deletes |
| The link points at a deleted folder | `map-current` refuses to delete the folder the link names; readers refuse to start, and say so |
| Disk: one campus folder per join | unchanged chunk files are hard links; `pixi run map-current --prune 5` keeps the newest 5 and the linked one |
| BAKE pressed on the Orin's page | the Orin's page has no BAKE: it says "bake on a laptop" (DQ8) |

---

## Open questions

Numbered DQ1-DQ12, apart from the design doc's Q1-Q34. Each has a recommended answer.

| # | Question | Options | Recommended |
|---|---|---|---|
| DQ1 | What does one join cover? | a) a chunk; b) **an area**; c) a drive | **b**: the Campus page already speaks in areas |
| DQ2 | Where does a join write? | a) in place; b) **a new folder; `maps/campus/chunks` becomes a link to the approved one** | **b**: undo for free; the editor's rule; no reader changes (review, 17 Dec: the link is `chunks` itself, not a new `current`) |
| DQ3 | When a drive and OpenStreetMap disagree | a) **the drive wins for NDT, cells, costmap; OpenStreetMap keeps lanes, stops, scene until a person edits** ; b) the drive wins everywhere | **a**: geometry from the lidar, meaning (lanes, rules) from people |
| DQ4 | How many drives before an area may be joined? | a) 1; b) **2 at least, 3 asked for**; c) 3 a must | **b**: removing parked cars needs 2; the page asks for 3, as the Hall's 3+ passes both ways |
| DQ5 | The lining-up gate | a) none; b) **2 m and 3°, 0.3 m fit, on joined areas only**; c) tighter | **b**: GPS without RTK is within about 2 m; the guess is no reference; tighten once RTK is on |
| DQ6 | Kerbs: their own layer, or kerb lines in the lane map? | a) **their own `kerbs/` layer, measured, own ids**; b) into `lanemap/` | **a**: measured kerbs and drawn lanes stay apart; the editor snaps one to the other |
| DQ7 | Who approves? | a) anyone; b) **a named person, written in `approved_by`**; c) only Ben | **b**: the record says who; no gate on one person |
| DQ8 | Where does the bake run? | a) the Orin; b) **a laptop with the `slam` environment; the Orin's page shows no BAKE** | **b**: KISS-SLAM may not run on the Orin (Places risks) |
| DQ9 | `voxels/` as the join's source? | a) now; b) **when the voxel map wins as NDT's map** | **b**: it hasn't won yet; don't build for a loser |
| DQ10 | Kerbs in this design or the next? | a) here; b) **a follow-up, step 9** | **b**: nothing reads them yet; halves the first build (review) |
| DQ11 | The campus folders' `voxels/` after a join | a) **remade from the new `ndt/` in the footprint**; b) marked stale; c) left as the guess | **a**: one folder that agrees with itself; `voxel-bake` exists |
| DQ12 | Hard links or full copies for chunks a join leaves alone? | a) **hard links**; b) full copies | **a**: G2 by construction; megabytes, not 400 MB |

---

## Detailed Implementation Plan

Each step merges alone. Steps 1-5 need no car: they run on Ravensim drives of the campus.
`pixi run record-drive --sim` always records the test lot, so use the Campus page:
`pixi run virtualcar world:=campus places:=true`, drive to P4 (lot P4 in `lots.yaml`), and
**RECORD THE DRIVE** (its bags are named `*_campus*`, which `campus_areas.py` counts).
Run `tools/test.sh`; steps 6-7 touch launch files and the web page: `pixi run test`.

| Step | What | Files | Done when |
|---|---|---|---|
| 0 | Two Ravensim drives of lot P4, recorded (above) | `bags/` (not in git) | `map-area` makes P4's map from them |
| 1 | `tile-join`: footprint, cut from `ndt.pcd` and `map2d.pgm`, seam, hard links, the record; the manifest writer keeps skipped layers and unknown keys; `map_cells.py --out` and a chunk list; labels a person checked, renumbered | `map-tiles/src/join.rs`, `bin/tile-join.rs`, `manifest.rs`, `tools/map_cells.py` | tests: chunks outside the footprint are the same files; a second join replaces the first; a write keeps `cells`, `lamps`, `voxels` and `joined:`; the guess kept where the drives saw nothing |
| 2 | Lining up (`ndt-core`'s matcher) | `map-tiles/src/join.rs`, `map-tiles/Cargo.toml` (`ndt-core`) | tests: a 1 m move found; a 3 m move refused; with nothing joined, the move recorded, not applied |
| 3 | `voxels/` remade in the footprint (DQ11) | `tile-join` calls `voxel-bake`'s library | a test: a joined chunk's voxels match its `ndt/` |
| 4 | `map-current` (point, list, prune) | `tools/map_current.py`, `pixi.toml`, README's "Every command" | tests: refuses to prune the linked folder |
| 5 | The editor's join view and **Approve** (its own action) | `map-edit/src/tiles.rs`, `aav_dev_window/src/map_edit/main.rs`, `docs/map-editor.md` | `map-edit/tests/folders.rs`: Approve writes `approval.yaml`, moves the link, refuses a stale `from:` |
| 6 | Readers resolve the link once; `ndt_chunks` defaults to it on the car; launches refuse an unapproved folder; the whole-campus files' readers listed | `car.launch.py`, `campus_world.py` (`--to-orin` copies the linked folder), `things-core/src/background.rs` | launch tests (the defaults) |
| 7 | Campus page: ◐ ⏳ ✓, **BAKE** per area on a laptop's page only | `tools/campus_areas.py`, `web-app/src/places.rs` | the page's tests; P4 ✓ on the virtual car |
| 8 | The first real area | car day | a lot ✓; NDT's score on it beside the guess's, in `docs/trials.md` |
| 9 | `kerb-bake` and the `kerbs/` layer (built 22 Dec: the reader is the lane layer's kerb check) | `map-tiles/src/kerbs/`, `src/bag.rs`, `bin/kerb-bake.rs` (not `aav_voxels`: see below) | on the Ravensim drives, the lot's kerbs within 0.2 m of `campus_world.py`'s kerbs |

`docs/features.md` gets a row (World: the map joiner) in step 1's commit; `docs/map-tiles.md`
gains the `joined:` key in step 1 (and the `kerbs/` layer in step 9).

### Built 22 Dec: step 9, kerbs

| Point | The design said | Built |
|---|---|---|
| Where the code lives | `aav_voxels/crates/voxels/src/bin/kerb-bake.rs` | `map-tiles` (`src/kerbs/`, `src/bag.rs`, `bin/kerb-bake.rs`, feature `bag`), beside `tile-join`, the `joined:` record and the kerb check's reader. It uses `voxels` as a library (the same step finder), so the ROS node's crate takes no MCAP code |
| Reading MCAP without ROS | not said | the `mcap` crate (MIT) streams the records, its default features off; zstd chunks unpacked by `ruzstd` (pure Rust, as `car-fit` does); lz4 refused, named. `car-fit`'s own reader loads a whole file and every message at once: too much for gigabytes of clouds. CDR's `PointCloud2` decoded here, its points read by `cloud-view` |
| Poses | `map-area`'s | each drive's `drives/<name>/poses.tum`, then its `onto_first` from `passes.yaml`, then the join's `moved`; a cloud with no pose within 5 ms is skipped (`map_area.py`'s rule) |
| The step finder | `voxels::steps` | the live chain: the road fit, `steps`, `kerbs_only` (no feet of tall things), with their defaults; each step's height over the fitted road |
| "Within 0.2 m" | 2 drives or more | a step is kept if a step of another drive lies within 0.2 m (each drive's first averaged in 0.1 m squares) |
| "Joined into lines" | not said | the simplest that works: the kept steps averaged in 0.5 m knots (the band's middle), knots within 1 m grouped, each group chained from one end to its nearest knot, smoothed (3 points), simplified (Douglas-Peucker, 0.1 m), a chain whose ends meet closed; under 1 m dropped |
| Which chunk | `kerbs/i_j.yaml` | each kerb whole in the chunk of its middle (the lane layer's rule; the reader loads the layer whole) |
| A second bake | not said | each kerb carries `area:`; baking the area again replaces only its own; ids continue after the folder's highest |
| Which folder | not said | only one not yet approved (the one `tile-join` just wrote); refused otherwise. A changed file is renamed over, never written through a hard link; its `.gz`/`.br` go |
| Only the footprint | not said | steps outside the joined record's footprint are dropped |
| Run by | not said | `campus_areas.py --bake` (the Campus page's BAKE) after `tile-join` and `map_cells.py`; it then prints the lane layer's kerb warnings |
| Tests | the lot's kerbs within 0.2 m | `finder.rs`: two drives cast past a 0.3 m kerb (the campus's) through zstd bags: one line within 0.2 m of its face (0.01-0.12 m), its height 0.30 m; steps outside the footprint dropped. `kerbs_tests.rs`, `tests/kerbs_layer.rs`, `bag.rs`. Read a real Ravensim bag (zstd, 1,013 clouds). **Not yet run on Ravensim drives of a lot**: the check in the "done when" column is left |

### Built 17 Dec: step 1, what the code decided

| Point | The design said | Built |
|---|---|---|
| How the footprint is given | "an area footprint" | a small YAML file, `--footprint` (`area:`, `ring:` for a lot or `line:` + `half_width_m:` for a road, `widen_m:` 12). `campus_areas.py` can write it later (step 7) |
| Widening by 12 m | an outline widened | no outline is offset: a point's **reach** is its distance from the shape less 12 m (and a road's half width). Exact, and the seam and the 30 m ring are the same test |
| "Where the drives saw" | points, or free space seen through | the area's 2D map cell under the point is known (free or taken), or a drive point stands in its 1 m column |
| The record | `area`, `drives`, `moved`, `fit_m`, `baked`, `from` | also `footprint:` (step 2 lines up only on points inside earlier joins' footprints, so it must know them) and `moved.about` (the turn is about the area's middle, not the map's origin, 1 km away) |
| `cells/` | remade by `map_cells.py --points --out` | `tile-join` removes the changed chunks' `cells/` files and prints the `map_cells.py <map> --out <folder> --chunks i_j,...` line; `--points` isn't needed (`--out`'s `ndt/` is read) |
| `voxels/` | step 3 | left the guess's (hard links) until step 3 |
| 2D cells | chunk-map's rule | chunk-map's (the worst of the area cells whose middles fall in a chunk cell); a chunk cell none fell in (area cells bigger than 0.25 m, or turned) takes the area cell under its middle |
| The first join's `from:` | `chunks-0` after the move | `chunks` (the folder as it is): moving it to `chunks-0` and the link are step 4's |
| `docs/features.md`'s "World" | a type | there is no World type: the row sits under Navigation, beside the map tiles |

### Built 17 Dec: step 2, lining up

| Point | The design said | Built |
|---|---|---|
| The match | `ndt-core`'s `align` | NDT's basin is narrow on crisp walls (a wall's curve is centimetres thin): from 1 m off it moved 0.06 m. So the best slide is found first (out to 3.5 m: a 0.5 m grid, then 0.1 m, scored by the fit), then `align` from there; NDT's answer kept when it fits no worse |
| "Joined areas in the ring" | the joined areas' `ndt/` points | the tiles' points in the ring that lie inside an earlier `joined:` record's footprint |
| "Nothing joined" | none | under 50 such points |
| The fit | mean nearest distance | over the moved points in the joined part of the ring; each distance at most 2 m |
| The record | `moved`, `fit_m` | also `lined_up: joined_areas` or `gps`, and with `gps` an `on_guess:` (the match onto the guess and its fit, not applied) |
| ndt-core | a new dependency | already one (the PCD files); no change |

### Built 18 Dec: step 3, `voxels/`

| Point | The design said | Built |
|---|---|---|
| Where | `tile-join` calls `voxel-bake`'s library | `map-tiles` depends on `voxel-place`; `join` calls `rebake_chunks` after the cut, only when the folder has a `voxels/` |
| Which files | the footprint's chunks | the voxel map's chunks (its own grid, the campus's) that a changed `ndt/` chunk touches; their points from every tile under them (on another grid a voxel chunk straddles two tiles) |
| Which levels | not said | the finest level the layer already keeps (`kept_level`: the campus's is 3, 1 m); none there: `BAKE_LEVEL` |
| Hard links | | each old file and its `.gz`/`.br` removed **before** the new one is written: the folder joined from keeps its voxels (a test) |
| The test | a joined chunk's voxels match its `ndt/` | `tests/join.rs`: the joined folder's whole `voxels/` the same bytes as a fresh bake of its `ndt/`; every file not remade the guess's |

### Built 18 Dec: step 4, the link and `map-current`

| Point | The design said | Built |
|---|---|---|
| The first move | the first join moves `chunks/` to `chunks-0/` and makes the link | `tile-join` does it when `--tiles` is a real `chunks/` (`map_tiles::link::adopt`); `map-current --adopt` too. The link is relative (`chunks -> chunks-0`) |
| `chunks-0`'s approval | not said | it gets an `approval.yaml` (`approved_by: in use before the map joiner`): it was the map in use, and only approved folders may be linked |
| A record written before the move | `from: chunks` | read as `chunks-0` (`made_from`) |
| What a folder was made from | the join's `from:` | a lane save's `edits.yaml`, else the newest `joined:` record. So `tile-join` no longer hard-links `edits.yaml`, nor the lane save `approval.yaml` (step 5) |
| Pointing | `map-current chunks-6` | only at a `chunks-<n>` with `approval.yaml`; a new link renamed over the old, so a reader starting then sees one or the other |
| Prune | the newest 5 and the linked one | `--prune N`; `--remove NAME`, refused for the linked one |
| Where the rules live | | Python `aav_description.tiles_link` (map-current, the launches, the Campus page); Rust `map_tiles::link` (tile-join, the editor). Both tested on the same cases |

### Built 18 Dec: step 5, the join view and Approve

| Point | The design said | Built |
|---|---|---|
| Where | `map-edit/src/tiles.rs`, the window | `JoinView` (no window): what made the folder (`Made::Join`, `Made::LaneSave`), from, the link now, its approval, NDT points added and removed in the footprint (the files not hard-linked compared point by point, thinned to 0.25 m); the window's panel **Join: check and approve** and its drawing |
| Approve | its own action | `map_tiles::link::approve`: a name (DQ7), `approval.yaml` (`approved_by`, `at`), then the link moved; the first move made if not yet |
| A stale `from:` | refused | refused, with "re-join (or save the lanes again) on the current map"; nothing written |
| Lane saves | one history | the same Approve. A lane save now writes `from:` as the folder's real name (opened through the link, the folder it names) and copies no `approval.yaml` |
| Tests | `map-edit/tests/folders.rs` | Approve writes the approval and moves the link (the first move too); a stale `from:` refused, the link kept; a lane save approved the same way. `tests/lanes.rs`: a save through the link names the real folder and is not approved |
| Tried by a person | | no: built and tested, the window not yet used on a real join |

### Built 18 Dec: step 6, the readers

| Point | The design said | Built |
|---|---|---|
| Resolve once | `canonicalize` at start-up | the launches pass the real folder (`tiles_link.resolve_tiles_path`: NDT, the costmap, the things' background, the lane layer); NDT's node and `things-core` `ChunkBackground::open` resolve again themselves (a test: the link moved mid-run, the next chunk still from the folder opened) |
| Refuse unapproved | a test of the defaults | every reader above refuses the link naming a folder without `approval.yaml`, and NDT, the costmap and the things also a `chunks-<n>` named by hand without one. The lane layer refuses only the link: its own `chunks-1` (the lane layer plan's, named by `sim.launch.py lanemap:=world`) has no approval until its gate 2 |
| `ndt_chunks` on the car | defaults to the link | with `ndt:=true` and no `ndt_map:=`: `~/aav/maps/campus/chunks/ndt`. Not with `ndt_ekf:=auto` alone: NDT never turns on by itself on a guessed map |
| `--to-orin` | the linked folder as a real `chunks` | `rsync -a --delete <the linked folder>/ orin:aav/maps/campus/chunks/`, refused if not approved |
| `pixi run campus` once the link is there | writes `chunks-<n+1>/` and asks for Approve | that, with `edits.yaml` (`from:` the linked folder, and that its joins are not in it) |
| The whole-campus files | their readers listed | [map-tiles.md](../map-tiles.md#who-reads-the-link-step-6-18-dec): they stay the guess |
| Not done | | the web page (`aav_web --maps`) follows the link file by file (it only shows); `voxel_map`'s `background:=` (a room's bake, not the campus) is not resolved |

### Built 18 Dec: step 7, the Campus page

| Point | The design said | Built |
|---|---|---|
| The marks | ✗ ◐ ⏳ ✓ | `campus_areas.py --page`: each area's `state` (`none`, `driven`, `waiting`, `joined`), `mark` and `drives`; ⏳ = a `chunks-<n>` newer than the linked one, not approved, whose `joined:` names the area; ✓ = in the linked folder's `joined:` (`join_states`) |
| Drives per area | count them | `coverage.json` keeps which drives saw each area (`by_area`); an old file is read again once |
| BAKE | per area, a laptop's page only | `campus_areas.py --bake AREA` (the slam env): `map-area` on its drives (2 at least, DQ4 asked 3) into `maps/areas/<area>/`, its footprint (`--footprint`: a lot's ring, a road's line and half width), `tile-join` into a new folder, then `map_cells.py --out --chunks`. The page's BAKE button (`do=campus_bake&area=`); `aav_web` refuses it on the real car's page ("Bake on a laptop"), and the page says so there |
| The lot's Real test | opens once mapped | opens once the lot is ✓ (joined and approved), no longer on "driven" alone |
| Tests | the page's | `tools/tests/test_campus_areas.py` (states, page, footprint, bake commands on a temp folder); `web-app` `places.rs` (the area's id checked, refused on the car) |

---

## Self-review (15 Dec)

| Check | Result |
|---|---|
| Structure: Glossary, Problem, Goals, Non-goals, CUJs, Plan, Alternatives, Risks, DQs, steps | present |
| Paths named that exist | `tools/campus_areas.py`, `tools/map_area.py`, `tools/map_cells.py`, `tools/campus_world.py`, `map-tiles/src/manifest.rs`, `aav_voxels/crates/voxels` (`memory.rs`, steps), `web-app/src/places.rs`, `map-edit/src/tiles.rs` |
| New, marked new | `tile-join`, `kerb-bake`, `map-current`, `kerbs/`, `joined:`, `approval.yaml`; `maps/campus/chunks` as a link |
| Checked against the code | `manifest.rs` has no `deny_unknown_fields` (old readers read `joined:`); its writer would drop it: step 1 carries it. Kerbs keep their own ids (review) |
| Scores quoted | the voxel map's 15 Dec costmap trial (`docs/trials.md`) |
