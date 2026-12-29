# The lane layer in RavenTiles: a build plan

* **Author:** Ben Woodhead
* **Status:** Building: steps 1-8b and 10 built (18 Dec); gate 1 passed (step 7); gate 2
  not passed 19 Dec (twice), **passed 20 Dec** once the campus's joins bent least
  ([gate 2](#gate-2-19-dec)); step 9 built 22 Dec: the lane layer is the default
  ([step 9](#step-9-22-dec-the-default)); step 11 waits ([what blocks it](#step-11-what-blocks-it-22-dec)). A build plan for the accepted design, not a
  new design. Reviewed 17 Dec ([review](2026-12-15_lane-layer-plan_review.md)); its fixes
  are in. What each built step decided: [Built](#built).
* **Date:** 2026-12-15
* **Request:** TODO row 14: "Lane layer in RavenTiles (lane-map design)". Our own lane layer;
  Lanelet2 only as an `.osm` importer; who reads it; how drives fix lanes.
* **Builds on:** [the lane map](2026-12-03_lane-map.md) (reviewed; L2, L3, L6 decided by Ben,
  3 Dec), [map tiles](../map-tiles.md), [the map joiner](2026-12-15_map-joiner.md)

---

## Why a plan, not a design

The lane-map design already settles the hard parts:

| Settled there | Section |
|---|---|
| what a lane, a line and a stop line hold; one id space | §2 |
| one YAML file per tile, `lanemap/`, loaded whole at start-up | §3, §4 |
| one reader, `lanelet-map` (renamed `map-lanes` later) | §5 |
| OpenStreetMap → first guess → the editor fixes it | §6 |
| the validator; gate 1 (format) and gate 2 (quality, sway ≤ 10 % worse) | §7 |
| what goes, when, after a `save/` tag | §8 |
| 11 build steps | its plan |

This page adds only what changed since 3 Dec, and the order to build it in.

**Nothing is built yet** (15 Dec): `lanelet-map/src/` holds `lib.rs`, `routing.rs`,
`tests.rs` and `bin/lanelet-route.rs`; no `yaml.rs`, `validate.rs` or `lanemap-json`.

---

## Glossary

| Word | Means |
|---|---|
| **lane layer** | the tiles' `lanemap/` layer: our own YAML lanes, lines and stop lines |
| **importer** | a tool that reads a Lanelet2 `.osm` once and writes a lane layer |
| **measured kerb** | a kerb line in the joiner's `kerbs/` layer, seen by 2 drives or more (the joiner's step 9, later) |
| **the linked folder** | the tiles folder `maps/campus/chunks` points at (the joiner's §6) |
| **road ahead** | `/world/road_ahead`: behaviour's line and stops for the next 40 m |

---

## What changed since the lane-map design

| # | Then (3 Dec) | Now (15 Dec) | Change to the plan |
|---|---|---|---|
| C1 | `lanemap/` comes with **manifest version 3** | version 3 already went to the `scene` layer (5 Dec); since then a reader skips a layer it doesn't know (`Manifest::skipped`) | **no new version**: `lanemap/` is a new layer name, as `cells/` was. But an old **writer** drops skipped layers and unknown keys (`manifest.rs:146`): every writer must keep them (the joiner's step 1) before step 2 lands. The loader refuses a folder whose `layers.lanemap` is missing or 0, not one "under version 3" |
| C2 | step 10 removes the XML reader (`from_osm`, `roxmltree`) | Ben, 14 Dec: Lanelet2 stays **as an `.osm` importer only** | keep `from_osm` behind a bin, `lanemap-import`; no node reads `.osm` at run time |
| C3 | "fixing the map by driving" is a later design (§12) | the [map joiner](2026-12-15_map-joiner.md) writes measured **`kerbs/`** (its step 9, later) | the validator and the editor use them (below) |
| C4 | the trajectory line not mentioned | the trajectory line is built (TODO 16): `look_ahead` reads `/world/road_ahead` | no new reader: it gets stop lines through behaviour, which **already** sends `stop_line` stops (from the planner's route stops and `lanes.yaml`). `/ego/ahead`'s note "No stop lines yet" is stale now: fixed in `docs/interfaces.yaml` in step 1 |
| C5 | MPPI and `aav_lane_pose` (Python) read lanes | MPPI went on 15 Dec (`save/mppi-2026-12-15`); lane pose is Rust (`aav_lane_pose/crates/lane-fix`); `mpc_lag` is `aav_mpc` (13 Dec) | MPPI out; lane pose reads `lanelet-map` directly; `lanemap-json` only for the Python tools |

---

## Who reads the lane layer

```text
 lanemap/*.yaml ──▶ lanelet-map: load all, validate ──┬─▶ planner (route on lanes, lane centre, pass)
                                                      ├─▶ behaviour ──▶ /world/road_ahead ──┬─▶ ego
                                                      │   (stop lines, lane bounds)          └─▶ look_ahead ─▶ the trajectory line
                                                      ├─▶ costmap (lane bounds)
                                                      ├─▶ the MPC's corridor (mpc-core corridor.rs)
                                                      ├─▶ lane pose (lane-fix, Rust)
                                                      ├─▶ map editor, web views (draw)
                                                      └─▶ lanemap-json ─▶ Python tools
```

| Reader | Reads it how | Notes |
|---|---|---|
| **Route** (which roads) | `street_router` (`router: campus`) keeps OpenStreetMap's **road** graph | a road route is enough for "which roads"; lanes start at the planner |
| **Planner** (which lane, its centre) | `LaneRouter::from_lanemap`, `lane_graph:=lanemap` | the design's step 3 |
| **Behaviour** (stops, lane bounds) | the same loader, a `lanemap:=` folder parameter | the design's step 4; its stops go out on `/world/road_ahead` |
| **The trajectory line** | **not directly**: `look_ahead` already reads `/world/road_ahead`, whose stops include `stop_line` | `road_why` can already say `stop_line`; the lane layer only changes where behaviour gets them |
| **The MPC's corridor** | `mpc-core`'s `corridor.rs` loads `lanemap/` through `lanelet-map` | not from `/world/road_ahead`: `aav_mpc`'s README says why (no `behaviour:=true` needed, no frame lag) |
| **Lane pose** | `lane-fix` (Rust) reads `lanelet-map` directly | no JSON hop |
| **Costmap** | lane bounds: soft (`solid`, `dashed`, `none`), hard (`kerb`) | the design's step 4 |
| **Screens** | the web views and the map editor draw lanes from the tiles | the views read `lanes/` today; `lanemap/` in step 8 (with the editor) |
| **Safety locks** | **never** | they read the raw sensors, not maps |

---

## How drives fix lanes

Three ways, smallest first. None changes a lane without a person.

**One history.** Every writer of a campus folder (the editor's lane save, `tile-join`) starts
from the linked folder and writes `chunks-<n+1>/`; only Approve moves the link, and a save is
refused if the link moved after the folder was opened. So a lane edit and a join never fork.

| Way | What | When |
|---|---|---|
| 1. Draw over the drive | the editor draws the joined NDT points (and the measured kerbs, once there) under the lanes; a person drags the lines | the design's step 8 + the joiner's step 5 |
| 2. Kerb check | a warning when a lane's `kerb` line has no measured kerb within **0.3 m** (from any tile: the layer is loaded whole), or a measured kerb crosses a lane. It lives in `map-tiles` (which depends on `lanelet-map`, not the other way), or takes the kerb lines as an argument. No `kerbs/`: the check does nothing, and the car still starts | after the joiner's step 9 |
| 3. Snap | in the editor, pick a lane line and a measured kerb: the line's points move onto it (one edit, undoable) | with way 2 |
| later | a paint picture from lidar intensity; lines snapped to paint | the design's §12; our NDT points keep x, y, z only |

```text
   kerb line (drawn)  ─────────────────────    ◀ 0.6 m off: a warning, drawn amber
   measured kerb      ═════════════════════      [Snap] moves the drawn line onto it
```

---

## The build order

The design's steps, with this page's changes. Each merges alone. Run `tools/test.sh`; steps
3, 4, 5 and 9 change launch files: `pixi run test` too.

| # | Step (lane-map design) | Change here | Needs |
|---|---|---|---|
| 1 | Format and reader, validator, `lanemap-json` | + `/ego/ahead`'s stale note fixed in `docs/interfaces.yaml`, then `interfaces.md` (C4) | - |
| 2 | Generator: `campus_lanelet.py`'s `.osm` through **`lanemap-import`** into `lanemap/`; `next_id` (lanes only) | no version bump (C1); one generation path, so gate 1's "same lanes" holds by construction (was 2 and 2b) | 1, the joiner's step 1 (writers keep layers) |
| 3 | Planner challenger `lane_graph:=lanemap` | none | 2 |
| 4 | Behaviour and costmap | none | 2 |
| 5 | The MPC's corridor loads `lanemap/` through `lanelet-map` (`aav_mpc`, not `mpc_lag`) | the corridor stays on the lane map, not `/world/road_ahead` (C5) | 2 |
| 6 | Python tools, the road world; lane pose (`lane-fix`) on `lanelet-map` | lane pose direct (C5) | 1 |
| 7 | League, gate 1 | none | 3, 4 |
| 8 | The editor edits lanes; the web views draw `lanemap/` | + draw measured kerbs and snap, once the joiner's step 9 is built; saves follow "one history" | 2, the joiner's step 5 |
| 8b | Kerb check | **new** (C3), in `map-tiles` | 1, the joiner's step 9 |
| 9 | The default | none; built 22 Dec | gate 2 |
| 10 | Clean-up 1 | keep `from_osm` in `lanemap-import` only (C2); remove `lanes/`, `lanes_from:=`, `Graph::Tiled` (`lattice-planner/src/tiled.rs`, `examples/lanelets.rs --tiles=`), the run-time `.osm` reads | gate 1 |
| 11 | Clean-up 2 | waits: [what blocks it](#step-11-what-blocks-it-22-dec) | gate 2 |

Steps 1 and 6 can start now; 5 after 2. Nothing waits on the car.

### Files and done-when for the changed steps

The lane-map design's table still holds for the others; where it says `version: 3`,
`mpc-lag` or `aav_lane_pose` (Python), read this page.

| # | Files | Done when |
|---|---|---|
| 1 | `lanelet-map/src/yaml.rs`, `validate.rs`, `bin/lanemap-json.rs`; `docs/interfaces.yaml` | tests: a lane layer round-trips; the validator's cases; `interfaces.md` in sync |
| 2 | `lanelet-map/src/bin/lanemap-import.rs`, `map-tiles/src/bin/tile-layers.rs` (`--lanemap`), `tools/campus_lanelet.py`; a small `.osm` fixture | tests: the fixture imports; the campus layer's lanes match `lanes.yaml`'s (gate 1's check); an old writer's folder is refused with a clear message. If `lanemap-import` becomes a pixi task: a README "Every command" row and a `docs/features.md` row |
| 5 | `aav_mpc/crates/mpc-core/src/corridor.rs`, the launch's `vehicle.mpc_corridor_params` | a test: the corridor from `lanemap/` equals the one from `lanes.yaml` on University Drive |
| 6 | `aav_lane_pose/crates/lane-fix`, `tools/lane_score.py`, `tools/lane_data.py` | their tests on `lanemap/` |
| 8 | `map-edit/src/tiles.rs`, the web views' lane drawing | the editor saves a moved line into `chunks-<n+1>/`; the views draw `lanemap/` |
| 8b | `map-tiles/src/kerb_check.rs` | tests: a line 0.6 m off warns; a kerb crossing a lane warns; no `kerbs/`, no warning |
| 10 | the files above, after a `save/` tag | `lanes_from:=` gone; `pixi run test` green |

---

## Open questions

| # | Question | Options | Recommended |
|---|---|---|---|
| DQ1 | A new manifest version for `lanemap/`? | a) bump to 4; b) **no: a new layer name** | **b**: readers since 5 Dec skip it; the lane map's own file has `version: 1` |
| DQ2 | Keep the Lanelet2 reader after step 10? | a) delete it; b) **keep it as `lanemap-import` only** | **b**: Ben's "importer only"; other teams' maps come as `.osm` |
| DQ3 | Should the route level (`street_router`) read lanes? | a) yes; b) **no: roads for the route, lanes from the planner down**, with a failure row (below) | **b**: one change at a time; revisit when one-way lanes on a two-way road matter |
| DQ4 | Does the trajectory line read the lane layer itself? | a) yes; b) **no: through `/world/road_ahead`** | **b**: one writer of "where the car must stop" (behaviour) |
| DQ5 | The kerb check's distance | a) 0.15 m; b) **0.3 m**, a warning; c) 0.5 m | **b**: the joiner's kerbs agree within 0.2 m, plus a margin; revisit with RTK |
| DQ7 | Do kerbs share the lane id space? | a) yes; b) **no: kerbs have their own ids** | **b**: kerbs are remade on every join; nothing refers to one by id (review) |
| DQ8 | One folder history for lane edits and joins? | a) separate; b) **one: every writer from the linked folder, only Approve moves it** | **b**: no forks, no clashing ids |
| DQ6 | May a drive change a lane by itself? | a) yes, snap automatically; b) **no: a warning, then a person snaps** | **b**: lanes carry rules; a person owns them (the joiner's DQ3) |

---

## When the road route and the lanes disagree

`street_router` routes on OpenStreetMap's roads; lanes come from the edited layer. If the
editor closes or one-ways a lane, the road route can ask for a way no lane gives.

| Failure | What happens | Test |
|---|---|---|
| a road edge with no lanes | the validator warns at load | step 1's cases |
| the planner finds no lane path for the road route | it says "no lane path for road route"; behaviour stops (no goal is driven half-way) | step 3: a closed lane on the route |

---

## Built

### Step 1 (17 Dec): format, reader, validator, `lanemap-json`

| Point | The design said | Built |
|---|---|---|
| Where | `lanelet-map/src/yaml.rs`, `validate.rs`, `bin/lanemap-json.rs` | those, and `lane_at.rs` (the lane at a point, for behaviour, the corridor and lane pose) and `import.rs` (the importer's library, for step 2) |
| The model | "extend `lanelet-map`" | `LaneLayer::map()` builds the same `LaneletMap` the `.osm` gives, so routing, centres, `stops_on` and `half_widths` are one code: a `reversed` lane reads its lines last point to first; a stop line is a stop rule; `next` and `left_lane`/`right_lane` (over a crossable line) are the graph |
| Writer | exact rules in the README | in `yaml.rs`'s header: lines, lanes, stops by id; flow style for lines and stop lines; 2 decimals; a field at its default left out. A round trip is exact (a test) |
| Refusal | "under version 3" (C1: missing or 0 `layers.lanemap`) | `LayerError::NoLayer`, `Count`, `Parse` (names the file), `Invalid` (the validator's errors) |
| Reachable | error both ways | **"no way in" is a warning**: an imported map's roads start at its edge (the campus's box), where a lane is driven only away from it. "No way out" stays an error unless `dead_end` |
| Margins | from `vehicle.yaml` | through the caller (`Checks`): the crate reads no car file; 0 turns a check off |
| Hard bounds | soft `solid`/`dashed`/`none`, hard `kerb` | across the lanes beside (`left_lane`, `right_lane`, `opposite`) to a kerb; where none is drawn, `EDGE_INSET` (0.5 m) beyond the last line, as `lanes.yaml` takes its kerbs. Driven the wrong way in a lane: its `opposite` (as a two-way road's lane is the one the car faces) |
| L3 (load under 1 s) | measured in step 1 | measured in step 2, on the campus's imported layer |

### Step 2 (17 Dec): the generator

| Point | The plan said | Built |
|---|---|---|
| One path | `campus_lanelet.py`'s `.osm` through `lanemap-import` | `campus_lanelet.write_lanemap` runs `lanemap-import` into `maps/campus/lanemap.yaml`; `campus_world.py` passes it to `tile-layers --lanemap`. `pixi run campus` does both; no new pixi task |
| Points | 2 decimals | **3 (1 mm)**: at 1 cm three campus joins lost their pairing across the lane (the 11° test) and their centres moved 6-12 cm |
| Two-way middles | not said | `campus_lanelet.py` draws a middle once a way: where both lie on each other (69 places) they become one line, the second way's lanes `reversed`, the two `opposite`. Elsewhere the two ways end at different places: each keeps its own line, and the lane at a point finds the lane beside by its line lying on ours (no link) |
| Stop lines | the count matches | 98, Lanelet2's; each of `lanes.yaml`'s 85 (one a sign, across all its lanes) within half a lane of one. On short roads 6 lanes run on past their line (a warning), and 2 lines stood before their too-short lane: given to the lane leading in that they lie across, the bar where it was |
| Gate 1's check | the six legs' lanes, centres within 5 cm | `map-tiles/tests/lanemap.rs` (with the campus there): every one of the 2,901 lanes, centres within 5 cm both ways, the same followers; the legs are routed in step 3 and driven in step 7 |
| L3 | the campus under 1 s | **0.17 s** (read, the model built, validated; M-series laptop, release). The Orin: when it is up |
| An old writer's folder | refused, clearly | `NoLayer`: "layers.lanemap is missing or 0 ... rewritten by an old writer; make it again" (a test) |
| The campus's tiles | `pixi run campus` | made into **`maps/campus/chunks-1/`** (clones of `chunks/` plus `lanemap/`), so the folder every reader opens today is untouched until gate 2; `lanemap:=` names it (steps 3-6) |

### Step 3 (17 Dec): the planner challenger

| Point | The plan said | Built |
|---|---|---|
| The router | `LaneRouter::from_lanemap` | that: the lane layer loaded whole and validated, routed by the same code as `lanelet2` (one model) |
| The switch | `lane_graph:=lanemap` | that, and **`lanemap:=`** (a tiles folder; empty: `<the lane map's folder>/chunks`), checked at launch (`lane_map.lanemap_folder`): a folder without the layer refused there, and by the planner. `lanes_from:=tiles` with it: refused. The league's option: `path:=lane_lanemap` |
| "No lane path for road route" | the planner says it; behaviour stops | both ends on lanes and no lane path: **no plan** (`Fallback::NoLanePath`, the status says "no lane path for road route"), so the navigator fails the goal and the car stays; nothing in behaviour needed. Ends off the lanes (a lot): the lattice, as before |
| Gate 1's check | the six legs route as `lanelet2` | `lattice-planner/tests/lanemap.rs`: the six campus legs' lane lines **0.000 m** apart from Lanelet2's (legs 0 and 3 start in lot P4: no line for either) |

### Step 4 (17 Dec): behaviour and the costmap

| Point | The plan said | Built |
|---|---|---|
| Behaviour | the same loader, a `lanemap:=` folder parameter | `behaviour-core`'s `LaneMap::from_lanemap` and `lanes::load_lanemap`: the car's lane from `LaneletMap::lane_at` (soft bounds its lines, hard ones across the lanes beside to a kerb); the stop lines as map stops (each bar's middle, the way its first lane runs). The node's `lanemap` parameter wins over `lane_map` and `map_stops` |
| Costmap | soft and hard bounds | `costmap::lanes::roads_from_lanemap`: each lane a road of its own for the one cost shape. A lane with one going the other way over its left line: a two-way road on that line (so the oncoming lane costs `wrong_lane`); else a one-way road of one lane. The block `{"lanemap": folder}` |
| The switch | one folder | `navigation.launch.py`: `lanemap:=` (or `lane_graph:=lanemap`) gives the planner, behaviour and the costmap's lanes (`lane_costs:=` on) the same folder (`lane_map.lanemap_for`) |
| Tests | the same as `lanes.yaml` | a hand two-way road: behaviour's lane, its four edges and the stop line the same as `lanes.yaml`'s (1e-9 m); the costmap's grid cell for cell the same, before and after a route. The campus: all 85 `lanes.yaml` stop lines within 1.8 m, the same way; its lanes found at 420 of 420 points, centres 0.25 m apart (median); 2,901 lanes drawn as roads (2,128 two-way) in 0.16 s |
| Not the same | | `lanes.yaml` also paints the public roads round the campus (Bronson Avenue, Riverside Drive, Prince of Wales Drive, their ramps). The campus's Lanelet2 map, so the lane layer, leaves them out: there the road ahead has no lane |

### Step 5 (18 Dec): the MPC's corridor

| Point | The plan said | Built |
|---|---|---|
| Where | `mpc-core/src/corridor.rs`, `vehicle.mpc_corridor_params` | `Lanes::load_lanemap` (through behaviour's reader, one copy); the node's `corridor.lanemap` wins over `corridor.lane_map`; `part_follower.launch.py` passes `lanemap:=` (or `lane_graph:=lanemap`) |
| The kerb | not said | the campus's Lanelet2 lanes ran to the kerb with a `solid` line there, where `lanes.yaml` paints its edge line 0.5 m in: every room was 0.5 m wider on the kerb side. Now `campus_lanelet.py` draws that line as a kerb (`curbstone`; the same map otherwise, byte for byte), and a lane's soft bound at a kerb is `EDGE_INSET` inside it (`lane_at`); the costmap's road ends at a kerb line |
| The test | the corridor from `lanemap/` equals `lanes.yaml`'s on University Drive | a hand road: the same to 1e-9 m. University Drive, both ways (its one-way stretches their own way): 3,244 samples, the rooms **0.00 m** apart (median), 0.27 m at 90 % (the junctions, where the lanes end short and the joins curve); 2 samples known in only one |
| Regenerated | | `maps/campus/campus.osm` and `lanemap.yaml` (the tool's own outputs), and `maps/campus/chunks-1/lanemap/`; `chunks/` untouched |

### Step 6 (18 Dec): the Python tools, the road world, lane pose

| Point | The plan said | Built |
|---|---|---|
| Python | `lanemap-json` | `lanemap-json --lane-at` answers `lane_at` a line at a time; `aav_description` `lane_map.LaneLayerLanes` keeps one running and is asked as a `LaneMap` is. Each answer and each lane in the JSON carries `two_way` (`oncoming_beside`) |
| `lane_score.py` | on `lanemap/` | `--lanemap <tiles>`; a test: a 7 m two-way road scores the same both ways (keep right, the pass). Not the same: a lane ends 0.5 m past its own line, `lanes.yaml`'s road 0.5 m past its kerb |
| `lane_data.py` | on `lanemap/` | `--lanemap`, `painted_layer`: a kerb's white edge line 0.5 m in, a two-way lane's left line yellow, joins unpainted, a middle drawn once a way painted once. The road world's labels the same as from `road.lanes.yaml` (a test); the campus, 1,763 painted lines in 11 s |
| The road world | `road.lanes.yaml` converted once | `aav_sim_models/worlds/road.lanemap/` (in git, 4 small files): the lane's two lines, east and west over them (`reversed`), split at the stop line (25 m). `sim.launch.py lanemap:=world` (and `lane_graph:=lanemap` with none given) reads each world's own; the campus's is `maps/campus/chunks-1` |
| Lane pose | `lanelet-map` directly | through behaviour's reader (one copy): the node's `lanemap` parameter; `localization.launch.py lanemap:=` (Rust only). A test: the road world's layer gives the same fixes and refusals as its `lanes.yaml` |
| Found | | a one-lane road both ways is two lanes over the same lines: walking to the kerb went back and forth between them (hard bounds 22.75 m). The same strip is no longer "beyond" (a test) |

### Step 7 (18 Dec): the league, gate 1

| Point | The plan said | Built |
|---|---|---|
| Runs | `lane_graph:=lanemap` against `lanelet2` and `lanes_yaml` | University and the campus tours, MPC: the lane layer 2 runs, `lanes.yaml` 2, Lanelet2 1 ([Trials](../history/trials-2026-12.md#the-lane-layer-gate-1-18-dec)) |
| Gate 1 | the same lanes, the league within one run's noise | **passes**: every leg reached (12/12); sway 0.046 / 0.129 against Lanelet2's 0.048 / 0.123 (University / campus) |
| Gate 2's look | | not run (3 runs a leg, the lot too). Against `lanes.yaml` (0.041 / 0.112) these 2 runs sway 12 % and 15 % more: over the 10 % bar so far |

### Step 8 (18 Dec): the editor edits lanes; the views draw `lanemap/`

| Point | The plan said | Built |
|---|---|---|
| Edits | move a line | `map-edit` `lanes.rs`: `LaneEditor` (`MoveLine`, `MovePoint`, `Paint`; undo), the layer read never changed |
| The save | `chunks-<n+1>/`, one history | `save`: refused if the link names another folder than at open, or on a validator error; a new `chunks-<n+1>/` sharing the other files (hard links), `edits.yaml` with `from:`. Until the joiner's link (its step 4) `chunks` is a real folder: the check is that it is the same one. Approve (its step 5) is not built: nothing moves the link |
| The window | | `map_edit` draws a tiles folder's lane layer and has a Lanes tool (L): drag a point; **Undo lane edit**, **Save lanes**. Built, not tried by a person |
| The views | draw `lanemap/` | world-view's `Layer::Lanemap` streams `lanemap/i_j.yaml` (`lanes::drawn_lanemap`); the whole-file asset is `lanemap.yaml`; the developer window's `--lanes` takes a tiles folder or a `lanemap.yaml` |
| Not yet | NDT points under the lanes, snap | the joiner's steps 5 and 9 |

### Step 8b (18 Dec): the kerb check

| Point | The plan said | Built |
|---|---|---|
| Where | `map-tiles/src/kerb_check.rs` | that: `read_kerbs` (`kerbs/`, the joiner's format), `check`, `check_folder`; `tile-layers --lanemap` prints its warnings, the editor's Save lanes notes them |
| Rules | 0.3 m (DQ5); a kerb across a lane | a drawn kerb line sampled every 1 m: over 0.3 m from every measured kerb, a warning; a measured kerb crossing a lane's centre, a warning |
| No `kerbs/` | does nothing, the car starts | no warning (every folder today) |
| Tests | 0.6 m off warns; across a lane warns; none, none | those, and 0.2 m off is quiet |

### Step 10 (18 Dec): clean-up 1

| Point | The plan said | Built |
|---|---|---|
| Tag | `save/` first | `save/lanes-osm-2026-12-18` (pushed) |
| Planner | `Graph::Tiled`, `tiled.rs`, `--tiles=` | gone; no `.osm` read in the node (`lane_graph:=lanelet2` gone too, `LANE_GRAPHS` = `lanes_yaml`, `lanemap`); `examples/lanelets.rs` compares `lanes.yaml` with the lane layer |
| `lanes_from:=` | gone | gone from the launches, `vehicle.py`, `lane_map.py` (`with_tiles`, `tiles_beside`, `lanelet2_beside`) |
| `lanes/` | gone | `map-tiles` `lanes.rs`, `Layer::Lanes`, `road_graph`, `tile-layers --osm`; an old folder's `lanes` and `road_graph` are skipped and kept. The views stream `lanemap/` and fetch `lanemap.yaml`, not `campus.osm` |
| `from_osm` | in `lanemap-import` only | the importers only: `lanemap-import`, and the map editor's save of a drive's `lanes.osm` (now imported into `lanemap/`); `lanelet-route` reads a tiles folder; tests compare with Lanelet2 |
| Kept | | `campus.osm` (`lanemap-import`'s input), `campus_lanelet.py`. `maps/campus/chunks` keeps its old `lanes/` until `pixi run campus` runs again (not run here) |

### Gate 2 (19 Dec)

| Point | The plan said | Found |
|---|---|---|
| Runs | 3 a leg, the lot, the campus, University; sway at most 10 % above `lanes.yaml`'s | **not passed**: the lot ties (0.021 / 0.020), the campus +9 % inside the spread (0.120 / 0.110), University +29 % (0.049 / 0.038); every leg reached ([Trials](../history/trials-2026-12.md#the-lane-layer-gate-2-19-dec)) |
| The lot | | `lane_graph:=lanemap` refused to start on a world with no lanes: now the lattice alone, as `lanes_yaml` there |
| Fixed | | (1) a "detour" route the lattice drove anyway: the lattice's own path decides; (2) a lane at a kerb: its centre between its line and the edge line, as `lanes.yaml`'s (was 0.25 m nearer the kerb); joins eased between; (3) the route line simplified to 5 cm before its corners are rounded. On University Drive the two lines now lie 0.00 m apart (median), bending alike (a test) |
| Left | | lot P4's aisles are lanes in the layer (none in `lanes.yaml`), with joins at 1.3-1.8 m radius, tighter than the car: the two legs from P4 sway 0.147 / 0.110 and 0.152 / 0.133. Next: those joins no tighter than the car, or lots left to the lattice; gate 2 again |
| Again (afternoon) | | the importer's joins in P4 were never tighter than the car (the planner's rounding was, 1.7 m of 95); the aisles' way turned 150° more. So the lots go to the lattice: a lane's `kind` is `parking_aisle` (OpenStreetMap's `service=parking_aisle`), kept in the map, left out of the planner's routing. Out of the lot now ties (0.111 / 0.111), onto University Drive 0.133 / 0.097. **Still not passed**: University +29 % (0.045 / 0.035), campus +18 % (0.124 / 0.105), outside the spread ([Trials](../history/trials-2026-12.md#the-lane-layer-gate-2-again-19-dec-afternoon)). Steps 9 and 11 wait; next, the turns |
| Third time (20 Dec) | | the turns: `campus_lanelet.py`'s joins kept the widest radius, so a right turn swung past its lane and back at full lock (onto University Drive: -91° against -67°). Now the join that bends least (90 %: 1.13 to 0.75 1/m). **Passed**: lot 0.022 / 0.021, University 0.038 / 0.037 (+3 %), campus 0.108 / 0.100 (+8 %); in the lane on the campus 97 % against 91 % ([Trials](../history/trials-2026-12.md#the-lane-layer-gate-2-the-third-time-20-dec)). Steps 9 and 11 are bigger than one change (the launch defaults, `chunks-1` made again or `lanemap:=world` moved, worlds with no lane layer): a TODO row |

### Step 9 (22 Dec): the default

| Point | The plan said | Built |
|---|---|---|
| The switch | `stacks.yaml`'s `lane` pick and `DEFAULT_LANE_GRAPH` | both `lanemap`, and `lane_jerk`'s. `lane_lanemap` went (it is `lane` now); `lane_yaml` keeps `lanes.yaml`'s roads to compare until step 11 |
| One resolver | | `lane_map.lane_layer(given, graph, lanes_yaml)`: the map, the folder, and why none. `lanemap:=` typed by hand without a layer: refused. The default with no layer in the tiles beside the lane map: `lanes.yaml`, the reason said in one line, **never refused**. No lane map at all (the lot): the lattice alone |
| The sim | `lanemap:=world` | the default; the campus's is now **`maps/campus/chunks`** (the tiles every reader opens; `pixi run campus` writes the layer there since 20 Dec). `chunks-1` (18 Dec's copy) is read by nothing. A world with a lane map but no lane layer (`lane_map:=` on the lot), or neither (the proving ground): `lanes.yaml`, or the lattice alone, said |
| The car | | `car.launch.py` resolves the layer once, in the tiles beside the car's lane map (`~/aav/maps/campus/chunks`, `pixi run campus --to-orin`), and gives it to navigation and lane pose. Tiles copied before the layer: `lanes.yaml`, said |
| Navigation | | `navigation.launch.py` alone: the tiles beside its lane map, the same fallback; the MPC's corridor the same (`part_follower.launch.py`) |
| Tests | | launch tests (sim, car, navigation): the default reads the layer; no layer, no refusal; typed by hand, refused. The campus tests (behaviour, the costmap, the corridor) now read `maps/campus/chunks`: they pass on it (419 of 419 lanes found, 2,939 lanes drawn, University Drive's rooms 0.00 m apart, median) |
| Not run | | the tours with the new default (the sim lane is another session's): the lot, University, the campus |

### Step 11: what blocks it (22 Dec)

`lanes.yaml` is more than the lane parts' map. These still read it, and the lane layer
can't stand in for them yet, so step 11 waits (no `save/lanes-yaml` tag yet):

| Reader | What it takes from `lanes.yaml` | What the lane layer lacks |
|---|---|---|
| Ravensim's cameras (`camera-core` `paint.rs`) | ~~the road paint: centre, lane, edge lines, `sides:`~~ built 22 Dec (below); still the lots' stall lines (`stalls:`) | the lots' paint: a `stalls` item in the layer, or a lot layer |
| the public roads round the campus | Bronson Avenue, Riverside Drive, Prince of Wales Drive and their ramps | not in the campus's Lanelet2 map, so not in the layer: no paint, no lane there |
| the HUD's street map (`map-core` `campus.rs`), the browser's MAP (`world-view` `campus_map.rs`) | each road's centre line, width and way | a road-level view of the layer, or each drawn from lanes (below) |
| the world view and the web views (`world-view` `view.rs`'s `PAINT_FILE`; `aav_web_views` `scene.rs`, `cubes.rs`) | the paint (`camera_core::paint`), and `cubes.rs`'s lane centres with their arrows | nothing: the views fetch `lanemap.yaml` already (`LANES_FILE`); the paint is one call (below) |
| `tile-layers --stops` (`campus_world.py`) | the tiles' `stops/` layer | stops from the layer's stop lines |
| `campus_world.py`, `road_world.py` | they write `lanes.yaml` (and `--to-orin` copies it to the car) | |
| `sim_check.py`, `stand_stills.py`, `lane_score.py`, `showcase_scenes.py` | the road world's stop line, scoring lanes | `--lanemap` exists for `lane_score.py` only |
| behaviour's `lane_map`/`map_stops`, lane pose's `lane_map`, the corridor's `lane_map` | the fallback where the tiles have no layer | every world and the car with a layer first |

Next: the views from the layer (below), the public roads drawn into the layer (or left
to the lattice), stops from the layer, the lots' stall lines; then step 11.

### The paint from the layer (22 Dec)

| Point | Built |
|---|---|
| The paint | `lanelet-map` `paint.rs`, `LaneLayer::road_paint()` (no ROS, no engine): each painted lane's lines (`kind` trunk to tertiary, or none: the road world's). A kerb: a white edge line 0.5 m (`EDGE_INSET`) inside it. A solid or dashed line: yellow where a lane the other way lies beyond it (`oncoming_beside`, halfway along), else white; solid or dashed as drawn. `none`: unpainted. Stop lines across their lanes, facing their traffic. A line drawn twice (the campus's two middles) painted once (0.2 m) |
| `sides:` | not needed: the layer's lanes stop short of every junction, so the edge lines end before a side road's mouth; service roads, aisles and driveways are lanes with no paint |
| The cameras | `camera-core` `paint_source.rs`: the world's lane layer (`<world>.lanemap/`, else `chunks/` beside the world), else `lanes.yaml`, said in one `road paint:` line, as `lane_map.lane_layer`; `--paint-from lanes_yaml`, `--lanemap DIR` (refused without a layer). The lots' stall lines still from `lanes.yaml`. `lane_data.py` paints its pictures from the map it labels from (`--paint-from`) |
| Not plumbed | `sim.launch.py`'s `lane_graph:=lanes_yaml` and a `lanemap:=` typed by hand don't reach the cameras yet (`ravensim.launch.py` → `sim_cameras_command` → `--paint-from`, `--lanemap`); the default is the same folder (`lanemap:=world`) |

On the campus (`camera-core` `tests/campus_paint.rs`; every `lanes.yaml` line sampled each
0.5 m, the nearest layer line of its colour, 0.3 m tolerance; junctions: 12 m of a road's end):

| Roads | Samples | Within 0.3 m | Away from junctions | Median | p95 | Solid/dashed differs |
|---|---|---|---|---|---|---|
| the campus's own (University, Colonel By, Library, Campus Ave, Sunnyside, ...) | 38,963 | 86 % | 96 % | 0.000 m | 0.002 m | 24 % |
| the public roads (primary, trunk: Bronson, Riverside, Prince of Wales, their ramps) | 49,616 | 0 % | 0 % | | | |

The other way, 99 % of the layer's paint lies on a `lanes.yaml` line. What differs:

| Difference | Why | Fix |
|---|---|---|
| no paint on the public roads | not in the campus's Lanelet2 map | the public roads into the layer |
| two-way centres solid, not dashed (24 % of the lines) | `campus_lanelet.py` draws every middle `solid` | its middle's subtype from `campus_world.py`'s `lane_paint` (`dashed`, `solid`; `double` has no paint word yet), then `pixi run campus` |
| gaps at junctions longer (the lanes' setback: half the widest road met and 1 m, a side) | the layer's lanes stop short of junctions | none needed: no paint in a junction |
| five short one-way tertiary pieces near (0, 320) not covered (the unnamed ones) | not in the layer's lanes | look at `campus_site.yaml`'s kinds |

The views, each:

| View | Needs |
|---|---|
| the world view, the web views' paint (`view.rs`) | when `LANES_FILE` comes, `LaneLayer::from_yaml` then `road_paint()`, `paint::from_road_paint`; the World panel asks for `LANES_FILE` too; `lanes.yaml` keeps the stalls; which wins when both come, and its tests (about an hour) |
| `cubes.rs`'s lane arrows (`lane_centres`) | the layer's lanes' centres (`LaneLayer::map()`'s `Lanelet::centre`, the painted ones) in place of `lane_centres_from_yaml` |
| the HUD's street map (`map-core` `campus.rs`), the browser's MAP (`campus_map.rs`) | roads, not paint: each road's centre line, width and way. From the layer: each lane's polygon (its two lines), drawn filled; or the lanes joined back into roads by `road` name. A design choice, not one call |

## Self-review (15 Dec)

| Check | Result |
|---|---|
| Overlap with the lane-map design | none repeated: this page lists changes and the order |
| Paths and names checked | `lanelet-map/src/` contents; `map-tiles/src/manifest.rs` version 3 = scene; `/world/road_ahead` (pub behaviour, sub ego, look_ahead); `/ego/ahead`'s "No stop lines yet"; `street_router` `router: campus` |
| New names, marked new | `lanemap-import`, step 8b (2b joined into 2 on review) |
