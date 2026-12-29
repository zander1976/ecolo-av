# Map tiles: every layer in one chunk

Ben, 1 Dec: "a route format that includes, costmaps, ndt, rodes, lane marking, static
ojects, etc all together that is chuncked and loaded as we go".

**RavenTiles version 3** (5 Dec: the `scene` layer, the world's meshes). The map is still
cut into fixed 64 m squares (chunks). Each chunk carries **every layer**, and one reader
loads them all.

## Quick start

```sh
pixi run campus                                   # makes maps/campus/chunks/, every layer
pixi run map-edit maps/campus/chunks              # look at it: the map editor
pixi run map-edit maps/campus/chunks --around 300,600 --reach 2    # somewhere else
```

The map editor opens the 7 x 7 chunks round `--around` (map metres; 0,0 is the datum, in
the middle of campus). Tick the **Lanes**, **Stop lines** and **Objects** layers on and off.

![The campus's tiles in the map editor: lanes, stop lines, buildings, trees](img/map-tiles-campus.jpg)

The editor on the campus's tiles (2 Dec, its own `--screenshot`): white lane lines
(dashed where a lane change is allowed), red stop lines, buildings (orange), trees (green)
and fences (violet), over the street map and the 64 m chunks.

## What a tile holds

```text
 maps/campus/chunks/
 ├── chunks.yaml        the manifest: version, grid, layers, datum
 ├── fine/3_2.pgm       costmap, 0.25 m cells
 ├── coarse/3_2.pgm     costmap, 1 m cells
 ├── ndt/3_2.pcd        NDT's points
 ├── stops/3_2.yaml     the stop lines in it
 ├── objects/3_2.yaml   the static objects touching it
 ├── scene/3_2.bin      the world's meshes in it (version 3)
 ├── cells/3_2.bin      the static cells: 1 m cubes of what never moves
 ├── lamps/3_2.yaml     the street lamps standing in it
 ├── lanemap/3_2.yaml   the lane layer: our own lines, lanes, stop lines
 └── kerbs/3_2.yaml     the kerbs measured from drives (kerb-bake)  ◀ new
```

Chunk `3_2` is 3 squares east and 2 north of the grid's origin.

| Layer | File | Holds | Made by |
|---|---|---|---|
| fine, coarse | `.pgm` | the costmap: free, taken, unknown | `chunk-map` (map-chunks) |
| ndt | `.pcd` | NDT's points | `ndt-chunks` (ndt-core) |
| **stops** | `.yaml` | each stop line whose middle is in the chunk: x, y, heading, road | `tile-layers` |
| **objects** | `.yaml` | each object whose outline touches the chunk: id, class, outline, height, source | `tile-layers`; the map editor's save |
| **scene** | `.bin` | the world's meshes (`campus.sdf`'s visuals, the water left whole): each triangle in the chunk that holds its middle; one part per shape | `tile-layers --scene campus.sdf` |
| **cells** | `.bin` | the 1 m cubes (NDT's finest) that hold anything that never moves: NDT's points, and the world's bodies NDT's map lacks (the stop signs) | `tools/map_cells.py` |
| **lamps** | `.yaml` | each street lamp whose foot is in the chunk: foot, height, arm, the ground under its head ([campus.md](campus.md#the-street-lamps-6-dec)); drawn only, no body | `tools/campus_world.py` |
| **lanemap** | `.yaml` | the lane layer: each line, lane and stop line whose first point is in the chunk, whole ([below](#the-lane-layer)) | `tile-layers --lanemap` (from `lanemap-import`) |
| **kerbs** | `.yaml` | each kerb a drive measured whose middle is in the chunk, whole: points, height, how many drives saw it, its area ([below](#kerbs-from-drives-kerb-bake)) | `kerb-bake`, after `tile-join` |

A chunk with nothing in a layer has no file there.

**Lanelet2's `lanes/` layer went on 18 Dec** (the lane layer plan's step 10; git tag
`save/lanes-osm-2026-12-18`): each chunk's lanelets as `.osm`, and the manifest's
`road_graph` naming the whole `campus.osm`. The lane layer holds the lanes now; only
`lanemap-import` reads a `.osm`. An older folder's `lanes/` and `road_graph` are skipped
and kept, never read.

## The manifest

```yaml
version: 3                 # 3: scene; 2: stops, objects; 1 (or none): costmap and NDT
origin: [-900.0, -900.0]   # chunk 0_0's lower-left corner (m, map frame)
size: 64.0                 # a chunk's side (m)
layers: {fine: 625, coarse: 625, ndt: 699, stops: 48, objects: 1422, scene: 6226, lanemap: 258}
datum: [45.386, -75.696]   # where the map frame is on the Earth
next_id: 52048             # the lane layer's next new id
joined: [...]              # each area the map joiner put in (below)
```

| Field | Why |
|---|---|
| `version` | a reader knows what it may find; an old folder still loads. A newer version than the reader's is refused, and said |
| `layers` | which layers are there: "not there" is different from "nothing here" |
| `next_id` | the lane layer's next new id: never given twice, by the importer or the editor |
| `joined` | each area the map joiner put in, oldest first: [Joining a driven area](#joining-a-driven-area-tile-join) |

A rewrite keeps what the writer doesn't know: the layers it skips (`cells`, `lamps`,
`voxels`) with their counts, and every key it has no field for (17 Dec).

**Versions** (R3 of the screens in the browser, settled 5 Dec):

| Reader | A version 3 folder |
|---|---|
| built before 5 Dec | refused: "unknown variant `scene`". A refusal, never a wrong map: run `pixi run campus` with the reader's own code, or update the reader |
| from 5 Dec | reads the version first, then skips a layer name it doesn't know (`Manifest::skipped`): the next new layer needs no new version |

## The scene layer

The world's meshes, cut so the browser streams only the ones round its camera
([the design](designs/2026-12-05_screens-in-the-browser.md#9-the-chunk-streamer), step 3).

```text
  scene/<i>_<j>.bin        little-endian
  0   "AAVS", u16 version 1, u16 materials M, i32 i, i32 j, f64 x, f64 y (corner)
  32  M x: name, sRGB colour, roughness, metallic, flags (1: picture coordinates, 2: corner colours)
      M x: positions, normals, [picture coordinates], [corner colours], triangles
```

| Rule | Why |
|---|---|
| a triangle goes to the chunk holding its middle; it is never cut | no seams to stitch |
| triangles longer than 32 m are split first | none sticks out of its chunk by more |
| the water stays whole (`water.obj`) | its moving surface is one shape |
| a part's name is the `campus.sdf` shape it came from | the views draw it with that shape's look (`world-look`) |

The code: `map_chunks::scene` (the bytes, no files: the browser's build reads it),
`map_tiles::scene` (the cut; `soups_from_world` behind the `sdf` feature).

| The campus (5 Dec) | |
|---|---|
| chunks with a scene file | 6,226 (most are the far grass sheet's small pieces) |
| raw | 223 MB |
| on the wire, the whole layer | 47.7 MB gzip, 41.0 MB brotli -q 9 (`tools/views_assets.py`) |
| the 200 m round the car | about 60 chunks, 1.8 MB brotli |

## The cells layer

Ben, 5 Dec: "The map should know about the ndt cubes ... bake them into the map". The
browser's CUBES view draws them blue, lighter the higher, and calls a lidar cube in one
(or beside one, 1 cell) the map's, never a moving thing's.

```text
  cells/<i>_<j>.bin        little-endian
  0   "AAVC", u8 version 1, 3 zero bytes, f32 the cell's side (1 m), u32 cells N
  12  N x: u8 x, u8 y (cells from the chunk's south-west corner), i16 z (cells from 0)
```

| Rule | Why |
|---|---|
| a new layer name, no new version | readers from 5 Dec skip a layer they don't know |
| from `ndt/` (or `--points DIR`: a drive's NDT map) | the guessed map today; a driven one later, the same file |
| the stop signs from the world file and the model's own mesh | Ravensim's lidar sees them; NDT's guessed map doesn't hold them |
| made by `pixi run campus` (after `tile-layers`) | one command makes the whole map |

| The campus (5 Dec) | |
|---|---|
| points | 12,290,010 NDT points and 85 stop signs |
| cells | 1,142,729 in 699 chunk files, 6.1 MB raw, 3.3 MB brotli; about 9 s |

The code: `tools/map_cells.py` (writes; tested), `world_view::cells` (reads, draws, and
says which lidar cubes the map explains; builds for the browser).

## The lane layer

Our own lane map (Ben, 2 Dec: "We don't want xml and JOSM"): Lanelet2's model in our own
YAML, one file a tile ([the design](designs/2026-12-03_lane-map.md), [the build plan](designs/2026-12-15_lane-layer-plan.md)).

```text
 campus.osm ──lanemap-import──▶ lanemap.yaml ──tile-layers --lanemap──▶ chunks/lanemap/i_j.yaml
                                                                        chunks.yaml: layers.lanemap, next_id
```

| Rule | Why |
|---|---|
| each item in **one** file, its home tile: its first point's (a lane's: its `left` line's first) | an edit changes one file |
| never cut at a tile's edge | no joining code |
| every reader loads the **whole** layer at start-up (`lanelet-map`'s `LaneLayer::load_checked`) | routing sees the whole map; the campus loads and validates in 0.17 s |
| no `layers.lanemap` (or 0), a tile missing, a bad file, a validator error: the reader **refuses to start** | a stop line is never silently missing |
| `next_id`: the next new id, any kind; writers raise it, never lower it | ids are never reused |
| no new manifest version | readers since 5 Dec skip a layer they don't know |

One tile's file:

```yaml
version: 1
lines:
- {id: 12, paint: kerb, points: [[-708.0, -768.2], [-660.0, -768.2]]}
- {id: 13, paint: solid, points: [[-708.0, -764.7], [-660.0, -764.7]]}
lanes:
- id: 40
  left: 13
  right: 12
  next: [41]
  opposite: 43
  stop: 90
  road: "Library Road"
stops:
- {id: 90, lanes: [40], points: [[-660.0, -768.2], [-660.0, -764.7]]}
```

| The campus (17 Dec, from `campus.osm`) | |
|---|---|
| lanes, lines, stop lines | 2,901, 5,679, 98 (Lanelet2's 98; each of `lanes.yaml`'s 85 stops has one within half a lane) |
| two-way middles drawn once a way, made one | 69 (the rest end at different places each way: each keeps its own line) |
| files | 258 |
| validator | 0 errors; warnings: 14 lanes coming in from the map's edge, 6 stop lines a short lane runs on past, 97 widths, 544 joins tighter than the planning radius |

**The kerb check** (`kerb_check`, 18 Dec): each `kerb` line against the tiles' mapped
kerbs (`kerbs/`, [kerb-bake](#kerbs-from-drives-kerb-bake) makes it). Warnings only, printed by `tile-layers
--lanemap` and the map editor's save:

| Warning | Means |
|---|---|
| a kerb line off every kerb | a `kerb` line more than 0.3 m from every mapped kerb |
| a kerb across a lane | a mapped kerb crosses a lane between its lines |

No `kerbs/` folder (every map until an area is baked): no warnings.

## Objects

```yaml
objects:
- id: 17
  class: building          # tree, building, parked_car, pole, other
  ring: [[1, 2], [9, 2], [9, 7], [1, 7]]   # outline, m, map frame
  height_m: 12.5           # optional
  band_m: [0.0, 2.0]       # optional: the heights a label covered
  source: map              # map (OpenStreetMap), person, camera, passes
```

An object in two chunks has one id, so it loads once.

## How to make tiles

| From | Command | Writes |
|---|---|---|
| the campus (OpenStreetMap) | `pixi run campus` | every layer: stops from `lanes.yaml`, objects from `objects.yaml`, the lane layer from `lanemap.yaml` (`campus.osm` imported once) |
| a drive, edited | `pixi run map-edit bags/<drive>/map`, then **Approve and save** | the new folder's `chunks/`: costmap, NDT, the labels as objects; the lane layer if the drive's folder has a `lanes.osm` (imported) |
| any folder with a `chunks.yaml` | `cargo run --release --features sdf --bin tile-layers -- <tiles> --datum LAT,LON --stops F --objects F --scene WORLD.sdf --lanemap F` (in `ros/bringup/aav_description/map-tiles`) | the layers given |
| a Lanelet2 `.osm` (ours, another team's) | `cargo run --release --bin lanemap-import -- map.osm lanemap.yaml` (in `.../lanelet-map`) | the lane layer in one file, for `--lanemap` |

On the campus `tile-layers` takes 2.5 s with the scene (0.8 s without).
`tools/views_assets.py` then writes a `.gz` and a `.br` beside every chunk file, for the
browser (`aav_web --maps` sends them as they are). All 2,901 lanelets read back the same, with the
same followers.

## Joining a driven area (`tile-join`)

The [map joiner](designs/2026-12-15_map-joiner.md) (steps 1-2 built 17 Dec, step 3 18 Dec) puts one
area's map from drives into a **new copy** of the tiles, inside the area's footprint only.

```text
 maps/campus/chunks/  ──hard links──▶  maps/campus/chunks-1/      a NEW folder
 maps/P4/ (map-area)  ──inside P4's footprint──▶  ndt/, fine/, coarse/, objects/
```

### How to run it

```sh
pixi run map-area P4 bags/<drive1> bags/<drive2> bags/<drive3>      # the area's map: maps/P4/
cargo run --release --manifest-path ros/bringup/aav_description/map-tiles/Cargo.toml \
    --bin tile-join -- maps/P4 --footprint maps/P4/footprint.yaml --tiles maps/campus/chunks
python3 tools/map_cells.py maps/campus --out maps/campus/chunks-1 --chunks 1_0,2_0   # it prints this line
```

The footprint file: the area's id and its shape (map metres).

```yaml
area: lot:P4
ring: [[-708.0, -768.0], [-660.0, -768.0], [-660.0, -730.0], [-708.0, -730.0]]   # a lot
# a road instead:  line: [[x, y], ...]  and  half_width_m: 4.0
widen_m: 12.0        # optional: 12 m, the lidar's useful reach
```

### Lining up first

GPS can be metres off, so the area's map is first lined up on the areas **already joined**
in a 30 m ring round its footprint (never on the OpenStreetMap guess).

| Check | Rule | If it fails |
|---|---|---|
| move | the best slide out to 3.5 m (a 0.5 m grid, then 0.1 m), then `ndt-core`'s NDT matcher from there; turned about the area's middle | over **2 m** or **3°**: refused, nothing written |
| fit | the mean distance from each moved point to the nearest joined point (2 m at most each) | over **0.3 m**: refused |
| nothing joined in the ring (under 50 points) | GPS alone; the match onto the guess recorded in `on_guess:`, **not applied**; `tile-join` prints a WARNING | - |

### What changes

| Layer | Inside the footprint | Outside |
|---|---|---|
| `ndt/` | the drives' points; a guessed point goes only where the drives **saw** | the same file |
| `fine/`, `coarse/` | the drives' 2D map, where it is known | the same file |
| `objects/` | labels with `source: person` (drawn or relabelled in the editor) added as `source: passes` | the same file |
| `cells/` | the changed chunks' files removed: `map_cells.py --chunks` makes them again | the same file |
| `voxels/` | the voxel map's chunks the changed NDT chunks touch, made again from the new `ndt/` (`voxel-place`'s `rebake_chunks`, voxel-bake's library), at the finest level the layer keeps (the campus: 3, 1 m) | the same file |
| lanes, stops, scene, lamps | untouched | the same file |

| Rule | Exactly |
|---|---|
| **saw** | the area's 2D map cell under the point is known (free or taken), or one of the drives' points stands in the same 1 m column |
| the seam | the fit under 0.1 m: both maps kept 1 m each side of the outline; else a hard cut |
| a second join | replaces the first one's points where its drives saw, and its `source: passes` objects |
| the files | every file a hard link to the folder joined from; a changed one is unlinked first, its `.gz` and `.br` removed |
| the folder | `chunks-<n+1>` (n the highest beside it), written as `.chunks-<n+1>.part`, then renamed; never written over |
| `approval.yaml` | never copied: a new join is not approved |

### The record

```yaml
joined:
- area: lot:P4
  drives: [2026-12-20_campus_1, 2026-12-20_campus_2]
  footprint: {ring: [[...]], widen_m: 12.0}   # where it changed: later joins line up on it
  lined_up: joined_areas                       # or gps: nothing joined round it
  moved: {x_m: 0.41, y_m: -0.22, yaw_deg: 0.3, about: [-684.0, -749.0]}   # applied; turned about `about`
  fit_m: 0.12
  # with gps:  on_guess: {moved: {...}, fit_m: 0.6}   the match onto the guess, NOT applied
  baked: 2026-12-21T15:02Z
  from: chunks-6
```

### The link and `map-current`

Every reader opens `maps/campus/chunks`. After the first join it is a **link** to the
approved folder (step 4, 18 Dec).

```text
 maps/campus/
 ├── chunks -> chunks-7      what every reader opens
 ├── chunks-0/               the tiles before the first join (approved: they were in use)
 ├── chunks-6/  approval.yaml
 ├── chunks-7/  approval.yaml
 └── chunks-8/               a new join: NOT read until Approve
```

| Rule | Exactly |
|---|---|
| the first join | `tile-join --tiles maps/campus/chunks` moves the real `chunks/` to `chunks-0/`, writes its `approval.yaml` and makes `chunks` a link to it (`map-current --adopt` does the same) |
| a writer | `tile-join` and the editor's lane save write `chunks-<n+1>/`, never over a folder; neither copies `approval.yaml` or the other's record |
| the link moves | only on Approve (the editor) or `map-current <folder>`, and only to a folder with `approval.yaml` |
| undo | `pixi run map-current chunks-6` |
| pruning | `pixi run map-current --prune 5`: the newest 5 and the linked one stay |

```sh
pixi run map-current                 # list: * marks the linked one
pixi run map-current chunks-6        # point the link (an approved folder)
pixi run map-current --prune 5
```

Approve is the map editor's (step 5, 18 Dec): [Checking a join](map-editor.md#checking-a-join-and-approve).

### Kerbs from drives (`kerb-bake`)

The joiner's step 9 (22 Dec). The planner and the kerb check knew a kerb only when the
lidar was near it; now the drives that made the area's map measure its kerbs too.

```text
 each drive's bag ──the car's own step finder──▶ steps, placed by its poses and the join's move
     ──kept where 2 drives saw a step within 0.2 m──▶ joined into lines ──▶ chunks-<n>/kerbs/
```

```sh
# after tile-join wrote maps/campus/chunks-1 (campus_areas.py --bake runs all of it)
cargo run --release --manifest-path ros/bringup/aav_description/map-tiles/Cargo.toml \
    --features bag --bin kerb-bake -- maps/P4 --tiles maps/campus/chunks-1 --area lot:P4
```

```yaml
# kerbs/3_2.yaml
version: 1
kerbs:
- id: 4              # the kerbs' own ids; new ones after the folder's highest
  area: lot:P4       # baking lot:P4 again replaces these, never another area's
  height_m: 0.299    # the median step over the road
  drives: 2          # how many drives saw it
  points: [[-708.0, -768.2], [-660.0, -768.3]]
```

| Rule | Why |
|---|---|
| 2 drives must agree, within 0.2 m | one drive's grass edge or a parked car's foot isn't a kerb |
| only inside the area's footprint | the join changed only that |
| each kerb whole in the chunk of its middle | as the lane layer: the layer is read whole |
| never into an approved folder | a folder in use is never written; bake a new join |
| a changed file renamed over, its `.gz`/`.br` gone | never written through a hard link to the folder joined from |

What it reads: `map-area`'s `passes.yaml` (each drive's folder, its move onto the first)
and `drives/<name>/poses.tum`; each drive's `/sensors/lidar/points` from its MCAP (no
ROS); the lidar's mount from the drive's own `vehicle.yaml`, else the repo's.

### Who reads the link (step 6, 18 Dec)

Each reader resolves the link **once**, at start-up, and keeps the real folder: Approve
moving the link while the car drives never mixes two folders. A link that names a folder
with no `approval.yaml` is refused at launch, saying what to do.

| Reader | Where it resolves | Refuses an unapproved folder |
|---|---|---|
| NDT on chunks (`ndt_chunks:=`) | `ndt.launch.py`; the node again (`canonicalize`) | yes |
| our costmap (`costmap_chunks:=`) | `vehicle.costmap_chunks_block` | yes |
| the things' background (`things_background_chunks:=`) | `navigation.launch.py`; `things-core` `ChunkBackground::open` | yes |
| the lane layer (`lanemap:=`) | `lane_map.lanemap_folder` | the link only (a `chunks-<n>` named by hand passes; the default is the campus's `chunks`, since 22 Dec) |
| the car's NDT | `car.launch.py ndt:=true` with no `ndt_map:=`: `ndt_chunks` defaults to `~/aav/maps/campus/chunks/ndt` | yes |
| the Orin's copy | `pixi run campus --to-orin`: the linked folder, `rsync --delete` into a real `chunks/` (the Orin needs no link) | yes |
| `pixi run campus` | never writes through the link: once it is one, it writes `chunks-<n+1>/` with `edits.yaml` saying `from:` the linked folder, for Approve | - |
| the web page (`aav_web --maps`) | follows the link file by file; its `rev` changes when the link moves, so browsers fetch again | no (it only shows) |

NDT does not turn on by itself for the tiles on the car: `ndt_ekf:=auto` still waits for
`ndt_map:=`; `ndt:=true` alone now runs NDT on the campus tiles.

**The whole-campus files stay the guess.** A join changes only the tiles. These read the
whole files, so they never see a join:

| File | Read by |
|---|---|
| `maps/campus/campus.yaml`, `campus.pgm` | `sim.launch.py world:=campus`'s `/map` (map_server): AMCL, our costmap with `costmap_chunks:=off`, the things' background without `things_background_chunks`, the map window and the developer window |
| `maps/ndt/campus.pcd` | NDT with `ndt_chunks:=off` (`sim.launch.py`), `measure controllers --ndt`, the developer window's NDT map (`--live`) |
| `maps/campus/lanes.yaml` | the lane parts with `lane_graph:=lanes_yaml` (the default until 22 Dec; now where the tiles have no lane layer), the car's lane map (`--to-orin`; the lane layer is found in the tiles beside it), the cameras' paint, the street maps, the tiles' stops |

## What reads it today

| Reader | Uses |
|---|---|
| `map-tiles` (Rust, no ROS) | `Tiles::load(wanted)`: every layer of the chunks `map_chunks::wanted` picks round the car; `Tiles::text`: one chunk's file |
| the map editor | the Lanes, Stop lines and Objects layers; opens a tiles folder as a map |
| our costmap, NDT | the costmap and NDT layers, as before |
| the views in a browser, `aav_web --maps` (5 Dec, off) | coarse, the lane layer, objects and scene round the camera; fine (and NDT with its key) round the car ([the design](designs/2026-12-05_screens-in-the-browser.md#9-the-chunk-streamer)) |
| **our planner, behaviour, the costmap, the MPC's corridor, lane pose** (the default since 22 Dec) | the **lane layer**, loaded whole and validated at the start ([the lane layer](#the-lane-layer)) |

By default the lane parts still read `lanes.yaml` (until gate 2 of the lane layer plan).
The planner's Lanelet2 lanes from `lanes/`, loaded as it went (`lanes_from:=tiles`, 2 Dec),
went on 18 Dec with the layer.

## Why this format

| Choice | Why |
|---|---|
| Lanes as our own YAML, each item whole in its home tile | one reader, loaded whole at the start; the editor changes it (Lanelet2's `.osm` until 18 Dec) |
| Stops and objects as small YAML | the same style as `labels.yaml` and `lanes.yaml` |
| `chunks.yaml` extended, not a new file | one manifest; version 1 readers still read the grid |

## Not done yet

- The lane parts read the lane layer only behind `lanemap:=` (gate 2 makes it the default).
- Lanes for a drive's map need a lane map drawn first (`lanes.osm` in its folder, imported).
- The editor edits the lane layer's lines (the Lanes tool); stops and objects it shows only.

## Code

| Where | What |
|---|---|
| `ros/bringup/aav_description/map-tiles/` | the format, the reader, the writer, `tile-layers`, `tile-join` (`src/join.rs`), `kerb-bake` (`src/kerbs/`, `src/bag.rs`) |
| `ros/bringup/aav_description/map-edit/src/tiles.rs` | labels to objects; a tiles folder opened as a map; what the window draws |
| `ros/view/aav_dev_window/src/map_edit/main.rs` | the window's new layers |
| `tools/campus_world.py` (`tile_layers`) | `pixi run campus` runs `tile-layers` (`--scene campus.sdf`) |
| `ros/bringup/aav_description/map-chunks/src/scene.rs`, `map-tiles/src/scene.rs` | the scene layer's bytes; the cut |
