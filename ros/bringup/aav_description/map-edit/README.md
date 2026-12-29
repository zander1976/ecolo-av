# map-edit

## Overview

The map editor's logic (TODO 251, phase E of the [testing plan](../../../../docs/testing-plan.md)):
a map folder from `pixi run map-drive`, edited by a person, saved as a **new** folder. A Rust
crate with no ROS and no window. The window is `map_edit` in
[`aav_dev_window`](../../../view/aav_dev_window/README.md); the page is
[docs/map-editor.md](../../../../docs/map-editor.md).

```text
 <drive>/map/ ─▶ MapFolder::load ─▶ Editor ── apply(Edit), undo ──▶ save ─▶ <drive>/map-edit-1/
  never changed                        │                                 edits.yaml, labels.yaml,
                                       ▼                                 chunks cut again
                    layers: HeightImage, grid_rgba, chunk_outlines
```

## Interface

| Item | What |
|---|---|
| `MapFolder::load(dir)` | `ndt.pcd`, `map2d.yaml`/`.pgm`; `ndt.yaml`, `poses.tum`, `labels.yaml` if there; `datum()`, `placed_by()` |
| `Editor::new(map)`, `apply(Edit)`, `undo()` | the edits; the map read never changes, the state is worked out from the list |
| `Edit::Align { to }` | the whole map moved by hand (x, y, yaw): one logged edit |
| `Edit::Delete { region, band, cells }` | a box (turned or not) and a height band: NDT's points go; the 2D cells become unknown, free or stay |
| `Edit::Label`, `Relabel`, `Unlabel` | a box with a class: tree, building, parked car, pole, other |
| `Edit::Road { change: RoadEdit }`, `Editor::roads()` | a lane (one way or both), stop line, sign or crossing drawn, moved, deleted on a drive's map; the lane layer's validator refuses a broken one. Saved in `chunks/lanemap`, `chunks/stops`, `marks.yaml`; once the road is changed, an old `lanes.osm` is not copied on |
| `Editor::redo()`, `set_edited_by(name)`, `check_by(folder, name, now)` | the edit taken back, again; who edited; a second person's `approval.yaml`, never the editor's own |
| `Editor::save(out)`, `next_free(source)` | approve: a new folder (`<map>-edit-<n>`), never over one that exists or the source |
| `tiles::write_tile_layers`, `object_of`, `lane_map_in` | a save's chunks get every layer ([map tiles](../../../../docs/map-tiles.md)): the labels as `objects`; with a `lanes.osm` in the folder (or its only `.osm`), copied beside them and imported into the lane layer (`lanemap/`, `LaneLayer::import`; Lanelet2's `lanes/` until 18 Dec) |
| `HeightImage`, `grid_rgba`, `chunk_outlines` | the layers as pictures and outlines |
| `LaneEditor::open(tiles)`, `apply(LaneEdit)`, `undo()`, `layer()`, `kerb_warnings()`, `save(checks)` | the lane layer's edits (lane layer plan step 8): `LaneEdit::MoveLine`, `MovePoint`, `Paint` on a tiles folder's `lanemap/`; the validator runs on each edit; a save writes `chunks-<n+1>/` beside the folder (the other layers hard-linked, the lane layer written whole), refused on a validator error or a moved line the other layers' links name |
| `TileView::with_lane_layer` | the lane layer's lines drawn with the other layers |
| `JoinView::load(folder)`, `approve(name)`, `blocked()`, `outline()`, `warning()` | the join view (the map joiner, step 5): what made a `chunks-<n>` (a join or a lane save), NDT points it added and removed in the footprint, and Approve: `approval.yaml`, then the link moved (`map_tiles::link::approve`), refused for a stale `from:` |
| `map-edit-batch` (a binary) | the same edits from the command line, for scripts |

```sh
cargo run --release --bin map-edit-batch -- bags/<drive>/map \
    --delete 49.5,-1,52.5,31 --label parked_car:49.5,-1,52.5,31     # → bags/<drive>/map-edit-1
```

## Invariants

- The source folder is only read (a lane save's tiles folder too: the new one is `chunks-<n+1>/`).
  A save writes `<out>.partial/`, then renames it.
- Boxes in edits are in the source map's frame, before the alignment. The road is in the map frame: an alignment leaves it.
- An aligned save moves the points, the 2D map, the path and the labels together, and says
  so: `placed: aligned_by_hand`, `slam_to_map` followed by the move, `edited:` in both YAMLs.
- An aligned 2D map gets new cells on whole metres (NDT's chunks need 1 m cube edges).
- Chunks are cut by the same code as `map-drive` (`map-chunks`, `ndt-core`).
- The lane map is copied as it is, never moved by an alignment: it is in the map frame already.
  Its lane layer is imported from it as it is, too.
- The 2D map writes unknown as grey 128, as `map-drive` does (between the thresholds).

## Testing

`cargo test` here (`tools/test.sh` runs it, with `cargo fmt` and `cargo clippy`).
