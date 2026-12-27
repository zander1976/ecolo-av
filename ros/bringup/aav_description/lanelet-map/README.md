# lanelet-map

## Overview

Our lane map in Rust, with no ROS: the tiles' **lane layer** (`lanemap/`, our own YAML:
lines, lanes, stop lines; [the lane map](../../../../docs/designs/2026-12-03_lane-map.md),
[its build plan](../../../../docs/designs/2026-12-15_lane-layer-plan.md)), and Lanelet2's
`.osm` read once by the importer (`lanemap-import`). One model for both: the routing
graph, the lane at a point, the validator. Every reader of the lane layer reads it here;
Python asks `lanemap-json`.

```text
 lanemap/*.yaml ─▶ LaneLayer::load_checked ─▶ LaneLayer ─▶ map() ─▶ LaneletMap (routing, lane_at)
 Lanelet2 .osm  ─▶ LaneletMap::from_osm ─▶ LaneLayer::import ─▶ lanemap.yaml ─▶ tile-layers --lanemap
```

```text
 map.osm ─▶ from_osm ─▶ lines, lanelets, rules ─▶ the routing graph
 from, to ─▶ route (A*) ─▶ [lanelets] ─▶ centre lines, stops_on (the stop lines met)
```

| Word | Means |
|---|---|
| lanelet | one stretch of one lane: a left and a right line, driven first point to last |
| follows | B starts where A's two lines end |
| beside | they share a line; a lane change only over a dashed (or virtual) one |
| rule | a stop sign, right of way, an all-way stop, a light, and its stop line |

## Interface

### The lane layer

| Item | What |
|---|---|
| `LaneLayer` (`lines`, `lanes`, `stops`: `LineItem`, `LaneItem`, `StopItem`) | the layer, items as the files hold them; `Paint` (`solid`, `dashed`, `kerb`, `none`) |
| `LaneLayer::from_yaml(text, path)`, `to_yaml()` | one file read and written (the writer's rules: `src/yaml.rs`'s table; a round trip is exact) |
| `LaneLayer::tiles(&Grid)`, `write_folder(dir, &Grid)` | each item into its home tile (its first point's; a lane's: its `left` line's first), whole |
| `LaneLayer::load(dir)`, `load_checked(dir, &Checks)` | a tiles folder's whole layer, at start-up: refused if `chunks.yaml`'s `layers.lanemap` is missing or 0 (`LayerError::NoLayer`: an old writer's folder), a file is missing or extra, one won't parse (named), or the validator finds an error |
| `LaneLayer::map()` | the routing model (`LaneletMap`): a `reversed` lane's lines read last point to first; stop lines as stop rules; `next`; `left_lane`/`right_lane` over a crossable line as changes |
| `LaneLayer::import(&LaneletMap)` | the importer: Lanelet2's model as a lane layer, points to 1 mm; a two-way road's middle drawn once a way made one line, the second way's lanes `reversed`, the two `opposite`; a stop line standing before its (too short) lane given to the lane leading in that it lies across (`Import`, its counts) |
| `validate::validate(&layer, &Checks)` (`Report`, `Problem`, `Level`) | the design's rules: ids, links both ways, opposite, no gaps, lines crossing, stops, reachable (errors); no way in, width, turning radius (warnings). `Checks` holds the car's numbers (`min_width`, `turning_radius`) from `vehicle.yaml`, through the caller |
| `LaneletMap::lane_at(x, y, heading, max_turn, margin)` (`LaneAt`) | the lane driven that way at a point: its centre, heading, soft bounds (its lines; a kerb: `EDGE_INSET` inside it, where `lanes.yaml` paints its edge line), hard bounds (across the lanes beside to a kerb; no kerb drawn: `EDGE_INSET`, 0.5 m, beyond); driven the wrong way, its `opposite` |
| `LaneletMap::roads_at(x, y, margin)`, `road_name(id)` | the streets whose lanes hold a point (two or more: a junction); a lane's street (`lane <id>` with no name) |
| `lanemap-import <map.osm> <lanemap.yaml> [--datum LAT,LON]` (a binary) | the importer: the `.osm` read once into the layer's one-file form (`tile-layers --lanemap` tiles it); prints the counts and the validator's summary, exit 1 on an error. `pixi run campus` runs it (`tools/campus_lanelet.py`'s `write_lanemap`): the campus, 0.1 s |
| `lanemap-json <tiles or file> [--near X,Y,R] [--check] [--lane-at]` (a binary) | the layer as JSON for the Python tools: lanes with `centre`, `widths` and `two_way`, lines, stop lines, problems; `--check`: the validator's counts and errors (exit 1); `--lane-at`: `X Y HEADING` lines on stdin, the lane there (`lane_at`, with `two_way`) a JSON line each (`aav_description` `lane_map.LaneLayerLanes`) |
| `LaneLayer::road_paint()` (`paint`: `RoadPaint`, `PaintedLine`, `LineColour`, `StopMark`) | the road paint, no engine: a kerb's white edge line `EDGE_INSET` inside it; a soft line yellow with a lane the other way beyond it, else white, solid or dashed as drawn; `none` unpainted; stop lines across their lanes. Only painted lanes' lines (`LaneItem::is_painted`: `kind` in `PAINTED_KINDS`, trunk to tertiary, or none); a line drawn twice painted once (within `SAME_LINE`, 0.2 m). Ravensim's cameras draw it (`camera_core::paint_source`) |
| `LaneletMap::oncoming_beside(lane, x, y, heading, left)` | a lane the other way beyond a lane's left line there: a two-way road (the costmap's roads, `lanemap-json`'s `two_way`) |

### Lanelet2 and routing

| Item | What |
|---|---|
| `LaneletMap::from_osm(text, Origin)` | read a map, for the importer only (`lanemap-import`, the map editor's save of a drive's `lanes.osm`; tests): no node reads a `.osm` at run time since 18 Dec; points from `local_x`/`local_y`, or lat/lon east and north of the origin (WGS-84) |
| `lanelets()`, `lanelet(id)`, `line(id)`, `rule(id)` | the parts |
| `Lanelet::centre` | the lane's middle: lines drawn in pairs across the lane (as many points, each pair square to it within 11°, as `tools/campus_lanelet.py` draws them), the middle of each pair; else both lines resampled by length, a point every 1 m (2 Dec: by length, on a curve the middle wandered inside the lane, and the campus joins turned tighter than drawn). A lane with a kerb on one side has its centre half `EDGE_INSET` (0.25 m) away from it, between its painted line and the edge line, as `lanes.yaml`'s; a join with no kerb eases from the lane before's to the lane after's (19 Dec, gate 2) |
| `following(id)`, `beside(id)` | the routing graph |
| `retain(keep)` | the map with only the lanelets `keep` takes, gone from the graph and the index (the planner's Lanelet2 router leaves a lot's aisles out, as the lane layer's does) |
| `nearest(x, y)` | the lanelet whose centre line passes nearest (an R-tree of the centre lines' segments, `rstar`; of two as near, the smaller id) |
| `route(from, to)` | A* over lanes: length driven, a lane change counted as 10 m, a turn-round 100 m more; `None` if no way |
| `stops_on(route)` | each stop line met: (lanelet, rule, the line's middle) |
| `place_on(id, x, y)`, `places_near(x, y, within)` | where a point meets a lanelet: a `Place` (m along, m off, the lane's heading there, the foot) |
| `point_at(id, along)`, `half_widths(id, along)` | a point on the centre line; m to the left and right bounds |
| `route_between(from, to)` | Dijkstra from one `Place` to another: never backwards, a change of lane where the car is (`LANE_CHANGE_COST`, 10 m), a turn-round `TURN_ROUND_COST` (100 m) more than its length; a `Route` (lanelets, where each is joined, cost) |
| `Lanelet::turns_round()` | a dead end's turn onto the other way: more than 150° (`TURN_ROUND_ANGLE`) in under 15 m (`TURN_ROUND_SPAN`); in a 3.5 m lane the car turns round only in several moves (1 Dec) |
| `route_line(route, to)` | its line: the centre lines joined, a change eased across over `LANE_CHANGE_LENGTH` (20 m), a step where one lane runs on into the next (up to 0.5 m) over `RUN_ON_LENGTH` (8 m) |
| `stops_between(route, to)` | the stop lines met between the two places |
| `MapError` | why a file couldn't be read |
| `lanelet-route <tiles> x0 y0 x1 y1` (a binary) | route on a tiles folder's lane layer (a Lanelet2 `.osm` until 18 Dec) between two map points, placed on their nearest lanelets (`route_between`, as the planner does), timed: the metres driven, the whole lanelets' metres, turn-rounds, stop lines. Before 1 Dec it counted whole lanelets: the "15-18 % longer" than `campus-route` |

Not yet: right of way and all-way stops in the route (read, not used; the lane layer's
`gives_way_to` is stored, not used), areas, Lanelet2's traffic rules by country.

## Testing

`cargo test` here (`tools/test.sh` runs it, with `cargo fmt` and `cargo clippy`).
