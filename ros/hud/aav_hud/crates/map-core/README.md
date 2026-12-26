# map-core

## Overview

The map window's logic, with no ROS and no raylib, so it is tested on any laptop. The
`map` program (`map-app`) feeds it the navigation map (`/map`), the car's position, the plan and the
goal, and draws what it says: the map, the car, the distance left, an offline street
map of Ottawa, and the place search.

## Interface

| Module | Holds |
|---|---|
| `config` | `MapConfig` from `config/map.yaml` (built in); `Topic`, `NODE_NAME` = `map` |
| `earth` | `LatLon`, `Datum` (`from_navsat_yaml`, `to_map`, `to_lat_lon`): as navsat_transform does; web Mercator |
| `geom` | points and poses in the map frame (m, rad) |
| `grid` | `Grid`: the map's occupancy grid, `to_rgba`; `GridInfo`, `Bounds` |
| `route` | `Route::progress(car)`: the nearest point, the distance left |
| `car` | `CarShape::from_vehicle_yaml`: the outline and arrow |
| `robot` | `CarMarker` (`car_marker`: `outline`, `robot`); `pieces(shape, pose, min_length, travelled)`: the little robot on the car's true outline and heading, from above (2.5D) |
| `view` | map to screen and back, flat (2D) or raised (2.5D: `Tilt`): follow the car, the whole map, zoom, the scale bar |
| `trip` | `Trip`: NO GOAL, DRIVING, ARRIVED...; `time_left` |
| `tiles`, `pmtiles`, `streets`, `tilecache` | the street map: which tiles, reading the PMTiles file (whole, or a part at a time: `Archive`), water, parks, buildings, trees and roads, the cache |
| `campus` | `Campus`: Carleton's buildings by their OpenStreetMap way (`tools/campus_buildings.yaml`, built in), the parking lots (`add_osm`), the lane map's roads (`LaneMap`) |
| `mesh` | a tile (`tile`) and the campus (`campus`) as triangles for the graphics card: solids, outlines, roads, trees, shadows |
| `stroke` | a line as triangles, with round bends and ends |
| `labels`, `hide` | which street names to write and where; what a building covers on the raised map |
| `signs` | the buildings' pins (ME) and the lots' tags (P5): where, none touching; which pin a tap hit; the one-way roads' arrows (`way_arrows`) |
| `places` | `Places::open(path)`, `search(query, near)`: names and addresses from `ottawa.db`; `campus_buildings`: Carleton's, by code or name |
| `destination` | the search box, picking a place, whether it can be the navigator's goal |
| `tap` | tap to go: `Gesture` (a tap or a drag), `Pin` (its card), `hold` and `goal`: the goal, or why GO is off |
| `face` | the HUD's campus face (TODO 329): `panel` (what the car does and why, its `Look`; green only when everything was heard and well), `line` (the trajectory line and the red bar), `things`, `next`, `going_to`, `chips`, `gauges`, `view` (car up) |
| `stops` | `target`: what was tapped, and where the car stops for it: a road's right lane, a lot, the road beside a building |
| `keyboard` | the on-screen keyboard: its keys, which one a tap hit |
| `debug` | the debug page (key D): `MuxReport` (who is driving, from `aav_mux_state`), `Ask`, `Sent`, `cards()`: WHO DRIVES, IT ASKS, EGO SENDS, GATE, THE CAR DID, LOCKS, SENSORS, DATA, each a big word and a `Tone` |
| `state` | everything above, as one value the screen draws |

Example: `cargo run --release -p map-core --example search -- carleton university`.

It builds on [`hud-core`](../hud-core/README.md) (a path dependency): `state` and `trip`
use its `health`, `origin`, `units` and `watchdog`.

## Invariants

- No ROS and no raylib.
- Map frame: metres, radians, x east, y north (ENU), as `/map`.
- The datum is navsat_transform's (`aav_localization`'s `navsat.yaml`), so the streets
  sit where the car's map puts them.
- The car's size is `aav_description`'s `vehicle.yaml`, never a copy.
- A tap gives the same map point at any tilt (`view`'s tests).
- Built-in defaults (`map.yaml`, `vehicle.yaml`, `navsat.yaml`, `campus_buildings.yaml`) are compiled in with
  `include_str!`; unit tests check each one parses.
- A place off the navigation map, or no car position, can't become a goal.
- A tap's stop is never on a building, and only on a free cell of the navigation map.
- The place database is opened read-only.
- The little robot's treads cover exactly the car's outline: its middle is the car's
  middle, its eyes face the car's heading (unit tests).

## Side Effects

- `Places::open` opens the SQLite file read-only. Everything else is pure logic on
  bytes the caller reads.

## Verification

```sh
cd ros/hud/aav_hud && cargo test --locked -p map-core
```

`tools/test.sh` runs it (with `hud-core`).
