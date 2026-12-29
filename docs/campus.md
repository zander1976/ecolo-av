# The campus

Carleton in Ravensim (Gazebo too, until 16 Nov), on one costmap, with a guessed NDT map. It's for practice while the
hardware catches up (Ben, 5 Nov). Nothing here has met the real campus yet. Its map, cut
into 64 m chunks (`maps/campus/chunks/`), is **RavenTiles** ([Own costmap](own-costmap.md)):
each chunk also holds its lanes, stop lines and objects ([Map tiles](map-tiles.md); see them with
`pixi run map-edit maps/campus/chunks`).

```sh
pixi run campus                                       # builds maps/campus/ (about 10 s)
pixi run virtualcar world:=campus screen_cubes:=true ndt:=true gui:=false
pixi run dev-window --live --ndt-map maps/ndt/campus.pcd   # in a second terminal
```

Click a road or lot on the map, then confirm, as in any world. The car starts in lot P4,
because the datum itself is on a station shelter. It drives at up to 2.5 m/s here, in the
simulator only: the real car's limit stays 1 m/s.

## What's real and what's guessed

| From OpenStreetMap | Guessed by `tools/campus_world.py` |
|---|---|
| where roads, lots, buildings and trees are | how tall most buildings are (522 of 574) |
| their shapes | where kerbs run (58 km: every edge of every road and lot, 0.30 m) |
| many road widths | other road widths, tree sizes, trees inside woods |
| | all the looks: pavement, grass, brick, stone; but 49 of Carleton's buildings, read off photos ([below](#the-buildings-5-dec)) |

The data is (c) OpenStreetMap contributors, under the ODbL, so anything showing it must say so.
`maps/` isn't in git: `pixi run campus` makes it again.

**Google:** being students doesn't change Google's terms, which limit copying their maps into
another map. So the world is built from OpenStreetMap. Your own tape measurements and points
you read by hand are for checking it.

## What it makes

| File | What it is |
|---|---|
| `maps/campus/campus.sdf`, `meshes/`, `textures/` | the world: about 630,000 triangles, bump-mapped |
| `maps/campus/campus.pgm`, `.yaml` | one map (Nav2's format): 1.6 x 1.6 km at 0.25 m (6400 x 6400 cells) |
| `maps/campus/place.yaml` | where the car starts, what went in, the credit |
| `maps/campus/lanes.yaml` | the painted roads' centre lines and widths: `lane_score.py` scores keeping right by them; the lane map (`sim world:=campus behaviour:=true lane_map:=world`): the road ahead on the right lane's centre. `sides:` the drivable roads with no paint (service roads, lot aisles, driveways): only so the pretty pictures break a painted road's edge line across their mouths (6 Dec). `stalls:` the lots' stall lines (`[x0, y0, x1, y1]`), white paint in the pretty pictures (in `edge.obj` too, for the simple ones) |
| `maps/ndt/campus.pcd` | NDT's map, **a guess**: points on the same shapes |
| `maps/campus/lamps.yaml`, `chunks/lamps/` | the street lamps ([below](#the-street-lamps-6-dec)) |

**The stop signs (26 Nov):** one at each of OpenStreetMap's `highway=stop` that binds a road
end (85 on the campus), so the camera, the map and the behaviour planner agree.

```text
   road met ║                     ┌ the sign: 1 m past the right kerb, facing the traffic
   ═════════╬═══════   ──▶ ──▶   ▣│   (Ravensim's stop_sign)
            ║  ◀── set back ──▶   █│ the white line, set back: half the road met + 1 m
```

| Where the line is | Who reads it |
|---|---|
| `campus.sdf`: the sign (`stop_sign_<n>`) and the painted bar | Ravensim's cameras: the detector sees the sign |
| `campus.osm` (Lanelet2): a stop line and a `traffic_sign` rule | the planner with `lane_graph:=lanelet2` |
| `lanes.yaml`, `stops:` (x, y, heading) | the behaviour planner (`map_stops`, on in `pixi run virtualcar`) |

Until 26 Nov the line sat on the junction's middle (the road crossed), and no sign stood there.
Since 2 Dec each Lanelet2 lane ends on its stop line (every lane stops short of a junction
by that same setback, so its join can curve: [own planner](history/own-planner-2026-12.md#how-far-a-lane-stops-short-2-dec)).
The joins turn no tighter than the car; where a turn has no room, the lane after the
junction starts later, and the stop lines stay where they are painted
([joins](history/own-planner-2026-12.md#joins-that-turn-within-the-radius-2-dec)).

**The water (5 Dec):** Ben: "There is also water on either side of the campus ... It's like
a V". The Rideau Canal runs up the west side to Dow's Lake, the Rideau River along the
south and east; they meet at Hog's Back, south of the map. Both are in the world, a metre
down between stone banks, and run on 800 m past the map's box, so the whole V shows.

```text
      Dow's Lake ▒▒▒
                  ▒  canal
        ┌─────────▒───────────────────┐   the map's box, 1.6 km
        │         ▒                   │
        │         ▒     campus        │
        │         ▒              ▒▒▒▒▒▒▒▒▒  river
        │         ▒        ▒▒▒▒▒▒     │
        └─────────▒───▒▒▒▒────────────┘
                  ▒  ▒
                  Hog's Back: the V's point (800 m of water drawn past the box)
```

| What | How |
|---|---|
| the shapes | OpenStreetMap's water; the river is one shape of 123 ways, so it comes whole from `tools/get_campus_osm.sh --water` (`maps/osm/carleton-water.osm`, fetched by `pixi run campus` if missing; without it, no river) |
| the surface | one sheet at -1.0 m under all the land (`water.obj`), seen where the land has holes |
| the banks | upright limestone walls from -1.5 m to the grass (`bank.obj`) |
| the bridges | a road over the water stays a road: drivable, its kerbs its parapets |
| the costmap | water is never drivable, as before (the grid is blocked until a road opens it); the campus's map came out the same cell for cell |
| the lidar | sees the water's surface and the banks, as ground and walls; nothing solid for the physics |
| `textures/water_map.png` | for the pretty pictures: how far from a bank, and river, canal or pond ([the look](designs/2026-12-05_screens-in-the-browser.md#the-water-5-dec-later)) |

**The paint (8 Nov):** big roads (trunk to tertiary) have a dashed yellow centre line and a
solid white line 0.5 m in from each edge, so the lane finder sees both sides of its lane.
Other roads have none.

**The shape (Ben, 5 Nov):** everything that isn't pavement is a foot up, held in by a concrete
kerb, with grass on top.

**The kerbs (6 Dec):** Ben's screenshots showed stepped, blocky kerbs and snow banks. Now:

| Part | How |
|---|---|
| the line | the pavement's 0.25 m cells smoothed along the edge (0.6 m), then straightened to 3 cm: one smooth curve round a bend |
| the kerb | one joined profile: a face 0.30 m high with a 4 cm chamfer, a top 0.30 m wide; each piece shares its ends with the next |
| the verge | the grass's own picture, 0.3 to 0.9 m behind the face (half way across a narrow island); the grass's square cells stop short of it, under it |
| specks | a patch of grass in a road under 4 m² is paved (no kerbed mound in the street); a speck of pavement in the grass grassed. Drawn only: the costmap keeps its own |
| the snow banks | one smooth ridge along each kerb, capped only where the kerb ends (`camera_core::winter::snow_banks`) |

Its height stays a foot (Ben, 5 Nov: "the lidar should be able to see the curb").

**One costmap, no segments.** It works on a Mac: only roads and lots are free. Gazebo (then) held
real time (0.98-1.01). Nav2's planner loop ran at about 8 Hz, not the 20 Hz it wanted, and warned
about it in the console. Paths and grass are blocked: the car stays on roads and lots.

**Sent once.** At this size Nav2's costmap sending the whole grid every second froze the window (up to
1.66 s) and may have caused the flashing. `world:=campus` sends it once, then only changes. The
window also skips a grid it already has.

## The street lamps (6 Dec)

December's sun sets at 16:20, so the campus is often seen in the dark. The browser's WORLD
view lights it with the real lamps.

| | From |
|---|---|
| where each lamp stands (867 in the box) | OpenStreetMap's `highway=street_lamp` (Carleton's are mapped) |
| its height | its `height` tag (220 of them); else its mount's usual: a bent mast 9 m, a straight one 6 m, on a wall 4 m (guessed: `guessed: true`) |
| its arm, 1.5 m | a bent mast's (or no mount said), reaching to the nearest road within 25 m |
| with no lamps in the map | one every 30 m along each road, alternate sides (all guessed) |

**Drawn only, no body**: Ravensim's lidar and NDT's guessed map never see them, so NDT's
map and the cells are unchanged. A real post would be a few lidar points; add one to the
world file if a drive shows NDT wants them.

`lamps.yaml` (the whole campus, 80 KB) and RavenTiles' `lamps/` layer (one YAML a chunk:
304 files, 0.1 MB brotli), each lamp `x, y, z` (its foot), `height`, `yaw` (the arm's way),
`arm`, `under` (the ground under its head: where its pool of light lies).

## The buildings (5 Dec)

Ben: "Can you find photos of each of the buildings and make
them look correct". 49 buildings, read off Carleton's building pages and Wikimedia
Commons, are in `tools/campus_buildings.yaml`, keyed by their OpenStreetMap way: wall
material, colour, storeys, roof, windows, how sure, and the page read. Facts only: **no
photo goes in git** (Carleton's are copyrighted; the repository is public).

| What | How it's drawn |
|---|---|
| material | red, brown or tan brick, precast concrete, exposed concrete, metal panel, stone, glass curtain wall; the dome's fabric |
| colour | the building's own (its tint in the mesh's corners, times a grey picture) |
| windows | punched, ribbon, full glass between piers, or blank |
| height | storeys x 3.6 m from the file (OSM's levels were missing or wrong on 11) |
| roof | flat, light grey; the Tennis Centre an air dome; the Ice House two barrel vaults; Nesbitt's narrow wings glass greenhouses |
| the other 525 | as before |

| Building | Before | Now |
|---|---|---|
| Dunton Tower | brick, 22 storeys (a special case in the code) | brown brick piers, dark glass between, 22 storeys (from the file) |
| MacOdrum Library | brick or stone, 5 storeys | blue-green glass curtain wall |
| Minto CASE | brick, 5 | dark brown brick with ribbon windows, 6 |
| Tennis Centre | a 3 or 4 storey box | a white air dome, 12 m high |
| Ice House | 1 storey | tan precast with ribbon windows, 3 storeys, two curved metal roofs |
| Glengarry House | brick, 11 | red brick, punched windows, 11 |

| Check (5 Dec) | Result |
|---|---|
| the costmap (`campus.pgm`) | the same, cell for cell: footprints still come from OSM |
| an empty facts file | every mesh, picture, `campus.sdf` and `objects.yaml` byte for byte as before |
| Ravensim, 9 places x 4 cameras, simple and pretty summer (the generator with an empty facts file, against before) | the same, pixel for pixel; Christmas differs only by the bulbs' twinkle |
| Ravensim on the new campus | only the 49 buildings change, **in the simple look too, on purpose**: they are the world |
| browser, headless Chrome, WebGPU / WebGL2: demo orbit at Christmas; still at Dunton | 60 / 59.4 fps; 60 / 60 fps (before: 60 / 60) |
| campus files, gzip, first load | 23.61 MB before, 24.40 MB now (15 pictures 0.55 MB: grey with alpha; their meshes 0.38 MB; the old brick, stone and roof meshes 0.14 MB smaller) |
| bundle, brotli | WebGPU 7.11 MB, WebGL2 7.35 MB (the glass's shader) |

How the glass looks, and why colours sit in the corners:
[the design](designs/2026-12-05_screens-in-the-browser.md#the-buildings-5-dec-later).
Pictures: `~/aav-tests/2026-12-campus-buildings/` (`OPEN-ME.md`).

## What was measured (Gazebo, 5 Nov)

| Check | Result |
|---|---|
| Nav2 goal from P4, 40 m | reached |
| EKF against the truth | within 0.36 m |
| NDT against the truth, on the guess, grass raised | within 0.13 m (near buildings, 90 s) |
| NDT on a map recorded on that road, grass not raised | within 0.11 m |

**This doesn't show the real campus will work.** The guess is made from the same shapes as the
world, so of course it fits here.

## NDT's score floor

`ndt.yaml`'s 2.3 is the test lot's, with walls close by. On the campus, fits at the true place
score about 1.6-1.9 on the guess, and 2.00-2.31 on a recorded map. So this world uses 1.5.

**Floors.** The grass is at 0.30 m, right on the car's usual 0.3 m floor. NDT looked at it and
got lost, so here NDT looks above 0.45 m. The window's cubes look down to 0.12 m, so kerbs and
grass show as the lidar's rings. The flat scan keeps 0.3 m: untested against kerbs (TODO 119).

**Not measured:** how high a *wrong* pose scores here. Until it is, leave `ndt_ekf` off on the
campus: NDT is watched, and doesn't steer the estimate.

## Found along the way

| Finding | What to do |
|---|---|
| With `reversing` on, the car backs a long way to a goal behind it, at 0.5 m/s | reversing stays on (a must-have for 0.4-rc1): our stack reached 9 of 9 campus legs with it (TODO 167); `reversing:=false` for forward only |
| MPPI stayed near 1 m/s at any `sim_speed`: its 3 m of path was shorter than its futures | fixed: the path now grows with the speed. Campus default 2.5 m/s (mean 2.2) |
| The car wiggles: the turn rate flips about once a second | TODO 124; to be tested on its own (TODO 149) |
| Kerbs sit at the flat scan's 0.3 m floor | TODO 119: test it now this world exists |
| Two ways of one road at an angle left a wedge of grass outside the bend: on University Drive at (51, -415) its kerb stuck 1.5 m into the right lane, and the planner passed it over the centre line (Ben, 5 Dec: "nav was a little janky") | fixed 6 Dec: a disc at every joint of two road ways (`road_joints`), as at a bend; `pixi run campus` again. On the `ring` lap the bend's offset went from 0.76-0.81 m RMS to 0.14-0.18 ([scores](history/own-planner-2026-12.md#the-last-metres-to-a-goal-one-ease-6-dec)) |
| A lot's middle is far from anything | the lidar sees little there: NDT may lose the fit |
| Lidar cubes reach 30 m, NDT's points 45 m | so the top view can look empty in open space |

Newer runs here (8 Nov, Ravensim, 2.5 m/s): [our planner](history/own-planner-log.md#the-campus-3-legs-25-ms),
[our navigator](history/own-stack-log.md#the-campus-25-ms-2-runs), [directions](routes.md#on-the-campus).

## Next: the real lidar drive

A drive suggests and a person accepts (Ben, 5 Nov). The tools to record and build a map exist,
and were rehearsed here:

```sh
tools/record.sh --lidar
pixi run ndt-map --out maps/ndt/<place> build <bag> --poses /localization/odom/global
```

Not built yet: fitting a drive onto the outlines, the GPS offset, and approving changes in the
window.
