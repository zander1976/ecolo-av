# aav_web_views

## Overview

The views in a browser (the digital twin, step 8;
[the design, section 10](../../../docs/designs/2026-12-03_digital-twin.md#10-the-views-in-a-browser-step-8-ben-3-dec);
[screens in the browser](../../../docs/designs/2026-12-05_screens-in-the-browser.md), step 1):
one Bevy app for **wasm32, built twice**, served by the Orin's web page (`aav_web --views`)
and shown in its **Views** tab. Any laptop at the car opens it; nothing to install.

```text
  Orin: aav_web --views DIR --views-assets maps/campus [--tls-cert .. --tls-key ..]
     ROS ──▶ /ws/car/<id> (frames; attach) ─┐
     files ─▶ /views/, /views/assets/ ──────┤      HTTP :8780, HTTPS :8781
                                            ▼
  browser: the Views tab = an iframe of /views/
     index.html (the loader) ── manifest.json ──▶ webgpu-<hash>/  (WebGPU offered: pretty)
                                              └─▶ webgl2-<hash>/  (else, or WebGPU failed)
  ┌──────────────────────────┬──────────────┐
  │ WORLD: the real scene     │ CUBES: the   │
  │ only: the campus, the     │ same camera; │
  │ cars, the plan; a sky     │ map's cubes, │
  │ [view] ride with / fly,   │ what moves,  │
  │        time of day        │ the road     │
  │                           ├──────────────┤
  │                           │ MAP          │
  └──────────────────────────┴──────────────┘
```

**Ben's feedback, 5 Dec** ("the whole campus looks amazing"; then his decisions):

| He said | Now |
|---|---|
| "remove the lidar rings and maybe the debugging info in the main screen" | WORLD is the real scene only: the campus, each car as a solid body, the plan's green line. The lidar's points, the cubes, the things' boxes and the words over the canvas are debug: key **I** (or `#debug`) shows them |
| "blue cubes ... lighter colours being higher ... and orange for dynamic things"; "They should only show up in the top right corner" | CUBES (top right) looks through **the world view's own camera**, every frame (the spring, free fly and all): the map's static cells blue, lighter the higher (RavenTiles' `cells/` layer, streamed with the chunks); a lidar cube the map doesn't explain (1 cell of slack) an **orange wireframe**; a thing whose middle the map doesn't explain, a box in its kind's colour. Key **L**: the old look, from above the car |
| "all the road markings and stuff in the top right debug window" | CUBES also draws the road over its dark ground: the paint (centre, lane, edge and stop lines), every lane's centre, a chevron every 25 m its traffic's way, the lane lines and kerbs, the plan |
| "We lost the ability to actually switch cars" | the **view** panel's **Ride with**: any car `aav_web` lists, or **Free fly**; the page's car picker and the panel follow each other (`postMessage`) |
| "The camera needs to be kind of second order with a little lag" | the chase camera follows a critically damped spring, 0.5 s (`camera_core::follow`); the car itself is drawn where its pose says. `#follow=raw`: no spring, to compare |
| "set the time of day in the web view" | the view panel's **Time of day** slider and **Now**; it writes `#sun=HH:MM` into the address. `#sun=12:00` is today at noon in Ottawa |
| the stop signs aren't there | a post and a red octagon with the white word STOP (6 Dec) at each `model://stop_sign` of `campus.sdf`, where Ravensim's bodies are (`world-look` `signs`, the sizes from `camera_core::stop_sign`) |
| night too dark; water too light; the lot's paint shimmers | a moonlight floor at night; a darker December river; far paint fades instead of flickering (`world-look`) |
| 15 Dec: the voxel map a carpet of solid cubes in level colours; "the ground is part of the mapping"; couldn't find the folded ATTACH | the voxel map's cubes see-through (fill 0.15) with outlines, blue, lighter the higher above the road (`cells::lod_shell`, `voxel_colour`), each still its own size; the road's own (the node's `ground` field) the same look fainter (0.05, edges 0.3), the 5,000 sent are what stands on the road first, then the road. 16 Dec ("I didn't see at any point where that was useful"): the voxel map **off by default**, one switch: SHOW VOXEL MAP, key **V**, or `#voxels` in the address (`#voxels=ground` with the road's cubes); the SHOW GROUND box went (Safari's clicks didn't reach the panel). `?panel=debug` attaches by itself to a virtual car; on a real car its ATTACH opens with a hint (the WiFi stays asked for) |

**What other vehicles see** (30 Dec, `hints:=true`): a **dashed magenta** outline, seen through
what hides it, with who sees it and how long ago. The ring is how unsure its place is; the
fainter, the less trusted. Nothing dashed means nobody told us, not that nobody is there.

| Key (the canvas focused) | Does |
|---|---|
| I | the debug: the lidar's points in both 3D views, the label and the stats window |
| W A S D, arrows, E Q; drag; wheel | free fly: move, up and down, look, speed (2 to 200 m/s); a touch drag looks too |
| C | ride with the car again |
| L | the CUBES view from above the car (its old look) |

| Build | Sky | When the loader picks it |
|---|---|---|
| `webgpu` (pretty) | Bevy's `Atmosphere`, the sun over Carleton now (`#sun=2026-06-21T17:30`: then) | the browser offers a WebGPU adapter (a secure page only: HTTPS, or `localhost`) that compiles a test shader with a texture in a `let`, as Bevy's materials have, as it is or (Safari) after `wgslForWebKit` |
| `webgl2` (fallback) | the skybox and distance fog (`sky-look`) | otherwise; or the WebGPU build panicked, hit a GPU error, or drew nothing after 30 s of the tab being seen (this tab only); `?gl=webgl2` forces it |

**The loading screen** (Ben, 5 Dec: "I just got a black screen"; [the design](../../../docs/designs/2026-12-05_screens-in-the-browser.md#the-loading-screen-5-dec-later)):
a card from the first byte, plain HTML before the app, over a sky-coloured page:

| Step | The card says | From |
|---|---|---|
| 1 | Downloading the app (3.0 of 7.2 MB) | the loader's count; MB on the wire (`Content-Length`) |
| 2 | Starting the app (WebGPU): getting it ready for this computer's graphics card | the loader; "Still starting: this takes longer on a busy computer" after 8 s; "This tab is behind another one" while hidden |
| 3 | Loading the campus: the buildings (7.7 of 24.6 MB), Next: the lawns | the app's `aavProgress` (`world_view::loading`), the sizes from `aav_web`'s `sizes.json` (else files counted) |
| then | the card moves to the world view's corner once the roads are drawn, and goes once all is in | |
| errors | the car's page isn't answering (again every 5 s); WebGPU failed: switching to the simpler build; the views stopped (Reload; the console); no campus served | |

At night over Carleton a line says why the world is dark (`#sun=12:00` shows it by day).
The campus loads the roads first, then the water, the buildings, the lawns, the fences and
the trees, a few files at a time; each shape drawn as soon as its own files are in, and its
files let go once no shape needs them (the browser's memory).

**The campus looks like Ravensim's own window** (Ben, 5 Dec): `campus.sdf` read as
Ravensim reads it, each shape drawn by the same code (`world-look`, shared with
`sim_cameras`): its pictures, the trees, the grass (blades on WebGPU), Christmas's snow
and lights (by the date), the sun's shadows.

| Look | WebGPU build | WebGL2 build |
|---|---|---|
| pictures and materials on the ground, roads, kerbs, paint, lots, paths, water, buildings, trees | yes | yes |
| the sun's shadows | four cascades out to 300 m, 4096 px | one cascade out to 80 m, 2048 px |
| Christmas: winter (snow over the grass with green showing, white roofs, wet roads and kerbs, snow banks, evergreens and bare trees) and the trees' lights | yes | yes |
| grass blades (bevy_grass) | yes, 60 m round the camera | no: compute shaders |
| road paint from `lanes.yaml`: centre, lane, edge and stop lines, crisp (the campus's `paint.obj` and `edge.obj` not fetched); each road's lines stop where they cross another road (6 Dec) | yes | yes |
| the river and the canal (`world-look` `water`): moving, the sky in them by Fresnel; at Christmas the canal a skating surface, the river iced along its banks (`textures/water_map.png` fetched with the water) | yes | yes |
| bumps (normal maps) | made from each picture at load (0 bytes); the campus's own with `#bumps` (29.5 MB more) | the same |
| the campus's stop signs (`model://stop_sign`): a post and a red octagon with STOP each, Ravensim's sizes | yes | yes |
| the street lamps (`lamps/` chunks, 6 Dec): posts by day; after dark warm heads and pools of light | yes, and real lights on the 12 nearest | the glow and the pools only |
| the cars' head and tail lamps after dark (6 Dec) | yes, and headlight beams on the car followed and the nearest other | the glow only |
| the buildings' windows after dark (6 Dec): a share lit warm (a few cool white), each window and building its own; about 45 % in the evening, fewer after 23:00 (`camera_core::lamps::lit_windows`) | yes | yes |

The page's address may end in `#key=value&...`: `sun=2026-06-21T12:00`, `orbit=30` (the
demo orbit held still: frame diffs), `height=2` (the orbit that high), `at=60.9,4,106` (a
still camera there, 1.6 m up, looking 106 degrees from east: University Drive),
`season=none`, `bumps`, `grass=off`, `debug` (key I's words and points), `follow=raw`
(the chase camera with no spring), `sun=12:00` (a time alone: today in Ottawa); for the MAP view, `map=2d` (flat; tilted
2.5D is the default since 14 Dec), `map-up=car` (the car's way up), `map-theme=campus_dark` (the dark map; light is the
default and nothing switches by itself) and `car=X,Y,DEG` (a pretend car there while none
is heard: the chunks and buildings load round it); `fly=X0,Y0,X1,Y1[,SPEED[,HEIGHT]]` and
`fly-wait=S` (while no car is heard: a flight along the line, 30 m/s and 40 m up by default,
after S seconds; the chunks stream round it).

**Streamed chunks** (the screens in the browser, step 3; `aav_web --maps DIR`, off by
default): the app asks `/api/maps` first. When it answers, the campus comes chunk by chunk
round the camera and the car (RavenTiles' `scene` layer and the rest), nearest first, from
`/maps/<map>/chunks/...?rev=`; a chunk that left every ring is cancelled. When it doesn't,
the whole campus model as before. The status line says the map, its `rev`, the chunks held
and their MB, the requests out and cancelled (`window.aavStream` too, for the checks).

**Components** (the screens in the browser, step 5; Ben, 6 Dec: "3 web assembly components
... they are just components so I can swap them in"): `?panel=world`, `debug` or `map` makes
an instance draw **one window on the whole canvas** and fetch only its own files; the page's
Views tab runs one instance a window ([aav_hud](../../hud/aav_hud/README.md)), and any one opens alone:
`/views/?panel=world&car=61#sun=12:00`.

| `?panel=` | Draws | Fetches | Also |
|---|---|---|---|
| `world` | the campus, the cars, the plan, the sky, the things (6 Dec); the view panel | `scene` chunks, `campus.sdf` and its pictures, `lanes.yaml`; `cells` (never drawn: which things are the map's) | says its eye on `BroadcastChannel("aav-views-eye")` each frame |
| `debug` | the cubes, the road, what moves; ATTACH (open; attached by itself to a virtual car, 15 Dec) and the cameras' pictures | `cells` and `lanes` chunks, `lanes.yaml` | follows the world's eye while it is fresh, else rides with the car |
| `map` | the campus map (10 Dec), the route, the cars | `/api/streets`, the street map's tiles in view (HTTP ranges), the lots, `lanes.yaml`, `place.yaml`; without a street map `coarse`, `objects`, `lanes` chunks | 30 frames a second (`#fps=N` changes any window's) |
| `all` (none) | the three on one canvas, as below | everything | |

Measured 6 Dec, two virtual cars, headless Chromium on an M4 Max: WORLD and DEBUG 60 fps
WebGPU (about 58 WebGL2), MAP 30; the browser +44 % memory against one canvas (2.2 GB
against 1.5 GB); the debug view fetched 0.3 MB and the map 0.08 MB, the app itself once
([the numbers](../../../docs/designs/2026-12-05_screens-in-the-browser.md#built-in-step-5-the-components-6-dec)).

**One canvas, three viewports** (the spike, 3 Dec): two Bevy windows on two canvases
panic in wgpu's WebGL2 backend ("Fallback system failed to choose present mode"), in
Safari and in Chrome alike. One canvas `#views` with three cameras works in both.

**Safari gets WebGPU too** ([the design](../../../docs/designs/2026-12-05_screens-in-the-browser.md#safari-gets-webgpu-5-dec-evening)):
Bevy 0.20's material shaders keep a texture in a `let`, which WGSL doesn't allow and Safari
refuses ("'texture_2d<f32>' cannot be used as the type of a 'let'"). Where the test shader
fails, the loader rewrites every shader first (`wgslForWebKit`: the `let` goes, its name
replaced by the texture), and Safari draws the Atmosphere and the whole look. Chrome gets
Bevy's shaders untouched.

## Interface

| File | What |
|---|---|
| `src/main.rs` | the Bevy app: three cameras on three viewports, or one on the whole canvas (`?panel=`, world-view's `Panel`); draws `world_view::view::ViewModel` (the logic, tested there); a demo orbit while no car is heard |
| `src/camera.rs` | the **view** panel (egui, top left; folded to its title in a window under 900 px wide, as in the Views tab: a click opens it): **Ride with** (every car of `/api/cars`, or Free fly), **Time of day** (a slider and **Now**: `#sun=` in the address); the free camera's keys, drag and wheel (`camera_core::follow::FreeFly`); the spring's on or off |
| `src/car_lights.rs` | the cars' lights after dark (the street lamps' switch): two warm headlamps and two red tail lamps on every body, glowing; WebGPU: the car followed and the nearest other throw two headlight beams each (spot lights, no shadows) |
| `src/lamps.rs` | the street lamps in WORLD (`world_look::street_lamps`, the `lamps/` chunks): each chunk's posts and heads as it comes; after dark (the sun 1 degree under the horizon) the heads glow and pools of light lie under them; WebGPU: real spot lights on the 12 nearest within 120 m. With them, the buildings' lit windows (`world_look::facade::set_windows`) |
| `src/things.rs` | the things in WORLD: their look by kind and size (`Look`), which are drawn (`to_draw`), placed each frame; tested |
| `src/cubes.rs` | the CUBES view: the map's cells (one mesh a chunk), the lidar's cubes the map doesn't explain (orange wireframes, one mesh), the voxel map's cubes (`/perception/voxel_map/lod`: each its own size, see-through with outlines, blue lighter the higher above the road, off by default (key V, `#voxels`), the road's own only with `#voxels=ground`, fainter; two meshes; what the baked map doesn't explain, `/perception/voxel_map/new`, isn't orange yet: a TODO in `sync_voxel_map`; `aavVoxelMap` for the checks), the things, the road (the paint, the lane centres and their chevrons); `aavCubes` for the checks |
| `src/campus.rs`, `src/campus.wesl` | the MAP view as the car's bright campus map (TODO 330), in Ben's Fresh look (TODO 17, 14 Dec): `world_view::campus_map` says what to fetch and makes the triangles with map-core, in hud-core's `campus` (`Illustrated::FRESH`) or `campus_dark` colours; these draw them (one mesh a kind a tile, one shader for WebGPU and WebGL2; the buildings solid, the route faint and the car's arrow over them) and write the pins, the lots' tags, the street names and the credit (egui) |
| `src/map.rs` | the MAP view's camera, flat or tilted 50 degrees, north or car up, and the **plain map** where there is no street map (`world_view::map_look`, tested there): the buildings as one mesh of blocks; the car's arrow and ring; the north arrow, the scale bar and the 2D / 2.5D, north up / car up buttons (`world_view::map_marks`, egui) |
| `src/see_through.wesl` | the plain map's blocks' material: Ben's circle, a block's pixels in front of the car within 40 px of it dithered away (one in four kept) |
| `src/scene.rs` | the campus world with Ravensim's look (`world-look`): its light once the sky is known, then one shape a frame, the first in the load order whose files are in; the lawn and the Christmas lights at the end; the files let go once drawn; `aavProgress` for the loading screen. Streamed (`aav_web --maps`): one scene chunk a frame, the nearest whose pictures are in, each part drawn as its `campus.sdf` shape (its lights and grass blades with it); a chunk let go takes its entities |
| `src/overlay.rs` | the sky once the GPU is known (`camera-core::Sky::choose`); `aavStarted` and `aavFailed` for the loader (a panic, or a GPU error: Bevy's own answer is to quit quietly); the frame counter (the status line, `#measure`, the wasm heap's MB); a Bevy text label and a small egui panel |
| `src/share.rs` | the world's eye shared with the other instances (`BroadcastChannel`, this page's origin only): one line a frame, `eye <sender> <car> <from> <to> <ground> <yaw>`; the debug view and the map follow it while fresh (0.5 s) and the same car; tested |
| `src/ws_feed.rs` | `WsFeed`, the `ViewFeed`: the car's frames on `/ws/car/<id>` for the page's `?car=<id>` (the loader puts the server's default car there when the address has none: `/ws/views` went in step 4) (`ewebsock`) and the files; tries again every 2 s. **Sends** `cameras` then `attach` when ATTACH is on (the panel, `#attach`, or a `postMessage` `{"attach": true}`), `detach` when it goes off, and `detach` before it closes for a hidden tab; each new socket is told again (the screens in the browser, step 4). The page around it (`aav_web`'s car picker) sends `{"car":"62"}` by `postMessage` (same origin only): it switches the socket with no reload, and the views forget the last car's frames (`world-view`'s `car` frame). While the browser's tab is hidden the socket is closed (the screens in the browser, R2) |
| `src/assets.rs` | the files over HTTP: in the browser its own `fetch`, each with an `AbortController`, so a chunk that left the rings is cancelled (R13); an address ending in `#bytes=A-B` asks for that part of the file only (a `Range`); on a laptop `ehttp`, a cancelled answer dropped. Paths from the server's root too (`/api/maps`, `/maps/...`). Today's campus model: `sizes.json`, `chunks/chunks.yaml`, the coarse chunks and their buildings (`chunks/objects/`) near the car, `campus.osm`, `lanes.yaml` (the road paint), `campus.sdf` and the meshes and pictures it names (about 25 MB gzipped, the first time; cached a day; `tools/views_assets.py` makes the `.gz` files once) |
| `index.html` | the loader and the loading screen (a window under 900 px wide shows only its name, `DEBUG`, not its key): `manifest.json`, the build (WebGPU's test shader; `wgslForWebKit` for Safari), the download's count, the start's watch (30 s of the tab seen), the fallback, the card; the canvas, the views' names, a status line |
| `dist/` | what `pixi run web-views` builds (not in git): `index.html`, `manifest.json`, `webgpu-<hash>/` and `webgl2-<hash>/`, a `.br` and `.gz` beside every file |

| Command | Does |
|---|---|
| `pixi run web-views` | builds both into `dist/` on a laptop (a few minutes), prints their sizes |
| `pixi run web-views --gpu webgl2` | only the fallback |
| `pixi run web-views --to-orin [HOST]` | builds, then swaps `dist/` into `HOST:~/aav/web-views/` (`aav-orin`); `car.launch.py` serves it from there |
| `pixi run web-views-check --serve` | headless Chromium (Playwright) opens it: which build, its sky, fps, console errors; `--url` a running `aav_web`; `--no-webgpu --expect webgl2` |
| `pixi run tls` | the team's HTTPS certificate (mkcert), for `aav_web --tls-cert` |
| `ros2 launch aav_hud web.launch.py views:=DIR views_assets:=maps/campus` | serves it; open `http://HOST:8780/#views` (add `tls_cert:=`, `tls_key:=` for `https://HOST:8781/#views`) |

| View | Shows |
|---|---|
| WORLD | the campus as Ravensim draws it (pictures, trees, grass, the season, the stop signs), each car a solid body (the one followed light grey, the others in their colours), the plan (green); the things the car's `/world/things` lists, from the same frame as DEBUG's boxes, each a simple solid where it is (a person a capsule, a cone a cone, a vehicle a plain body, anything else a post or a block; none on a car already drawn, none the map's cells explain: `src/things.rs`); a chase camera on a spring, or free fly. Key I: the lidar's points and the words |
| CUBES | the world view's camera, every frame: the map's cubes blue (lighter higher), what the map doesn't explain orange wireframes, the things, the road's lines and paint, the plan, every car's wire box. Key L: from above the car, its way up |
| ATTACH (a panel, bottom left) | ATTACH / DETACH, a box for each camera (`front_left`, `front_right`, `rear`), SHOW VOXEL MAP (off by default; key V or `#voxels`: the voxel map's cubes in CUBES): attached, the lidar (20,000 points at most, 5 a second), the voxels, the voxel map (5,000 cubes at most), the cameras ticked (320 px pictures in the world view's top left, 5 a second at most: a real car's once a second) and the info pages' rows (counted on the status line; drawn in step 5). `#attach&cameras=front_left` opens attached |
| MAP | the car's bright campus map in the Fresh look ([docs/hud.md](../../../docs/hud.md#the-web-pages-map)): the ground, the roads, the buildings with their codes, the lots, the trees; the route, bold blue with a navy edge and white arrows; the car, a red arrow on top; the other virtual cars, a smaller arrow each in its colour; a north arrow and a scale bar. **2.5D** (the default since 14 Dec, as the map window): tilted 50 degrees, 200 m; a building in front of the car stays solid, the route faint through it. **2D** (the button, or `#map=2d`): north up, 300 m. **Car up** turns the map and the north arrow with the car. No street map on that computer: the plain map (the coarse chunks, the buildings as blocks, its see-through circle round the car), and the status line says why |

## Invariants

- **Built on a laptop, never on the car**: its own Cargo workspace, no `package.xml`, so
  colcon and the Orin never compile Bevy. The Orin only serves files, never compresses them.
- **One GPU API a build**: Bevy compiles WebGL2's layouts out when `webgpu` is on, so the
  `webgpu` (default) and `webgl2` features never go together.
- **Watch only**: on its socket it sends only `attach`, `detach` and `cameras`, which change
  what `aav_web` subscribes to, never anything in ROS; `aav_web` ignores anything else (and
  more than 10 a second).
- **No threads, no files**: `world-view`'s `web` feature (no rclrs, no file reads, no
  `rayon`); no `SharedArrayBuffer`, so no special page headers.
- **Nothing from the internet**; no build's file name is fixed in the page (the manifest
  names them), so a new build never meets an old cached file.
- Size: a warning above 15 MB brotli a build, never a failure (DQ2; `tools/tests/test_web_views.py`).

## Verification

```sh
pixi run web-views                              # both builds; prints the sizes
pixi run python3 -m pytest tools/tests/test_web_views.py
pixi run web-views-check --serve --expect webgpu          # on a Mac with a GPU
pixi run web-views-check --serve --no-webgpu --expect webgl2
```

Seen 3 Dec on the virtual car (domain 140, this computer only), in Safari and in Chrome
(headless): the three views live, 46 chunks, 12 meshes, about 1,900 cubes and 10 things;
the pose 33 ms behind `/localization/odom/global` at the socket (median, 95 % under 67 ms),
the car parked. Not checked on the Orin yet.

Seen 5 Dec (screens in the browser, step 1), served by `aav_web` on a Mac, in headless
Chrome: WebGPU and its Atmosphere at 60 fps over HTTPS and on `127.0.0.1`; WebGL2 and the
skybox at 60 fps without WebGPU; the fallback when WebGPU breaks; no console errors. Sizes:
WebGPU 6.6 MB, WebGL2 7.2 MB brotli ([the numbers](../../../docs/designs/2026-12-05_screens-in-the-browser.md#built-in-step-1-5-dec)).
Safari on screen and the Orin: not checked yet.

Seen 5 Dec (the look), `web-views-check --serve --assets maps/campus`, headless Chrome on
an M4 Max: the 16 drawn shapes of `campus.sdf`; WebGPU 60 fps with the Atmosphere and the
blades, WebGL2 30 fps (the skybox); no console errors. Ben's "flicker" (salmon and beige
patches crawling over the walls) was the step-1 build drawing `solids.obj`, the
collision mesh, in the same place as the walls: gone, with the browser's own shadow
cascades. Sizes: WebGPU 7.0 MB, WebGL2 7.3 MB brotli. Pictures:
`~/aav-tests/2026-12-screens-look/`.

Seen 5 Dec (the loading screen), `aav_web` on a Mac with `twin-demo --cars 4` beside it,
headless Chrome (a fresh profile each, `--mbit 20` throttled) and WebKit off screen (Safari's
engine, a window outside every screen): Safari's engine picks WebGL2 at once and draws the
campus; the roads show at 7.0 s at 20 Mbit/s (14.7 s before), all of it at 16.3 s; never a
black canvas. Safari on screen: Ben's eyes. Pictures and the timelines:
`~/aav-tests/2026-12-views-loading/`.

Seen 5 Dec (the map's north arrow and 2.5D), `web-views-check --serve --assets
maps/campus --hash 'car=2.1,-401.2,35&map=2.5d'`, headless Chrome on an M4 Max: WebGPU 59 fps
(2D and 2.5D), WebGL2 60 fps (2D, and 2.5D car up); the circle shows the car through the
block in front of it on both; no console errors. Sizes: WebGPU 7.2 MB, WebGL2 7.4 MB
brotli. Pictures: `~/aav-tests/2026-12-map-view/`.

Seen 5 Dec (Safari gets WebGPU), WebKit off screen (Safari's engine): the loader picks
WebGPU, rewrites the shaders, the Atmosphere and the whole look (grass blades too) at 60 fps
for 75 s, no shader errors but the loader's own probe; `?gl=webgpu` the same. Headless
Chrome: WebGPU at 60 fps, shaders untouched, no console errors; `--no-webgpu` still WebGL2.
Safari on screen: Ben's eyes. Pictures: `~/aav-tests/2026-12-safari-webgpu/`.

Seen 17 Dec (Safari's clicks), `web-views-check --serve --assets maps/campus --browser
webkit --click-attach` with `--panel debug` and `all`, WebKit (Safari's engine, Playwright's)
and Chromium: once the campus had loaded, the loading card, gone (see-through) but not
hidden, lay over the ATTACH panel's boxes and its folded header in both, so no click
reached them. Now `gone` hides it and the small card lets clicks through but for its
buttons: on top the canvas, SHOW VOXEL MAP off to on, PASS in both, both layouts. The page
says the panel's state in `window.aavAttachPanel` (open, attach, voxel_map, cameras).
Safari on screen: Ben's eyes.

Seen 5 Dec (Ben's feedback), `twin-demo --cars 2` on an M4 Max, headless Chrome:
WebGPU 60 fps and WebGL2 57.7 fps attached (p95 17.7 and 17.9 ms); the views alone
switched from car 61 to 62 themselves (`web-views-check --switch-car`) and the page's
picker followed the views' pick; the eye's jerk over 20 s riding with a car, 33.4 m/s²
RMS with no spring (`#follow=raw`), 0.55 with it; attached, 2,029 lidar cubes, all
explained by the map or ground (0 orange). Pictures: `~/aav-tests/2026-12-ben-feedback/`.
Safari on screen and the Orin: not checked.

Seen 15 Dec (the voxel map's look), `twin-demo mpc` on an M4 Max, `?panel=debug&car=62`
in headless Chromium (WebGL2, software: 3 fps): it attached by itself; of the node's 5,826
voxels 2,139 the road (`ground`; level 1: 1,563 of the 1,767 in the road's layer); sent
5,000, what stands first, drawn 3,100 to 3,600 firm and 1,400 to 1,900 road (faint), none
hidden. The campus's raised grass and kerbs (0.3 m) stand above the road: firm. Picture:
`~/aav-tests/2026-12-15-voxel-view/debug-attached.png`.

Seen 10 Dec (the MAP view in the campus look), `aav_web` on an M4 Max with a pretend car's
frames (no ROS car), headless Chromium, 1200 x 900:

| | Before | Now |
|---|---|---|
| fps, WebGPU and WebGL2, parked and driving | 30 (its cap) | 30 (its cap) |
| fps with `#fps=240` | 240 | 240: a frame takes under 4.2 ms |
| fetched besides the app, parked | 0.20 MB, 136 files | 0.21 MB, 12 files |
| the same after 130 m of driving | 0.30 MB | 0.21 MB (the same tiles) |
| the app, brotli | 7.38 / 7.61 MB | 7.52 / 7.74 MB (WebGPU / WebGL2) |
| the app's memory | 70 / 46 MB | 91 / 67 MB |

WORLD and DEBUG: the same files and the same pictures, pixel for pixel. Not checked: Safari,
the Orin, a phone in the hand, a live car.
