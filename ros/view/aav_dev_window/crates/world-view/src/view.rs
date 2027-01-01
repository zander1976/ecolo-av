//! The views in a browser (the digital twin, step 8, feature `web`): what they draw, built
//! from a [`ViewFeed`]. No Bevy, no ROS, no file reads, no `rayon`: the feed brings the
//! frames (`/ws/views`) and the files (`/views/assets/`), and [`ViewModel`] keeps what to
//! draw. The Bevy app (`aav_web_views`) only draws the model.
//!
//! ```text
//! ViewFeed (the browser's WebSocket and HTTP, or a recording) ──drain──▶ ViewModel ──▶ the three views
//!        ▲                                                                  │
//!        └────────────── fetch(path): the files the model wants ────────────┘
//! ```
//!
//! The files, under `aav_web --views-assets DIR` (the campus world, `maps/campus`):
//!
//! | Path | What |
//! |---|---|
//! | `chunks/chunks.yaml` | the chunks' grid: `origin`, `size` |
//! | `chunks/coarse/<i>_<j>.pgm` | each coarse chunk's saved map (1 m cells), those within [`CHUNK_REACH`] of the car |
//! | `chunks/objects/<i>_<j>.yaml` | each chunk's static objects, the same chunks: the buildings, the MAP view's blocks ([`map_look`]) |
//! | `lanemap.yaml` | the lane layer, one file (`lanemap-import`'s; Lanelet2's `campus.osm` until 18 Dec) |
//! | `campus.sdf` | the campus world, as Ravensim reads it ([`SCENE_FILE`]): its shapes, looks and light |
//! | `meshes/<name>.obj`, `textures/<name>.png` | each shape's mesh and picture, as `campus.sdf` names them (its bumps, `textures/<name>_n.png`, only with [`ViewModel::bumps`]: else made from the picture) |
//! | `lanes.yaml` | the painted roads and stop lines: the road paint ([`PAINT_FILE`]) |
//! | `chunks/lamps/<i>_<j>.yaml` | each chunk's street lamps (`camera_core::lamps`), those within [`LAMPS_REACH`] of where the views look: the world view's, after dark |
//! | `sizes.json` | `aav_web`'s list of each file's size on the wire, for the loading screen ([`crate::loading`]) |
//!
//! The world's files are asked for shape by shape, the roads first and the trees last
//! ([`crate::loading::load_order`]); [`ViewModel::progress`] says how far they have got.
//!
//! **Streaming** (the screens in the browser, step 3): the model first asks `/api/maps`
//! ([`MAPS_API`]). When `aav_web --maps` answers, the files come from `/maps/<map>/...?rev=`
//! instead ([`Source::Maps`]), and the map's chunks stream round where the views look
//! ([`crate::stream`]): the coarse costmap, the buildings, the lanes and the **scene**
//! (`chunks/scene/`, the world's meshes cut by chunk) nearest first, the far ones let go.
//! The world file still brings the look of each shape, the light and the shapes that aren't
//! cut (the ground plane, the water); a shape's pictures come when a chunk first needs them.
//! When it doesn't answer, everything is as before ([`Source::Assets`]).

use std::collections::{BTreeMap, BTreeSet, VecDeque};

use std::path::{Path, PathBuf};

use camera_core::SimWorld;
use map_chunks::scene::SceneChunk;
use serde::Deserialize;
use views_wire::{Ahead, Car, Frame, Hinted, MapVoxel, Maps, Other, Part, Pose, Thing, Voxel};

use crate::campus_map::CampusMap;
use crate::cells::{self, StaticCells};
use crate::loading::{self, Group, Progress};
use crate::panel::Panel;
use crate::stream::{self, Focus, Streamer};
use crate::{lanes, map_look};

/// `aav_web`'s list of maps (`--maps`): answered, the views stream; not, they load
/// `/views/assets/` whole.
pub const MAPS_API: &str = "/api/maps";
/// `aav_web`'s cars (the car picker's list): the views' camera may ride with any of them.
pub const CARS_API: &str = "/api/cars";
/// How often the list is asked for again, s.
pub const CARS_EVERY: f64 = 5.0;

/// One car `aav_web` lists (`/api/cars`).
#[derive(Clone, Debug, Default, PartialEq, Eq, Deserialize)]
pub struct ListedCar {
    /// Its id, for `/ws/car/<id>` (`61`, `42@aav-orin`).
    pub id: String,
    #[serde(default)]
    pub name: String,
    #[serde(default)]
    pub domain: u32,
    /// `virtual` or `real` (a real car is only watched).
    #[serde(default)]
    pub kind: String,
    /// Its colour, `#rrggbb`.
    #[serde(default)]
    pub colour: String,
    /// The car this `aav_web` runs beside.
    #[serde(default)]
    pub own: bool,
}

/// `/api/cars`'s answer, read; nothing for anything else.
#[must_use]
pub fn read_cars(bytes: &[u8]) -> Vec<ListedCar> {
    serde_saphyr::from_slice(bytes).unwrap_or_default()
}

/// The layers the views draw (the others a map has are never asked for here).
pub const DRAWN_LAYERS: [stream::Layer; 6] = [
    stream::Layer::Coarse,
    stream::Layer::Objects,
    stream::Layer::Lanemap,
    stream::Layer::Scene,
    stream::Layer::Cells,
    stream::Layer::Lamps,
];

/// Where the map's files come from.
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub enum Source {
    /// `/views/assets/`, whole (`aav_web --views-assets`): today's, and a test's default.
    #[default]
    Assets,
    /// [`MAPS_API`] asked, no answer yet: nothing else is asked for.
    Asking,
    /// `/maps/<map>/...?rev=<rev>` (`aav_web --maps`), the chunks streamed.
    Maps(MapSource),
}

/// The map streamed, its revision and its layers.
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct MapSource {
    /// The map's folder name (`campus`).
    pub map: String,
    /// Its revision: every address carries it.
    pub rev: String,
    /// Its layers this reader knows (one it doesn't is skipped).
    pub layers: BTreeSet<stream::Layer>,
}

impl MapSource {
    /// The address of a file of this map: `/maps/<map>/<path>?rev=<rev>`.
    #[must_use]
    pub fn url(&self, path: &str) -> String {
        format!("/maps/{}/{path}?rev={}", self.map, self.rev)
    }

    /// The file an address names, if it is this map's at this revision.
    #[must_use]
    pub fn path<'a>(&self, url: &'a str) -> Option<&'a str> {
        url.strip_prefix("/maps/")?
            .strip_prefix(self.map.as_str())?
            .strip_prefix('/')?
            .strip_suffix(self.rev.as_str())?
            .strip_suffix("?rev=")
    }
}

/// One map in `/api/maps`.
#[derive(Debug, Deserialize)]
struct ListedMap {
    map: String,
    rev: String,
    #[serde(default)]
    layers: Vec<String>,
}

/// The chunks' grid file.
pub const GRID_FILE: &str = "chunks/chunks.yaml";
/// The lane layer, one file.
pub const LANES_FILE: &str = "lanemap.yaml";
/// The campus world, as Ravensim draws it: the views draw its shapes with Ravensim's look
/// (`world-look`). Its meshes are about 14 MB gzipped and its pictures 11 MB, the trees
/// and the grass included (Ben, 5 Dec: "look like Ravensim with snow and grass").
pub const SCENE_FILE: &str = "campus.sdf";
/// The lane map's painted roads and stop lines (`tools/campus_world.py`): the road paint
/// the views draw (`camera_core::paint`), 36 KB.
pub const PAINT_FILE: &str = "lanes.yaml";
/// How far from the car the map's chunks are fetched, m.
pub const CHUNK_REACH: f64 = 200.0;
/// How far from where the views look the map's static cells are fetched, m (the cubes
/// view's reach), and past what they are let go (the drawing's cost).
pub const CELLS_REACH: f64 = 150.0;
pub const CELLS_LET_GO: f64 = 260.0;
/// How far from where the views look the street lamps are fetched, m (from
/// `/views/assets/`; streamed, the rings' own reach).
pub const LAMPS_REACH: f64 = 400.0;
/// Past what they are let go, m.
pub const LAMPS_LET_GO: f64 = 520.0;
/// How often a whole file is asked for before it counts as missing.
pub const TRIES: u32 = 3;

/// Whether a file that didn't come may come if asked again: not when the server said it
/// isn't there or isn't allowed (a 4xx status); yes when the connection failed, or the
/// server was busy or broke (a 5xx).
#[must_use]
pub fn worth_again(why: &str) -> bool {
    !why.trim_start().starts_with('4')
}

/// The world's files asked for at once, at most: the browser's own limit a host.
pub const IN_FLIGHT: usize = 6;
/// The world's files come but not yet drawn, at most (bytes, as they come): no more are
/// asked for while the drawing is behind. It keeps the browser's memory down when the
/// network is faster than the drawing (Safari ended the page at 1 GB, 5 Dec).
pub const HOLD_BYTES: usize = 96_000_000;
/// The longest the car is carried on past its last pose, s: then it waits.
pub const CARRY_ON: f64 = 0.3;
/// s: a list of hints older than this is not shown (they come 5 a second).
pub const HINTS_KEPT: f64 = 1.5;

/// One camera's newest picture (the `camera` frame, attached only; the screens in the
/// browser, step 4).
#[derive(Clone, Debug, PartialEq)]
pub struct Picture {
    /// The picture, a JPEG: the browser decodes it.
    pub jpeg: Vec<u8>,
    /// Pixels.
    pub width: u16,
    /// Pixels.
    pub height: u16,
    /// s: its own stamp.
    pub stamp: f64,
    /// How many have come since the car was picked.
    pub count: u64,
}

/// What came while attached (the screens in the browser, step 4): the lidar, the cameras
/// and the info pages' rows. Forgotten with the car.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Attached {
    /// The lidar's points on the map (m), from the newest `lidar` frame.
    pub lidar: Vec<[f32; 3]>,
    /// `lidar` frames come.
    pub lidar_frames: u64,
    /// Each camera's newest picture, by name.
    pub cameras: BTreeMap<String, Picture>,
    /// `update` frames come, by the variant's name (`Vehicle`, `Log`...): the info pages
    /// read them in step 5.
    pub updates: BTreeMap<String, u64>,
    /// The newest `update` of each variant, as it came (JSON): step 5's pages decode it
    /// with world-view's `wire` feature.
    pub latest: BTreeMap<String, String>,
}

impl Attached {
    /// Every `update` frame come.
    #[must_use]
    pub fn update_count(&self) -> u64 {
        self.updates.values().sum()
    }
}

/// The variant's name of an `update` frame's `u` (`{"Vehicle":{..}}` or `"Ghost"`).
fn update_name(u: &views_wire::Json) -> String {
    match u {
        views_wire::Json::String(name) => name.clone(),
        views_wire::Json::Object(fields) => fields.keys().next().cloned().unwrap_or_default(),
        _ => String::new(),
    }
}

/// The link to `aav_web`.
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub enum Link {
    /// Not open yet.
    #[default]
    Connecting,
    /// Open: frames come.
    Open,
    /// Closed, and why; the feed tries again.
    Closed(String),
}

/// One piece of news from a feed.
#[derive(Clone, Debug, PartialEq)]
pub enum ViewNews {
    /// A frame from `/ws/views`.
    Frame(Frame),
    /// The link opened or closed.
    Link(Link),
    /// A file asked for with [`ViewFeed::fetch`]: its bytes, or why not.
    File {
        path: String,
        bytes: Result<Vec<u8>, String>,
    },
}

/// Where the views' data comes from: the browser's WebSocket and HTTP, or a recording.
pub trait ViewFeed {
    /// A short label for the screen: "LIVE" or "RECORDED".
    fn label(&self) -> &'static str;

    /// Everything that arrived since the last call. Never blocks.
    fn drain(&mut self) -> Vec<ViewNews>;

    /// Ask for a file under `/views/assets/` (a path starting with `/`: from the server's
    /// root, as `/api/maps` and `/maps/...`); its bytes come back through [`Self::drain`].
    fn fetch(&mut self, path: &str);

    /// Stop a request (its chunk left every ring): its answer, if it still comes, is dropped.
    fn cancel(&mut self, _path: &str) {}
}

/// The chunks' grid (`chunks/chunks.yaml`): where chunk (0, 0) starts and each chunk's side.
#[derive(Clone, Copy, Debug, PartialEq, Deserialize)]
pub struct ChunkGrid {
    /// m, chunk (0, 0)'s lower-left corner.
    pub origin: [f64; 2],
    /// m, a chunk's side.
    pub size: f64,
}

impl ChunkGrid {
    /// From `chunks.yaml`'s text.
    ///
    /// # Errors
    ///
    /// The YAML doesn't read, or the size isn't above 0.
    pub fn from_yaml(text: &str) -> Result<Self, String> {
        let grid: Self = serde_saphyr::from_str(text).map_err(|e| e.to_string())?;
        if grid.size > 0.0 && grid.size.is_finite() {
            Ok(grid)
        } else {
            Err(format!("chunks.yaml: size {}", grid.size))
        }
    }

    /// The chunk a point is in.
    #[must_use]
    pub fn key_at(&self, p: [f64; 2]) -> (i32, i32) {
        (
            ((p[0] - self.origin[0]) / self.size).floor() as i32,
            ((p[1] - self.origin[1]) / self.size).floor() as i32,
        )
    }

    /// A chunk's lower-left corner.
    #[must_use]
    pub fn corner(&self, (i, j): (i32, i32)) -> [f64; 2] {
        [
            self.origin[0] + f64::from(i) * self.size,
            self.origin[1] + f64::from(j) * self.size,
        ]
    }

    /// Every chunk within `reach` of a point (by its square), nearest first.
    #[must_use]
    pub fn near(&self, p: [f64; 2], reach: f64) -> Vec<(i32, i32)> {
        let (ci, cj) = self.key_at(p);
        let n = (reach / self.size).ceil() as i32;
        let mut keys: Vec<(i32, i32)> = (-n..=n)
            .flat_map(|di| (-n..=n).map(move |dj| (ci + di, cj + dj)))
            .filter(|&k| {
                let [x, y] = self.corner(k);
                let dx = (p[0] - p[0].clamp(x, x + self.size)).abs();
                let dy = (p[1] - p[1].clamp(y, y + self.size)).abs();
                dx.hypot(dy) <= reach
            })
            .collect();
        keys.sort_by_key(|&(i, j)| (i - ci).pow(2) + (j - cj).pow(2));
        keys
    }

    /// A coarse chunk's file, as `chunk-map` names it.
    #[must_use]
    pub fn coarse_file((i, j): (i32, i32)) -> String {
        format!("chunks/coarse/{i}_{j}.pgm")
    }

    /// A chunk's static objects (RavenTiles' `objects/`): the map's buildings.
    #[must_use]
    pub fn objects_file((i, j): (i32, i32)) -> String {
        format!("chunks/objects/{i}_{j}.yaml")
    }
}

/// One coarse chunk's saved map: grey levels, the top (north) row first, as the `.pgm`.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Chunk {
    /// Cells along a side.
    pub side: u32,
    /// `side × side` grey levels: 0 occupied, 254 free, others unknown.
    pub grey: Vec<u8>,
}

/// A binary 8-bit `.pgm` (P5): its width, height and pixels, top row first.
///
/// # Errors
///
/// Not a P5 with an 8-bit maximum, or too short.
pub fn read_pgm(bytes: &[u8]) -> Result<(u32, u32, Vec<u8>), String> {
    let mut fields = Vec::new();
    let mut at = 0;
    while fields.len() < 4 {
        while at < bytes.len() && (bytes[at].is_ascii_whitespace() || bytes[at] == b'#') {
            if bytes[at] == b'#' {
                while at < bytes.len() && bytes[at] != b'\n' {
                    at += 1;
                }
            } else {
                at += 1;
            }
        }
        let start = at;
        while at < bytes.len() && !bytes[at].is_ascii_whitespace() {
            at += 1;
        }
        if start == at {
            return Err("a short header".to_owned());
        }
        fields.push(String::from_utf8_lossy(&bytes[start..at]).into_owned());
    }
    // One white space byte, then the pixels.
    at += 1;
    if fields[0] != "P5" {
        return Err(format!("{}, not P5", fields[0]));
    }
    let number = |s: &str| s.parse::<u32>().map_err(|e| format!("{s}: {e}"));
    let (width, height, max) = (
        number(&fields[1])?,
        number(&fields[2])?,
        number(&fields[3])?,
    );
    if max > 255 {
        return Err(format!("maxval {max}: not 8-bit"));
    }
    let n = width as usize * height as usize;
    let pixels = bytes
        .get(at..at + n)
        .ok_or_else(|| format!("{} pixels, not {n}", bytes.len().saturating_sub(at)))?;
    Ok((width, height, pixels.to_vec()))
}

/// How many times each part of the model has changed: the drawing rebuilds a part only
/// when its count moves.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Changes {
    pub plan: u64,
    pub things: u64,
    pub voxels: u64,
    /// The voxel map's cubes (the `voxel_map` frame).
    pub voxel_map: u64,
    /// The lidar's points (the `lidar` frame).
    pub lidar: u64,
    /// A camera's picture (the `camera` frame).
    pub cameras: u64,
    pub chunks: u64,
    pub lanes: u64,
    pub scene: u64,
    pub buildings: u64,
    /// The map's static cells (chunks in or out: `cells_new`, `cells_gone`).
    pub cells: u64,
    /// The street lamps (chunks in or out: `lamps_new`, `lamps_gone`).
    pub lamps: u64,
    /// The map started again (a new `rev`): the drawing forgets all it drew of it.
    pub generation: u64,
}

/// What the views draw: the latest of each frame, and the files read so far.
#[derive(Debug, Default)]
pub struct ViewModel {
    /// The car's last pose, and when it came (the feed's seconds).
    pub car: Option<(Pose, f64)>,
    /// The cars `aav_web` lists ([`CARS_API`], asked again every [`CARS_EVERY`] s).
    pub cars: Vec<ListedCar>,
    /// Ask for the list (the views' camera panel; off in the tests' recordings).
    pub list_cars: bool,
    /// When the list was last asked for (the feed's seconds); `None`: never.
    cars_asked: Option<f64>,
    /// Which car the feed follows (`aav_web`'s `car` frame; the screens in the browser,
    /// step 2): its name, colour, kind and domain. `None` from an older `aav_web`.
    pub selected: Option<Car>,
    /// `/plan`, a point every 0.5 m.
    pub plan: Vec<[f64; 2]>,
    /// The things near the car.
    pub things: Vec<Thing>,
    /// What other vehicles see and this one doesn't, and when it came.
    pub hints: (Vec<Hinted>, f64),
    /// The other virtual cars this car's Ravensim holds (the digital twin).
    pub others: Vec<Other>,
    /// The cubes, nearest first.
    pub voxels: Vec<Voxel>,
    /// The voxel map's cubes (fine near the car, coarse far), nearest first: attached only.
    pub voxel_map: Vec<MapVoxel>,
    /// The followed car's parts (the `parts` frame).
    pub parts: Vec<Part>,
    /// The trajectory line's news (the `ahead` frame), and when it came (the feed's
    /// seconds): `crate::line` draws from it.
    pub ahead: Option<(Ahead, f64)>,
    /// What came while attached: the lidar, the cameras, the info pages' rows.
    pub attached: Attached,
    /// The link to `aav_web`.
    pub link: Link,
    /// The chunks' grid, once read.
    pub grid: Option<ChunkGrid>,
    /// Each coarse chunk read, by key; a chunk with no file is left out.
    pub chunks: BTreeMap<(i32, i32), Chunk>,
    /// The lane map's lines.
    pub lanes: Vec<lanes::Drawn>,
    /// The buildings near the car (the chunks' `objects/`), by id: the MAP view's blocks.
    pub buildings: BTreeMap<u64, map_look::Building>,
    /// The campus world ([`SCENE_FILE`]), once read: what to draw, and which files.
    pub scene: Option<SimWorld>,
    /// Its files come so far (meshes, pictures), by path: the drawing takes them.
    pub scene_files: BTreeMap<PathBuf, Vec<u8>>,
    /// Its files that wouldn't come: the drawing leaves their shapes out.
    pub scene_missing: BTreeSet<PathBuf>,
    /// Its shapes drawn (or left out) so far, by index: the drawing says.
    pub drawn: BTreeSet<usize>,
    /// Its files come so far (or that won't), with their bytes (the loading screen's count).
    pub scene_arrived: BTreeMap<PathBuf, u64>,
    /// Each file's size on the wire ([`loading::SIZES_FILE`]), once read; empty when
    /// `aav_web` has no list (an older one, or a plain file server).
    pub sizes: Option<BTreeMap<String, u64>>,
    /// Why the campus world didn't come (`campus.sdf`), if it didn't.
    pub no_campus: Option<String>,
    /// Fetch the shapes' bumps (normal maps) too: 33 MB more on the campus, so off unless
    /// asked for (the page's `#bumps`); without, the drawing makes them from the pictures.
    pub bumps: bool,
    /// The road paint ([`PAINT_FILE`]), once it has come (empty: it didn't, or has none).
    pub markings: Option<Vec<camera_core::paint::Marking>>,
    /// Every lane's centre line, in its traffic's way, from the same file: the CUBES
    /// view's lane centres and direction arrows.
    pub lane_centres: Vec<Vec<[f64; 2]>>,
    /// What changed, for the drawing.
    pub changes: Changes,
    /// Frames heard (the screen's counter).
    pub frames: u64,
    /// The files that wouldn't read (a missing chunk isn't one: nothing is known there).
    pub errors: Vec<String>,
    /// Where the map's files come from (the app starts with [`Source::Asking`]).
    pub source: Source,
    /// Which window this instance draws (`?panel=`; the screens in the browser, step 5):
    /// only its own files are asked for.
    pub panel: Panel,
    /// Where the views look: the streamed chunks are round it (the app sets it each frame).
    pub focus: Focus,
    /// What is asked, held, and not there, of the streamed chunks.
    pub streamer: Streamer,
    /// Scene chunks come and not yet drawn: the drawing takes them.
    pub scene_chunks: BTreeMap<(i32, i32), SceneChunk>,
    /// Scene chunks drawn (or empty): the drawing says.
    pub scene_drawn: BTreeSet<(i32, i32)>,
    /// Scene chunks let go: the drawing takes their entities away.
    pub scene_gone: Vec<(i32, i32)>,
    /// Coarse chunks let go: the drawing takes their squares away.
    pub chunks_gone: Vec<(i32, i32)>,
    /// The bytes of every map file come so far (streamed: the measure of a flight).
    pub map_bytes: u64,
    /// The map's static cells near where the views look ([`cells`]): NDT's cubes.
    pub cells: StaticCells,
    /// Cell chunks come and not yet drawn, and let go: the drawing takes them.
    pub cells_new: Vec<(i32, i32)>,
    pub cells_gone: Vec<(i32, i32)>,
    /// The street lamps near where the views look, by chunk (`camera_core::lamps`).
    pub lamps: BTreeMap<(i32, i32), Vec<camera_core::lamps::Lamp>>,
    /// Lamp chunks come and not yet drawn, and let go: the drawing takes them.
    pub lamps_new: Vec<(i32, i32)>,
    pub lamps_gone: Vec<(i32, i32)>,
    /// The campus's stop signs (`campus.sdf`'s `model://stop_sign`): where the lidar
    /// meets their bodies, so the views draw them there.
    pub stop_signs: Vec<camera_core::stop_sign::Placed>,
    lanes_by_chunk: BTreeMap<(i32, i32), Vec<lanes::Drawn>>,
    /// The MAP view as the dash's bright campus map; off (the plain map) unless the page
    /// sets it ([`CampusMap::asking`]).
    pub campus_map: CampusMap,
    cancels: Vec<String>,
    told_maps: Option<Maps>,
    asked: BTreeSet<String>,
    /// How often each whole file failed for a reason that may pass ([`worth_again`]).
    failed: BTreeMap<String, u32>,
}

impl ViewModel {
    /// Everything new from the feed in, then the files now wanted asked for. `now`: the
    /// feed's clock, seconds.
    pub fn pump(&mut self, feed: &mut dyn ViewFeed, now: f64) {
        for news in feed.drain() {
            self.apply(news, now);
        }
        if self.list_cars && self.cars_asked.is_none_or(|t| now - t >= CARS_EVERY) {
            self.cars_asked = Some(now);
            feed.fetch(CARS_API);
        }
        for path in self.wanted() {
            feed.fetch(&path);
        }
        for path in self.cancels.drain(..) {
            feed.cancel(&path);
        }
    }

    /// One piece of news.
    pub fn apply(&mut self, news: ViewNews, now: f64) {
        match news {
            ViewNews::Frame(frame) => {
                self.frames += 1;
                match frame {
                    Frame::Pose(p) => self.car = Some((p, now)),
                    Frame::Plan(p) => {
                        self.plan = p.xy;
                        self.changes.plan += 1;
                    }
                    Frame::Things(t) => {
                        self.things = t.list;
                        self.changes.things += 1;
                    }
                    Frame::Hints(h) => self.hints = (h.list, now),
                    Frame::Voxels(v) => {
                        self.voxels = v;
                        self.changes.voxels += 1;
                    }
                    Frame::VoxelMap(v) => {
                        self.voxel_map = v;
                        self.changes.voxel_map += 1;
                    }
                    Frame::Others(o) => self.others = o.list,
                    Frame::Car(c) => self.follow(c),
                    Frame::Maps(m) => self.told(m),
                    Frame::Parts(p) => self.parts = p.list,
                    Frame::Ahead(a) => self.ahead = Some((a, now)),
                    Frame::Lidar(l) => {
                        self.attached.lidar = l
                            .on_map()
                            .map(|p| [p[0] as f32, p[1] as f32, p[2] as f32])
                            .collect();
                        self.attached.lidar_frames += 1;
                        self.changes.lidar += 1;
                    }
                    Frame::Camera(c) => {
                        let count = self.attached.cameras.get(&c.name).map_or(0, |p| p.count);
                        self.attached.cameras.insert(
                            c.name,
                            Picture {
                                jpeg: c.jpeg,
                                width: c.width,
                                height: c.height,
                                stamp: c.stamp,
                                count: count + 1,
                            },
                        );
                        self.changes.cameras += 1;
                    }
                    Frame::Update(u) => {
                        let name = update_name(&u);
                        *self.attached.updates.entry(name.clone()).or_default() += 1;
                        self.attached.latest.insert(name, u.to_string());
                    }
                }
            }
            ViewNews::Link(link) => self.link = link,
            ViewNews::File { path, bytes } => {
                if path == MAPS_API {
                    self.maps_listed(bytes.ok());
                    return;
                }
                if path == CARS_API {
                    if let Ok(b) = bytes {
                        self.cars = read_cars(&b);
                    }
                    return;
                }
                if self.campus_map.owns(&path) {
                    self.campus_map.came(&path, bytes);
                    return;
                }
                let Source::Maps(source) = &self.source else {
                    self.file(&path, bytes);
                    return;
                };
                // Another rev's (or map's) answer: stale, dropped.
                let Some(file) = source.path(&path).map(str::to_owned) else {
                    return;
                };
                if let Ok(b) = &bytes {
                    self.map_bytes += b.len() as u64;
                }
                match stream::parse_path(&file) {
                    Some(key) => self.chunk_file(key, bytes),
                    None => self.file(&file, bytes),
                }
            }
        }
    }

    /// `/api/maps`'s answer: a map, and the views stream; nothing (no `--maps`, an older
    /// `aav_web`), and they load `/views/assets/` as before.
    fn maps_listed(&mut self, bytes: Option<Vec<u8>>) {
        let listed: Vec<ListedMap> = bytes
            .and_then(|b| serde_saphyr::from_slice(&b).ok())
            .unwrap_or_default();
        let told = self.told_maps.take();
        let pick = told
            .as_ref()
            .and_then(|t| listed.iter().find(|m| m.map == t.map))
            .or_else(|| listed.iter().find(|m| m.map == "campus"))
            .or_else(|| listed.first());
        self.source = match pick {
            Some(m) => {
                // The newest rev: the socket's frame may be newer than the list.
                let rev = told
                    .filter(|t| t.map == m.map)
                    .map_or_else(|| m.rev.clone(), |t| t.rev);
                // No sizes.json there: the loading screen counts files.
                self.sizes = Some(BTreeMap::new());
                Source::Maps(MapSource {
                    map: m.map.clone(),
                    rev,
                    layers: m
                        .layers
                        .iter()
                        .filter_map(|l| stream::Layer::named(l))
                        .collect(),
                })
            }
            None => Source::Assets,
        };
    }

    /// A `maps` frame: the map's new `rev` starts the map again; before `/api/maps` has
    /// answered, it is kept for then.
    fn told(&mut self, maps: Maps) {
        match &self.source {
            Source::Maps(now) if now.map == maps.map && now.rev != maps.rev => {
                self.start_again(maps.rev);
            }
            Source::Asking => self.told_maps = Some(maps),
            _ => {}
        }
    }

    /// A new `rev`: every request out cancelled, every chunk let go, every file of the
    /// map asked for again at its new address; the drawing starts again.
    fn start_again(&mut self, rev: String) {
        let Source::Maps(source) = &mut self.source else {
            return;
        };
        let reset = self.streamer.reset();
        self.cancels.extend(
            reset
                .cancel
                .into_iter()
                .map(|k| source.url(&stream::path(k))),
        );
        for path in &self.asked {
            if stream::parse_path(path).is_none() && !path.starts_with('/') {
                self.cancels.push(source.url(path));
            }
        }
        source.rev = rev;
        self.asked.clear();
        self.failed.clear();
        self.grid = None;
        self.chunks.clear();
        self.buildings.clear();
        self.lanes.clear();
        self.lanes_by_chunk.clear();
        self.scene = None;
        self.scene_files.clear();
        self.scene_missing.clear();
        self.scene_arrived.clear();
        self.drawn.clear();
        self.markings = None;
        self.lane_centres.clear();
        self.no_campus = None;
        self.scene_chunks.clear();
        self.scene_drawn.clear();
        self.scene_gone.clear();
        self.chunks_gone.clear();
        self.cells = StaticCells::default();
        self.cells_new.clear();
        self.cells_gone.clear();
        self.lamps.clear();
        self.lamps_new.clear();
        self.lamps_gone.clear();
        self.stop_signs.clear();
        self.campus_map.start_again();
        self.changes.generation += 1;
        self.changes.cells += 1;
        self.changes.lanes += 1;
        self.changes.scene += 1;
    }

    /// A streamed chunk's file (or its 404: nothing there).
    fn chunk_file(&mut self, key: stream::Key, bytes: Result<Vec<u8>, String>) {
        let size = bytes.as_ref().ok().map(Vec::len);
        if !self.streamer.arrived(key, size) {
            // Cancelled: dropped as it comes.
            return;
        }
        let Ok(bytes) = bytes else {
            return;
        };
        let k = (key.1.i, key.1.j);
        let at = stream::path(key);
        let read: Result<(), String> = match key.0 {
            stream::Layer::Coarse => read_pgm(&bytes).and_then(|(w, h, grey)| {
                if w != h {
                    return Err(format!("{w} x {h}: not square"));
                }
                self.chunks.insert(k, Chunk { side: w, grey });
                self.changes.chunks += 1;
                Ok(())
            }),
            stream::Layer::Objects => {
                map_look::buildings_from_yaml(&String::from_utf8_lossy(&bytes)).map(|found| {
                    for b in found {
                        self.buildings.insert(b.id, b);
                    }
                    self.changes.buildings += 1;
                })
            }
            stream::Layer::Lanemap => {
                lanes::drawn_lanemap(&String::from_utf8_lossy(&bytes)).map(|l| {
                    self.lanes_by_chunk.insert(k, l);
                    self.join_lanes();
                })
            }
            stream::Layer::Scene => SceneChunk::from_bytes(&bytes)
                .map(|c| {
                    self.scene_chunks.insert(k, c);
                    self.changes.scene += 1;
                })
                .map_err(|e| e.to_string()),
            stream::Layer::Cells => self.cells_came(k, &bytes),
            stream::Layer::Lamps => self.lamps_came(k, &bytes),
            // Held only: the views don't draw them.
            stream::Layer::Fine | stream::Layer::Ndt | stream::Layer::Stops => Ok(()),
        };
        if let Err(why) = read {
            self.errors.push(format!("{at}: {why}"));
        }
    }

    /// A chunk's static cells come (once the grid is known: they are numbered on it).
    fn cells_came(&mut self, k: (i32, i32), bytes: &[u8]) -> Result<(), String> {
        let Some(grid) = self.grid else {
            return Err("before chunks.yaml".to_owned());
        };
        self.cells.origin = grid.origin;
        let chunk = cells::read(bytes, k, grid.size)?;
        self.cells.insert(k, chunk);
        self.cells_new.push(k);
        self.changes.cells += 1;
        Ok(())
    }

    /// A chunk's street lamps come.
    fn lamps_came(&mut self, k: (i32, i32), bytes: &[u8]) -> Result<(), String> {
        let lamps = camera_core::lamps::read(&String::from_utf8_lossy(bytes))?;
        self.lamps.insert(k, lamps);
        self.lamps_new.push(k);
        self.changes.lamps += 1;
        Ok(())
    }

    /// A chunk's street lamps let go.
    fn lamps_let_go(&mut self, k: (i32, i32)) {
        if self.lamps.remove(&k).is_some() {
            self.lamps_gone.push(k);
            self.changes.lamps += 1;
        }
    }

    /// The lane lines of every chunk held, as one list (a lanelet in two chunks is drawn
    /// twice, in the same place).
    fn join_lanes(&mut self) {
        self.lanes = self.lanes_by_chunk.values().flatten().cloned().collect();
        self.changes.lanes += 1;
    }

    /// A streamed chunk let go: out of the model, and told to the drawing.
    fn let_go(&mut self, key: stream::Key) {
        let k = (key.1.i, key.1.j);
        match key.0 {
            stream::Layer::Coarse if self.chunks.remove(&k).is_some() => self.chunks_gone.push(k),
            stream::Layer::Scene => {
                self.scene_chunks.remove(&k);
                if self.scene_drawn.remove(&k) {
                    self.scene_gone.push(k);
                }
            }
            stream::Layer::Lanemap if self.lanes_by_chunk.remove(&k).is_some() => {
                self.join_lanes();
            }
            stream::Layer::Cells if self.cells.let_go(k) => {
                self.cells_gone.push(k);
                self.changes.cells += 1;
            }
            stream::Layer::Lamps => self.lamps_let_go(k),
            // The buildings stay (small; one id may be in several chunks).
            _ => {}
        }
    }

    /// Whether a shape is drawn from the scene layer's chunks, not whole: a mesh, when
    /// the map has the layer, but the water (`map-tiles`' `soups_from_world` keeps it whole).
    #[must_use]
    pub fn chunked(&self, shape: &camera_core::Shape) -> bool {
        let streamed =
            matches!(&self.source, Source::Maps(m) if m.layers.contains(&stream::Layer::Scene));
        streamed
            && matches!(shape.geometry, camera_core::Geometry::Mesh { .. })
            && !camera_core::water::is_water(&shape.name)
    }

    /// Whether a file is one the world's shapes draw with: a whole shape's, or (streamed) a
    /// picture of a shape cut into chunks.
    fn is_scene_file(&self, path: &Path) -> bool {
        if self.scene_paths().iter().any(|p| p == path) {
            return true;
        }
        self.scene.as_ref().is_some_and(|w| {
            w.shapes.iter().filter(|s| self.chunked(s)).any(|s| {
                s.look.texture.as_deref() == Some(path)
                    || s.look.normal_map.as_deref() == Some(path)
            })
        })
    }

    /// The world's shape a scene chunk's material names.
    #[must_use]
    pub fn shape_named(&self, name: &str) -> Option<&camera_core::Shape> {
        self.scene.as_ref()?.shapes.iter().find(|s| s.name == name)
    }

    /// The pictures a scene chunk's parts draw with (bumps only with [`Self::bumps`]).
    #[must_use]
    pub fn chunk_pictures(&self, chunk: &SceneChunk) -> BTreeSet<PathBuf> {
        chunk
            .parts
            .iter()
            .filter_map(|p| self.shape_named(&p.material.name))
            .flat_map(|s| {
                s.look
                    .texture
                    .iter()
                    .chain(s.look.normal_map.iter().filter(|_| self.bumps))
                    .cloned()
            })
            .collect()
    }

    /// Whether a scene chunk can be drawn: the world file read, its pictures in (or won't).
    #[must_use]
    pub fn chunk_ready(&self, chunk: &SceneChunk) -> bool {
        self.scene.is_some()
            && self.markings.is_some()
            && self
                .chunk_pictures(chunk)
                .iter()
                .all(|p| self.scene_files.contains_key(p) || self.scene_missing.contains(p))
    }

    /// A `car` frame: another car than the one followed so far forgets that car's pose,
    /// plan, things, cubes and others (the map's files stay: they are the campus's).
    fn follow(&mut self, car: Car) {
        let switched = self.selected.as_ref().is_some_and(|old| old.id != car.id);
        if switched {
            self.forget_car();
        }
        self.selected = Some(car);
    }

    /// Forgets what the followed car sent: before another car's frames come.
    pub fn forget_car(&mut self) {
        self.car = None;
        self.plan.clear();
        self.things.clear();
        self.hints.0.clear();
        self.others.clear();
        self.voxels.clear();
        self.voxel_map.clear();
        self.parts.clear();
        self.attached = Attached::default();
        self.changes.plan += 1;
        self.changes.things += 1;
        self.changes.voxels += 1;
        self.changes.voxel_map += 1;
        self.changes.lidar += 1;
        self.changes.cameras += 1;
    }

    /// Forgets what came while attached (the views asked to detach): no stale lidar drawn.
    pub fn detached(&mut self) {
        self.voxels.clear();
        self.voxel_map.clear();
        self.attached = Attached::default();
        self.changes.voxels += 1;
        self.changes.voxel_map += 1;
        self.changes.lidar += 1;
        self.changes.cameras += 1;
    }

    fn file(&mut self, path: &str, bytes: Result<Vec<u8>, String>) {
        let key = |p: &str| {
            p.split_once('_')
                .and_then(|(i, j)| Some((i.parse::<i32>().ok()?, j.parse::<i32>().ok()?)))
        };
        let chunk = path
            .strip_prefix("chunks/coarse/")
            .and_then(|p| p.strip_suffix(".pgm"))
            .and_then(key);
        let objects = path
            .strip_prefix("chunks/objects/")
            .and_then(|p| p.strip_suffix(".yaml"))
            .and_then(key);
        let cell_chunk = path
            .strip_prefix("chunks/cells/")
            .and_then(|p| p.strip_suffix(".bin"))
            .and_then(key);
        let lamp_chunk = path
            .strip_prefix("chunks/lamps/")
            .and_then(|p| p.strip_suffix(".yaml"))
            .and_then(key);
        if let Some(k) = lamp_chunk {
            // No file: no lamp there.
            if let Ok(bytes) = bytes {
                if let Err(why) = self.lamps_came(k, &bytes) {
                    self.errors.push(format!("{path}: {why}"));
                }
            }
            return;
        }
        if let Some(k) = cell_chunk {
            // No file: nothing static there.
            if let Ok(bytes) = bytes {
                if let Err(why) = self.cells_came(k, &bytes) {
                    self.errors.push(format!("{path}: {why}"));
                }
            }
            return;
        }
        if objects.is_some() {
            // No file: nothing stands there.
            if let Ok(bytes) = bytes {
                match map_look::buildings_from_yaml(&String::from_utf8_lossy(&bytes)) {
                    Ok(found) => {
                        for b in found {
                            self.buildings.insert(b.id, b);
                        }
                        self.changes.buildings += 1;
                    }
                    Err(why) => self.errors.push(format!("{path}: {why}")),
                }
            }
            return;
        }
        let bytes = match (bytes, chunk) {
            (Ok(b), _) => b,
            // No file: nothing is known there (chunk-map writes only chunks with something).
            (Err(_), Some(_)) => return,
            (Err(why), None) => {
                // A dropped connection or a busy server: asked again, up to TRIES times,
                // before the shape is left out for good (6 Dec: one "Failed to fetch" of
                // textures/road.png left the roads out of the whole view).
                let tries = self.failed.entry(path.to_owned()).or_insert(0);
                *tries += 1;
                if worth_again(&why) && *tries < TRIES {
                    self.asked.remove(path);
                    return;
                }
                if path == loading::SIZES_FILE {
                    // No list: the loading screen counts files.
                    self.sizes = Some(BTreeMap::new());
                    return;
                }
                if path == SCENE_FILE {
                    self.no_campus = Some(why.clone());
                }
                if path == PAINT_FILE {
                    self.markings = Some(Vec::new());
                    self.changes.scene += 1;
                }
                if self.is_scene_file(Path::new(path)) {
                    self.scene_missing.insert(PathBuf::from(path));
                    self.scene_arrived.insert(PathBuf::from(path), 0);
                    self.changes.scene += 1;
                }
                self.errors.push(format!("{path}: {why}"));
                return;
            }
        };
        let text = || String::from_utf8_lossy(&bytes).into_owned();
        let read: Result<(), String> = if let Some(key) = chunk {
            read_pgm(&bytes).and_then(|(w, h, grey)| {
                if w != h {
                    return Err(format!("{w} x {h}: not square"));
                }
                self.chunks.insert(key, Chunk { side: w, grey });
                self.changes.chunks += 1;
                Ok(())
            })
        } else if path == GRID_FILE {
            ChunkGrid::from_yaml(&text()).map(|g| self.grid = Some(g))
        } else if path == LANES_FILE {
            lanes::drawn_lanemap(&text()).map(|l| {
                self.lanes = l;
                self.changes.lanes += 1;
            })
        } else if path == PAINT_FILE {
            let marks = camera_core::paint::from_lanes_yaml(&text());
            self.lane_centres =
                camera_core::paint::lane_centres_from_yaml(&text()).unwrap_or_default();
            self.markings = Some(marks.clone().unwrap_or_default());
            self.changes.scene += 1;
            marks.map(|_| ())
        } else if path == loading::SIZES_FILE {
            let sizes = loading::read_sizes(&text());
            self.sizes = Some(sizes.clone().unwrap_or_default());
            sizes.map(|_| ())
        } else if path == SCENE_FILE {
            self.stop_signs = camera_core::stop_sign::placed(&text());
            SimWorld::drawn_from_sdf(&text()).map(|mut world| {
                if !self.bumps {
                    for shape in &mut world.shapes {
                        shape.look.normal_map = None;
                    }
                }
                self.scene = Some(world);
                self.changes.scene += 1;
            })
        } else if self.is_scene_file(Path::new(path)) {
            self.scene_arrived
                .insert(PathBuf::from(path), bytes.len() as u64);
            self.scene_files.insert(PathBuf::from(path), bytes);
            self.changes.scene += 1;
            Ok(())
        } else {
            Err("not a file the views read".to_owned())
        };
        if let Err(why) = read {
            self.errors.push(format!("{path}: {why}"));
        }
    }

    /// The campus world's shapes in the order they load ([`loading::load_order`]): the
    /// roads first, the trees last. Indices into its `shapes`.
    #[must_use]
    pub fn load_order(&self) -> Vec<usize> {
        self.scene.as_ref().map_or_else(Vec::new, |world| {
            loading::load_order(world.shapes.iter().map(|s| s.name.as_str()))
        })
    }

    /// Every file the campus world's shapes draw with, shape by shape in the load order
    /// (each mesh beside its pictures, so a shape is ready as soon as possible); none
    /// before the world file is read.
    #[must_use]
    pub fn scene_paths(&self) -> Vec<PathBuf> {
        let Some(world) = &self.scene else {
            return Vec::new();
        };
        let mut seen = BTreeSet::new();
        self.load_order()
            .into_iter()
            .map(|i| &world.shapes[i])
            .filter(|s| !self.painted_over(s) && !self.chunked(s))
            .flat_map(|s| {
                let mesh = match &s.geometry {
                    camera_core::Geometry::Mesh { file, .. } => Some(file.clone()),
                    _ => None,
                };
                // The water's map (`camera_core::water`) after its picture: an older world
                // has none, and the water is drawn without it.
                mesh.into_iter()
                    .chain(s.look.texture.iter().cloned())
                    .chain(s.look.normal_map.iter().cloned())
                    .chain(camera_core::water::map_path(s))
            })
            .filter(|p| seen.insert(p.clone()))
            .collect()
    }

    /// The world's files the drawing is done with: those of the shapes in `drawn` that no
    /// shape still to draw uses, except the meshes of shapes `keep` says are read again at
    /// the end (the lawn's, the Christmas lights'). Letting them go keeps the browser's
    /// memory down (Safari ended the page at 1 GB, 5 Dec).
    #[must_use]
    pub fn files_done_with(
        &self,
        drawn: &BTreeSet<usize>,
        keep: impl Fn(&camera_core::Shape) -> bool,
    ) -> Vec<PathBuf> {
        let Some(world) = &self.scene else {
            return Vec::new();
        };
        let files = |s: &camera_core::Shape, meshes: bool| {
            let mesh = match &s.geometry {
                camera_core::Geometry::Mesh { file, .. } if meshes => Some(file.clone()),
                _ => None,
            };
            mesh.into_iter()
                .chain(s.look.texture.iter().cloned())
                .chain(s.look.normal_map.iter().cloned())
                .chain(camera_core::water::map_path(s))
                .collect::<Vec<_>>()
        };
        let mut still: BTreeSet<PathBuf> = BTreeSet::new();
        for (i, shape) in world.shapes.iter().enumerate() {
            if !drawn.contains(&i) {
                still.extend(files(shape, true));
            } else if keep(shape) {
                if let camera_core::Geometry::Mesh { file, .. } = &shape.geometry {
                    still.insert(file.clone());
                }
            }
        }
        let mut done: Vec<PathBuf> = drawn
            .iter()
            .filter_map(|&i| world.shapes.get(i))
            .flat_map(|s| files(s, true))
            .filter(|p| !still.contains(p) && self.scene_files.contains_key(p))
            .collect();
        done.sort();
        done.dedup();
        done
    }

    /// How far the campus has loaded, for the loading screen. `drawn`: the shapes drawn
    /// or left out so far, by index; `done`: the lawn and the lights too.
    #[must_use]
    pub fn progress(&self, drawn: &BTreeSet<usize>, done: bool) -> Progress {
        if self.panel == Panel::Map && !self.campus_map.is_plain() {
            return self.campus_map_progress();
        }
        if let Source::Maps(_) = &self.source {
            return self.stream_progress();
        }
        if !self.panel.wants_scene() {
            return self.map_progress();
        }
        let paths = self.scene_paths();
        let wire = |p: &PathBuf, raw: u64| {
            self.sizes
                .as_ref()
                .and_then(|s| s.get(p.to_string_lossy().as_ref()))
                .copied()
                .unwrap_or(raw)
        };
        let arrived: Vec<(&PathBuf, u64)> = paths
            .iter()
            .filter_map(|p| self.scene_arrived.get(p).map(|&raw| (p, raw)))
            .collect();
        let bytes_done = arrived.iter().map(|(p, raw)| wire(p, *raw)).sum();
        // The whole only when every file is on the list (and the list has come).
        let total = self.sizes.as_ref().and_then(|sizes| {
            paths
                .iter()
                .map(|p| sizes.get(p.to_string_lossy().as_ref()).copied())
                .sum::<Option<u64>>()
        });
        let shapes = self.scene.as_ref().map_or(&[][..], |w| &w.shapes[..]);
        let waiting = shapes
            .iter()
            .enumerate()
            .filter(|(i, _)| !drawn.contains(i))
            .map(|(_, s)| Group::of(&s.name));
        let ground = shapes
            .iter()
            .enumerate()
            .filter(|(_, s)| Group::of(&s.name) == Group::Roads)
            .all(|(i, _)| drawn.contains(&i))
            && self.scene.is_some();
        let mut progress = Progress {
            files: (arrived.len(), paths.len()),
            bytes: (bytes_done, total),
            shapes: (drawn.len(), shapes.len()),
            ground,
            done,
            no_campus: self.no_campus.clone(),
            ..Progress::default()
        };
        progress.set_groups(waiting);
        progress
    }

    /// How far the streamed map has got: the files and the scene chunks round the focus
    /// (those within [`stream::NEAR_REACH`]); the ground once the chunks within one chunk
    /// of the focus are drawn (or have nothing).
    fn stream_progress(&self) -> Progress {
        let layer = self.panel.loads();
        let near: Vec<(i32, i32, f64)> = self
            .grid
            .and_then(|g| {
                map_chunks::Grid::new(map_chunks::Point::new(g.origin[0], g.origin[1]), g.size).ok()
            })
            .map(|grid| {
                let layers = BTreeSet::from([layer]);
                stream::rings(&grid, &self.focus, &layers)
                    .into_iter()
                    .filter(|w| w.distance <= stream::NEAR_REACH)
                    .map(|w| (w.key.1.i, w.key.1.j, w.distance))
                    .collect()
            })
            .unwrap_or_default();
        let settled = |&(i, j, _): &(i32, i32, f64)| {
            let key = (layer, map_chunks::ChunkKey::new(i, j));
            let drawn = if layer == stream::Layer::Scene {
                self.scene_drawn.contains(&(i, j))
            } else {
                self.streamer.is_held(key)
            };
            drawn || self.streamer.is_absent(key)
        };
        let size = self.grid.map_or(64.0, |g| g.size);
        let ground = (self.scene.is_some() || !self.panel.wants_scene())
            && !near.is_empty()
            && near.iter().filter(|n| n.2 <= size).all(settled);
        let all_in = near.iter().all(settled);
        let asked = self.asked.len() as u64 + self.streamer.counts.asked;
        let come = (self.scene_arrived.len() as u64)
            + self.streamer.counts.arrived
            + u64::from(self.scene.is_some())
            + u64::from(self.grid.is_some());
        let mut progress = Progress {
            files: (
                usize::try_from(come).unwrap_or(usize::MAX),
                usize::try_from(asked.max(come)).unwrap_or(usize::MAX),
            ),
            bytes: (self.map_bytes, None),
            shapes: (near.iter().filter(|n| settled(n)).count(), near.len()),
            ground,
            done: ground && all_in && self.streamer.in_flight() == 0,
            no_campus: self.no_campus.clone(),
            ..Progress::default()
        };
        progress.set_groups(std::iter::empty());
        progress
    }

    /// How far the campus map has got: its files, and the tiles in view.
    fn campus_map_progress(&self) -> Progress {
        let tiles = self.campus_map.tiles_in();
        let ground = tiles.0 > 0;
        let mut progress = Progress {
            files: self.campus_map.files_in(),
            bytes: (self.campus_map.bytes, None),
            shapes: tiles,
            ground,
            done: ground && tiles.0 == tiles.1,
            ..Progress::default()
        };
        progress.set_groups(std::iter::empty());
        progress
    }

    /// Whether the MAP view is the plain one: the chunks' grey squares, blocks and lines.
    fn plain_map(&self) -> bool {
        self.panel.draws_map() && self.campus_map.is_plain()
    }

    /// How far a window without the campus world (the debug view, the map) has got from
    /// `/views/assets/`: the grid and the files asked for so far, come or not.
    fn map_progress(&self) -> Progress {
        let asked = self.asked.len();
        let come = usize::from(self.grid.is_some())
            + self.cells.keys().count()
            + self.chunks.len()
            + usize::from(!self.lanes.is_empty());
        let ground = self.grid.is_some();
        let mut progress = Progress {
            files: (come.min(asked), asked),
            bytes: (self.map_bytes, None),
            shapes: (0, 0),
            ground,
            done: ground,
            no_campus: None,
            ..Progress::default()
        };
        progress.set_groups(std::iter::empty());
        progress
    }

    /// Whether a shape is the world's own road paint, which the lane map's paint replaces
    /// (its files never fetched: 0.6 MB on the campus).
    #[must_use]
    pub fn painted_over(&self, shape: &camera_core::Shape) -> bool {
        self.markings.as_ref().is_some_and(|m| !m.is_empty())
            && camera_core::paint::replaces(&shape.name)
    }

    /// Whether every file a shape draws with has come (or won't).
    #[must_use]
    pub fn shape_ready(&self, shape: &camera_core::Shape) -> bool {
        if self.painted_over(shape) {
            return true;
        }
        let mesh = match &shape.geometry {
            camera_core::Geometry::Mesh { file, .. } => Some(file),
            _ => None,
        };
        let water_map = camera_core::water::map_path(shape);
        mesh.into_iter()
            .chain(shape.look.texture.iter())
            .chain(shape.look.normal_map.iter())
            .chain(water_map.iter())
            .all(|p| self.scene_files.contains_key(p) || self.scene_missing.contains(p))
    }

    /// Whether any file a shape draws with won't come: the drawing leaves it out.
    #[must_use]
    pub fn shape_missing(&self, shape: &camera_core::Shape) -> bool {
        let mesh = match &shape.geometry {
            camera_core::Geometry::Mesh { file, .. } => Some(file),
            _ => None,
        };
        mesh.into_iter()
            .chain(shape.look.texture.iter())
            .chain(shape.look.normal_map.iter())
            .any(|p| self.scene_missing.contains(p))
    }

    /// The files wanted and not yet asked for: the grid, the lanes and the campus world at
    /// once, then its shapes' files; the chunks near the car once the grid and the car are
    /// known.
    pub fn wanted(&mut self) -> Vec<String> {
        let mut want = if self.panel.draws_map() {
            self.campus_map.wanted(&self.source)
        } else {
            Vec::new()
        };
        want.extend(self.files_wanted());
        want
    }

    fn files_wanted(&mut self) -> Vec<String> {
        match &self.source {
            Source::Asking => {
                return if self.asked.insert(MAPS_API.to_owned()) {
                    vec![MAPS_API.to_owned()]
                } else {
                    Vec::new()
                };
            }
            Source::Maps(_) => return self.wanted_streamed(),
            Source::Assets => {}
        }
        // The campus world and its paint first (they decide what else comes), the map's
        // lanes and grid after them.
        // Only what this window draws (the screens in the browser, step 5).
        let panel = self.panel;
        let mut want: Vec<String> = [
            (loading::SIZES_FILE, panel.wants_scene()),
            (SCENE_FILE, panel.wants_scene()),
            (PAINT_FILE, panel.wants_paint()),
            (GRID_FILE, true),
            (LANES_FILE, panel.draws_debug() || self.plain_map()),
        ]
        .into_iter()
        .filter(|(_, wanted)| *wanted)
        .map(|(p, _)| p.to_owned())
        .collect();
        if let (Some(grid), Some((car, _)), true) = (self.grid, self.car, self.plain_map()) {
            let near = grid.near([car.x, car.y], CHUNK_REACH);
            want.extend(near.iter().copied().map(ChunkGrid::coarse_file));
            want.extend(near.into_iter().map(ChunkGrid::objects_file));
        }
        want.retain(|p| self.asked.insert(p.clone()));
        if panel.wants_cells() {
            want.extend(self.cells_wanted());
        }
        if panel.wants_lamps() {
            want.extend(self.lamps_wanted());
        }
        want.extend(self.whole_shapes_wanted());
        want
    }

    /// The static cells round where the views look (`/views/assets/`: the car, the free
    /// camera), nearest first; those far behind let go, to be asked for again if wanted.
    fn cells_wanted(&mut self) -> Vec<String> {
        let Some(grid) = self.grid else {
            return Vec::new();
        };
        let at = self.focus.at;
        let far: Vec<(i32, i32)> = self
            .cells
            .keys()
            .filter(|&k| {
                let [x, y] = grid.corner(k);
                let c = [x + grid.size / 2.0, y + grid.size / 2.0];
                (c[0] - at[0]).hypot(c[1] - at[1]) > CELLS_LET_GO
            })
            .collect();
        for k in far {
            self.cells.let_go(k);
            self.cells_gone.push(k);
            self.asked.remove(&cells::file(k));
            self.changes.cells += 1;
        }
        grid.near(at, CELLS_REACH)
            .into_iter()
            .map(cells::file)
            .filter(|p| self.asked.insert(p.clone()))
            .collect()
    }

    /// The street lamps round where the views look (`/views/assets/`), nearest first; those
    /// far behind let go, to be asked for again if wanted.
    fn lamps_wanted(&mut self) -> Vec<String> {
        let Some(grid) = self.grid else {
            return Vec::new();
        };
        let at = self.focus.at;
        let far: Vec<(i32, i32)> = self
            .lamps
            .keys()
            .copied()
            .filter(|&k| {
                let [x, y] = grid.corner(k);
                let c = [x + grid.size / 2.0, y + grid.size / 2.0];
                (c[0] - at[0]).hypot(c[1] - at[1]) > LAMPS_LET_GO
            })
            .collect();
        for k in far {
            self.lamps_let_go(k);
            self.asked.remove(&camera_core::lamps::file(k));
        }
        grid.near(at, LAMPS_REACH)
            .into_iter()
            .map(camera_core::lamps::file)
            .filter(|p| self.asked.insert(p.clone()))
            .collect()
    }

    /// Streamed (`/maps/`): the world file, its paint and the grid; then the chunks round
    /// the focus ([`stream::rings`], [`Streamer::step`]: started, cancelled, let go); the
    /// pictures the chunks come with need; the files of the shapes not cut into chunks.
    /// Every one at its address with the `rev`.
    fn wanted_streamed(&mut self) -> Vec<String> {
        let Source::Maps(source) = self.source.clone() else {
            return Vec::new();
        };
        let panel = self.panel;
        let grid_needed = panel != Panel::Map || self.plain_map();
        let mut want: Vec<String> = [
            (SCENE_FILE, panel.wants_scene()),
            (PAINT_FILE, panel.wants_paint()),
            (GRID_FILE, grid_needed),
        ]
        .into_iter()
        .filter(|(_, wanted)| *wanted)
        .map(|(p, _)| p.to_owned())
        .filter(|p| self.asked.insert(p.clone()))
        .collect();
        let grid = self.grid.and_then(|g| {
            map_chunks::Grid::new(map_chunks::Point::new(g.origin[0], g.origin[1]), g.size).ok()
        });
        if let Some(grid) = grid {
            // The campus map has its own ground, roads and buildings: no chunks for it.
            let plain = self.plain_map();
            let mut own = panel.layers();
            if !plain {
                own.remove(&stream::Layer::Coarse);
                own.remove(&stream::Layer::Objects);
                if !panel.draws_debug() {
                    own.remove(&stream::Layer::Lanemap);
                }
            }
            let layers: BTreeSet<stream::Layer> = DRAWN_LAYERS
                .into_iter()
                .filter(|l| source.layers.contains(l) && own.contains(l))
                .collect();
            let wanted = stream::rings(&grid, &self.focus, &layers);
            let step = self.streamer.step(&wanted);
            for key in step.drop {
                self.let_go(key);
            }
            self.cancels.extend(
                step.cancel
                    .into_iter()
                    .map(|k| source.url(&stream::path(k))),
            );
            // Each asked for in the order wanted: nearest first.
            want.extend(step.start.into_iter().map(stream::path));
        }
        // The pictures the chunks come so far need, once each.
        let pictures: BTreeSet<PathBuf> = self
            .scene_chunks
            .values()
            .flat_map(|c| self.chunk_pictures(c))
            .collect();
        for p in pictures {
            let p = p.to_string_lossy().into_owned();
            if self.asked.insert(p.clone()) {
                want.push(p);
            }
        }
        want.extend(self.whole_shapes_wanted());
        want.into_iter().map(|p| source.url(&p)).collect()
    }

    /// The files of the shapes drawn whole (all of them from `/views/assets/`; streamed,
    /// those not cut into chunks), once the paint has come (it says which are left out), in
    /// the load order, a few at a time: at most IN_FLIGHT asked and not come, and none while
    /// HOLD_BYTES have come and wait to be drawn.
    fn whole_shapes_wanted(&mut self) -> Vec<String> {
        let mut want = Vec::new();
        if self.markings.is_some() {
            let paths = self.scene_paths();
            let asked = |p: &PathBuf| self.asked.contains(p.to_string_lossy().as_ref());
            let mut in_flight = paths
                .iter()
                .filter(|p| asked(p) && !self.scene_arrived.contains_key(*p))
                .count();
            let held = self.waiting_bytes();
            let next: Vec<String> = paths
                .iter()
                .filter(|p| !asked(p))
                .take_while(|_| {
                    in_flight += 1;
                    in_flight <= IN_FLIGHT && held < HOLD_BYTES
                })
                .map(|p| p.to_string_lossy().into_owned())
                .collect();
            for p in &next {
                self.asked.insert(p.clone());
            }
            want.extend(next);
        }
        want
    }

    /// The bytes of the world's files come and waiting for their shapes to be drawn.
    fn waiting_bytes(&self) -> usize {
        let Some(world) = &self.scene else {
            return 0;
        };
        let mut waiting: BTreeSet<&PathBuf> = BTreeSet::new();
        for (i, s) in world.shapes.iter().enumerate() {
            if self.drawn.contains(&i) {
                continue;
            }
            if let camera_core::Geometry::Mesh { file, .. } = &s.geometry {
                waiting.insert(file);
            }
            waiting.extend(s.look.texture.iter());
            waiting.extend(s.look.normal_map.iter());
        }
        waiting
            .into_iter()
            .filter_map(|p| self.scene_files.get(p))
            .map(Vec::len)
            .sum()
    }

    /// What other vehicles see and this one doesn't, while the list is fresh: with no list
    /// for [`HINTS_KEPT`] s, nothing (the link lost, or `hints:=false`).
    #[must_use]
    pub fn hints_now(&self, now: f64) -> &[Hinted] {
        let (list, came) = &self.hints;
        if now - came <= HINTS_KEPT {
            list
        } else {
            &[]
        }
    }

    /// The car now: its last pose carried on along its heading at its speed, for at most
    /// [`CARRY_ON`] seconds (so 10 Hz poses move smoothly, and a lost link stops it).
    #[must_use]
    pub fn car_now(&self, now: f64) -> Option<Pose> {
        let (p, at) = self.car?;
        let dt = (now - at).clamp(0.0, CARRY_ON);
        Some(Pose {
            x: p.x + p.v * dt * p.yaw.cos(),
            y: p.y + p.v * dt * p.yaw.sin(),
            ..p
        })
    }
}

/// A recorded feed: frames and files given beforehand, handed out as a live one would.
/// The tests build the scene from it; with no `aav_web` it is a demo.
#[derive(Debug, Default)]
pub struct Recorded {
    frames: VecDeque<Frame>,
    files: BTreeMap<String, Vec<u8>>,
    answers: Vec<ViewNews>,
    /// Every path asked for, in order.
    pub asked: Vec<String>,
    /// Every path cancelled, in order.
    pub cancelled: Vec<String>,
}

impl Recorded {
    /// A recording of these frames, with these files to hand out.
    #[must_use]
    pub fn new(frames: Vec<Frame>, files: BTreeMap<String, Vec<u8>>) -> Self {
        Self {
            frames: frames.into(),
            files,
            answers: vec![ViewNews::Link(Link::Open)],
            asked: Vec::new(),
            cancelled: Vec::new(),
        }
    }
}

impl ViewFeed for Recorded {
    fn label(&self) -> &'static str {
        "RECORDED"
    }

    /// The files' answers, then one frame a call.
    fn drain(&mut self) -> Vec<ViewNews> {
        let mut out = std::mem::take(&mut self.answers);
        out.extend(self.frames.pop_front().map(ViewNews::Frame));
        out
    }

    /// A cancelled request's answer never comes.
    fn cancel(&mut self, path: &str) {
        self.cancelled.push(path.to_owned());
        self.answers
            .retain(|a| !matches!(a, ViewNews::File { path: p, .. } if p == path));
    }

    fn fetch(&mut self, path: &str) {
        self.asked.push(path.to_owned());
        let bytes = self
            .files
            .get(path)
            .cloned()
            .ok_or_else(|| "404 not found".to_owned());
        self.answers.push(ViewNews::File {
            path: path.to_owned(),
            bytes,
        });
    }
}

#[cfg(test)]
mod tests {
    use views_wire::{Band, Others, Plan, Things};

    fn car_frame(id: &str) -> Frame {
        Frame::Car(Car {
            id: id.into(),
            own: false,
            name: format!("car {id}"),
            domain: id.parse().unwrap_or(0),
            kind: "virtual".into(),
            colour: "#e6194b".into(),
            car_file: String::new(),
            fake_parts: true,
            heard_s: Some(0.1),
            relayed_from: None,
        })
    }

    #[test]
    fn attached_frames_are_kept_and_forgotten_with_the_car() {
        let mut model = ViewModel::default();
        model.apply(ViewNews::Frame(car_frame("61")), 0.0);
        let lidar = views_wire::Lidar {
            stamp: 1.0,
            x0: 100.0,
            y0: -50.0,
            points: vec![[150, -225, 30], [0, 0, 100]],
        };
        model.apply(ViewNews::Frame(Frame::Lidar(lidar)), 0.0);
        assert_eq!(model.attached.lidar.len(), 2);
        assert!((model.attached.lidar[0][0] - 101.5).abs() < 1e-4);
        assert_eq!(model.changes.lidar, 1);
        for n in 1..=3 {
            model.apply(
                ViewNews::Frame(Frame::Camera(views_wire::Camera {
                    name: "front_left".into(),
                    stamp: f64::from(n),
                    width: 320,
                    height: 180,
                    jpeg: vec![0xFF, 0xD8, n as u8],
                })),
                0.0,
            );
        }
        let picture = &model.attached.cameras["front_left"];
        assert_eq!(
            (picture.count, picture.jpeg[2]),
            (3, 3),
            "the newest, counted"
        );
        model.apply(
            ViewNews::Frame(Frame::Update(views_wire::Json::Object(
                [("Gate".to_owned(), "OPEN".into())].into_iter().collect(),
            ))),
            0.0,
        );
        model.apply(
            ViewNews::Frame(Frame::Update(views_wire::Json::String("Ghost".into()))),
            0.0,
        );
        assert_eq!(model.attached.updates["Gate"], 1);
        assert_eq!(model.attached.update_count(), 2);
        assert_eq!(model.attached.latest["Gate"], r#"{"Gate":"OPEN"}"#);
        model.apply(
            ViewNews::Frame(Frame::Parts(views_wire::Parts {
                list: vec![Part {
                    slot: "gps".into(),
                    part: "sim".into(),
                    source: 1,
                }],
            })),
            0.0,
        );
        assert_eq!(model.parts.len(), 1);
        // Detached: the lidar and the pictures go; the car stays.
        model.detached();
        assert!(model.attached.lidar.is_empty() && model.attached.cameras.is_empty());
        assert_eq!(model.parts.len(), 1);
        // Another car: everything of the last one goes.
        model.apply(ViewNews::Frame(car_frame("62")), 0.0);
        assert!(model.parts.is_empty());
    }

    #[test]
    fn another_car_forgets_the_last_ones_frames() {
        let mut model = ViewModel::default();
        let pose = Pose {
            x: 1.0,
            y: 2.0,
            yaw: 0.0,
            v: 0.0,
            stamp: 1.0,
        };
        model.apply(ViewNews::Frame(car_frame("61")), 0.0);
        model.apply(ViewNews::Frame(Frame::Pose(pose)), 0.0);
        model.apply(
            ViewNews::Frame(Frame::Plan(Plan {
                xy: vec![[0.0, 0.0], [1.0, 0.0]],
            })),
            0.0,
        );
        // The same car again (a reconnect): kept.
        model.apply(ViewNews::Frame(car_frame("61")), 0.1);
        assert!(model.car.is_some() && !model.plan.is_empty());
        // Another car: forgotten until its own frames come.
        let plans = model.changes.plan;
        model.apply(ViewNews::Frame(car_frame("62")), 0.2);
        assert!(model.car.is_none() && model.plan.is_empty());
        assert!(model.changes.plan > plans, "the plan is drawn again");
        assert_eq!(model.selected.as_ref().map(|c| c.id.as_str()), Some("62"));
    }

    use crate::lanes::LaneLook;

    use super::*;

    fn pgm(side: u32, fill: u8) -> Vec<u8> {
        let mut b = format!("P5\n# a comment\n{side} {side}\n255\n").into_bytes();
        b.extend(std::iter::repeat_n(fill, (side * side) as usize));
        b
    }

    fn pose(x: f64, y: f64) -> Frame {
        Frame::Pose(Pose {
            x,
            y,
            yaw: 0.0,
            v: 2.0,
            stamp: 1.0,
        })
    }

    const LANES: &str = "version: 1\nlines:\n\
        - {id: 10, paint: solid, points: [[0.0, 0.0], [10.0, 0.0]]}\n\
        - {id: 11, paint: dashed, points: [[0.0, 3.0], [10.0, 3.0]]}\n\
        lanes:\n- {id: 20, left: 11, right: 10}\nstops: []\n";

    const OBJ: &str = "v 0 0 0\nv 1 0 0\nv 0 1 0\nf 1 2 3\n";

    /// Two shapes: the road (its mesh and picture in the recording, its bumps not
    /// asked for) and the grass (its mesh missing).
    const SDF: &str = r#"<?xml version="1.0"?>
<sdf version="1.9"><world name="w">
  <light type="directional" name="sun"><direction>-0.5 0.3 -0.8</direction></light>
  <model name="campus"><link name="link">
    <visual name="road"><geometry><mesh><uri>meshes/road.obj</uri></mesh></geometry>
      <material><pbr><metal><albedo_map>textures/road.png</albedo_map>
        <normal_map>textures/road_n.png</normal_map></metal></pbr></material></visual>
    <visual name="grass"><geometry><mesh><uri>meshes/grass.obj</uri></mesh></geometry></visual>
  </link></model>
</world></sdf>"#;

    fn recording() -> Recorded {
        let mut files = BTreeMap::new();
        files.insert(
            GRID_FILE.to_owned(),
            b"origin: [-900, -900]\nsize: 64\n".to_vec(),
        );
        files.insert(LANES_FILE.to_owned(), LANES.as_bytes().to_vec());
        files.insert(SCENE_FILE.to_owned(), SDF.as_bytes().to_vec());
        files.insert(
            PAINT_FILE.to_owned(),
            b"roads:\n- {width: 7, points: [[0, 0], [9, 0]]}\n".to_vec(),
        );
        files.insert("meshes/road.obj".to_owned(), OBJ.as_bytes().to_vec());
        files.insert("textures/road.png".to_owned(), b"a picture".to_vec());
        // The car at (0, 0) is in chunk (14, 14): (0 + 900) / 64 = 14.06.
        files.insert("chunks/coarse/14_14.pgm".to_owned(), pgm(64, 254));
        files.insert(
            "chunks/objects/14_14.yaml".to_owned(),
            b"version: 1\nobjects:\n- {id: 5, class: building, ring: [[4, 4], [9, 4], [9, 9]], height_m: 14.4}\n- {id: 6, class: tree, ring: [[1, 1], [2, 1], [2, 2]]}\n".to_vec(),
        );
        let frames = vec![
            pose(0.0, 0.0),
            Frame::Plan(Plan {
                xy: vec![[0.0, 0.0], [0.5, 0.0]],
            }),
            Frame::Things(Things {
                list: vec![Thing {
                    id: 1,
                    kind: "person".into(),
                    x: 3.0,
                    y: 0.0,
                    l: 0.5,
                    w: 0.5,
                    yaw: 0.0,
                    speed: 0.0,
                }],
            }),
            Frame::Voxels(vec![Voxel {
                at: [3.0, 0.0, 1.0],
                band: Band::Moving,
            }]),
            Frame::Others(Others {
                list: vec![Other {
                    name: "mpc-2".into(),
                    x: 20.0,
                    y: 0.0,
                    yaw: 0.0,
                }],
            }),
        ];
        Recorded::new(frames, files)
    }

    #[test]
    fn the_voxel_map_is_kept_until_detached() {
        let mut model = ViewModel::default();
        let cube = views_wire::MapVoxel {
            new: false,
            at: [1.0, 2.0, 0.5],
            size: 0.5,
            level: 2,
            ground: false,
        };
        model.apply(ViewNews::Frame(Frame::VoxelMap(vec![cube])), 0.0);
        assert_eq!(model.voxel_map, vec![cube]);
        assert_eq!(model.changes.voxel_map, 1);
        model.detached();
        assert!(model.voxel_map.is_empty());
        assert_eq!(model.changes.voxel_map, 2);
    }

    #[test]
    fn a_hint_goes_with_its_list_or_when_the_lists_stop() {
        let hint = Hinted {
            key: "van 1".into(),
            kind: "person".into(),
            x: 10.0,
            y: 0.0,
            yaw: 0.0,
            l: 0.5,
            w: 0.5,
            h: 1.8,
            sigma: 0.3,
            trust: 0.6,
            degree: 2,
            age: 0.1,
            by: vec!["pc/van".into()],
            empty: 0.0,
        };
        let frame = |list| ViewNews::Frame(Frame::Hints(views_wire::Hints { list }));
        let mut model = ViewModel::default();
        model.apply(frame(vec![hint.clone()]), 10.0);
        assert_eq!(model.hints_now(10.2).len(), 1);
        assert!(model.hints_now(10.0 + HINTS_KEPT + 0.1).is_empty());
        model.apply(frame(vec![hint]), 20.0);
        model.apply(frame(Vec::new()), 20.2);
        assert!(model.hints_now(20.3).is_empty());
    }

    #[test]
    fn the_scene_builds_from_a_recorded_feed() {
        let mut feed = recording();
        let mut model = ViewModel::default();
        for tick in 0..8 {
            model.pump(&mut feed, f64::from(tick) * 0.1);
        }
        assert_eq!(model.link, Link::Open);
        assert_eq!(feed.label(), "RECORDED");
        assert_eq!(model.frames, 5);
        assert_eq!(model.others[0].name, "mpc-2");
        assert_eq!(model.plan.len(), 2);
        assert_eq!(model.things[0].kind, "person");
        assert_eq!(model.voxels[0].band, Band::Moving);
        assert_eq!(model.grid.map(|g| g.size), Some(64.0));
        assert_eq!(model.chunks[&(14, 14)].side, 64);
        assert_eq!(model.lanes.len(), 2, "{:?}", model.errors);
        assert!(model
            .lanes
            .iter()
            .any(|(_, look)| *look == LaneLook::Dashed));
        // The world's files: shape by shape, the road before the grass, each mesh beside its
        // picture; no bumps unless asked for.
        let scene = model.scene.as_ref().expect("the campus world read");
        assert_eq!(scene.shapes.len(), 2);
        assert_eq!(
            model.scene_paths(),
            ["meshes/road.obj", "textures/road.png", "meshes/grass.obj"].map(PathBuf::from)
        );
        // No sizes.json in the recording: counted in files, the bytes so far.
        let progress = model.progress(&BTreeSet::new(), false);
        assert_eq!(progress.files, (3, 3));
        assert_eq!(progress.bytes.1, None);
        assert_eq!(progress.shapes, (0, 2));
        assert_eq!(
            (progress.now, progress.next),
            (Some(Group::Roads), Some(Group::Lawns))
        );
        assert!(!progress.ground);
        assert!(model.progress(&BTreeSet::from([0]), false).ground);
        assert!(model.shape_ready(&scene.shapes[0]) && !model.shape_missing(&scene.shapes[0]));
        // The grass's mesh isn't in the recording: it said so once, nothing else broke.
        assert!(model.shape_ready(&scene.shapes[1]) && model.shape_missing(&scene.shapes[1]));
        assert_eq!(model.errors.len(), 1, "{:?}", model.errors);
        assert!(model.errors[0].starts_with("meshes/grass.obj"));
        assert!(!feed.asked.iter().any(|p| p.ends_with("_n.png")));
        // Each file asked for once, and the chunks only near the car.
        let unique: BTreeSet<&String> = feed.asked.iter().collect();
        assert_eq!(unique.len(), feed.asked.len());
        let chunks = feed
            .asked
            .iter()
            .filter(|p| p.starts_with("chunks/coarse/"))
            .count();
        assert!((9..=60).contains(&chunks), "{chunks} chunks within 200 m");
        // The paint: a dashed yellow middle (one dash in 9 m) and two edge lines.
        assert_eq!(model.markings.as_ref().map(Vec::len), Some(3));
        assert!(model.changes.chunks == 1 && model.changes.scene == 5);
        // The buildings near the car, for the MAP view's blocks: the tree left out.
        assert_eq!(model.buildings.len(), 1);
        assert_eq!(model.buildings[&5].height, 14.4);
        assert_eq!(model.changes.buildings, 1);
    }

    #[test]
    fn the_worlds_own_paint_is_not_fetched_when_the_lane_map_paints() {
        let sdf = SDF.replace(
            "</link>",
            "<visual name=\"paint\"><geometry><mesh><uri>meshes/paint.obj</uri></mesh>\
             </geometry></visual></link>",
        );
        let mut model = ViewModel::default();
        model.apply(
            ViewNews::File {
                path: SCENE_FILE.into(),
                bytes: Ok(sdf.into_bytes()),
            },
            0.0,
        );
        // Not before the paint has come: it decides.
        assert!(!model.wanted().iter().any(|p| p.starts_with("meshes/")));
        model.apply(
            ViewNews::File {
                path: PAINT_FILE.into(),
                bytes: Ok(b"roads:\n- {width: 7, points: [[0, 0], [9, 0]]}\n".to_vec()),
            },
            0.0,
        );
        let want = model.wanted();
        assert!(want.iter().any(|p| p == "meshes/road.obj"));
        assert!(!want.iter().any(|p| p == "meshes/paint.obj"));
        let paint = &model.scene.as_ref().unwrap().shapes[2];
        assert!(model.painted_over(paint) && model.shape_ready(paint));
    }

    #[test]
    fn the_waters_map_is_fetched_but_not_needed() {
        let sdf = SDF.replace(
            "</link>",
            "<visual name=\"water\"><geometry><mesh><uri>meshes/water.obj</uri></mesh>\
             </geometry><material><pbr><metal><albedo_map>textures/water.png</albedo_map>\
             </metal></pbr></material></visual></link>",
        );
        let mut model = ViewModel::default();
        for (path, bytes) in [(SCENE_FILE, sdf.into_bytes()), (PAINT_FILE, Vec::new())] {
            model.apply(
                ViewNews::File {
                    path: path.into(),
                    bytes: Ok(bytes),
                },
                0.0,
            );
        }
        assert!(model.wanted().iter().any(|p| p == "textures/water_map.png"));
        let water = model.scene.as_ref().unwrap().shapes[2].clone();
        for (path, bytes) in [
            ("meshes/water.obj", Ok(OBJ.as_bytes().to_vec())),
            ("textures/water.png", Ok(b"a picture".to_vec())),
        ] {
            model.apply(
                ViewNews::File {
                    path: path.into(),
                    bytes,
                },
                0.0,
            );
        }
        assert!(!model.shape_ready(&water), "it waits for the map");
        // An older world has none: the water is drawn without it.
        model.apply(
            ViewNews::File {
                path: "textures/water_map.png".into(),
                bytes: Err("404".into()),
            },
            0.0,
        );
        assert!(model.shape_ready(&water) && !model.shape_missing(&water));
    }

    #[test]
    fn a_file_the_connection_dropped_is_asked_for_again() {
        let sdf = SDF.replace(
            "</link>",
            "<visual name=\"water\"><geometry><mesh><uri>meshes/water.obj</uri></mesh>\
             </geometry><material><pbr><metal><albedo_map>textures/water.png</albedo_map>\
             </metal></pbr></material></visual></link>",
        );
        let mut model = ViewModel::default();
        for (path, bytes) in [(SCENE_FILE, sdf.into_bytes()), (PAINT_FILE, Vec::new())] {
            model.apply(
                ViewNews::File {
                    path: path.into(),
                    bytes: Ok(bytes),
                },
                0.0,
            );
        }
        let water = model.scene.as_ref().unwrap().shapes[2].clone();
        let picture = "textures/water.png";
        let fail = |model: &mut ViewModel, why: &str| {
            model.apply(
                ViewNews::File {
                    path: picture.into(),
                    bytes: Err(why.into()),
                },
                0.0,
            );
        };
        assert!(model.wanted().iter().any(|p| p == picture));
        // The connection dropped: asked again, not left out, up to TRIES times.
        for _ in 1..TRIES {
            fail(&mut model, "TypeError: Failed to fetch");
            assert!(!model.shape_missing(&water));
            assert!(model.wanted().iter().any(|p| p == picture), "asked again");
        }
        fail(&mut model, "503 Service Unavailable");
        assert!(model.shape_missing(&water), "then left out");
        // A 404 is believed at once.
        assert!(!worth_again("404 Not Found") && worth_again("500 Internal Server Error"));
    }

    #[test]
    fn the_progress_counts_the_bytes_on_the_wire() {
        let mut model = ViewModel::default();
        let file = |model: &mut ViewModel, path: &str, bytes: Result<Vec<u8>, String>| {
            model.apply(
                ViewNews::File {
                    path: path.into(),
                    bytes,
                },
                0.0,
            );
        };
        file(
            &mut model,
            loading::SIZES_FILE,
            Ok(
                br#"{"version": 1, "files": {"meshes/road.obj": 10, "textures/road.png": 20,
                "meshes/grass.obj": 30}}"#
                    .to_vec(),
            ),
        );
        file(&mut model, SCENE_FILE, Ok(SDF.as_bytes().to_vec()));
        file(&mut model, PAINT_FILE, Ok(Vec::new()));
        assert_eq!(model.progress(&BTreeSet::new(), false).bytes, (0, Some(60)));
        file(&mut model, "meshes/road.obj", Ok(OBJ.as_bytes().to_vec()));
        file(&mut model, "meshes/grass.obj", Err("404".into()));
        let p = model.progress(&BTreeSet::new(), false);
        assert_eq!((p.files, p.bytes), ((2, 3), (40, Some(60))));
        assert!(p.to_json().contains("\"bytes\":[40,60]"));
        // No campus world served: the loading screen says so.
        let mut none = ViewModel::default();
        file(&mut none, SCENE_FILE, Err("404 Not Found".into()));
        assert_eq!(
            none.progress(&BTreeSet::new(), false).no_campus.as_deref(),
            Some("404 Not Found")
        );
    }

    #[test]
    fn the_worlds_files_are_asked_for_a_few_at_a_time() {
        // Ten shapes, a mesh each: six asked at once, the next as each comes.
        let visuals: String = (0..10)
            .map(|i| {
                format!(
                    "<visual name=\"brick{i}\"><geometry><mesh><uri>meshes/b{i}.obj</uri>\
                     </mesh></geometry></visual>"
                )
            })
            .collect();
        let sdf = SDF.replace("</link>", &format!("{visuals}</link>"));
        let mut model = ViewModel::default();
        for (path, bytes) in [(SCENE_FILE, sdf.into_bytes()), (PAINT_FILE, Vec::new())] {
            model.apply(
                ViewNews::File {
                    path: path.into(),
                    bytes: Ok(bytes),
                },
                0.0,
            );
        }
        let first: Vec<String> = model
            .wanted()
            .into_iter()
            .filter(|p| p.starts_with("meshes/") || p.starts_with("textures/"))
            .collect();
        assert_eq!(first.len(), IN_FLIGHT);
        assert_eq!(
            first[..3],
            ["meshes/road.obj", "textures/road.png", "meshes/b0.obj"],
            "the road first, its picture beside it"
        );
        assert!(model.wanted().iter().all(|p| !p.starts_with("meshes/")));
        let come = |model: &mut ViewModel, path: &str, size: usize| {
            model.apply(
                ViewNews::File {
                    path: path.into(),
                    bytes: Ok(vec![b' '; size]),
                },
                0.0,
            );
        };
        come(&mut model, "meshes/road.obj", 10);
        assert_eq!(model.wanted(), ["meshes/b4.obj"]);
        // A big file come and not drawn: nothing more until it is.
        come(&mut model, "meshes/b0.obj", HOLD_BYTES);
        come(&mut model, "meshes/b1.obj", 10);
        assert!(model.wanted().is_empty());
        let b0 = model.load_order()[1];
        model.drawn.insert(b0);
        assert_eq!(model.wanted().len(), 2);
    }

    #[test]
    fn a_drawn_shapes_files_go_unless_needed_again() {
        // Two shapes share the road's picture; the grass's mesh is kept for the lawn.
        let sdf = SDF.replace(
            "</link>",
            "<visual name=\"kerb\"><geometry><mesh><uri>meshes/kerb.obj</uri></mesh></geometry>\
             <material><pbr><metal><albedo_map>textures/road.png</albedo_map></metal></pbr>\
             </material></visual></link>",
        );
        let mut model = ViewModel::default();
        model.apply(
            ViewNews::File {
                path: SCENE_FILE.into(),
                bytes: Ok(sdf.into_bytes()),
            },
            0.0,
        );
        for path in [
            "meshes/road.obj",
            "textures/road.png",
            "meshes/grass.obj",
            "meshes/kerb.obj",
        ] {
            model.scene_files.insert(PathBuf::from(path), Vec::new());
        }
        let lawn = |s: &camera_core::Shape| s.name.ends_with("grass");
        // The road drawn: its mesh goes, its picture stays for the kerb.
        assert_eq!(
            model.files_done_with(&BTreeSet::from([0]), lawn),
            [PathBuf::from("meshes/road.obj")]
        );
        // All drawn: the picture goes too; the lawn's mesh stays.
        assert_eq!(
            model.files_done_with(&BTreeSet::from([0, 1, 2]), lawn),
            ["meshes/kerb.obj", "meshes/road.obj", "textures/road.png"].map(PathBuf::from)
        );
    }

    #[test]
    fn the_car_is_carried_on_briefly() {
        let mut model = ViewModel::default();
        model.apply(ViewNews::Frame(pose(10.0, 0.0)), 5.0);
        let at = |t| model.car_now(t).map(|p| p.x);
        assert_eq!(at(5.0), Some(10.0));
        assert!((at(5.1).unwrap_or(0.0) - 10.2).abs() < 1e-9);
        assert!(
            (at(9.0).unwrap_or(0.0) - 10.6).abs() < 1e-9,
            "at most 0.3 s"
        );
        assert!(ViewModel::default().car_now(1.0).is_none());
    }

    /// A streamed campus: `/api/maps`, and its files at `/maps/campus/...?rev=1-1`.
    fn streamed(rev: &str) -> Recorded {
        let at = |p: &str| format!("/maps/campus/{p}?rev={rev}");
        let mut files = BTreeMap::new();
        files.insert(
            MAPS_API.to_owned(),
            format!(
                r#"[{{"map":"campus","rev":"{rev}","layers":["coarse","ndt","scene","weather"]}}]"#
            )
            .into_bytes(),
        );
        // The road is cut into chunks; the water stays whole.
        let sdf = SDF.replace(
            "</link>",
            "<visual name=\"water\"><geometry><mesh><uri>meshes/water.obj</uri></mesh>\
             </geometry></visual></link>",
        );
        files.insert(at(SCENE_FILE), sdf.into_bytes());
        files.insert(at(PAINT_FILE), Vec::new());
        files.insert(at(GRID_FILE), b"origin: [-900, -900]\nsize: 64\n".to_vec());
        files.insert(at("meshes/water.obj"), OBJ.as_bytes().to_vec());
        files.insert(at("textures/road.png"), b"a picture".to_vec());
        files.insert(at("chunks/coarse/14_14.pgm"), pgm(64, 254));
        let road = map_chunks::scene::SceneChunk {
            key: map_chunks::ChunkKey::new(14, 14),
            origin: map_chunks::Point::new(-4.0, -4.0),
            parts: vec![map_chunks::scene::Part {
                material: map_chunks::scene::Material {
                    name: "road".into(),
                    rgba: [60, 60, 60, 255],
                    roughness: 0.9,
                    metallic: 0.0,
                },
                positions: vec![[0.0; 3], [4.0, 0.0, 0.0], [0.0, 4.0, 0.0]],
                normals: vec![[0.0, 0.0, 1.0]; 3],
                uvs: Some(vec![[0.0; 2]; 3]),
                colours: None,
                indices: vec![0, 1, 2],
            }],
        };
        files.insert(
            at("chunks/scene/14_14.bin"),
            road.to_bytes().expect("bytes"),
        );
        Recorded::new(vec![pose(0.0, 0.0)], files)
    }

    #[test]
    fn with_maps_the_chunks_stream_and_the_cut_meshes_never_come_whole() {
        let mut feed = streamed("1-1");
        let mut model = ViewModel {
            source: Source::Asking,
            ..ViewModel::default()
        };
        model.pump(&mut feed, 0.0);
        assert_eq!(feed.asked, [MAPS_API], "nothing else before the answer");
        for tick in 1..40 {
            model.pump(&mut feed, f64::from(tick) * 0.1);
        }
        let Source::Maps(source) = &model.source else {
            panic!("streams: {:?}", model.source);
        };
        assert_eq!(source.rev, "1-1");
        // A layer this reader doesn't know is skipped (R3).
        assert!(source.layers.contains(&stream::Layer::Scene) && source.layers.len() == 3);
        assert!(feed
            .asked
            .iter()
            .skip(1)
            .all(|p| p.starts_with("/maps/campus/") && p.ends_with("?rev=1-1")));
        // The chunk under the focus came; its picture asked for because it needs it.
        assert!(
            model.scene_chunks.contains_key(&(14, 14)),
            "{:?}",
            model.errors
        );
        assert!(model.chunks.contains_key(&(14, 14)));
        let chunk = &model.scene_chunks[&(14, 14)];
        assert!(model.chunk_ready(chunk));
        // The road's whole mesh is never fetched; the water's is.
        assert!(!feed.asked.iter().any(|p| p.contains("meshes/road.obj")));
        assert!(feed.asked.iter().any(|p| p.contains("meshes/water.obj")));
        // No NDT: its key is off; no fine costmap: no car layer wanted here.
        assert!(!feed.asked.iter().any(|p| p.contains("chunks/ndt/")));
        assert!(model.streamer.held_bytes() > 0 && model.map_bytes > 0);
        // Drawn: the loading screen's ground once the near chunks are in (or have none).
        model.scene_drawn.insert((14, 14));
        model.scene_chunks.clear();
        let p = model.progress(&BTreeSet::new(), false);
        assert!(p.ground, "{p:?}");
    }

    /// The campus map asks for its street map and no chunks; without one, the plain map's.
    #[test]
    fn the_campus_map_needs_no_chunks_and_falls_back_to_them() {
        use crate::campus_map::{CampusMap, STREETS_API};
        let listed = br#"{"file": "/maps/streets/ottawa.pmtiles?rev=3", "lots": null}"#;
        let run = |answer: &[u8], ticks: i32| {
            let mut feed = streamed("1-1");
            feed.files.insert(STREETS_API.to_owned(), answer.to_vec());
            let mut model = ViewModel {
                source: Source::Asking,
                panel: Panel::Map,
                campus_map: CampusMap::asking(hud_core::theme::Illustrated::FRESH),
                ..ViewModel::default()
            };
            for tick in 0..ticks {
                model.pump(&mut feed, f64::from(tick) * 0.1);
            }
            (model, feed.asked)
        };
        // Listed, its file not come yet: the street map's own files, no chunk, no grid.
        let (model, asked) = run(listed, 3);
        assert!(!model.campus_map.is_plain());
        assert!(asked.iter().any(|p| p.contains("ottawa.pmtiles")));
        assert!(!asked.iter().any(|p| p.contains("chunks/")), "{asked:?}");
        assert!(!model.progress(&BTreeSet::new(), false).done);
        // None there, or its file never comes: the plain map, as it was.
        for (answer, ticks) in [(&b"null"[..], 40), (&listed[..], 40)] {
            let (model, asked) = run(answer, ticks);
            assert!(model
                .campus_map
                .words()
                .is_some_and(|w| w.starts_with("PLAIN MAP")));
            assert!(asked.iter().any(|p| p.contains("chunks/coarse/")));
            assert!(model.chunks.contains_key(&(14, 14)));
        }
    }

    /// A streamed run of one panel: every path it asked for.
    fn streamed_asks(panel: Panel) -> (ViewModel, Vec<String>) {
        let mut feed = streamed("1-1");
        let mut model = ViewModel {
            source: Source::Asking,
            panel,
            ..ViewModel::default()
        };
        for tick in 0..40 {
            model.pump(&mut feed, f64::from(tick) * 0.1);
        }
        (model, feed.asked)
    }

    #[test]
    fn each_panel_streams_only_its_own_layers() {
        let (_, all) = streamed_asks(Panel::All);
        let has = |asked: &[String], part: &str| asked.iter().any(|p| p.contains(part));
        assert!(has(&all, SCENE_FILE) && has(&all, "chunks/scene/") && has(&all, "chunks/coarse/"));
        // The world: the scene, its world file and its paint; no costmap.
        let (world, asked) = streamed_asks(Panel::World);
        assert!(has(&asked, SCENE_FILE) && has(&asked, "chunks/scene/"));
        assert!(has(&asked, "meshes/water.obj"), "the shapes drawn whole");
        assert!(!has(&asked, "chunks/coarse/"));
        assert!(world.scene_chunks.contains_key(&(14, 14)));
        // The debug view: never the campus world nor its scene chunks.
        let (_, asked) = streamed_asks(Panel::Debug);
        assert!(!has(&asked, SCENE_FILE) && !has(&asked, "chunks/scene/"));
        assert!(!has(&asked, "meshes/") && !has(&asked, "textures/"));
        assert!(has(&asked, PAINT_FILE) && has(&asked, GRID_FILE));
        // The map: the coarse chunks; no scene, no paint.
        let (map, asked) = streamed_asks(Panel::Map);
        assert!(has(&asked, "chunks/coarse/") && !has(&asked, "chunks/scene/"));
        assert!(!has(&asked, SCENE_FILE) && !has(&asked, PAINT_FILE));
        assert!(map.chunks.contains_key(&(14, 14)));
        // Its loading screen waits for its own layer, not the scene's.
        let p = map.progress(&BTreeSet::new(), false);
        assert!(p.ground, "{p:?}");
    }

    #[test]
    fn from_the_assets_each_panel_asks_only_its_files() {
        let asked = |panel: Panel| {
            let mut feed = recording();
            let mut model = ViewModel {
                panel,
                ..ViewModel::default()
            };
            for tick in 0..10 {
                model.pump(&mut feed, f64::from(tick) * 0.1);
            }
            (model, feed.asked)
        };
        let (_, world) = asked(Panel::World);
        assert!(world.contains(&SCENE_FILE.to_owned()));
        assert!(!world.iter().any(|p| p.starts_with("chunks/coarse/")));
        let (map, files) = asked(Panel::Map);
        assert!(!files.contains(&SCENE_FILE.to_owned()) && !files.contains(&PAINT_FILE.to_owned()));
        assert!(!files.iter().any(|p| p.starts_with("meshes/")));
        assert_eq!(map.chunks[&(14, 14)].side, 64);
        assert!(map.progress(&BTreeSet::new(), false).done);
        let (_, debug) = asked(Panel::Debug);
        assert!(!debug.contains(&SCENE_FILE.to_owned()));
        assert!(debug.contains(&PAINT_FILE.to_owned()) && debug.contains(&LANES_FILE.to_owned()));
    }

    #[test]
    fn a_new_rev_starts_the_map_again_and_a_far_jump_cancels() {
        let mut feed = streamed("1-1");
        let mut model = ViewModel {
            source: Source::Asking,
            ..ViewModel::default()
        };
        // The socket's frame before the list: kept, then used (the newer rev).
        model.apply(
            ViewNews::Frame(Frame::Maps(Maps {
                map: "campus".into(),
                rev: "1-1".into(),
            })),
            0.0,
        );
        for tick in 0..20 {
            model.pump(&mut feed, f64::from(tick) * 0.1);
        }
        assert!(matches!(&model.source, Source::Maps(m) if m.rev == "1-1"));
        // Far away: what is out is cancelled, its answer never kept.
        model.focus.at = [3000.0, 3000.0];
        model.pump(&mut feed, 3.0);
        model.focus.at = [0.0, 0.0];
        let generation = model.changes.generation;
        model.apply(
            ViewNews::Frame(Frame::Maps(Maps {
                map: "campus".into(),
                rev: "2-2".into(),
            })),
            3.1,
        );
        assert_eq!(model.changes.generation, generation + 1);
        assert!(model.scene.is_none() && model.chunks.is_empty() && model.grid.is_none());
        assert_eq!(model.streamer.held_count(), 0);
        // The old rev's late answers are stale: dropped.
        model.apply(
            ViewNews::File {
                path: "/maps/campus/campus.sdf?rev=1-1".into(),
                bytes: Ok(SDF.as_bytes().to_vec()),
            },
            3.2,
        );
        assert!(model.scene.is_none());
        let want = model.wanted();
        assert!(want.contains(&"/maps/campus/campus.sdf?rev=2-2".to_owned()));
        assert!(!feed.cancelled.is_empty() || model.streamer.counts.cancelled > 0);
    }

    #[test]
    fn no_maps_answer_loads_the_assets_as_before() {
        let mut feed = recording();
        let mut model = ViewModel {
            source: Source::Asking,
            ..ViewModel::default()
        };
        for tick in 0..10 {
            model.pump(&mut feed, f64::from(tick) * 0.1);
        }
        assert_eq!(model.source, Source::Assets);
        assert!(feed.asked.contains(&"meshes/road.obj".to_owned()));
        assert_eq!(model.chunks[&(14, 14)].side, 64);
    }

    #[test]
    fn the_cars_are_listed_every_few_seconds() {
        let mut files = BTreeMap::new();
        files.insert(
            CARS_API.to_owned(),
            br##"[{"id":"61","name":"twin-1","domain":61,"kind":"virtual","colour":"#3cb44b","own":true,"heard_s":0.2,"default":true},{"id":"62","name":"mpc-2","domain":62,"kind":"virtual","colour":"#e6194b","own":false,"heard_s":null,"default":false}]"##.to_vec(),
        );
        let mut feed = Recorded::new(Vec::new(), files);
        let mut model = ViewModel {
            list_cars: true,
            ..ViewModel::default()
        };
        model.pump(&mut feed, 0.0);
        model.pump(&mut feed, 1.0);
        let ids: Vec<&str> = model.cars.iter().map(|c| c.id.as_str()).collect();
        assert_eq!(ids, ["61", "62"]);
        assert!(model.cars[0].own && model.cars[1].kind == "virtual");
        let asked = |f: &Recorded| f.asked.iter().filter(|p| *p == CARS_API).count();
        assert_eq!(asked(&feed), 1);
        model.pump(&mut feed, CARS_EVERY + 0.1);
        assert_eq!(asked(&feed), 2);
        assert!(read_cars(b"not json").is_empty());
    }

    #[test]
    fn the_static_cells_come_round_where_the_views_look_and_go_far_behind() {
        let mut files = BTreeMap::new();
        files.insert(
            GRID_FILE.to_owned(),
            b"origin: [-900.0, -900.0]\nsize: 64.0\n".to_vec(),
        );
        let mut cell = b"AAVC\x01\0\0\0".to_vec();
        cell.extend(1.0_f32.to_le_bytes());
        cell.extend(1_u32.to_le_bytes());
        cell.extend([10, 11, 2, 0]);
        files.insert(cells::file((14, 14)), cell);
        let mut feed = Recorded::new(Vec::new(), files);
        let mut model = ViewModel::default();
        model.focus.at = [0.0, 0.0];
        for t in 0..4 {
            model.pump(&mut feed, f64::from(t));
        }
        assert!(feed.asked.contains(&cells::file((14, 14))));
        assert!(model.cells.explains([6.5, 7.5, 2.5]));
        assert_eq!(model.cells_new, vec![(14, 14)]);
        // Far away: let go, and the drawing told.
        model.focus.at = [600.0, 0.0];
        model.pump(&mut feed, 5.0);
        assert!(model.cells.is_empty());
        assert_eq!(model.cells_gone, vec![(14, 14)]);
    }

    #[test]
    fn the_street_lamps_come_round_where_the_world_looks_and_go_far_behind() {
        let mut files = BTreeMap::new();
        files.insert(
            GRID_FILE.to_owned(),
            b"origin: [-900.0, -900.0]\nsize: 64.0\n".to_vec(),
        );
        files.insert(
            camera_core::lamps::file((14, 14)),
            b"version: 1\nlamps:\n- {x: 5.0, y: 6.0, z: 0.3, height: 9.0}\n".to_vec(),
        );
        let mut feed = Recorded::new(Vec::new(), files);
        let mut model = ViewModel {
            panel: Panel::World,
            ..ViewModel::default()
        };
        model.focus.at = [0.0, 0.0];
        for t in 0..4 {
            model.pump(&mut feed, f64::from(t));
        }
        assert!(feed.asked.contains(&camera_core::lamps::file((14, 14))));
        assert_eq!(model.lamps[&(14, 14)].len(), 1);
        assert_eq!(model.lamps_new, vec![(14, 14)]);
        // The map view never asks for them.
        assert!(Panel::Map
            .layers()
            .iter()
            .all(|l| *l != stream::Layer::Lamps));
        // Far away: let go, and the drawing told.
        model.focus.at = [900.0, 0.0];
        model.pump(&mut feed, 5.0);
        assert!(model.lamps.is_empty());
        assert_eq!(model.lamps_gone, vec![(14, 14)]);
    }

    #[test]
    fn the_stop_signs_come_with_the_world_file() {
        let mut model = ViewModel::default();
        model.apply(
            ViewNews::File {
                path: SCENE_FILE.to_owned(),
                bytes: Ok(br#"<?xml version="1.0"?><sdf version="1.9"><world name="w">
                <include><uri>model://stop_sign</uri><name>s</name><pose>1 2 0 0 0 0.5</pose></include>
                </world></sdf>"#
                    .to_vec()),
            },
            0.0,
        );
        assert_eq!(model.stop_signs.len(), 1);
        assert_eq!((model.stop_signs[0].x, model.stop_signs[0].yaw), (1.0, 0.5));
    }

    #[test]
    fn the_lane_centres_come_with_the_road_paint() {
        let mut model = ViewModel::default();
        model.apply(
            ViewNews::File {
                path: PAINT_FILE.to_owned(),
                bytes: Ok(
                    b"roads:\n- points: [[0, 0], [50, 0]]\n  width: 7\n  lanes: 2\n".to_vec(),
                ),
            },
            0.0,
        );
        assert!(model.markings.as_ref().is_some_and(|m| !m.is_empty()));
        assert_eq!(model.lane_centres.len(), 2, "one each way");
    }

    #[test]
    fn the_grid_finds_its_chunks() {
        let grid = ChunkGrid::from_yaml("origin: [-900, -900]\nsize: 64\n").expect("reads");
        assert_eq!(grid.key_at([0.0, 0.0]), (14, 14));
        assert_eq!(grid.key_at([-900.0, -836.1]), (0, 0));
        assert_eq!(grid.corner((14, 14)), [-4.0, -4.0]);
        let near = grid.near([0.0, 0.0], 64.0);
        assert_eq!(near[0], (14, 14), "its own chunk first");
        assert!(near.contains(&(13, 13)) && !near.contains(&(12, 14)));
        assert_eq!(ChunkGrid::coarse_file((3, 12)), "chunks/coarse/3_12.pgm");
        assert!(ChunkGrid::from_yaml("origin: [0, 0]\nsize: 0\n").is_err());
    }

    #[test]
    fn a_pgm_reads_and_a_bad_one_says_why() {
        let (w, h, px) = read_pgm(&pgm(4, 7)).expect("reads");
        assert_eq!((w, h, px.len(), px[0]), (4, 4, 16, 7));
        assert!(read_pgm(b"P2\n4 4\n255\n").is_err());
        assert!(read_pgm(b"P5\n4 4\n255\nshort").is_err());
        assert!(read_pgm(b"P5\n4").is_err());
    }
}
