//! The frames on `aav_web`'s `/ws/views` WebSocket (the digital twin, step 8, section 10 of
//! `docs/designs/2026-12-03_digital-twin.md`): written by `aav_web` on the Orin, read by the
//! views in a browser (`aav_web_views`). No ROS, no Bevy, no file reads.
//!
//! | Frame | On the wire |
//! |---|---|
//! | [`Frame::Pose`] | text `{"t":"pose","x","y","yaw","v","stamp"}` |
//! | [`Frame::Plan`] | text `{"t":"plan","xy":[[x,y],...]}` |
//! | [`Frame::Hints`] | text `{"t":"hints","list":[{"key","kind","x","y","yaw","l","w","h","sigma","trust","degree","age","by","empty"}]}`: what others see and this car doesn't |
//! | [`Frame::Things`] | text `{"t":"things","list":[{"id","kind","x","y","l","w","yaw"}]}` |
//! | [`Frame::Others`] | text `{"t":"others","list":[{"name","x","y","yaw"}]}`: the other virtual cars |
//! | [`Frame::Car`] | text `{"t":"car","id","own","name","domain","kind","colour","car_file","fake_parts","heard_s","relayed_from"}`: which car this socket follows (`aav_web`'s `/ws/car/<id>`; one `/api/cars` row) |
//! | [`Frame::Maps`] | text `{"t":"maps","map","rev"}`: which map the chunks stream from (step 3) |
//! | [`Frame::Parts`] | text `{"t":"parts","list":[{"slot","part","source"}]}`: the followed car's parts (step 4) |
//! | [`Frame::Ahead`] | text `{"t":"ahead","look","headline","why","reason","stop_m","trace":[[x,y],...]}`: the trajectory line's intent, stop and faint line (TODO 16) |
//! | [`Frame::Update`] | text `{"t":"update","u":<world-view's feed::Update>}`: the info pages' rows, attached only (step 4) |
//! | [`Frame::Voxels`] | binary `[u8 kind=1][u32 n][n × (f32 x, f32 y, f32 z, u8 band)]`, little-endian; attached only |
//! | [`Frame::VoxelMap`] | binary `[u8 kind=4][u32 n][n × (f32 x, f32 y, f32 z, f32 size, u8 level)]`, little-endian: the voxel map's level-of-detail cubes (`/perception/voxel_map/lod`); attached only |
//! | [`Frame::Lidar`] | binary `[u8 kind=2][f64 stamp][f64 x0][f64 y0][u32 n][n × (i16 dx, i16 dy, i16 z)]`, cm from (x0, y0); attached only |
//! | [`Frame::Camera`] | binary `[u8 kind=3][u8 name length][name][f64 stamp][u16 width][u16 height][JPEG]`; attached, the asked cameras only |
//!
//! The browser's messages on `/ws/car/<id>` are [`Ask`]s: `attach`, `detach`, `cameras`
//! (the screens in the browser, section 7), and `console` (step 5: the console's lines only). They change only what `aav_web` subscribes to.
//!
//! Everything is in `map`: metres, radians, m/s.

#![warn(missing_docs, clippy::must_use_candidate)]

use std::fmt;

use serde::{Deserialize, Serialize};

/// An `update` frame's `u`: world-view's `feed::Update` as JSON. views-wire doesn't name
/// the type (no world-view here); `aav_web` writes it, the views read it with world-view's
/// `wire` feature.
pub use serde_json::Value as Json;

/// The most voxels in one frame: the nearest to the car are kept.
pub const MAX_VOXELS: usize = 3_000;
/// The plan's spacing on the wire, metres.
pub const PLAN_STEP: f64 = 0.5;
/// The binary frames' first byte for the voxels.
pub const VOXELS_KIND: u8 = 1;
/// Bytes one voxel takes on the wire.
const VOXEL_BYTES: usize = 13;
/// The most voxel-map cubes in one frame: the nearest to the car are kept.
pub const MAX_VOXEL_MAP: usize = 5_000;
/// The binary frames' first byte for the voxel map.
pub const VOXEL_MAP_KIND: u8 = 4;
/// Bytes one voxel-map cube takes on the wire: x y z size (f32), level, ground (0 or 1).
const MAP_VOXEL_BYTES: usize = 18;
/// The binary frames' first byte for the lidar.
pub const LIDAR_KIND: u8 = 2;
/// The binary frames' first byte for a camera's picture.
pub const CAMERA_KIND: u8 = 3;
/// The most lidar points in one frame: the nearest to the car are kept.
pub const MAX_LIDAR: usize = 20_000;
/// Bytes one lidar point takes on the wire.
const LIDAR_POINT_BYTES: usize = 6;
/// The lidar frame's head: kind, stamp, x0, y0, n.
const LIDAR_HEAD: usize = 1 + 8 + 8 + 8 + 4;
/// The furthest a lidar point may be from (x0, y0) along an axis, or above or below the
/// ground, m: an `i16` of centimetres.
pub const LIDAR_REACH: f64 = 327.67;
/// The longest camera name on the wire, bytes.
pub const MAX_CAMERA_NAME: usize = 32;
/// The most cameras one browser may ask for.
pub const MAX_CAMERAS: usize = 8;

/// The car in `map`.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct Pose {
    /// m.
    pub x: f64,
    /// m.
    pub y: f64,
    /// rad, + left of `map`'s x.
    pub yaw: f64,
    /// m/s, forward.
    pub v: f64,
    /// s: the odometry's own stamp.
    pub stamp: f64,
}

/// `/plan` in `map`, a point every [`PLAN_STEP`].
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct Plan {
    /// Each point, `[x, y]`.
    pub xy: Vec<[f64; 2]>,
}

/// One thing near the car (`/world/things`), moved into `map`.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct Thing {
    /// Its tracking number, kept while it is listed.
    pub id: u32,
    /// `unknown`, or the camera's name for it (`person`, `car`...).
    pub kind: String,
    /// m.
    pub x: f64,
    /// m.
    pub y: f64,
    /// Its length along `yaw`, m.
    pub l: f64,
    /// Its width across `yaw`, m.
    pub w: f64,
    /// rad: the way its box points.
    pub yaw: f64,
    /// m/s over the ground along `yaw` (0: standing; the trajectory line's `moving` reason).
    #[serde(default)]
    pub speed: f64,
}

/// Every thing near the car.
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct Things {
    /// One for each thing.
    pub list: Vec<Thing>,
}

/// Something another vehicle sees and this one doesn't (`/world/warnings`), in `map`: a
/// warning to show, never a fact.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct Hinted {
    /// One of a kind while it is listed: who saw it first and their number for it.
    pub key: String,
    /// `person`, `car`, `cyclist`, `cone`, `drone` or `other`.
    pub kind: String,
    /// m.
    pub x: f64,
    /// m.
    pub y: f64,
    /// rad.
    pub yaw: f64,
    /// Its length along `yaw`, m.
    pub l: f64,
    /// Its width across `yaw`, m.
    pub w: f64,
    /// Its height, m.
    pub h: f64,
    /// m, one sigma: how unsure its place is.
    pub sigma: f64,
    /// 0 to 1.
    pub trust: f64,
    /// 2: from who saw it; 3: from somebody they told.
    pub degree: u8,
    /// s since it was last seen.
    pub age: f64,
    /// Who saw it, the most trusted first: `<computer>/<name>`.
    pub by: Vec<String>,
    /// 0 to 1: how sure this car's own lidar is that nobody is there. Its `trust` has lost
    /// that share already.
    #[serde(default)]
    pub empty: f64,
}

/// From here a screen says that this car looked there and saw nobody.
const LOOKED_EMPTY: f64 = 0.5;

impl Hinted {
    /// What a screen says of it, such as `PERSON · mpc-2 sees them · 0.4 s ago`. Of a place
    /// this car looks past: `... · we see nobody there`, which is never "clear".
    #[must_use]
    pub fn words(&self) -> String {
        let what = match self.kind.as_str() {
            "other" => "SOMETHING MOVING".to_owned(),
            kind => kind.to_uppercase(),
        };
        // Nobody is an it.
        let it = match self.kind.as_str() {
            "person" | "cyclist" => "them",
            _ => "it",
        };
        let who = self.who();
        let how = match (self.degree, self.by.len()) {
            (3.., _) => format!("{who} saw {it}, second-hand"),
            (_, 0 | 1) => format!("{who} sees {it}"),
            _ => format!("{who} see {it}"),
        };
        let we = match (self.empty >= LOOKED_EMPTY, it) {
            (false, _) => "",
            (true, "them") => " · we see nobody there",
            (true, _) => " · we see nothing there",
        };
        format!("{what} · {how} · {:.1} s ago{we}", self.age)
    }

    /// Who saw it, by their short names: `van and mpc-2`.
    fn who(&self) -> String {
        let short = |peer: &String| peer.rsplit('/').next().unwrap_or(peer).to_owned();
        self.by.iter().map(short).collect::<Vec<_>>().join(" and ")
    }

    /// What the green panel says instead of "road is clear" while this shows: `clear for us,
    /// but van sees a person`. Words only: it changes nothing that drives.
    #[must_use]
    pub fn clear_but(&self) -> String {
        let what = match self.kind.as_str() {
            "other" => "something moving".to_owned(),
            kind => format!("a {kind}"),
        };
        let sees = match (self.degree, self.by.len()) {
            (3.., _) => "saw",
            (_, 0 | 1) => "sees",
            _ => "see",
        };
        format!("clear for us, but {} {sees} {what}", self.who())
    }
}

/// Everything the others see and this car doesn't.
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct Hints {
    /// One for each, the most trusted first.
    pub list: Vec<Hinted>,
}

/// Another virtual car, where this car's Ravensim holds its body (the digital twin: the
/// world sim places each car's body in the others' Ravensim, `/vehicle/sim/entity_poses`).
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct Other {
    /// Its name, as `tools/virtual_cars.py` gives it: `<follower>-<number>`.
    pub name: String,
    /// m.
    pub x: f64,
    /// m.
    pub y: f64,
    /// rad, + left of `map`'s x.
    pub yaw: f64,
}

impl Other {
    /// Its colour (sRGB bytes), as `tools/virtual_cars.py` gives car `n` (the number after
    /// the name's last `-`): Sasha Trubetskoy's list, in order; grey for another name.
    #[must_use]
    pub fn colour(&self) -> [u8; 3] {
        const COLOURS: [[u8; 3]; 10] = [
            [0x3c, 0xb4, 0x4b],
            [0xe6, 0x19, 0x4b],
            [0x43, 0x63, 0xd8],
            [0xf5, 0x82, 0x31],
            [0x91, 0x1e, 0xb4],
            [0x42, 0xd4, 0xf4],
            [0xf0, 0x32, 0xe6],
            [0xbf, 0xef, 0x45],
            [0x46, 0x99, 0x90],
            [0x9a, 0x63, 0x24],
        ];
        self.name
            .rsplit_once('-')
            .and_then(|(_, n)| n.parse::<usize>().ok())
            .and_then(|n| n.checked_sub(1))
            .and_then(|i| COLOURS.get(i).copied())
            .unwrap_or([0xa0, 0xa0, 0xa0])
    }
}

/// Every other virtual car this car's Ravensim holds.
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct Others {
    /// One for each car.
    pub list: Vec<Other>,
}

/// Whether a voxel is still or moving.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum Band {
    /// Still: drawn grey.
    Still,
    /// Inside a moving thing: drawn orange.
    Moving,
}

impl Band {
    /// Its byte on the wire.
    #[must_use]
    pub const fn byte(self) -> u8 {
        match self {
            Self::Still => 0,
            Self::Moving => 1,
        }
    }

    /// From its byte; `None` for a byte that names no band.
    #[must_use]
    pub const fn from_byte(byte: u8) -> Option<Self> {
        match byte {
            0 => Some(Self::Still),
            1 => Some(Self::Moving),
            _ => None,
        }
    }
}

/// One cube of `/perception/voxels/cubes`, moved into `map`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Voxel {
    /// Its centre, m.
    pub at: [f32; 3],
    /// Still or moving.
    pub band: Band,
}

/// One cube of the voxel map (`/perception/voxel_map/lod`), moved into `map`: fine near
/// the car, coarse far.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct MapVoxel {
    /// Its centre, m.
    pub at: [f32; 3],
    /// Its edge, m: 0.25, 0.5, 1 or 2.
    pub size: f32,
    /// Its level of detail: 1 the finest (0.25 m), 4 the coarsest (2 m).
    pub level: u8,
    /// The road itself (the node's `ground` field: its points lie flat on the road), not a
    /// thing on it: drawn fainter, or hidden by SHOW GROUND.
    pub ground: bool,
    /// Not on the baked map: a `/perception/voxel_map/new` cube lies in it (only with a
    /// baked background: the Lab, a hall, the campus). Drawn orange.
    pub new: bool,
}

/// The last byte of a voxel-map cube on the wire: its flags.
const GROUND_FLAG: u8 = 1;
const NEW_FLAG: u8 = 2;

/// One car `aav_web` lists (`/api/cars`, and the `car` frame): the screens in the browser,
/// section 7 (`docs/designs/2026-12-05_screens-in-the-browser.md`).
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct Car {
    /// Its id: the domain (`"61"`), or `"61@laptop"` for a relayed car (step 10).
    pub id: String,
    /// The page's own car (`aav_web`'s own domain): Drive and the Parts swaps only there.
    pub own: bool,
    /// Its `/system/car` name; "the real car" or "this page's car" while unheard.
    pub name: String,
    /// The domain it was heard on.
    pub domain: u8,
    /// `real` or `virtual`.
    pub kind: String,
    /// `#rrggbb`.
    pub colour: String,
    /// Its car file, as `/system/car` says; empty while unheard.
    pub car_file: String,
    /// A part on anything but real data.
    pub fake_parts: bool,
    /// Seconds since its `/system/car` or its pose was last heard; `None`: never.
    pub heard_s: Option<f64>,
    /// The laptop that relays it (step 10); `None`: heard on a domain `aav_web` joins.
    pub relayed_from: Option<String>,
}

/// Which map the browser streams its chunks from (`aav_web --maps`; the screens in the
/// browser, step 3): `/maps/<map>/chunks/...?rev=<rev>`. A new `rev` (a layer rebuilt) makes
/// the browser fetch again.
#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub struct Maps {
    /// The map's folder name under `--maps` (`campus`).
    pub map: String,
    /// Its revision: the newest file's time and the whole folder's size (`<seconds>-<bytes>`).
    pub rev: String,
}

/// One slot of the followed car and the part in it (`/system/parts`; world-core's `Part`).
#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub struct Part {
    /// The slot (`gps`, `follower`...).
    pub slot: String,
    /// The part in it.
    pub part: String,
    /// Where its data comes from: an `aav_interfaces/SensorSource` value.
    pub source: u8,
}

/// The followed car's parts (the screens in the browser, step 4).
#[derive(Clone, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
pub struct Parts {
    /// One for each slot.
    pub list: Vec<Part>,
}

/// The trajectory line's news (TODO 16; map-core's `trajectory`): what the car means to
/// do, where it stops, and the car model's next 2 s, worked out by `aav_web` once for every
/// view.
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct Ahead {
    /// The panel's colour, and the line's: `clear`, `reacting`, `held`, `plain` or `quiet`.
    pub look: String,
    /// One or two big words: DRIVING, SLOWING, WAITING.
    pub headline: String,
    /// Why, small: "road is clear", "person ahead".
    pub why: String,
    /// The behaviour planner's reason as sent (`person`, `sign`, `obstacle`); empty: none.
    pub reason: String,
    /// m from the rear axle along the line to where the front bumper stops; `None`: no stop.
    pub stop_m: Option<f64>,
    /// `/ego/trace` on the map: the car model's next 2 s.
    pub trace: Vec<[f64; 2]>,
}

/// The lidar, thinned (one point per 0.2 m cell, the nearest [`MAX_LIDAR`] kept by
/// `aav_web`), each point in centimetres from the car's place on the map at the stamp.
#[derive(Clone, Debug, PartialEq)]
pub struct Lidar {
    /// s: the cloud's own stamp.
    pub stamp: f64,
    /// m: the car's x on the map at the stamp.
    pub x0: f64,
    /// m: the car's y on the map at the stamp.
    pub y0: f64,
    /// Each point: cm along the map's x from `x0`, along its y from `y0`, and above the ground.
    pub points: Vec<[i16; 3]>,
}

impl Lidar {
    /// A map point as it goes on the wire, from (`x0`, `y0`); `None` past [`LIDAR_REACH`]
    /// along any axis, or not finite.
    #[must_use]
    pub fn encode(x0: f64, y0: f64, p: [f64; 3]) -> Option<[i16; 3]> {
        let cm = |v: f64| {
            let c = (v * 100.0).round();
            (c.is_finite() && c.abs() <= f64::from(i16::MAX)).then_some(c as i16)
        };
        Some([cm(p[0] - x0)?, cm(p[1] - y0)?, cm(p[2])?])
    }

    /// Every point back on the map, m.
    pub fn on_map(&self) -> impl Iterator<Item = [f64; 3]> + '_ {
        self.points.iter().map(|p| {
            [
                self.x0 + f64::from(p[0]) / 100.0,
                self.y0 + f64::from(p[1]) / 100.0,
                f64::from(p[2]) / 100.0,
            ]
        })
    }
}

/// One camera's small picture: the real car's preview passed through, a virtual car's
/// shrunk to 320 px and made a JPEG by `aav_web`.
#[derive(Clone, Debug, PartialEq)]
pub struct Camera {
    /// Its name: `front_left`, `front_right`, `rear`.
    pub name: String,
    /// s: the picture's own stamp.
    pub stamp: f64,
    /// Pixels.
    pub width: u16,
    /// Pixels.
    pub height: u16,
    /// The picture, a JPEG.
    pub jpeg: Vec<u8>,
}

/// A camera's name as a browser may ask for it: 1 to [`MAX_CAMERA_NAME`] bytes of `a-z`,
/// `0-9` and `_` (it goes into a topic's name).
#[must_use]
pub fn camera_name_ok(name: &str) -> bool {
    !name.is_empty()
        && name.len() <= MAX_CAMERA_NAME
        && name
            .bytes()
            .all(|b| b.is_ascii_lowercase() || b.is_ascii_digit() || b == b'_')
}

/// One frame of `/ws/car/<id>`.
#[derive(Clone, Debug, PartialEq)]
pub enum Frame {
    /// The car.
    Pose(Pose),
    /// The plan.
    Plan(Plan),
    /// The things.
    Things(Things),
    /// What others see and this car doesn't.
    Hints(Hints),
    /// The cubes, at most [`MAX_VOXELS`].
    Voxels(Vec<Voxel>),
    /// The other virtual cars.
    Others(Others),
    /// The voxel map's cubes, at most [`MAX_VOXEL_MAP`]: attached only.
    VoxelMap(Vec<MapVoxel>),
    /// Which car the socket follows (`/ws/car/<id>`): first, then on change.
    Car(Car),
    /// Which map the chunks come from (`--maps`): first, then on change.
    Maps(Maps),
    /// The followed car's parts: first, then on change.
    Parts(Parts),
    /// The trajectory line's intent, stop and faint line.
    Ahead(Ahead),
    /// One of the info pages' rows (world-view's `feed::Update`, as JSON): attached only.
    Update(Json),
    /// The lidar, thinned: attached only.
    Lidar(Lidar),
    /// One camera's picture: attached, and asked for.
    Camera(Camera),
}

/// A frame's kind: a new client gets the latest frame of each.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub enum Kind {
    /// [`Frame::Pose`].
    Pose,
    /// [`Frame::Plan`].
    Plan,
    /// [`Frame::Things`].
    Things,
    /// [`Frame::Hints`].
    Hints,
    /// [`Frame::Voxels`].
    Voxels,
    /// [`Frame::Others`].
    Others,
    /// [`Frame::VoxelMap`].
    VoxelMap,
    /// [`Frame::Car`].
    Car,
    /// [`Frame::Maps`].
    Maps,
    /// [`Frame::Parts`].
    Parts,
    /// [`Frame::Ahead`].
    Ahead,
    /// [`Frame::Update`].
    Update,
    /// [`Frame::Lidar`].
    Lidar,
    /// [`Frame::Camera`].
    Camera,
}

impl Kind {
    /// Every kind a selected socket gets, in the order a new one gets the latest of each.
    pub const ALL: [Self; 9] = [
        Self::Car,
        Self::Maps,
        Self::Parts,
        Self::Pose,
        Self::Plan,
        Self::Ahead,
        Self::Things,
        Self::Hints,
        Self::Others,
    ];

    /// Sent only to a socket that asked to `attach` (the screens in the browser, section 6).
    #[must_use]
    pub const fn attached(self) -> bool {
        matches!(
            self,
            Self::Voxels | Self::VoxelMap | Self::Update | Self::Lidar | Self::Camera
        )
    }
}

/// A frame as it goes on the WebSocket.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum Wire {
    /// A text message (JSON).
    Text(String),
    /// A binary message.
    Binary(Vec<u8>),
}

/// Why a frame doesn't read.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum WireError {
    /// The JSON doesn't read, or isn't a frame.
    Json(String),
    /// The binary frame's first byte names no kind.
    UnknownKind(u8),
    /// The binary frame is shorter or longer than its count says.
    Length {
        /// The bytes its count needs.
        wanted: usize,
        /// The bytes it has.
        got: usize,
    },
    /// A voxel's band byte names no band.
    Band(u8),
    /// A camera's name isn't UTF-8.
    Name,
}

impl fmt::Display for WireError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Json(why) => write!(f, "a text frame that doesn't read: {why}"),
            Self::UnknownKind(k) => write!(f, "a binary frame of kind {k}: not 1 to 4"),
            Self::Length { wanted, got } => {
                write!(f, "a binary frame of {got} bytes, its count needs {wanted}")
            }
            Self::Band(b) => write!(f, "a voxel's band {b}, not 0 or 1"),
            Self::Name => f.write_str("a camera's name that isn't UTF-8"),
        }
    }
}

impl std::error::Error for WireError {}

/// The text frames as serde sees them: the tag `t` names the kind.
#[derive(Serialize, Deserialize)]
#[serde(tag = "t", rename_all = "lowercase")]
enum Text {
    Pose(Pose),
    Plan(Plan),
    Things(Things),
    Hints(Hints),
    Others(Others),
    Car(Car),
    Maps(Maps),
    Parts(Parts),
    Ahead(Ahead),
    Update { u: Json },
}

impl Frame {
    /// Its kind.
    #[must_use]
    pub const fn kind(&self) -> Kind {
        match self {
            Self::Pose(_) => Kind::Pose,
            Self::Plan(_) => Kind::Plan,
            Self::Things(_) => Kind::Things,
            Self::Hints(_) => Kind::Hints,
            Self::Voxels(_) => Kind::Voxels,
            Self::Others(_) => Kind::Others,
            Self::VoxelMap(_) => Kind::VoxelMap,
            Self::Car(_) => Kind::Car,
            Self::Maps(_) => Kind::Maps,
            Self::Parts(_) => Kind::Parts,
            Self::Ahead(_) => Kind::Ahead,
            Self::Update(_) => Kind::Update,
            Self::Lidar(_) => Kind::Lidar,
            Self::Camera(_) => Kind::Camera,
        }
    }

    /// As it goes on the WebSocket.
    #[must_use]
    pub fn to_wire(&self) -> Wire {
        let text = |t: &Text| Wire::Text(serde_json::to_string(t).unwrap_or_default());
        match self {
            Self::Pose(p) => text(&Text::Pose(*p)),
            Self::Plan(p) => text(&Text::Plan(p.clone())),
            Self::Things(t) => text(&Text::Things(t.clone())),
            Self::Hints(h) => text(&Text::Hints(h.clone())),
            Self::Voxels(v) => Wire::Binary(voxels_to_bytes(v)),
            Self::Others(o) => text(&Text::Others(o.clone())),
            Self::VoxelMap(v) => Wire::Binary(voxel_map_to_bytes(v)),
            Self::Car(c) => text(&Text::Car(c.clone())),
            Self::Maps(m) => text(&Text::Maps(m.clone())),
            Self::Parts(p) => text(&Text::Parts(p.clone())),
            Self::Ahead(a) => text(&Text::Ahead(a.clone())),
            Self::Update(u) => text(&Text::Update { u: u.clone() }),
            Self::Lidar(l) => Wire::Binary(lidar_to_bytes(l)),
            Self::Camera(c) => Wire::Binary(camera_to_bytes(c)),
        }
    }

    /// A text message's frame.
    ///
    /// # Errors
    ///
    /// [`WireError::Json`] if it isn't one of the text frames.
    pub fn from_text(text: &str) -> Result<Self, WireError> {
        let t: Text = serde_json::from_str(text).map_err(|e| WireError::Json(e.to_string()))?;
        Ok(match t {
            Text::Pose(p) => Self::Pose(p),
            Text::Plan(p) => Self::Plan(p),
            Text::Things(t) => Self::Things(t),
            Text::Hints(h) => Self::Hints(h),
            Text::Others(o) => Self::Others(o),
            Text::Car(c) => Self::Car(c),
            Text::Maps(m) => Self::Maps(m),
            Text::Parts(p) => Self::Parts(p),
            Text::Ahead(a) => Self::Ahead(a),
            Text::Update { u } => Self::Update(u),
        })
    }

    /// A binary message's frame.
    ///
    /// # Errors
    ///
    /// [`WireError`] if its kind, length or a band is wrong.
    pub fn from_binary(bytes: &[u8]) -> Result<Self, WireError> {
        let (&kind, rest) = bytes
            .split_first()
            .ok_or(WireError::Length { wanted: 5, got: 0 })?;
        match kind {
            VOXELS_KIND => {}
            VOXEL_MAP_KIND => return voxel_map_from_bytes(bytes).map(Self::VoxelMap),
            LIDAR_KIND => return lidar_from_bytes(bytes).map(Self::Lidar),
            CAMERA_KIND => return camera_from_bytes(bytes).map(Self::Camera),
            _ => return Err(WireError::UnknownKind(kind)),
        }
        let (count, body) = rest.split_at_checked(4).ok_or(WireError::Length {
            wanted: 5,
            got: bytes.len(),
        })?;
        let n = u32::from_le_bytes([count[0], count[1], count[2], count[3]]) as usize;
        let wanted = 5 + n.saturating_mul(VOXEL_BYTES);
        if bytes.len() != wanted {
            return Err(WireError::Length {
                wanted,
                got: bytes.len(),
            });
        }
        body.as_chunks::<VOXEL_BYTES>()
            .0
            .iter()
            .map(|v| {
                let f = |i: usize| f32::from_le_bytes([v[i], v[i + 1], v[i + 2], v[i + 3]]);
                let band = Band::from_byte(v[12]).ok_or(WireError::Band(v[12]))?;
                Ok(Voxel {
                    at: [f(0), f(4), f(8)],
                    band,
                })
            })
            .collect::<Result<_, _>>()
            .map(Self::Voxels)
    }
}

fn voxels_to_bytes(voxels: &[Voxel]) -> Vec<u8> {
    let n = voxels.len().min(MAX_VOXELS);
    let mut out = Vec::with_capacity(5 + n * VOXEL_BYTES);
    out.push(VOXELS_KIND);
    out.extend_from_slice(&(n as u32).to_le_bytes());
    for v in &voxels[..n] {
        v.at.iter()
            .for_each(|c| out.extend_from_slice(&c.to_le_bytes()));
        out.push(v.band.byte());
    }
    out
}

fn voxel_map_to_bytes(voxels: &[MapVoxel]) -> Vec<u8> {
    let n = voxels.len().min(MAX_VOXEL_MAP);
    let mut out = Vec::with_capacity(5 + n * MAP_VOXEL_BYTES);
    out.push(VOXEL_MAP_KIND);
    out.extend_from_slice(&(n as u32).to_le_bytes());
    for v in &voxels[..n] {
        v.at.iter()
            .chain(std::iter::once(&v.size))
            .for_each(|c| out.extend_from_slice(&c.to_le_bytes()));
        out.push(v.level);
        out.push(if v.ground { GROUND_FLAG } else { 0 } | if v.new { NEW_FLAG } else { 0 });
    }
    out
}

fn voxel_map_from_bytes(bytes: &[u8]) -> Result<Vec<MapVoxel>, WireError> {
    let count = bytes.get(1..5).ok_or(WireError::Length {
        wanted: 5,
        got: bytes.len(),
    })?;
    let n = u32::from_le_bytes([count[0], count[1], count[2], count[3]]) as usize;
    let wanted = 5 + n.saturating_mul(MAP_VOXEL_BYTES);
    if bytes.len() != wanted {
        return Err(WireError::Length {
            wanted,
            got: bytes.len(),
        });
    }
    Ok(bytes[5..]
        .as_chunks::<MAP_VOXEL_BYTES>()
        .0
        .iter()
        .map(|v| {
            let f = |i: usize| f32::from_le_bytes([v[i], v[i + 1], v[i + 2], v[i + 3]]);
            MapVoxel {
                at: [f(0), f(4), f(8)],
                size: f(12),
                level: v[16],
                ground: v[17] & GROUND_FLAG != 0,
                new: v[17] & NEW_FLAG != 0,
            }
        })
        .collect())
}

fn f64_at(bytes: &[u8], at: usize) -> f64 {
    let mut b = [0u8; 8];
    b.copy_from_slice(&bytes[at..at + 8]);
    f64::from_le_bytes(b)
}

fn lidar_to_bytes(lidar: &Lidar) -> Vec<u8> {
    let n = lidar.points.len().min(MAX_LIDAR);
    let mut out = Vec::with_capacity(LIDAR_HEAD + n * LIDAR_POINT_BYTES);
    out.push(LIDAR_KIND);
    for v in [lidar.stamp, lidar.x0, lidar.y0] {
        out.extend_from_slice(&v.to_le_bytes());
    }
    out.extend_from_slice(&(n as u32).to_le_bytes());
    for p in &lidar.points[..n] {
        p.iter()
            .for_each(|c| out.extend_from_slice(&c.to_le_bytes()));
    }
    out
}

fn lidar_from_bytes(bytes: &[u8]) -> Result<Lidar, WireError> {
    if bytes.len() < LIDAR_HEAD {
        return Err(WireError::Length {
            wanted: LIDAR_HEAD,
            got: bytes.len(),
        });
    }
    let n = u32::from_le_bytes([bytes[25], bytes[26], bytes[27], bytes[28]]) as usize;
    let wanted = LIDAR_HEAD + n.saturating_mul(LIDAR_POINT_BYTES);
    if bytes.len() != wanted {
        return Err(WireError::Length {
            wanted,
            got: bytes.len(),
        });
    }
    let points = bytes[LIDAR_HEAD..]
        .as_chunks::<LIDAR_POINT_BYTES>()
        .0
        .iter()
        .map(|p| {
            [
                i16::from_le_bytes([p[0], p[1]]),
                i16::from_le_bytes([p[2], p[3]]),
                i16::from_le_bytes([p[4], p[5]]),
            ]
        })
        .collect();
    Ok(Lidar {
        stamp: f64_at(bytes, 1),
        x0: f64_at(bytes, 9),
        y0: f64_at(bytes, 17),
        points,
    })
}

fn camera_to_bytes(camera: &Camera) -> Vec<u8> {
    // A name too long is cut at a character's edge (camera_name_ok keeps them short).
    let mut end = camera.name.len().min(MAX_CAMERA_NAME);
    while !camera.name.is_char_boundary(end) {
        end -= 1;
    }
    let name = &camera.name.as_bytes()[..end];
    let mut out = Vec::with_capacity(2 + name.len() + 12 + camera.jpeg.len());
    out.push(CAMERA_KIND);
    out.push(name.len() as u8);
    out.extend_from_slice(name);
    out.extend_from_slice(&camera.stamp.to_le_bytes());
    out.extend_from_slice(&camera.width.to_le_bytes());
    out.extend_from_slice(&camera.height.to_le_bytes());
    out.extend_from_slice(&camera.jpeg);
    out
}

fn camera_from_bytes(bytes: &[u8]) -> Result<Camera, WireError> {
    let short = |wanted: usize| WireError::Length {
        wanted,
        got: bytes.len(),
    };
    let len = usize::from(*bytes.get(1).ok_or_else(|| short(2))?);
    let head = 2 + len + 12;
    if bytes.len() < head {
        return Err(short(head));
    }
    let name = std::str::from_utf8(&bytes[2..2 + len])
        .map_err(|_| WireError::Name)?
        .to_owned();
    let at = 2 + len;
    Ok(Camera {
        name,
        stamp: f64_at(bytes, at),
        width: u16::from_le_bytes([bytes[at + 8], bytes[at + 9]]),
        height: u16::from_le_bytes([bytes[at + 10], bytes[at + 11]]),
        jpeg: bytes[head..].to_vec(),
    })
}

/// What a browser sends on `/ws/car/<id>` (text, at most 10 a second): it changes only what
/// `aav_web` subscribes to; nothing from the browser reaches ROS.
#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(tag = "t", rename_all = "lowercase")]
pub enum Ask {
    /// `{"t":"attach"}`: start the attached frames (voxels, lidar, cameras, updates).
    Attach,
    /// `{"t":"detach"}`: stop them (closing the socket does the same).
    Detach,
    /// `{"t":"console"}`: only the console's lines (the logs, the states, the gate, the
    /// watchdog, who drives, the stop zone), for the page's console (the screens in the
    /// browser, step 5): no lidar, no voxels, no cameras. `detach` stops them too.
    Console,
    /// `{"t":"cameras","list":["front_left"]}`: which cameras to send; `[]`: none.
    Cameras {
        /// Their names.
        list: Vec<String>,
    },
}

impl Ask {
    /// As the browser sends it.
    #[must_use]
    pub fn to_text(&self) -> String {
        serde_json::to_string(self).unwrap_or_default()
    }

    /// A message from a browser. A `cameras` list keeps only names [`camera_name_ok`]
    /// allows, each once, at most [`MAX_CAMERAS`].
    ///
    /// # Errors
    ///
    /// [`WireError::Json`] for anything that isn't one of the four.
    pub fn from_text(text: &str) -> Result<Self, WireError> {
        let ask: Self = serde_json::from_str(text).map_err(|e| WireError::Json(e.to_string()))?;
        Ok(match ask {
            Self::Cameras { list } => {
                let mut kept: Vec<String> = Vec::new();
                for name in list {
                    if camera_name_ok(&name) && !kept.contains(&name) && kept.len() < MAX_CAMERAS {
                        kept.push(name);
                    }
                }
                Self::Cameras { list: kept }
            }
            other => other,
        })
    }
}

/// A line with a point every `step` metres along it (its first and last points kept).
#[must_use]
pub fn resample(line: &[[f64; 2]], step: f64) -> Vec<[f64; 2]> {
    let (Some(&first), Some(&last)) = (line.first(), line.last()) else {
        return Vec::new();
    };
    if step <= 0.0 || !step.is_finite() {
        return line.to_vec();
    }
    let mut out = vec![first];
    // How far past the last point kept the walk is, along the line.
    let mut carried = 0.0;
    for pair in line.windows(2) {
        let ([ax, ay], [bx, by]) = (pair[0], pair[1]);
        let length = (bx - ax).hypot(by - ay);
        let mut along = step - carried;
        while along <= length {
            let t = along / length;
            out.push([ax + t * (bx - ax), ay + t * (by - ay)]);
            along += step;
        }
        carried = length - (along - step);
    }
    if out.last() != Some(&last) {
        out.push(last);
    }
    out
}

/// The `max` voxels nearest the car (in the plane), nearest first.
#[must_use]
pub fn nearest_first(mut voxels: Vec<Voxel>, car: [f64; 2], max: usize) -> Vec<Voxel> {
    let d = |v: &Voxel| {
        let (dx, dy) = (f64::from(v.at[0]) - car[0], f64::from(v.at[1]) - car[1]);
        dx * dx + dy * dy
    };
    voxels.sort_by(|a, b| d(a).total_cmp(&d(b)));
    voxels.truncate(max);
    voxels
}

/// The `max` voxel-map cubes to send: what stands on the road first, then the road, each
/// nearest the car (in the plane) first.
#[must_use]
pub fn nearest_map_first(mut voxels: Vec<MapVoxel>, car: [f64; 2], max: usize) -> Vec<MapVoxel> {
    let d = |v: &MapVoxel| {
        let (dx, dy) = (f64::from(v.at[0]) - car[0], f64::from(v.at[1]) - car[1]);
        dx * dx + dy * dy
    };
    // What stands on the road first, then the road: the cap goes to real things.
    voxels.sort_by(|a, b| a.ground.cmp(&b.ground).then(d(a).total_cmp(&d(b))));
    voxels.truncate(max);
    voxels
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_voxel_map_is_binary_and_keeps_each_cubes_size_and_level() {
        let cubes = vec![
            MapVoxel {
                at: [1.0, 2.0, 0.5],
                size: 0.25,
                level: 1,
                ground: false,
                new: true,
            },
            MapVoxel {
                at: [-30.0, 4.0, 1.0],
                size: 2.0,
                level: 4,
                ground: true,
                new: false,
            },
        ];
        let frame = Frame::VoxelMap(cubes.clone());
        assert_eq!(frame.kind(), Kind::VoxelMap);
        assert!(Kind::VoxelMap.attached());
        let Wire::Binary(bytes) = frame.to_wire() else {
            panic!("the voxel map is binary");
        };
        assert_eq!(bytes.len(), 5 + 2 * 18);
        assert_eq!(bytes[0], VOXEL_MAP_KIND);
        assert_eq!(&bytes[1..5], &2u32.to_le_bytes());
        assert_eq!(&bytes[17..21], &0.25f32.to_le_bytes());
        assert_eq!((bytes[21], bytes[22]), (1, NEW_FLAG));
        assert_eq!((bytes[39], bytes[40]), (4, 1));
        assert_eq!(Frame::from_binary(&bytes), Ok(Frame::VoxelMap(cubes)));
        assert!(matches!(
            Frame::from_binary(&bytes[..20]),
            Err(WireError::Length { .. })
        ));
        assert!(matches!(
            Frame::from_binary(&[VOXEL_MAP_KIND, 1]),
            Err(WireError::Length { .. })
        ));
    }

    #[test]
    fn the_voxel_map_sends_the_nearest_first() {
        let at = |x: f32| MapVoxel {
            at: [x, 0.0, 0.0],
            size: 1.0,
            level: 3,
            ground: false,
            new: false,
        };
        let got = nearest_map_first(vec![at(30.0), at(-2.0), at(10.0)], [0.0, 0.0], 2);
        assert_eq!(got, vec![at(-2.0), at(10.0)]);
        // The road waits behind what stands on it, however near.
        let road = MapVoxel {
            ground: true,
            ..at(0.5)
        };
        let got = nearest_map_first(vec![road, at(30.0), at(10.0)], [0.0, 0.0], 2);
        assert_eq!(got, vec![at(10.0), at(30.0)]);
        let got = nearest_map_first(vec![road, at(30.0)], [0.0, 0.0], 5);
        assert_eq!(got, vec![at(30.0), road], "kept while there is room");
        let many = vec![at(1.0); MAX_VOXEL_MAP + 10];
        let Wire::Binary(bytes) = Frame::VoxelMap(many).to_wire() else {
            panic!("binary");
        };
        assert_eq!(bytes.len(), 5 + MAX_VOXEL_MAP * 18);
    }

    #[test]
    fn the_car_frame_is_an_api_cars_row() {
        let car = Frame::Car(Car {
            id: "61".into(),
            own: false,
            name: "twin-1".into(),
            domain: 61,
            kind: "virtual".into(),
            colour: "#e6194b".into(),
            car_file: "virtual.yaml".into(),
            fake_parts: true,
            heard_s: Some(0.5),
            relayed_from: None,
        });
        let Wire::Text(text) = car.to_wire() else {
            panic!("the car is text");
        };
        assert!(text.starts_with(r#"{"t":"car","id":"61","own":false,"name":"twin-1""#));
        assert!(text.ends_with(r#""heard_s":0.5,"relayed_from":null}"#));
        assert_eq!(Frame::from_text(&text), Ok(car));
        assert_eq!(
            Kind::ALL[0],
            Kind::Car,
            "a new client hears which car first"
        );
    }

    #[test]
    fn the_maps_frame_is_the_designs() {
        let maps = Frame::Maps(Maps {
            map: "campus".into(),
            rev: "1733300000-48213".into(),
        });
        let Wire::Text(text) = maps.to_wire() else {
            panic!("the maps frame is text");
        };
        assert_eq!(
            text,
            r#"{"t":"maps","map":"campus","rev":"1733300000-48213"}"#
        );
        assert_eq!(Frame::from_text(&text), Ok(maps));
    }

    #[test]
    fn the_text_frames_are_the_designs() {
        let pose = Frame::Pose(Pose {
            x: 1.5,
            y: -2.0,
            yaw: 0.25,
            v: 3.0,
            stamp: 12.5,
        });
        let Wire::Text(text) = pose.to_wire() else {
            panic!("the pose is text");
        };
        assert_eq!(
            text,
            r#"{"t":"pose","x":1.5,"y":-2.0,"yaw":0.25,"v":3.0,"stamp":12.5}"#
        );
        assert_eq!(Frame::from_text(&text), Ok(pose));
        let plan = Frame::Plan(Plan {
            xy: vec![[0.0, 0.0], [0.5, 0.0]],
        });
        let Wire::Text(text) = plan.to_wire() else {
            panic!("the plan is text");
        };
        assert_eq!(text, r#"{"t":"plan","xy":[[0.0,0.0],[0.5,0.0]]}"#);
        let things = Frame::Things(Things {
            list: vec![Thing {
                id: 7,
                kind: "person".into(),
                x: 1.0,
                y: 2.0,
                l: 0.5,
                w: 0.5,
                yaw: 0.0,
                speed: 1.2,
            }],
        });
        let Wire::Text(text) = things.to_wire() else {
            panic!("the things are text");
        };
        assert!(text.starts_with(r#"{"t":"things","list":[{"id":7,"kind":"person","x":1.0"#));
        assert_eq!(Frame::from_text(&text), Ok(things));
        let others = Frame::Others(Others {
            list: vec![Other {
                name: "mpc-2".into(),
                x: 3.0,
                y: 4.0,
                yaw: 1.0,
            }],
        });
        let Wire::Text(text) = others.to_wire() else {
            panic!("the others are text");
        };
        assert_eq!(
            text,
            r#"{"t":"others","list":[{"name":"mpc-2","x":3.0,"y":4.0,"yaw":1.0}]}"#
        );
        assert_eq!(Frame::from_text(&text), Ok(others));
        assert!(Frame::from_text(r#"{"t":"moon"}"#).is_err());
        assert!(Frame::from_text("not json").is_err());
    }

    #[test]
    fn each_other_car_has_its_virtual_cars_colour() {
        let car = |name: &str| Other {
            name: name.into(),
            x: 0.0,
            y: 0.0,
            yaw: 0.0,
        };
        assert_eq!(car("twin-1").colour(), [0x3c, 0xb4, 0x4b]);
        assert_eq!(car("mpc-4").colour(), [0xf5, 0x82, 0x31]);
        assert_eq!(car("box").colour(), [0xa0, 0xa0, 0xa0]);
        assert_eq!(car("x-0").colour(), [0xa0, 0xa0, 0xa0]);
        assert_eq!(car("x-11").colour(), [0xa0, 0xa0, 0xa0]);
    }

    #[test]
    fn the_voxels_are_binary_and_little_endian() {
        let voxels = vec![
            Voxel {
                at: [1.0, 2.0, 0.5],
                band: Band::Still,
            },
            Voxel {
                at: [-3.0, 4.0, 1.25],
                band: Band::Moving,
            },
        ];
        let Wire::Binary(bytes) = Frame::Voxels(voxels.clone()).to_wire() else {
            panic!("the voxels are binary");
        };
        assert_eq!(bytes.len(), 5 + 2 * 13);
        assert_eq!(bytes[0], 1);
        assert_eq!(&bytes[1..5], &2u32.to_le_bytes());
        assert_eq!(&bytes[5..9], &1.0f32.to_le_bytes());
        assert_eq!(bytes[17], 0);
        assert_eq!(bytes[30], 1);
        assert_eq!(Frame::from_binary(&bytes), Ok(Frame::Voxels(voxels)));
        assert_eq!(
            Frame::from_binary(&[9, 0, 0, 0, 0]),
            Err(WireError::UnknownKind(9))
        );
        assert!(matches!(
            Frame::from_binary(&bytes[..20]),
            Err(WireError::Length { .. })
        ));
        let mut bad = bytes.clone();
        bad[17] = 9;
        assert_eq!(Frame::from_binary(&bad), Err(WireError::Band(9)));
        assert!(Frame::from_binary(&[]).is_err());
    }

    #[test]
    fn at_most_3000_voxels_nearest_first() {
        let many: Vec<Voxel> = (0..5_000)
            .rev()
            .map(|i| Voxel {
                at: [i as f32 * 0.1, 0.0, 0.5],
                band: Band::Still,
            })
            .collect();
        let kept = nearest_first(many, [0.0, 0.0], MAX_VOXELS);
        assert_eq!(kept.len(), MAX_VOXELS);
        assert_eq!(kept[0].at[0], 0.0);
        assert!(kept.windows(2).all(|w| w[0].at[0] <= w[1].at[0]));
        // Even unsorted, the wire never carries more than 3,000.
        let too_many = vec![
            Voxel {
                at: [0.0; 3],
                band: Band::Still
            };
            4_000
        ];
        let Wire::Binary(bytes) = Frame::Voxels(too_many).to_wire() else {
            panic!("binary");
        };
        assert_eq!(bytes.len(), 5 + MAX_VOXELS * 13);
    }

    #[test]
    fn the_step_4_text_frames_round_trip() {
        let parts = Frame::Parts(Parts {
            list: vec![Part {
                slot: "gps".into(),
                part: "sim_gps".into(),
                source: 1,
            }],
        });
        let Wire::Text(text) = parts.to_wire() else {
            panic!("the parts are text");
        };
        assert_eq!(
            text,
            r#"{"t":"parts","list":[{"slot":"gps","part":"sim_gps","source":1}]}"#
        );
        assert_eq!(Frame::from_text(&text), Ok(parts));
        let ahead = Frame::Ahead(Ahead {
            look: "reacting".into(),
            headline: "SLOWING".into(),
            why: "person ahead".into(),
            reason: "person".into(),
            stop_m: Some(9.5),
            trace: vec![[1.0, 2.0]],
        });
        let Wire::Text(text) = ahead.to_wire() else {
            panic!("ahead is text");
        };
        assert_eq!(
            text,
            r#"{"t":"ahead","look":"reacting","headline":"SLOWING","why":"person ahead","reason":"person","stop_m":9.5,"trace":[[1.0,2.0]]}"#
        );
        assert_eq!(Frame::from_text(&text), Ok(ahead));
        assert!(!Kind::Ahead.attached() && Kind::ALL.contains(&Kind::Ahead));
        let update = Frame::Update(serde_json::json!({"Gate": "OPEN"}));
        let Wire::Text(text) = update.to_wire() else {
            panic!("an update is text");
        };
        assert_eq!(text, r#"{"t":"update","u":{"Gate":"OPEN"}}"#);
        assert_eq!(Frame::from_text(&text), Ok(update));
        assert!(Kind::Update.attached() && Kind::Lidar.attached() && Kind::Voxels.attached());
        assert!(
            !Kind::ALL.iter().any(|k| k.attached()),
            "a new socket gets no attached frame"
        );
    }

    #[test]
    fn the_lidar_is_centimetres_round_the_car_within_327_m() {
        let (x0, y0) = (1000.0, -500.0);
        assert_eq!(
            Lidar::encode(x0, y0, [1001.5, -502.25, 0.3]),
            Some([150, -225, 30])
        );
        // ±327.67 m is the most an i16 of centimetres holds; past it, the point is left out.
        assert!(Lidar::encode(x0, y0, [x0 + LIDAR_REACH, y0, 0.0]).is_some());
        assert!(Lidar::encode(x0, y0, [x0 - LIDAR_REACH, y0, 0.0]).is_some());
        assert_eq!(Lidar::encode(x0, y0, [x0 + 327.7, y0, 0.0]), None);
        assert_eq!(Lidar::encode(x0, y0, [x0, y0 - 400.0, 0.0]), None);
        assert_eq!(Lidar::encode(x0, y0, [f64::NAN, y0, 0.0]), None);
        let lidar = Lidar {
            stamp: 12.5,
            x0,
            y0,
            points: vec![[150, -225, 30], [-32_767, 32_767, -10]],
        };
        let Wire::Binary(bytes) = Frame::Lidar(lidar.clone()).to_wire() else {
            panic!("the lidar is binary");
        };
        assert_eq!(bytes[0], LIDAR_KIND);
        assert_eq!(bytes.len(), 29 + 2 * 6);
        assert_eq!(&bytes[1..9], &12.5f64.to_le_bytes());
        assert_eq!(&bytes[29..31], &150i16.to_le_bytes());
        assert_eq!(Frame::from_binary(&bytes), Ok(Frame::Lidar(lidar.clone())));
        let back: Vec<[f64; 3]> = lidar.on_map().collect();
        assert!((back[0][0] - 1001.5).abs() < 1e-9 && (back[0][1] + 502.25).abs() < 1e-9);
        assert!(matches!(
            Frame::from_binary(&bytes[..35]),
            Err(WireError::Length { .. })
        ));
        // Never more than 20,000 on the wire.
        let many = Lidar {
            points: vec![[0, 0, 0]; MAX_LIDAR + 5],
            ..lidar
        };
        let Wire::Binary(bytes) = Frame::Lidar(many).to_wire() else {
            panic!("binary");
        };
        assert_eq!(bytes.len(), 29 + MAX_LIDAR * 6);
    }

    #[test]
    fn a_camera_picture_carries_its_name_and_size() {
        let camera = Camera {
            name: "front_left".into(),
            stamp: 3.25,
            width: 320,
            height: 180,
            jpeg: vec![0xFF, 0xD8, 1, 2, 3, 0xFF, 0xD9],
        };
        let Wire::Binary(bytes) = Frame::Camera(camera.clone()).to_wire() else {
            panic!("a picture is binary");
        };
        assert_eq!(bytes[0], CAMERA_KIND);
        assert_eq!(bytes[1], 10);
        assert_eq!(&bytes[2..12], b"front_left");
        assert_eq!(&bytes[20..22], &320u16.to_le_bytes());
        assert_eq!(Frame::from_binary(&bytes), Ok(Frame::Camera(camera)));
        assert!(Frame::from_binary(&[3, 10, b'f']).is_err());
        assert_eq!(
            Frame::from_binary(&[3, 1, 0xFF, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0]),
            Err(WireError::Name)
        );
    }

    #[test]
    fn the_browsers_messages_are_the_designs() {
        assert_eq!(Ask::Attach.to_text(), r#"{"t":"attach"}"#);
        assert_eq!(Ask::Detach.to_text(), r#"{"t":"detach"}"#);
        assert_eq!(Ask::Console.to_text(), r#"{"t":"console"}"#);
        let cameras = Ask::Cameras {
            list: vec!["front_left".into(), "front_right".into()],
        };
        assert_eq!(
            cameras.to_text(),
            r#"{"t":"cameras","list":["front_left","front_right"]}"#
        );
        for ask in [Ask::Attach, Ask::Detach, Ask::Console, cameras] {
            assert_eq!(Ask::from_text(&ask.to_text()), Ok(ask));
        }
        // A name that could reach outside the camera's topic is dropped; each once; at most 8.
        assert_eq!(
            Ask::from_text(r#"{"t":"cameras","list":["../x","front_left","front_left","A",""]}"#),
            Ok(Ask::Cameras {
                list: vec!["front_left".into()]
            })
        );
        let ten: Vec<String> = (0..10).map(|i| format!("c{i}")).collect();
        let Ok(Ask::Cameras { list }) =
            Ask::from_text(&serde_json::json!({"t": "cameras", "list": ten}).to_string())
        else {
            panic!("cameras");
        };
        assert_eq!(list.len(), MAX_CAMERAS);
        assert!(Ask::from_text(r#"{"t":"drive"}"#).is_err());
        assert!(Ask::from_text("attach").is_err());
    }

    #[test]
    fn the_plan_gets_a_point_every_half_metre() {
        let line = [[0.0, 0.0], [1.2, 0.0], [1.2, 1.0]];
        let out = resample(&line, PLAN_STEP);
        assert_eq!(out.first(), Some(&[0.0, 0.0]));
        assert_eq!(out.last(), Some(&[1.2, 1.0]));
        for pair in out.windows(2).take(out.len() - 2) {
            let d = (pair[1][0] - pair[0][0]).hypot(pair[1][1] - pair[0][1]);
            assert!(d <= 0.5 + 1e-9, "{d}");
        }
        // 2.2 m long: 0, 0.5, 1.0, (1.2, 0.3), (1.2, 0.8), the end.
        assert_eq!(out.len(), 6, "{out:?}");
        assert!((out[3][1] - 0.3).abs() < 1e-9);
        assert!(resample(&[], 0.5).is_empty());
        assert_eq!(resample(&[[1.0, 1.0]], 0.5), vec![[1.0, 1.0]]);
    }

    #[test]
    fn a_hint_says_what_who_and_how_long_ago() {
        let hint = |kind: &str, degree: u8, by: &[&str]| Hinted {
            key: "ben-mbp/mpc-2 7".into(),
            kind: kind.into(),
            x: 10.0,
            y: 2.0,
            yaw: 0.0,
            l: 0.5,
            w: 0.5,
            h: 1.8,
            sigma: 0.4,
            trust: 0.6,
            degree,
            age: 0.42,
            by: by.iter().map(|b| (*b).to_owned()).collect(),
            empty: 0.0,
        };
        let one = hint("person", 2, &["ben-mbp/mpc-2"]);
        assert_eq!(one.words(), "PERSON · mpc-2 sees them · 0.4 s ago");
        let two = hint("car", 2, &["ben-mbp/mpc-2", "ben-mbp/drone_1"]);
        assert_eq!(two.words(), "CAR · mpc-2 and drone_1 see it · 0.4 s ago");
        let told = hint("other", 3, &["orin/real"]);
        assert_eq!(
            told.words(),
            "SOMETHING MOVING · real saw it, second-hand · 0.4 s ago"
        );
        let faded = Hinted {
            empty: 1.0,
            ..one.clone()
        };
        assert_eq!(
            faded.words(),
            "PERSON · mpc-2 sees them · 0.4 s ago · we see nobody there"
        );
        let frame = Frame::Hints(Hints { list: vec![one] });
        let Wire::Text(text) = frame.to_wire() else {
            panic!("the hints are text");
        };
        assert!(text.starts_with(r#"{"t":"hints","list":[{"key""#), "{text}");
        assert_eq!(Frame::from_text(&text), Ok(frame));
    }
}
