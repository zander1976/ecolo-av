//! The views in a browser (`--views`; the digital twin, step 8; the screens in the browser,
//! steps 2 to 4): what `/ws/car/<id>` sends, with no ROS. One hub ([`Views`]) a car's domain:
//! `views_ros` and `cars_ros` hand each message in; this moves it into `map`, holds each kind
//! to its rate, keeps the latest of each for a new socket, and passes it on. The frames are
//! views-wire's (`docs/designs/2026-12-05_screens-in-the-browser.md`, section 7).
//!
//! | Frame | From | Rate here | To |
//! |---|---|---|---|
//! | pose | `/localization/odom/global` (map) | at most 10 Hz | every socket (selected) |
//! | plan | `/plan` (map), a point every 0.5 m | on change | selected |
//! | hints | `/world/warnings` (map): what other vehicles see and this one doesn't | as it comes, 5 Hz | selected |
//! | things | `/world/things` (odom), moved into map with the two odometries | at most 10 Hz | selected |
//! | ahead | the trajectory line's news (TODO 16): `/drivers/nav/behaviour/state` read by map-core's `trajectory::planner` (the HUD's rule), `/ego/ahead`'s stop, `/ego/trace` moved onto the map | at most 10 Hz | selected |
//! | others | `/vehicle/sim/entities`, `/vehicle/sim/entity_poses` (map): the other virtual cars | at most 10 Hz | selected |
//! | voxels | `/perception/voxels/cubes` (base_link), placed with the global pose | at most 5 Hz, 3,000 nearest | attached |
//! | voxel_map | `/perception/voxel_map/lod` (base_link: x y z size level), placed with the global pose: each cube its own size and level; new (orange) when it holds one of the last second's `/perception/voxel_map/new` cubes | at most 5 Hz (it comes at 2), 5,000 nearest | attached |
//! | lidar | `/sensors/lidar/points`, moved into base_link by `vehicle.yaml`'s mount ([`thin_lidar`]) | at most 5 Hz (a cloud sooner is dropped before it is thinned), one point per 0.2 m cell, 20,000 nearest | attached |
//! | camera | the real car's preview passed through; a virtual car's picture made a 320 px JPEG ([`preview`]) | at most 5 Hz a camera | attached, and asked for |
//! | update | feed-ros's `Update`s (the info pages' rows) as JSON | each kind at most 10 Hz; the logs in a batch every 0.5 s (at most 50) | attached |
//!
//! **Attach** ([`Door::attach`]): each socket that asked to attach holds an [`Attachment`];
//! the hub counts them. [`Views::wants`] says what to subscribe to: the attached topics while
//! one is held, and for [`LINGER`] after the last goes (a reload doesn't drop and remake
//! them); each camera while an attached socket asks for it, and [`LINGER`] after.
//!
//! **Console** ([`Door::console`]; the screens in the browser, step 5): a socket that said
//! `console` holds an [`Attachment`] that takes only the console's lines
//! ([`CONSOLE_KINDS`]); while only consoles are held, [`Wants::pages`] keeps the info
//! pages' topics and not the lidar's or the voxels'.

use std::{
    collections::{BTreeMap, BTreeSet, HashSet},
    sync::{Arc, Mutex, PoisonError},
    time::{Duration, Instant},
};

use hud_core::{ahead::Summary, behaviour::Report};
use map_core::trajectory::{self, Look, Said};
use serde_json::Value;
use tokio::sync::broadcast;
use views_wire::{
    Ahead, Band, Camera, Frame, Hinted, Hints, Kind, Lidar, MapVoxel, Other, Others, Plan, Pose,
    Thing, Things, Voxel, Wire,
};
use world_view::feed::Update;

/// The pose's and the things' least gap: 10 Hz.
pub const POSE_EVERY: Duration = Duration::from_millis(100);
/// The behaviour planner's and `/ego/ahead`'s words are fresh this long (both 10 Hz).
pub const AHEAD_FRESH: Duration = Duration::from_secs(1);
/// The voxels' least gap: 5 Hz.
pub const VOXELS_EVERY: Duration = Duration::from_millis(200);
/// The lidar's least gap: 5 Hz.
pub const LIDAR_EVERY: Duration = Duration::from_millis(200);
/// A camera's least gap: 5 Hz.
pub const CAMERA_EVERY: Duration = Duration::from_millis(200);
/// Each kind of update's least gap: 10 Hz.
pub const UPDATE_EVERY: Duration = Duration::from_millis(100);
/// The logs go in a batch this often: 2 Hz.
pub const LOGS_EVERY: Duration = Duration::from_millis(500);
/// The most log lines in one batch: the rest are counted, and said in one line.
pub const MAX_LOGS: usize = 50;
/// How long the attached subscriptions stay after the last socket lets go.
pub const LINGER: Duration = Duration::from_secs(5);
/// The lidar's cells: one point kept in each, m.
pub const LIDAR_CELL: f64 = 0.2;
/// A virtual car's pictures are made this wide, px (the real car's preview's width).
pub const PREVIEW_WIDTH: u32 = 320;
/// A thing slower than this is still: its cubes are grey (m/s).
pub const MOVING: f64 = 0.5;
/// How many frames a slow client may fall behind before it skips to the newest.
const BACKLOG: usize = 64;

/// A pose on the plane: metres and radians.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Planar {
    pub x: f64,
    pub y: f64,
    pub yaw: f64,
}

impl Planar {
    /// A point in this pose's frame, in the frame the pose is given in.
    #[must_use]
    pub fn apply(&self, x: f64, y: f64) -> [f64; 2] {
        let (s, c) = self.yaw.sin_cos();
        [self.x + x * c - y * s, self.y + x * s + y * c]
    }
}

/// The car in odom and on the map, newest of each: odom -> map.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Odometries {
    pub odom: Option<Planar>,
    pub map: Option<Planar>,
}

impl Odometries {
    /// An odom point on the map; `None` until both odometries are heard.
    #[must_use]
    pub fn odom_to_map(&self, p: [f64; 2]) -> Option<[f64; 2]> {
        let (odom, map) = (self.odom?, self.map?);
        let (dx, dy) = (p[0] - odom.x, p[1] - odom.y);
        let turn = map.yaw - odom.yaw;
        let (s, c) = turn.sin_cos();
        Some([map.x + dx * c - dy * s, map.y + dx * s + dy * c])
    }

    /// The turn from odom to map (rad); `None` until both are heard.
    #[must_use]
    pub fn turn(&self) -> Option<f64> {
        Some(self.map?.yaw - self.odom?.yaw)
    }
}

/// One `/world/things` entry as heard (odom).
#[derive(Clone, Debug, PartialEq)]
pub struct HeardThing {
    pub id: u32,
    pub kind: String,
    pub x: f64,
    pub y: f64,
    pub vx: f64,
    pub vy: f64,
    pub length: f64,
    pub width: f64,
}

/// A moving thing's box on the map, to band the cubes inside it.
#[derive(Clone, Copy, Debug, PartialEq)]
struct MovingBox {
    centre: [f64; 2],
    half: [f64; 2],
}

/// The things moved onto the map, and the boxes of the moving ones.
fn things_on_map(things: &[HeardThing], odoms: &Odometries) -> Option<(Things, Vec<MovingBox>)> {
    let turn = odoms.turn()?;
    let mut moving = Vec::new();
    let list = things
        .iter()
        .filter_map(|t| {
            let [x, y] = odoms.odom_to_map([t.x, t.y])?;
            let speed = t.vx.hypot(t.vy);
            // Its box lies along odom's axes (aav_things); a moving one points its way.
            let yaw = if speed >= MOVING {
                t.vy.atan2(t.vx) + turn
            } else {
                turn
            };
            if speed >= MOVING {
                // Axis-aligned on the map, big enough for the box turned any way.
                let r = t.length.hypot(t.width) / 2.0;
                moving.push(MovingBox {
                    centre: [x, y],
                    half: [r, r],
                });
            }
            Some(Thing {
                id: t.id,
                kind: t.kind.clone(),
                x,
                y,
                l: t.length,
                w: t.width,
                yaw,
                speed,
            })
        })
        .collect();
    Some((Things { list }, moving))
}

/// The cubes (base_link) onto the map, banded, the 3,000 nearest the car first.
fn voxels_on_map(points: &[[f32; 3]], car: Planar, moving: &[MovingBox]) -> Vec<Voxel> {
    let voxels = points
        .iter()
        .filter(|p| p.iter().all(|v| v.is_finite()))
        .map(|p| {
            let [x, y] = car.apply(f64::from(p[0]), f64::from(p[1]));
            let inside = moving.iter().any(|b| {
                (x - b.centre[0]).abs() <= b.half[0] && (y - b.centre[1]).abs() <= b.half[1]
            });
            Voxel {
                at: [x as f32, y as f32, p[2]],
                band: if inside { Band::Moving } else { Band::Still },
            }
        })
        .collect();
    views_wire::nearest_first(voxels, [car.x, car.y], views_wire::MAX_VOXELS)
}

/// The voxel map's cubes (base_link rows: x, y, z, size, level, ground) onto the map, the
/// [`views_wire::MAX_VOXEL_MAP`] sent: what stands on the road, then the road, each
/// nearest the car first. A row that isn't a cube (not finite, no size, a level past 255)
/// is left out. A cube holding one of `new` (base_link, as the rows) is new: not on the
/// baked map.
fn voxel_map_on_map(rows: &[[f32; 6]], new: &[[f32; 3]], car: Planar) -> Vec<MapVoxel> {
    let cubes = rows
        .iter()
        .filter(|r| r.iter().all(|v| v.is_finite()) && r[3] > 0.0 && (0.0..=255.0).contains(&r[4]))
        .map(|r| {
            let [x, y] = car.apply(f64::from(r[0]), f64::from(r[1]));
            MapVoxel {
                at: [x as f32, y as f32, r[2]],
                size: r[3],
                level: r[4].round() as u8,
                ground: r[5] > 0.5,
                new: holds_any(r, new),
            }
        })
        .collect();
    views_wire::nearest_map_first(cubes, [car.x, car.y], views_wire::MAX_VOXEL_MAP)
}

/// Does the cube `row` (x, y, z, size: its centre and edge) hold any of `points`? Its
/// edge counts as in.
fn holds_any(row: &[f32; 6], points: &[[f32; 3]]) -> bool {
    let half = row[3] / 2.0;
    points
        .iter()
        .any(|p| (0..3).all(|k| (p[k] - row[k]).abs() <= half))
}

/// The lidar's cloud (base_link) as its frame: one point in each [`LIDAR_CELL`] cube, the
/// [`views_wire::MAX_LIDAR`] nearest the car kept, placed with the car's pose on the map
/// and said in centimetres from it (points past ±327 m left out).
#[must_use]
pub fn thin_lidar(points: &[[f32; 3]], car: Planar, stamp: f64) -> Lidar {
    let mut cells = HashSet::new();
    let mut kept: Vec<[f64; 3]> = points
        .iter()
        .filter(|p| p.iter().all(|v| v.is_finite()))
        .map(|p| p.map(f64::from))
        .filter(|p| {
            let cell = p.map(|v| (v / LIDAR_CELL).floor() as i64);
            cells.insert(cell)
        })
        .collect();
    let d = |p: &[f64; 3]| p[0] * p[0] + p[1] * p[1];
    kept.sort_by(|a, b| d(a).total_cmp(&d(b)));
    kept.truncate(views_wire::MAX_LIDAR);
    let points = kept
        .iter()
        .filter_map(|p| {
            let [x, y] = car.apply(p[0], p[1]);
            Lidar::encode(car.x, car.y, [x, y, p[2]])
        })
        .collect();
    Lidar {
        stamp,
        x0: car.x,
        y0: car.y,
        points,
    }
}

/// Why a picture didn't become a preview.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum PreviewError {
    /// Only `rgb8` and `bgr8` (what the simulator's cameras send).
    Encoding(String),
    /// The bytes don't fit the width, height and step.
    Size,
    /// The JPEG encoder refused (stream-core's words).
    Jpeg(String),
}

impl std::fmt::Display for PreviewError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            Self::Encoding(e) => write!(f, "a picture in {e}: only rgb8 and bgr8"),
            Self::Size => f.write_str("a picture whose bytes don't fit its size"),
            Self::Jpeg(why) => write!(f, "the preview: {why}"),
        }
    }
}

/// A virtual car's picture (`sensor_msgs/Image`'s parts) as the real car's preview is: a
/// JPEG [`PREVIEW_WIDTH`] wide, with its width and height (stream-core's `preview::jpeg`,
/// the camera stream's own).
///
/// # Errors
///
/// [`PreviewError`]: an encoding other than `rgb8` or `bgr8`, bytes that don't fit, or the
/// encoder's refusal.
pub fn preview(
    encoding: &str,
    width: u32,
    height: u32,
    step: u32,
    data: &[u8],
) -> Result<(Vec<u8>, u16, u16), PreviewError> {
    let swap = match encoding {
        "rgb8" => true,
        "bgr8" => false,
        other => return Err(PreviewError::Encoding(other.to_owned())),
    };
    let (w, h, step) = (width as usize, height as usize, step as usize);
    if w == 0 || h == 0 || step < w * 3 || data.len() < step * (h - 1) + w * 3 {
        return Err(PreviewError::Size);
    }
    let bgr: Vec<u8> = data
        .chunks(step)
        .take(h)
        .flat_map(|row| row[..w * 3].as_chunks::<3>().0)
        .flat_map(|p| if swap { [p[2], p[1], p[0]] } else { *p })
        .collect();
    let to_width = PREVIEW_WIDTH.min(width);
    let jpeg = stream_core::preview::jpeg(&bgr, width, height, to_width)
        .map_err(|e| PreviewError::Jpeg(e.to_string()))?;
    let to_height = stream_core::preview::preview_height(width, height, to_width).max(1);
    let size = |n: u32| u16::try_from(n).unwrap_or(u16::MAX);
    Ok((jpeg, size(to_width), size(to_height)))
}

/// An update's rate key: its variant, and for the rows that share one, which row
/// (`Debug.Heard.Imu`, `Sample.EkfSpeed`, `State.SensorMux`).
fn update_key(u: &Value) -> String {
    let Value::Object(outer) = u else {
        return u.as_str().unwrap_or_default().to_owned();
    };
    let Some((name, inner)) = outer.iter().next() else {
        return String::new();
    };
    match inner {
        // Sample(Signal, f64), State(Channel, ..), Log(Level, ..): the first part names the row.
        Value::Array(parts) => match parts.first().and_then(Value::as_str) {
            Some(first) if name != "Log" => format!("{name}.{first}"),
            _ => name.clone(),
        },
        // Debug(Heard { source, .. }), Debug(Pose { who, .. }): the row is its source or who.
        Value::Object(fields) => match fields.iter().next() {
            Some((variant, Value::Object(f))) => {
                let row = f
                    .get("source")
                    .or_else(|| f.get("who"))
                    .and_then(Value::as_str);
                row.map_or_else(
                    || format!("{name}.{variant}"),
                    |r| format!("{name}.{variant}.{r}"),
                )
            }
            Some((variant, _)) => format!("{name}.{variant}"),
            None => name.clone(),
        },
        _ => name.clone(),
    }
}

/// One message from ROS, as `views_ros` and `cars_ros` hand it in.
#[derive(Clone, Debug)]
pub enum Heard {
    /// `/localization/odom/global`: the car on the map, its speed, its stamp.
    Global { pose: Planar, v: f64, stamp: f64 },
    /// `/localization/odom/local`: the car in odom.
    Local(Planar),
    /// `/plan`: map points.
    Plan(Vec<[f64; 2]>),
    /// `/ego/trace`: base_link points, the car model's next 2 s.
    Trace(Vec<[f64; 2]>),
    /// `/drivers/nav/behaviour/state`.
    Planner(Report),
    /// `/ego/ahead`.
    Ahead(Summary),
    /// `/world/things` (odom).
    Things(Vec<HeardThing>),
    /// `/world/virtual/things` (odom): the P2P world's people and cones, sent with the
    /// next real list.
    VirtualThings(Vec<HeardThing>),
    /// `/world/warnings` (map): what others see and this car doesn't.
    Hinted(Vec<Hinted>),
    /// `/perception/voxels/cubes`: base_link points.
    Voxels(Vec<[f32; 3]>),
    /// `/perception/voxel_map/lod`: base_link rows x, y, z, size, level, ground (0 when
    /// the node sends no ground field).
    VoxelMap(Vec<[f32; 6]>),
    /// `/perception/voxel_map/new`: base_link cubes (z above the road, as the lod's) the
    /// baked map doesn't hold; only with a baked background.
    VoxelMapNew(Vec<[f32; 3]>),
    /// The other virtual cars placed in this car's Ravensim (map): each its name and pose.
    Others(Vec<(String, Planar)>),
    /// `/sensors/lidar/points`, moved into base_link: its points and stamp.
    Lidar { points: Vec<[f32; 3]>, stamp: f64 },
    /// One camera's picture, a JPEG already (the preview, or [`preview`]'s).
    Camera {
        name: String,
        stamp: f64,
        width: u16,
        height: u16,
        jpeg: Vec<u8>,
    },
    /// One of the info pages' rows (feed-ros).
    Page(Update),
}

/// What goes to the attached sockets: the frame, and the camera it is from (a socket gets
/// only the cameras it asked for).
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Out {
    pub wire: Wire,
    pub camera: Option<String>,
    /// One of the console's lines ([`CONSOLE_KINDS`]): a console socket takes only these.
    pub console: bool,
}

/// The update kinds the page's console shows (the screens in the browser, step 5): what
/// is going on (the logs, the states and their changes, the gate, the watchdog, who
/// drives, the stop zone), not the rows' numbers.
pub const CONSOLE_KINDS: [&str; 6] = ["Log", "State", "Gate", "Watchdog", "Driving", "StopAction"];

/// Whether an update (as JSON) is one of the console's lines.
#[must_use]
pub fn is_console(u: &Value) -> bool {
    let name = match u {
        Value::Object(outer) => outer.keys().next().map(String::as_str),
        other => other.as_str(),
    };
    name.is_some_and(|n| CONSOLE_KINDS.contains(&n))
}

/// What the attached sockets ask for, counted.
#[derive(Debug, Default)]
struct Asks {
    attached: usize,
    /// Console sockets (`{"t":"console"}`): the pages' topics, not the lidar's.
    console: usize,
    /// The last console socket went at this time.
    console_idle: Option<Instant>,
    /// The last attached socket went at this time.
    idle_since: Option<Instant>,
    /// Each camera: how many attached sockets ask for it, and when the last stopped.
    cameras: BTreeMap<String, (usize, Option<Instant>)>,
}

/// What to subscribe to now, by the sockets attached.
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct Wants {
    /// The voxels, the lidar and the info pages' topics.
    pub attached: bool,
    /// The info pages' topics (an attached or a console socket): `attached` false and this
    /// true is a console alone: no lidar, no voxels.
    pub pages: bool,
    /// These cameras.
    pub cameras: BTreeSet<String>,
}

impl Asks {
    fn wants(&self, now: Instant) -> Wants {
        let fresh = |since: Option<Instant>| {
            since.is_some_and(|t| now.saturating_duration_since(t) < LINGER)
        };
        let attached = self.attached > 0 || fresh(self.idle_since);
        Wants {
            attached,
            pages: attached || self.console > 0 || fresh(self.console_idle),
            cameras: self
                .cameras
                .iter()
                .filter(|(_, (n, since))| *n > 0 || fresh(*since))
                .map(|(name, _)| name.clone())
                .collect(),
        }
    }

    fn camera(&mut self, name: &str, more: bool, now: Instant) {
        let entry = self.cameras.entry(name.to_owned()).or_default();
        if more {
            entry.0 += 1;
        } else {
            entry.0 = entry.0.saturating_sub(1);
            if entry.0 == 0 {
                entry.1 = Some(now);
            }
        }
    }
}

/// The frames' state: what came, when each kind last went out, and the latest of each.
pub struct Views {
    odoms: Odometries,
    moving: Vec<MovingBox>,
    /// The last `/world/virtual/things` list.
    virtual_things: Vec<HeardThing>,
    sent: BTreeMap<String, Instant>,
    latest: Arc<Mutex<BTreeMap<Kind, Wire>>>,
    clients: broadcast::Sender<Wire>,
    attached_latest: Arc<Mutex<BTreeMap<String, Out>>>,
    attached: broadcast::Sender<Out>,
    asks: Arc<Mutex<Asks>>,
    logs: Vec<Value>,
    logs_dropped: usize,
    logs_sent: Option<Instant>,
    news: AheadNews,
    /// The last `/perception/voxel_map/new` cubes and when they came: the voxel map's
    /// cubes holding one go out orange ([`NEW_FRESH`]).
    voxel_new: Option<(Vec<[f32; 3]>, Instant)>,
}

/// How long the last `/perception/voxel_map/new` marks the voxel map's cubes (it comes
/// with every cloud, 10 Hz; the map at 2 Hz).
const NEW_FRESH: Duration = Duration::from_secs(1);

/// What the trajectory line's frame is made of (TODO 16).
#[derive(Default)]
struct AheadNews {
    /// m/s, forward: the global odometry's.
    speed: f64,
    /// `/ego/trace`, base_link.
    trace: Vec<[f64; 2]>,
    planner: Option<(Report, Instant)>,
    summary: Option<(Summary, Instant)>,
}

/// A look's word on the wire.
#[must_use]
pub fn look_word(look: Look) -> &'static str {
    match look {
        Look::Clear => "clear",
        Look::Reacting => "reacting",
        Look::Held => "held",
        Look::Plain => "plain",
        Look::Quiet => "quiet",
    }
}

impl AheadNews {
    /// The frame: the planner's word read as the HUD reads it (no word: grey, and why),
    /// the stop where the road ahead ends, the trace on the map. `None` with no car yet.
    fn frame(&self, car: Option<Planar>, now: Instant) -> Option<Ahead> {
        let car = car?;
        let fresh = |at: Instant| now.saturating_duration_since(at) <= AHEAD_FRESH;
        let said = match &self.planner {
            Some((report, at)) if fresh(*at) => trajectory::planner(report, self.speed),
            Some(_) => Said::new(Look::Quiet, "NO DATA", "the road ahead: silent"),
            None => Said::new(Look::Quiet, "NO DATA", "the road ahead: never heard"),
        };
        let reason = match &self.planner {
            Some((report, at)) if fresh(*at) => report.reason.clone(),
            _ => String::new(),
        };
        let stop_m = self
            .summary
            .as_ref()
            .filter(|(_, at)| fresh(*at))
            .and_then(|(s, _)| {
                let front = s.body.map_or(0.0, |b| b.front);
                s.road
                    .as_ref()
                    .and_then(|r| trajectory::stop_at(r.room, &r.why, front))
            });
        let (sin, cos) = car.yaw.sin_cos();
        let trace = self
            .trace
            .iter()
            .map(|[x, y]| [car.x + cos * x - sin * y, car.y + sin * x + cos * y])
            .collect();
        Some(Ahead {
            look: look_word(said.look).into(),
            headline: said.headline,
            why: said.why,
            reason,
            stop_m,
            trace,
        })
    }
}

impl Default for Views {
    fn default() -> Self {
        Self::new()
    }
}

impl Views {
    #[must_use]
    pub fn new() -> Self {
        Self {
            odoms: Odometries::default(),
            moving: Vec::new(),
            virtual_things: Vec::new(),
            sent: BTreeMap::new(),
            latest: Arc::default(),
            clients: broadcast::channel(BACKLOG).0,
            attached_latest: Arc::default(),
            attached: broadcast::channel(BACKLOG).0,
            asks: Arc::default(),
            logs: Vec::new(),
            logs_dropped: 0,
            logs_sent: None,
            news: AheadNews::default(),
            voxel_new: None,
        }
    }

    /// What a new socket is handed: the latest of each kind, then every frame after; and
    /// its way to attach.
    #[must_use]
    pub fn door(&self) -> Door {
        Door {
            latest: Arc::clone(&self.latest),
            clients: self.clients.clone(),
            attached_latest: Arc::clone(&self.attached_latest),
            attached: self.attached.clone(),
            asks: Arc::clone(&self.asks),
        }
    }

    /// What to subscribe to now ([`LINGER`] after the last socket let go).
    #[must_use]
    pub fn wants(&self, now: Instant) -> Wants {
        self.asks
            .lock()
            .unwrap_or_else(PoisonError::into_inner)
            .wants(now)
    }

    /// Whether `key` may go out at `now`, held to `every`; if so, it is marked sent.
    fn due(&mut self, key: &str, every: Duration, now: Instant) -> bool {
        if !self.ready(key, every, now) {
            return false;
        }
        self.sent.insert(key.to_owned(), now);
        true
    }

    /// Whether `key` could go out at `now` (nothing marked). A tenth of `every` is allowed
    /// for jitter: a 10 Hz lidar's every other cloud comes 190 to 210 ms after the last
    /// one sent, and held to a strict 200 ms it went out at 3.8 Hz (the twin-demo, 5 Dec).
    fn ready(&self, key: &str, every: Duration, now: Instant) -> bool {
        let at_least = every.saturating_sub(every / 10);
        self.sent
            .get(key)
            .is_none_or(|last| now.saturating_duration_since(*last) >= at_least)
    }

    /// Whether a lidar cloud heard now would go out: else it is dropped before it is thinned.
    #[must_use]
    pub fn lidar_ready(&self, now: Instant) -> bool {
        self.odoms.map.is_some() && self.ready("lidar", LIDAR_EVERY, now)
    }

    /// Whether a picture from `camera` heard now would go out: else it isn't made a JPEG.
    #[must_use]
    pub fn camera_ready(&self, camera: &str, now: Instant) -> bool {
        self.ready(&format!("camera/{camera}"), CAMERA_EVERY, now)
    }

    /// A selected frame out: kept as the latest of its kind, and to every socket.
    fn to_selected(&self, frame: &Frame) {
        let wire = frame.to_wire();
        self.latest
            .lock()
            .unwrap_or_else(PoisonError::into_inner)
            .insert(frame.kind(), wire.clone());
        // No socket listening is fine: the latest is kept for the next one.
        let _ = self.clients.send(wire);
    }

    /// An attached frame out: kept by `key` (none: not kept, a log), and to every attached socket.
    fn to_attached(&self, frame: &Frame, key: Option<String>, camera: Option<String>) {
        let console = matches!(frame, Frame::Update(u) if is_console(u));
        let out = Out {
            wire: frame.to_wire(),
            camera,
            console,
        };
        if let Some(key) = key {
            self.attached_latest
                .lock()
                .unwrap_or_else(PoisonError::into_inner)
                .insert(key, out.clone());
        }
        let _ = self.attached.send(out);
    }

    /// One message in; the frame it makes, if one goes out now.
    pub fn hear(&mut self, heard: Heard, now: Instant) -> Option<Frame> {
        let frame = match heard {
            Heard::Global { pose, v, stamp } => {
                self.odoms.map = Some(pose);
                self.news.speed = v;
                self.due("pose", POSE_EVERY, now)
                    .then_some(Frame::Pose(Pose {
                        x: pose.x,
                        y: pose.y,
                        yaw: pose.yaw,
                        v,
                        stamp,
                    }))?
            }
            Heard::Local(pose) => {
                self.odoms.odom = Some(pose);
                return None;
            }
            Heard::Plan(xy) => Frame::Plan(Plan {
                xy: views_wire::resample(&xy, views_wire::PLAN_STEP),
            }),
            Heard::Trace(xy) => {
                self.news.trace = xy;
                return self.ahead(now);
            }
            Heard::Planner(report) => {
                self.news.planner = Some((report, now));
                return self.ahead(now);
            }
            Heard::Ahead(summary) => {
                self.news.summary = Some((summary, now));
                return self.ahead(now);
            }
            Heard::VirtualThings(things) => {
                self.virtual_things = things;
                return None;
            }
            Heard::Things(mut things) => {
                // The voxels' "what moves" is the real things' only.
                self.moving = things_on_map(&things, &self.odoms)?.1;
                things.extend(self.virtual_things.iter().cloned());
                let (things, _) = things_on_map(&things, &self.odoms)?;
                self.due("things", POSE_EVERY, now)
                    .then_some(Frame::Things(things))?
            }
            // Every list, empty too: that is how a warning goes.
            Heard::Hinted(list) => Frame::Hints(Hints { list }),
            Heard::Others(cars) => {
                if !self.due("others", POSE_EVERY, now) {
                    return None;
                }
                let list = cars
                    .into_iter()
                    .map(|(name, p)| Other {
                        name,
                        x: p.x,
                        y: p.y,
                        yaw: p.yaw,
                    })
                    .collect();
                Frame::Others(Others { list })
            }
            Heard::Voxels(points) => {
                let car = self.odoms.map?;
                if !self.due("voxels", VOXELS_EVERY, now) {
                    return None;
                }
                let frame = Frame::Voxels(voxels_on_map(&points, car, &self.moving));
                self.to_attached(&frame, Some("voxels".into()), None);
                return Some(frame);
            }
            Heard::VoxelMap(rows) => {
                let car = self.odoms.map?;
                if !self.due("voxel_map", VOXELS_EVERY, now) {
                    return None;
                }
                let new = match &self.voxel_new {
                    Some((cubes, at)) if now.saturating_duration_since(*at) <= NEW_FRESH => {
                        cubes.as_slice()
                    }
                    _ => &[],
                };
                let frame = Frame::VoxelMap(voxel_map_on_map(&rows, new, car));
                self.to_attached(&frame, Some("voxel_map".into()), None);
                return Some(frame);
            }
            Heard::VoxelMapNew(cubes) => {
                self.voxel_new = Some((cubes, now));
                return None;
            }
            Heard::Lidar { points, stamp } => {
                let car = self.odoms.map?;
                if !self.due("lidar", LIDAR_EVERY, now) {
                    return None;
                }
                let frame = Frame::Lidar(thin_lidar(&points, car, stamp));
                self.to_attached(&frame, Some("lidar".into()), None);
                return Some(frame);
            }
            Heard::Camera {
                name,
                stamp,
                width,
                height,
                jpeg,
            } => {
                let key = format!("camera/{name}");
                if !self.due(&key, CAMERA_EVERY, now) {
                    return None;
                }
                let frame = Frame::Camera(Camera {
                    name: name.clone(),
                    stamp,
                    width,
                    height,
                    jpeg,
                });
                self.to_attached(&frame, Some(key), Some(name));
                return Some(frame);
            }
            Heard::Page(update) => return self.page(&update, now),
        };
        self.to_selected(&frame);
        Some(frame)
    }

    /// The trajectory line's frame, at most [`POSE_EVERY`].
    fn ahead(&mut self, now: Instant) -> Option<Frame> {
        if !self.due("ahead", POSE_EVERY, now) {
            return None;
        }
        let frame = Frame::Ahead(self.news.frame(self.odoms.map, now)?);
        self.to_selected(&frame);
        Some(frame)
    }

    /// An info page's row: each kind at most [`UPDATE_EVERY`]; a log waits for its batch.
    fn page(&mut self, update: &Update, now: Instant) -> Option<Frame> {
        // The six heavy ones never go (feed-ros's Wire doesn't make them): the error says so.
        let u = serde_json::to_value(update).ok()?;
        let key = update_key(&u);
        if key == "Log" {
            if self.logs.len() < MAX_LOGS {
                self.logs.push(u);
            } else {
                self.logs_dropped += 1;
            }
            return None;
        }
        if !self.due(&format!("update/{key}"), UPDATE_EVERY, now) {
            return None;
        }
        let frame = Frame::Update(u);
        self.to_attached(&frame, Some(format!("update/{key}")), None);
        Some(frame)
    }

    /// Time passing: the logs' batch goes out every [`LOGS_EVERY`]. Returns how many frames.
    pub fn tick(&mut self, now: Instant) -> usize {
        if self
            .logs_sent
            .is_some_and(|t| now.saturating_duration_since(t) < LOGS_EVERY)
        {
            return 0;
        }
        self.logs_sent = Some(now);
        if self.logs_dropped > 0 {
            let line = Update::Log(
                world_view::feed::Level::Warn,
                format!(
                    "[aav_web] {} log lines left out (at most {MAX_LOGS} each half second)",
                    self.logs_dropped
                ),
            );
            self.logs_dropped = 0;
            if let Ok(u) = serde_json::to_value(&line) {
                self.logs.push(u);
            }
        }
        let batch = std::mem::take(&mut self.logs);
        let n = batch.len();
        for u in batch {
            self.to_attached(&Frame::Update(u), None, None);
        }
        n
    }
}

/// A new socket's way in: the latest frames, a receiver for the rest, and attaching.
#[derive(Clone)]
pub struct Door {
    latest: Arc<Mutex<BTreeMap<Kind, Wire>>>,
    clients: broadcast::Sender<Wire>,
    attached_latest: Arc<Mutex<BTreeMap<String, Out>>>,
    attached: broadcast::Sender<Out>,
    asks: Arc<Mutex<Asks>>,
}

impl Door {
    /// The latest frame of each selected kind, and every one after. Subscribed first, so
    /// nothing falls between the two.
    #[must_use]
    pub fn open(&self) -> (Vec<Wire>, broadcast::Receiver<Wire>) {
        let rx = self.clients.subscribe();
        let latest = self.latest.lock().unwrap_or_else(PoisonError::into_inner);
        (
            Kind::ALL
                .iter()
                .filter_map(|k| latest.get(k).cloned())
                .collect(),
            rx,
        )
    }

    /// A socket attaches: counted until the [`Attachment`] is dropped.
    #[must_use]
    pub fn attach(&self) -> Attachment {
        let mut asks = self.asks.lock().unwrap_or_else(PoisonError::into_inner);
        asks.attached += 1;
        Attachment {
            asks: Arc::clone(&self.asks),
            cameras: Vec::new(),
            latest: Arc::clone(&self.attached_latest),
            attached: self.attached.clone(),
            console_only: false,
        }
    }

    /// A console socket (`{"t":"console"}`): the console's lines only; it keeps the info
    /// pages' topics, never the lidar's or the voxels'.
    #[must_use]
    pub fn console(&self) -> Attachment {
        let mut asks = self.asks.lock().unwrap_or_else(PoisonError::into_inner);
        asks.console += 1;
        Attachment {
            asks: Arc::clone(&self.asks),
            cameras: Vec::new(),
            latest: Arc::clone(&self.attached_latest),
            attached: self.attached.clone(),
            console_only: true,
        }
    }

    /// How many sockets are attached now.
    #[cfg(test)]
    #[must_use]
    pub fn attached_count(&self) -> usize {
        self.asks
            .lock()
            .unwrap_or_else(PoisonError::into_inner)
            .attached
    }
}

/// One socket attached: its cameras counted; dropped (detach, or the socket closes), it
/// lets go of them.
pub struct Attachment {
    asks: Arc<Mutex<Asks>>,
    cameras: Vec<String>,
    latest: Arc<Mutex<BTreeMap<String, Out>>>,
    attached: broadcast::Sender<Out>,
    /// A console socket: only [`Out::console`] lines, no cameras.
    console_only: bool,
}

impl Attachment {
    /// The latest attached frame of each kind (only the cameras asked for), and every one
    /// after. Subscribed first, so nothing falls between the two.
    #[must_use]
    pub fn open(&self) -> (Vec<Out>, broadcast::Receiver<Out>) {
        let rx = self.attached.subscribe();
        let latest = self.latest.lock().unwrap_or_else(PoisonError::into_inner);
        (
            latest.values().filter(|o| self.wants(o)).cloned().collect(),
            rx,
        )
    }

    /// Whether this socket takes `out` (a camera it didn't ask for: no).
    #[must_use]
    pub fn wants(&self, out: &Out) -> bool {
        if self.console_only {
            return out.console;
        }
        out.camera.as_ref().is_none_or(|c| self.cameras.contains(c))
    }

    /// The cameras this socket asks for now (names already checked: views-wire's `Ask`).
    pub fn set_cameras(&mut self, list: Vec<String>, now: Instant) {
        let mut asks = self.asks.lock().unwrap_or_else(PoisonError::into_inner);
        for gone in self.cameras.iter().filter(|c| !list.contains(c)) {
            asks.camera(gone, false, now);
        }
        for new in list.iter().filter(|c| !self.cameras.contains(c)) {
            asks.camera(new, true, now);
        }
        self.cameras = list;
    }
}

impl Drop for Attachment {
    fn drop(&mut self) {
        let now = Instant::now();
        let mut asks = self.asks.lock().unwrap_or_else(PoisonError::into_inner);
        for c in &self.cameras {
            asks.camera(c, false, now);
        }
        if self.console_only {
            asks.console = asks.console.saturating_sub(1);
            if asks.console == 0 {
                asks.console_idle = Some(now);
            }
            return;
        }
        asks.attached = asks.attached.saturating_sub(1);
        if asks.attached == 0 {
            asks.idle_since = Some(now);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn global(x: f64, y: f64, yaw: f64) -> Heard {
        Heard::Global {
            pose: Planar { x, y, yaw },
            v: 1.0,
            stamp: 5.0,
        }
    }

    fn read(w: &Wire) -> Frame {
        match w {
            Wire::Text(t) => Frame::from_text(t),
            Wire::Binary(b) => Frame::from_binary(b),
        }
        .expect("a frame")
    }

    #[test]
    fn the_trajectory_lines_news_reads_as_the_huds() {
        let mut v = Views::new();
        let t0 = Instant::now();
        // No car yet: nothing to place the trace on.
        assert!(v.hear(Heard::Trace(vec![[1.0, 0.0]]), t0).is_none());
        v.hear(global(10.0, 20.0, std::f64::consts::FRAC_PI_2), t0);
        let t1 = t0 + POSE_EVERY;
        let Some(Frame::Ahead(quiet)) = v.hear(Heard::Trace(vec![[1.0, 0.0]]), t1) else {
            panic!("the ahead frame");
        };
        assert_eq!(
            (quiet.look.as_str(), quiet.why.as_str()),
            ("quiet", "the road ahead: never heard")
        );
        // base_link's x is the map's y here.
        assert!((quiet.trace[0][0] - 10.0).abs() < 1e-9 && (quiet.trace[0][1] - 21.0).abs() < 1e-9);
        let report = Report::from_values([("state", "APPROACH"), ("reason", "person")]);
        let t2 = t1 + POSE_EVERY;
        let values = [
            ("road_mps", "0.5"),
            ("road_m", "6"),
            ("road_why", "person"),
            ("front_m", "2.5"),
            ("rear_m", "-0.5"),
            ("half_width_m", "0.7"),
        ];
        v.hear(Heard::Ahead(Summary::from_status(0, "", values)), t2);
        let Some(Frame::Ahead(slowing)) = v.hear(Heard::Planner(report), t2 + POSE_EVERY) else {
            panic!("the ahead frame");
        };
        assert_eq!(
            (
                slowing.look.as_str(),
                slowing.headline.as_str(),
                slowing.reason.as_str()
            ),
            ("reacting", "SLOWING", "person")
        );
        assert_eq!(slowing.stop_m, Some(8.5));
        // Its latest goes to a new socket.
        let (latest, _) = v.door().open();
        assert!(latest.iter().any(|w| matches!(read(w), Frame::Ahead(_))));
    }

    #[test]
    fn the_other_cars_go_out_at_most_10_hz_and_a_new_client_gets_them() {
        let mut v = Views::new();
        let t0 = Instant::now();
        let heard = |x: f64| {
            Heard::Others(vec![(
                "twin-3".to_owned(),
                Planar {
                    x,
                    y: 2.0,
                    yaw: 0.5,
                },
            )])
        };
        let Some(Frame::Others(o)) = v.hear(heard(1.0), t0) else {
            panic!("the others");
        };
        assert_eq!(o.list[0].name, "twin-3");
        assert_eq!((o.list[0].x, o.list[0].y, o.list[0].yaw), (1.0, 2.0, 0.5));
        assert!(v.hear(heard(1.1), t0 + Duration::from_millis(50)).is_none());
        assert!(v.hear(heard(1.2), t0 + POSE_EVERY).is_some());
        let (latest, _) = v.door().open();
        assert_eq!(latest.len(), 1);
    }

    #[test]
    fn each_frame_has_the_designs_shape() {
        let mut v = Views::new();
        let t0 = Instant::now();
        let Some(Frame::Pose(p)) = v.hear(global(10.0, 20.0, 0.5), t0) else {
            panic!("a pose");
        };
        assert_eq!((p.x, p.y, p.yaw, p.v, p.stamp), (10.0, 20.0, 0.5, 1.0, 5.0));
        let Some(Frame::Plan(plan)) = v.hear(Heard::Plan(vec![[0.0, 0.0], [2.0, 0.0]]), t0) else {
            panic!("a plan");
        };
        assert_eq!(plan.xy.len(), 5, "every 0.5 m: {:?}", plan.xy);
        v.hear(
            Heard::Local(Planar {
                x: 0.0,
                y: 0.0,
                yaw: 0.0,
            }),
            t0,
        );
        let thing = HeardThing {
            id: 3,
            kind: "person".into(),
            x: 1.0,
            y: 0.0,
            vx: 0.0,
            vy: 1.0,
            length: 0.6,
            width: 0.6,
        };
        let Some(Frame::Things(things)) = v.hear(Heard::Things(vec![thing.clone()]), t0) else {
            panic!("things");
        };
        // odom (0,0,0) is map (10,20,0.5): 1 m along odom x is 1 m along yaw 0.5.
        let t = &things.list[0];
        assert!((t.x - (10.0 + 0.5f64.cos())).abs() < 1e-9);
        assert!((t.y - (20.0 + 0.5f64.sin())).abs() < 1e-9);
        assert!((t.yaw - (std::f64::consts::FRAC_PI_2 + 0.5)).abs() < 1e-9);
        let Some(Frame::Voxels(cubes)) =
            v.hear(Heard::Voxels(vec![[1.0, 0.0, 0.5], [30.0, 0.0, 1.0]]), t0)
        else {
            panic!("voxels");
        };
        // The cube at base_link (1, 0) is the moving person's: band 1.
        assert_eq!(cubes[0].band, Band::Moving);
        assert_eq!(cubes[1].band, Band::Still);
        // A virtual person comes with the next real list (the trajectory line's capsule).
        let walker = HeardThing {
            id: 1_000_000,
            ..thing.clone()
        };
        assert_eq!(v.hear(Heard::VirtualThings(vec![walker]), t0), None);
        let later = t0 + Duration::from_secs(1);
        let Some(Frame::Things(things)) = v.hear(Heard::Things(vec![thing]), later) else {
            panic!("things");
        };
        let ids: Vec<u32> = things.list.iter().map(|t| t.id).collect();
        assert_eq!(ids, [3, 1_000_000]);
    }

    #[test]
    fn a_new_client_gets_the_latest_of_each() {
        let mut v = Views::new();
        let t0 = Instant::now();
        let door = v.door();
        assert!(door.open().0.is_empty(), "nothing heard yet");
        v.hear(global(1.0, 0.0, 0.0), t0);
        v.hear(global(2.0, 0.0, 0.0), t0 + Duration::from_millis(150));
        v.hear(Heard::Plan(vec![[0.0, 0.0], [1.0, 0.0]]), t0);
        let (first, mut rx) = door.open();
        assert_eq!(first.len(), 2, "the pose and the plan");
        let Frame::Pose(p) = read(&first[0]) else {
            panic!("the pose first");
        };
        assert_eq!(p.x, 2.0, "the latest pose, not the first");
        v.hear(global(3.0, 0.0, 0.0), t0 + Duration::from_millis(300));
        assert!(matches!(rx.try_recv(), Ok(Wire::Text(t)) if t.contains("\"x\":3.0")));
    }

    #[test]
    fn voxels_at_most_5_hz_and_3000_cubes() {
        let mut v = Views::new();
        let t0 = Instant::now();
        assert!(
            v.hear(Heard::Voxels(vec![[1.0, 0.0, 0.5]]), t0).is_none(),
            "no pose yet: no map"
        );
        v.hear(global(0.0, 0.0, 0.0), t0);
        let cloud: Vec<[f32; 3]> = (0..5_000).map(|i| [i as f32 * 0.01, 0.0, 0.5]).collect();
        let mut sent = 0;
        // Ten clouds a second for one second: five go out.
        for i in 0..10 {
            let at = t0 + Duration::from_millis(i * 100);
            if let Some(Frame::Voxels(c)) = v.hear(Heard::Voxels(cloud.clone()), at) {
                assert_eq!(c.len(), views_wire::MAX_VOXELS);
                assert!(c[0].at[0] <= c[1].at[0], "nearest first");
                sent += 1;
            }
        }
        assert_eq!(sent, 5);
        // The pose too, at most 10 Hz.
        assert!(v
            .hear(global(0.0, 0.0, 0.0), t0 + Duration::from_millis(50))
            .is_none());
    }

    #[test]
    fn the_voxel_maps_cubes_holding_a_new_cube_go_out_new() {
        let mut v = Views::new();
        let t0 = Instant::now();
        v.hear(global(0.0, 0.0, 0.0), t0);
        let rows = vec![
            [4.0, 0.0, 0.5, 2.0, 4.0, 0.0], // 3 to 5 m: holds the new cube at 4.9
            [10.0, 0.0, 0.5, 0.25, 1.0, 0.0], // the baked map's
        ];
        assert!(v
            .hear(Heard::VoxelMapNew(vec![[4.9, 0.9, 1.4]]), t0)
            .is_none());
        let Some(Frame::VoxelMap(cubes)) = v.hear(Heard::VoxelMap(rows.clone()), t0) else {
            panic!("the voxel map");
        };
        let new: Vec<(f32, bool)> = cubes.iter().map(|c| (c.at[0], c.new)).collect();
        assert!(
            new.contains(&(4.0, true)) && new.contains(&(10.0, false)),
            "{new:?}"
        );
        // Once the new cubes are old, nothing is new.
        let later = t0 + NEW_FRESH + Duration::from_millis(500);
        let Some(Frame::VoxelMap(cubes)) = v.hear(Heard::VoxelMap(rows), later) else {
            panic!("the voxel map");
        };
        assert!(cubes.iter().all(|c| !c.new));
    }

    #[test]
    fn a_point_on_a_cubes_edge_is_in_it_and_one_past_is_not() {
        let row = [0.0, 0.0, 0.0, 1.0, 3.0, 0.0];
        assert!(holds_any(&row, &[[0.5, -0.5, 0.5]]));
        assert!(!holds_any(&row, &[[0.51, 0.0, 0.0]]));
        assert!(!holds_any(&row, &[]));
    }

    #[test]
    fn the_voxel_map_goes_onto_the_map_with_each_cubes_size_and_level() {
        let mut v = Views::new();
        let t0 = Instant::now();
        let rows = vec![
            [30.0, 0.0, 1.0, 2.0, 4.0, 0.0],
            [1.0, 0.0, 0.5, 0.25, 1.0, 0.0],
            [0.5, 0.0, 0.125, 0.25, 1.0, 1.0],
            [f32::NAN, 0.0, 0.5, 0.25, 1.0, 0.0],
            [2.0, 0.0, 0.5, 0.0, 1.0, 0.0],
        ];
        assert!(
            v.hear(Heard::VoxelMap(rows.clone()), t0).is_none(),
            "no pose yet: no map"
        );
        // The car at (10, 5), facing +y: base_link's x is the map's y.
        v.hear(global(10.0, 5.0, std::f64::consts::FRAC_PI_2), t0);
        let Some(Frame::VoxelMap(cubes)) = v.hear(Heard::VoxelMap(rows.clone()), t0) else {
            panic!("the voxel map");
        };
        assert_eq!(cubes.len(), 3, "the cubes only");
        assert!((cubes[0].at[0] - 10.0).abs() < 1e-4 && (cubes[0].at[1] - 6.0).abs() < 1e-4);
        assert_eq!((cubes[0].size, cubes[0].level), (0.25, 1));
        assert_eq!((cubes[1].size, cubes[1].level), (2.0, 4));
        assert!(
            cubes[2].ground && !cubes[0].ground && !cubes[1].ground,
            "the road kept, after what stands on it"
        );
        assert!(
            v.hear(Heard::VoxelMap(rows), t0 + Duration::from_millis(100))
                .is_none(),
            "at most 5 Hz"
        );
    }

    /// The design's step 4: no lidar without an attach; selected sockets never get it.
    #[test]
    fn views_no_lidar_without_an_attach() {
        let mut v = Views::new();
        let t0 = Instant::now();
        let door = v.door();
        let (_, mut selected) = door.open();
        assert_eq!(
            v.wants(t0),
            Wants::default(),
            "nobody attached: nothing wanted"
        );
        v.hear(global(0.0, 0.0, 0.0), t0);
        let _ = selected.try_recv();
        v.hear(
            Heard::Lidar {
                points: vec![[1.0, 0.0, 0.5]],
                stamp: 1.0,
            },
            t0,
        );
        v.hear(Heard::Voxels(vec![[1.0, 0.0, 0.5]]), t0);
        assert!(
            selected.try_recv().is_err(),
            "a selected socket gets no lidar or voxels"
        );
        let attached = door.attach();
        assert!(v.wants(t0).attached);
        let (latest, mut rx) = attached.open();
        assert_eq!(latest.len(), 2, "the newest lidar and voxels, on attach");
        v.hear(
            Heard::Lidar {
                points: vec![[2.0, 0.0, 0.5]],
                stamp: 2.0,
            },
            t0 + LIDAR_EVERY,
        );
        let out = rx.try_recv().expect("the lidar, attached");
        assert!(matches!(read(&out.wire), Frame::Lidar(_)));
    }

    /// At most 20,000 points, one per 0.2 m cell, nearest first; 5 Hz; dropped before
    /// thinning when too soon.
    #[test]
    fn views_lidar_at_most_20000_points_at_5_hz() {
        let car = Planar {
            x: 100.0,
            y: 50.0,
            yaw: std::f64::consts::FRAC_PI_2,
        };
        // 300 x 300 points 0.1 m apart, off the cells' edges: 22,500 cells of 0.2 m, 4
        // points to a cell.
        let cloud: Vec<[f32; 3]> = (0..300)
            .flat_map(|i| {
                (0..300).map(move |j| [i as f32 * 0.1 + 0.05, j as f32 * 0.1 - 14.95, 0.31])
            })
            .collect();
        let still = thin_lidar(&cloud, Planar::default(), 7.0);
        assert_eq!(still.points.len(), views_wire::MAX_LIDAR);
        // Each cell once.
        let cells: HashSet<_> = still
            .points
            .iter()
            .map(|p| (p[0].div_euclid(20), p[1].div_euclid(20)))
            .collect();
        assert_eq!(cells.len(), views_wire::MAX_LIDAR, "one point a cell");
        let lidar = thin_lidar(&cloud, car, 7.0);
        assert_eq!(lidar.points.len(), views_wire::MAX_LIDAR);
        assert_eq!((lidar.x0, lidar.y0, lidar.stamp), (100.0, 50.0, 7.0));
        // The nearest kept: base_link (0, 0) is on the map at the car, turned 90 degrees.
        let first: Vec<[f64; 3]> = lidar.on_map().take(1).collect();
        assert!((first[0][0] - 100.0).abs() < 0.5 && (first[0][1] - 50.0).abs() < 0.5);
        // base_link x ahead is map +y here.
        let ahead = thin_lidar(&[[10.0, 0.0, 1.0]], car, 0.0);
        let p: Vec<[f64; 3]> = ahead.on_map().collect();
        assert!((p[0][0] - 100.0).abs() < 0.01 && (p[0][1] - 60.0).abs() < 0.01);
        assert!((p[0][2] - 1.0).abs() < 0.01);
        // Past ±327 m: left out.
        assert!(thin_lidar(&[[400.0, 0.0, 0.0]], car, 0.0).points.is_empty());

        let mut v = Views::new();
        let t0 = Instant::now();
        assert!(!v.lidar_ready(t0), "no pose yet");
        v.hear(global(0.0, 0.0, 0.0), t0);
        let mut sent = 0;
        // 10 clouds a second, each up to 10 ms early (as the twin-demo's lidar).
        for i in 0..10_u64 {
            let jitter = [0, 9, 0, 0, 8, 0, 0, 10, 0, 0][i as usize];
            let at = t0 + Duration::from_millis(i * 100 - jitter);
            let ready = v.lidar_ready(at);
            let went = v
                .hear(
                    Heard::Lidar {
                        points: cloud.clone(),
                        stamp: 0.0,
                    },
                    at,
                )
                .is_some();
            assert_eq!(ready, went, "ready says what hear does");
            sent += usize::from(went);
        }
        assert_eq!(sent, 5, "10 clouds a second, jittered: 5 go");
        // But never two within 150 ms.
        assert!(!v.lidar_ready(t0 + Duration::from_millis(800 + 150)));
    }

    /// The last detach drops the subscriptions after 5 s; a camera only while asked.
    #[test]
    fn views_the_last_detach_drops_the_subscription_after_5_s() {
        let v = Views::new();
        let door = v.door();
        let t0 = Instant::now();
        let mut a = door.attach();
        let b = door.attach();
        a.set_cameras(vec!["front_left".into()], t0);
        assert_eq!(door.attached_count(), 2);
        let wants = v.wants(t0);
        assert!(wants.attached);
        assert_eq!(wants.cameras, BTreeSet::from(["front_left".to_owned()]));
        drop(b);
        assert!(v.wants(t0).attached, "one still attached");
        let gone = Instant::now();
        drop(a);
        assert_eq!(door.attached_count(), 0);
        let soon = v.wants(gone + Duration::from_secs(4));
        assert!(soon.attached, "kept for 5 s: a reload doesn't remake them");
        assert!(soon.cameras.contains("front_left"));
        let later = v.wants(gone + LINGER + Duration::from_millis(100));
        assert_eq!(later, Wants::default(), "5 s after the last: dropped");
        // A camera let go while still attached goes the same way.
        let mut c = door.attach();
        let t1 = Instant::now();
        c.set_cameras(vec!["rear".into()], t1);
        c.set_cameras(Vec::new(), t1);
        assert!(v
            .wants(t1 + LINGER + Duration::from_millis(100))
            .cameras
            .is_empty());
        assert!(v.wants(t1 + LINGER + Duration::from_millis(100)).attached);
    }

    #[test]
    fn views_a_socket_gets_only_the_cameras_it_asked_for() {
        let mut v = Views::new();
        let door = v.door();
        let mut a = door.attach();
        let t0 = Instant::now();
        a.set_cameras(vec!["front_left".into()], t0);
        let (_, mut rx) = a.open();
        let picture = |name: &str| Heard::Camera {
            name: name.into(),
            stamp: 1.0,
            width: 320,
            height: 180,
            jpeg: vec![0xFF, 0xD8],
        };
        v.hear(picture("front_left"), t0);
        v.hear(picture("rear"), t0);
        let got: Vec<Out> = std::iter::from_fn(|| rx.try_recv().ok())
            .filter(|o| a.wants(o))
            .collect();
        assert_eq!(got.len(), 1);
        assert_eq!(got[0].camera.as_deref(), Some("front_left"));
        // 5 Hz a camera.
        assert!(!v.camera_ready("front_left", t0 + Duration::from_millis(100)));
        assert!(v
            .hear(picture("front_left"), t0 + Duration::from_millis(100))
            .is_none());
        assert!(v.hear(picture("front_left"), t0 + CAMERA_EVERY).is_some());
        // On a new attach, only its own cameras' latest.
        let other = door.attach();
        assert!(other.open().0.is_empty());
    }

    #[test]
    fn views_updates_at_10_hz_a_kind_and_logs_in_batches() {
        use world_view::{feed::Level, plots::Signal};
        let mut v = Views::new();
        let door = v.door();
        let a = door.attach();
        let (_, mut rx) = a.open();
        let t0 = Instant::now();
        assert!(v
            .hear(Heard::Page(Update::Gate("OPEN".into())), t0)
            .is_some());
        assert!(v
            .hear(
                Heard::Page(Update::Gate("SHUT".into())),
                t0 + Duration::from_millis(50)
            )
            .is_none());
        // Another row of the same variant is its own kind.
        assert!(v
            .hear(Heard::Page(Update::Sample(Signal::EkfSpeed, 1.0)), t0)
            .is_some());
        assert!(v
            .hear(Heard::Page(Update::Sample(Signal::WheelSpeed, 1.0)), t0)
            .is_some());
        let Frame::Update(u) = read(&rx.try_recv().expect("the gate").wire) else {
            panic!("an update");
        };
        assert_eq!(u.to_string(), r#"{"Gate":"OPEN"}"#);
        // The logs wait for their batch: at most 50, then one line says how many were left out.
        for i in 0..60 {
            assert!(v
                .hear(
                    Heard::Page(Update::Log(Level::Info, format!("line {i}"))),
                    t0
                )
                .is_none());
        }
        assert_eq!(v.tick(t0), 51);
        assert_eq!(v.tick(t0 + Duration::from_millis(100)), 0, "2 Hz");
        let logs = std::iter::from_fn(|| rx.try_recv().ok())
            .filter(|o| matches!(&o.wire, Wire::Text(t) if t.contains("\"Log\"")))
            .count();
        assert_eq!(logs, 51);
        // The heavy six never make a frame.
        let cubes = Update::Cubes(Default::default());
        assert!(v
            .hear(Heard::Page(cubes), t0 + Duration::from_secs(1))
            .is_none());
    }

    /// The page's console (step 5): its lines only, and it keeps the pages' topics, not
    /// the lidar's.
    #[test]
    fn views_a_console_gets_its_lines_and_never_the_lidar() {
        use world_view::{feed::Level, plots::Signal};
        let mut v = Views::new();
        let door = v.door();
        let t0 = Instant::now();
        let console = door.console();
        assert_eq!(
            v.wants(t0),
            Wants {
                attached: false,
                pages: true,
                cameras: BTreeSet::new()
            },
            "the pages' topics, no lidar"
        );
        let (_, mut rx) = console.open();
        v.hear(global(0.0, 0.0, 0.0), t0);
        v.hear(
            Heard::Lidar {
                points: vec![[1.0, 0.0, 0.5]],
                stamp: 1.0,
            },
            t0,
        );
        v.hear(Heard::Page(Update::Sample(Signal::EkfSpeed, 1.0)), t0);
        v.hear(Heard::Page(Update::Gate("OPEN".into())), t0);
        v.hear(Heard::Page(Update::Log(Level::Warn, "kerb".into())), t0);
        v.tick(t0);
        let got: Vec<Out> = std::iter::from_fn(|| rx.try_recv().ok())
            .filter(|o| console.wants(o))
            .collect();
        let words: Vec<String> = got
            .iter()
            .map(|o| match &o.wire {
                Wire::Text(t) => t.clone(),
                Wire::Binary(_) => "binary".into(),
            })
            .collect();
        assert_eq!(words.len(), 2, "the gate and the log: {words:?}");
        assert!(words[0].contains("Gate") && words[1].contains("kerb"));
        // Gone: the pages linger, then go.
        drop(console);
        assert!(v.wants(t0 + Duration::from_secs(1)).pages);
        assert_eq!(v.wants(t0 + LINGER * 2), Wants::default());
    }

    #[test]
    fn console_lines_are_the_states_and_locks() {
        use world_view::{feed::Level, plots::Signal};
        let json = |u: Update| serde_json::to_value(u).expect("json");
        assert!(is_console(&json(Update::Log(Level::Info, "x".into()))));
        assert!(is_console(&json(Update::Watchdog("HOLD".into()))));
        assert!(is_console(&json(Update::Driving("keyboard (90)".into()))));
        assert!(!is_console(&json(Update::Sample(Signal::EkfSpeed, 1.0))));
        assert!(!is_console(&json(Update::Ghost(None))));
    }

    #[test]
    fn update_keys_name_the_row() {
        let key = |u: Update| update_key(&serde_json::to_value(u).expect("json"));
        assert_eq!(key(Update::Gate("x".into())), "Gate");
        assert_eq!(
            key(Update::Sample(world_view::plots::Signal::EkfSpeed, 1.0)),
            "Sample.EkfSpeed"
        );
        assert_eq!(
            key(Update::Log(world_view::feed::Level::Warn, "x".into())),
            "Log"
        );
        assert_eq!(key(Update::Ghost(None)), "Ghost");
    }

    #[test]
    fn a_virtual_cars_picture_becomes_a_320_px_jpeg() {
        // 640 x 360 rgb8, with 8 bytes of padding on each row.
        let (w, h, step) = (640u32, 360u32, 640 * 3 + 8);
        let data: Vec<u8> = (0..h)
            .flat_map(|_| (0..step).map(|i| if i < 640 * 3 { (i % 3 * 100) as u8 } else { 0 }))
            .collect();
        let (jpeg, pw, ph) = preview("rgb8", w, h, step, &data).expect("a preview");
        assert_eq!((pw, ph), (320, 180));
        assert_eq!(&jpeg[..2], &[0xFF, 0xD8]);
        assert!(jpeg.len() < 30_000, "{} bytes", jpeg.len());
        assert!(matches!(
            preview("mono16", w, h, step, &data),
            Err(PreviewError::Encoding(_))
        ));
        assert_eq!(
            preview("bgr8", w, h, step, &data[..100]),
            Err(PreviewError::Size)
        );
        // A small picture isn't made bigger.
        let (_, pw, _) = preview("bgr8", 160, 90, 480, &vec![0; 480 * 90]).expect("small");
        assert_eq!(pw, 160);
    }
}
