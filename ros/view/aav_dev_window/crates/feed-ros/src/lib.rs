//! ROS messages to world-view's [`Update`]: the developer window's news, shared with
//! `aav_web` (the screens in the browser, step 4). rclrs, no Bevy, no window. It only ever
//! subscribes: no publisher, no client, no service, whatever the caller.
//!
//! [`subscribe`] makes every subscription below on a node it is given, each message into a
//! [`Sink`]. The topic names are `config/dev_window.yaml`'s ([`Topics::builtin`]).
//!
//! | Topics (`config/dev_window.yaml`) | Update |
//! |---|---|
//! | `cubes`, `road` (PointCloud2, base_link), placed with `local_odom` at their stamp | `Cubes`, `Road` (only [`Which::All`]) |
//! | `local_odom`, `global_odom` (Odometry) | `CarInOdom`, `CarInMap`, `Sample(EkfSpeed)` |
//! | `picture` (Image) | `Picture`, through a newest-only slot (only [`Which::All`]) |
//! | `camera` (Image, a slot too), `detections` (Detection2DArray) | `Camera`, `Seen` (only [`Which::All`] with a `camera` slot: never beside a real car) |
//! | `virtual_things` (Things) | `VirtualThings` (only [`Which::All`]) |
//! | `map`, `costmap`, `local_costmap` (OccupancyGrid) | `Map`, `Costmap`, `LocalCostmap` (only [`Which::All`]) |
//! | `ndt_pose`, `ndt_status`, `log` (/rosout), `plan`, `road_ahead`, `things`, `route` | `NdtPose`, `Ndt`, `Log`, `Plan`, `RoadAhead`, `Things`, `Route` |
//! | `ghost`, `keep_out` (Marker), `stop_box` (PolygonStamped), `stop_state` | `Ghost`, `KeepOut`, `StopBox`, `StopAction` |
//! | `source`, `status`, `gate`, `watchdog`, `driving` | `Origin`, `Vehicle`, `Gate`, `Watchdog`, `Driving` |
//! | `trace`, `plan_ahead`, `stop_point`, `ahead` (base_link) | `Trace`, `PlanAhead`, `StopPoint`, `Ahead` |
//! | `tf`, `imu`, `gps`, `wheels`, `wheel_odom`, `amcl`, `amcl_particles`, `health`, `voxels_status`, `track_status` | `Debug(...)`: the pages' rows |
//! | `truth` (Ravensim's) | `Debug(Pose Truth)` (only [`Which::All`]: `aav_web`'s watch-only plan has no truth) |
//! | `cmd_vel`, `steering`, `watchdog_lock`, `sensor_mux`, `behaviour`, `diagnostics`, `radar_points`, `radar_clusters`, `tf_static` | `Sample`, `State`, `Diagnostics`, `RadarPoints`, `RadarClusters`, `StaticFrames` |
//!
//! Two sets ([`Which`]): the developer window's (`All`), and the wire's (`Wire`: `aav_web`'s
//! `update` frame, R11), which leaves out the cubes, the road, the picture, the three grids
//! and the truth: the `voxels`, `lidar` and `camera` frames carry what the browser needs of
//! them, and the map streams as chunks.
//!
//! Two QoS rules ([`Rules`]): the developer window's own (`Own`, as before), and a
//! watch-only one (`WatchOnly`: every subscription best-effort, the latched ones reliable
//! only when the caller says so: a virtual car; never on the real car, 42).

use std::{
    any::Any,
    sync::{Arc, Mutex, PoisonError},
    time::{Duration, Instant},
};

use cloud_view::{CloudError, Datatype};
use debug_core::{
    cloud::{CloudView, Field},
    cubes::{CubeScan, Metres},
    frames::{frame_name, Stamp, StaticFrames},
    localization_health::Verdict,
    ndt::NdtStatus,
    poses::PoseBuffer,
    scan::ScanError,
    state::{Localizer, Source, Update as DebugUpdate},
    track::TrackStatus,
    voxels::{self, VoxelSettings, VoxelStatus},
    words,
};
use hud_core::{
    ahead::{StopMark, Summary},
    origin::{Announcement, Entry, Origin, ANNOUNCEMENT_DEPTH},
    picture::Picture,
    things::Thing,
    units::{Fraction, MetresPerSecond, Radians},
    vehicle::{Faults, Mode, VehicleStatus},
};
use map_core::{
    geom::{Point, Pose, Quaternion},
    grid::{Grid, GridInfo},
};
use nav_core::{
    marker::{self, MarkerParts},
    zone::ZoneAction,
};
use rclrs::{IntoPrimitiveOptions as _, Node, QoSProfile, RclrsError};
use ros_env::aav_interfaces::msg::{
    ActuatorState, DataSource, RoadAhead as RoadAheadMsg, SourceCheck, Things,
    VehicleStatus as VehicleStatusMsg, WheelSpeeds,
};
use ros_env::builtin_interfaces::msg::Time;
use ros_env::diagnostic_msgs::msg::{DiagnosticArray, DiagnosticStatus};
use ros_env::geometry_msgs::msg::{
    PolygonStamped, Pose as PoseMsg, PoseStamped, PoseWithCovarianceStamped, TwistStamped,
};
use ros_env::nav2_msgs::msg::{CollisionMonitorState, ParticleCloud};
use ros_env::nav_msgs::msg::{OccupancyGrid, Odometry, Path};
use ros_env::rcl_interfaces::msg::Log;
use ros_env::sensor_msgs::msg::{Image, Imu, NavSatFix, PointCloud2};
use ros_env::std_msgs::msg::{Bool, String as StringMsg};
use ros_env::tf2_msgs::msg::TFMessage;
use ros_env::vision_msgs::msg::Detection2DArray;
use ros_env::visualization_msgs::msg::Marker;
use serde::Deserialize;
use world_view::{
    car_frames::StaticTransform,
    diagnostics::{DiagLevel, Status},
    events::{self, Channel},
    feed::{Level, RoadAhead, Update},
    lens::SeenBox,
    plots::Signal,
    radar,
};

/// The frame the cubes are made in.
const BASE: &str = "base_link";
/// The most cubes kept from one cloud: the nearest stay.
const MAX_CUBES: usize = 100_000;
/// One cube's edge, metres: `aav_voxels_py`' size.
const CUBE_SIZE: f64 = 0.25;
/// The most a fast sensor's row is sent a second: a row needs only its freshness and its
/// newest words, and the IMU's 200 Hz would crowd the window's queue.
const ROW_GAP: Duration = Duration::from_millis(100);
/// The most a plotted topic is sent a second: 20 points a second draws a smooth line.
const PLOT_GAP: Duration = Duration::from_millis(50);

/// Every topic's name (`config/dev_window.yaml`): the developer window's writes too
/// (`goal`, `estop`, `cancel_goal`, `screen_alive`), which only it makes.
#[derive(Debug, Deserialize)]
#[expect(
    missing_docs,
    reason = "each field is the topic of the same name in dev_window.yaml"
)]
pub struct Topics {
    pub cubes: String,
    pub road: String,
    pub local_odom: String,
    pub global_odom: String,
    pub picture: String,
    pub camera: String,
    pub detections: String,
    pub ndt_pose: String,
    pub ndt_status: String,
    pub log: String,
    pub plan: String,
    pub map: String,
    pub costmap: String,
    pub source: String,
    pub status: String,
    pub gate: String,
    pub watchdog: String,
    pub driving: String,
    pub goal: String,
    pub estop: String,
    pub cancel_goal: String,
    pub screen_alive: String,
    pub trace: String,
    pub plan_ahead: String,
    pub stop_point: String,
    pub ahead: String,
    pub road_ahead: String,
    pub things: String,
    pub virtual_things: String,
    pub route: String,
    pub local_costmap: String,
    pub ghost: String,
    pub keep_out: String,
    pub stop_box: String,
    pub stop_state: String,
    pub tf: String,
    pub imu: String,
    pub gps: String,
    pub wheels: String,
    pub wheel_odom: String,
    pub truth: String,
    pub amcl: String,
    pub amcl_particles: String,
    pub health: String,
    pub voxels_status: String,
    pub track_status: String,
    pub cmd_vel: String,
    pub steering: String,
    pub watchdog_lock: String,
    pub sensor_mux: String,
    pub behaviour: String,
    pub diagnostics: String,
    pub radar_points: String,
    pub radar_clusters: String,
    pub tf_static: String,
}

impl Topics {
    /// The names built in: `config/dev_window.yaml`, the only place they live.
    ///
    /// # Errors
    ///
    /// The file doesn't read (a test checks it does).
    pub fn builtin() -> Result<Self, String> {
        serde_saphyr::from_str(include_str!("../../../config/dev_window.yaml"))
            .map_err(|e| format!("config/dev_window.yaml: {e}"))
    }
}

/// Which subscriptions to make.
#[derive(Clone)]
pub enum Which {
    /// The developer window's: every topic, the picture into this newest-only slot.
    All {
        /// The scene's newest picture: a slow window gets the newest, not a backlog.
        picture: Arc<Mutex<Option<Picture>>>,
        /// What the camera sees, newest only, and its boxes: `None` leaves both unread
        /// (beside a real car, whose network a picture stream would fill).
        camera: Option<Arc<Mutex<Option<Picture>>>>,
    },
    /// `aav_web`'s `update` frame: no cubes, road, picture, grids or truth (R11).
    Wire,
}

/// How each subscription is made.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Rules {
    /// The developer window's own QoS, as before: reliable where it was.
    Own,
    /// Watch only: every subscription best-effort; the latched ones transient-local, and
    /// reliable only with `reliable_latched` (a virtual car's, never the real car's).
    WatchOnly {
        /// The latched topics reliable (a virtual car).
        reliable_latched: bool,
    },
}

/// The kinds of subscription, each with its QoS by [`Rules`].
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Class {
    /// The newest only (reliable for the window).
    Newest,
    /// Latched: transient-local, one kept.
    Latched,
    /// A sensor stream: best-effort.
    Sensor,
    /// Reliable, the default depth (NDT's and AMCL's poses).
    Reliable,
    /// A busy stream read whole (`/rosout`, `/tf`, `/diagnostics`): 100 kept.
    Busy,
    /// `/tf_static`: latched, one from each sender.
    Static,
    /// `/system/source`: latched, one from each announcer.
    Announcements,
}

impl Rules {
    fn qos(self, class: Class) -> QoSProfile {
        let base = QoSProfile::topics_default();
        match (self, class) {
            (Self::Own, Class::Newest) => base.reliable().keep_last(1),
            (Self::Own, Class::Latched) => base.reliable().transient_local().keep_last(1),
            (Self::Own, Class::Sensor) => QoSProfile::sensor_data_default(),
            (Self::Own, Class::Reliable) => base.reliable(),
            (Self::Own, Class::Busy) => base.reliable().keep_last(100),
            (Self::Own, Class::Static) => base.reliable().transient_local().keep_last(100),
            (Self::Own, Class::Announcements) => base
                .reliable()
                .transient_local()
                .keep_last(ANNOUNCEMENT_DEPTH),
            (
                Self::WatchOnly { reliable_latched },
                Class::Latched | Class::Static | Class::Announcements,
            ) => {
                let depth = match class {
                    Class::Static => 100,
                    Class::Announcements => ANNOUNCEMENT_DEPTH,
                    _ => 1,
                };
                let latched = base.transient_local().keep_last(depth);
                if reliable_latched {
                    latched.reliable()
                } else {
                    latched.best_effort()
                }
            }
            (Self::WatchOnly { .. }, Class::Busy) => base.best_effort().keep_last(100),
            (Self::WatchOnly { .. }, _) => base.best_effort().keep_last(1),
        }
    }
}

/// Where each [`Update`] goes: the window's queue, or `aav_web`'s hub.
pub type Sink = Arc<dyn Fn(Update) + Send + Sync>;

/// The subscriptions made; dropped, they go.
pub struct Kept(Vec<Box<dyn Any + Send + Sync>>);

impl Kept {
    /// How many subscriptions are held.
    #[must_use]
    pub fn len(&self) -> usize {
        self.0.len()
    }

    /// Whether none is.
    #[must_use]
    pub fn is_empty(&self) -> bool {
        self.0.is_empty()
    }
}

/// Lets one message through each `gap`: the rest are dropped.
struct Throttle {
    gap: Duration,
    last: Mutex<Option<Instant>>,
}

impl Throttle {
    fn new(gap: Duration) -> Self {
        Self {
            gap,
            last: Mutex::new(None),
        }
    }

    /// Whether this message goes on.
    fn due(&self) -> bool {
        let now = Instant::now();
        let mut last = self.last.lock().unwrap_or_else(PoisonError::into_inner);
        if last.is_some_and(|t| now.saturating_duration_since(t) < self.gap) {
            return false;
        }
        *last = Some(now);
        true
    }
}

/// A row of the SENSORS page.
fn heard(source: Source, detail: String) -> Update {
    Update::Debug(DebugUpdate::Heard { source, detail })
}

/// A localizer's pose, in the frame its message says (the debug state checks it).
fn estimate(who: Localizer, frame: &str, p: &PoseMsg) -> Update {
    Update::Debug(DebugUpdate::Pose {
        who,
        pose: pose(p),
        frame: frame.to_owned(),
        speed: None,
    })
}

/// A DiagnosticStatus's key-value pairs, as debug-core reads them.
fn values(m: &DiagnosticStatus) -> impl Iterator<Item = (&str, &str)> {
    m.values
        .iter()
        .map(|kv| (kv.key.as_str(), kv.value.as_str()))
}

/// A Marker as the view's line on the ground; `None` when it is deleted or not drawn.
fn marker_outline(m: &Marker) -> Option<marker::Outline> {
    let points: Vec<(f64, f64)> = m.points.iter().map(|p| (p.x, p.y)).collect();
    marker::outline(&MarkerParts {
        frame_id: &m.header.frame_id,
        shape: marker::Shape::from_code(m.type_),
        action: marker::Action::from_code(m.action),
        pose: pose(&m.pose),
        scale: (m.scale.x, m.scale.y),
        points: &points,
        rgb: [m.color.r, m.color.g, m.color.b],
    })
}

/// A radar point: x and y in its cloud's frame, and its cluster number if the cloud has them.
type RadarPoint = ([f64; 2], Option<u32>);

/// A radar cloud's x and y (its own frame), with each point's `cluster` number if it has
/// one (`aav_radar_clusters`' cloud does).
fn radar_xy(m: &PointCloud2) -> Result<Vec<RadarPoint>, CloudError> {
    let cloud = view(m);
    let x = cloud.column("x", &Datatype::FLOATS)?;
    let y = cloud.column("y", &Datatype::FLOATS)?;
    let cluster = cloud.optional_column("cluster", &Datatype::ALL)?;
    Ok(cloud
        .points()?
        .map(|p| {
            let id = cluster.as_ref().map(|c| c.read(p) as u32);
            ([x.read(p), y.read(p)], id)
        })
        .collect())
}

/// A DiagnosticStatus as the DIAGNOSTICS tab keeps it.
fn status(m: &DiagnosticStatus) -> Status {
    Status {
        name: m.name.clone(),
        hardware_id: m.hardware_id.clone(),
        level: DiagLevel::from_ros(m.level),
        message: m.message.clone(),
        values: values(m)
            .map(|(k, v)| (k.to_owned(), v.to_owned()))
            .collect(),
    }
}

/// A Path's points, as they are (base_link for the trajectory line's two).
fn path_points(m: &Path) -> Vec<(f64, f64)> {
    m.poses
        .iter()
        .map(|p| (p.pose.position.x, p.pose.position.y))
        .collect()
}

/// The things in a message.
fn things(m: &Things) -> Vec<Thing> {
    m.things
        .iter()
        .map(|t| Thing {
            id: t.id,
            name: t.kind.clone(),
            x: f64::from(t.x),
            y: f64::from(t.y),
            vx: f64::from(t.vx),
            vy: f64::from(t.vy),
            length: f64::from(t.length),
            width: f64::from(t.width),
            height: f64::from(t.height),
            coasting: t.coasting,
        })
        .collect()
}

/// The detector's boxes, each by its surest name.
fn seen(m: &Detection2DArray) -> Vec<SeenBox> {
    m.detections
        .iter()
        .filter_map(|d| {
            let best = d
                .results
                .iter()
                .map(|r| &r.hypothesis)
                .max_by(|a, b| a.score.total_cmp(&b.score))?;
            Some(SeenBox {
                label: best.class_id.clone(),
                score: best.score,
                centre: [d.bbox.center.position.x, d.bbox.center.position.y],
                size: [d.bbox.size_x, d.bbox.size_y],
            })
        })
        .collect()
}

fn stamp(t: &Time) -> Stamp {
    Stamp::new(t.sec, t.nanosec)
}

/// A ROS pose on the plane.
#[must_use]
pub fn pose(p: &PoseMsg) -> Pose {
    let q = &p.orientation;
    Pose::from_ros(
        p.position.x,
        p.position.y,
        Quaternion {
            x: q.x,
            y: q.y,
            z: q.z,
            w: q.w,
        },
    )
}

fn view(m: &PointCloud2) -> CloudView<'_> {
    CloudView {
        fields: m
            .fields
            .iter()
            .map(|f| Field {
                name: &f.name,
                offset: f.offset,
                datatype: f.datatype,
                count: f.count,
            })
            .collect(),
        width: m.width,
        height: m.height,
        point_step: m.point_step,
        row_step: m.row_step,
        is_bigendian: m.is_bigendian,
        data: &m.data,
    }
}

fn grid(m: &OccupancyGrid) -> Result<Grid, String> {
    let info = GridInfo {
        width: m.info.width,
        height: m.info.height,
        resolution: f64::from(m.info.resolution),
        origin: pose(&m.info.origin),
    };
    Grid::new(info, m.header.frame_id.clone(), m.data.clone()).map_err(|e| e.to_string())
}

fn vehicle(m: &VehicleStatusMsg) -> VehicleStatus {
    VehicleStatus {
        mode: Mode::from(m.mode),
        armed: m.armed,
        estop_active: m.estop_active,
        speed: MetresPerSecond(m.speed),
        steering_angle: Radians(m.steering_angle),
        throttle: Fraction::new(m.throttle),
        brake: Fraction::new(m.brake),
        faults: Faults(m.faults),
    }
}

fn announcement(m: &DataSource) -> Announcement {
    Announcement {
        announcer: m.announcer.clone(),
        entries: m
            .sensors
            .iter()
            .map(|e| Entry {
                name: e.name.clone(),
                topic: e.topic.clone(),
                origin: Origin::from(e.source),
            })
            .collect(),
    }
}

/// Moves a cube cloud into odom, with the local EKF's pose at its stamp.
fn place(m: &PointCloud2, poses: &PoseBuffer) -> Result<CubeScan, ScanError> {
    let settings = VoxelSettings {
        size: Metres(CUBE_SIZE),
        max_cubes: MAX_CUBES,
    };
    voxels::place(
        &view(m),
        &m.header.frame_id,
        stamp(&m.header.stamp),
        BASE,
        &StaticFrames::default(),
        poses,
        settings,
    )
}

/// The cubes that wait for the pose at their stamp, one newest cloud of each kind.
#[derive(Default)]
struct Waiting {
    cubes: Option<PointCloud2>,
    road: Option<PointCloud2>,
}

/// One cloud into an update, or back to wait for its pose. Other problems reach the console.
fn try_place(
    cloud: PointCloud2,
    poses: &PoseBuffer,
    wrap: fn(CubeScan) -> Update,
    sink: &Sink,
) -> Option<PointCloud2> {
    match place(&cloud, poses) {
        Ok(scan) => {
            sink(wrap(scan));
            None
        }
        Err(e) if e.is_too_new() => Some(cloud),
        Err(e) => {
            sink(Update::Log(Level::Warn, format!("cubes not placed: {e}")));
            None
        }
    }
}

/// What the Orin's Eyes page draws (`aav_web`): the car's pose, the detector's boxes, the
/// things (real and virtual), the ghost, the radar and the console. The cameras and the
/// lidar are the page's own: it thins them.
///
/// # Errors
///
/// rclrs refused a subscription.
pub fn subscribe_eyes(
    node: &Node,
    topics: &Topics,
    rules: Rules,
    sink: &Sink,
) -> Result<Kept, RclrsError> {
    let mut kept: Vec<Box<dyn Any + Send + Sync>> = Vec::new();
    let q = |class: Class| rules.qos(class);
    for (topic, wrap) in [
        (&topics.local_odom, Update::CarInOdom as fn(Pose) -> Update),
        (&topics.global_odom, Update::CarInMap),
    ] {
        let s = Arc::clone(sink);
        kept.push(Box::new(node.create_subscription(
            topic.as_str().qos(q(Class::Newest)),
            move |m: Odometry| s(wrap(pose(&m.pose.pose))),
        )?));
    }
    let s = Arc::clone(sink);
    kept.push(Box::new(node.create_subscription(
        topics.detections.as_str().qos(q(Class::Newest)),
        move |m: Detection2DArray| s(Update::Seen(seen(&m))),
    )?));
    for (topic, wrap) in [
        (&topics.things, Update::Things as fn(Vec<Thing>) -> Update),
        (&topics.virtual_things, Update::VirtualThings),
    ] {
        let s = Arc::clone(sink);
        kept.push(Box::new(node.create_subscription(
            topic.as_str().qos(q(Class::Newest)),
            move |m: Things| s(wrap(things(&m))),
        )?));
    }
    let s = Arc::clone(sink);
    kept.push(Box::new(node.create_subscription(
        topics.ghost.as_str().qos(q(Class::Newest)),
        move |m: Marker| s(Update::Ghost(marker_outline(&m))),
    )?));
    // No radar on this car: nothing to draw.
    if let Ok(mount) = radar::mount() {
        let s = Arc::clone(sink);
        kept.push(Box::new(node.create_subscription(
            topics.radar_points.as_str().qos(q(Class::Newest)),
            move |m: PointCloud2| {
                if let Ok(read) = radar_xy(&m) {
                    let xy: Vec<_> = read.into_iter().map(|(p, _)| p).collect();
                    let mount = mount.for_frame(&m.header.frame_id);
                    s(Update::RadarPoints(radar::points(mount, &xy)));
                }
            },
        )?));
    }
    let s = Arc::clone(sink);
    kept.push(Box::new(node.create_subscription(
        topics.log.as_str().qos(q(Class::Busy)),
        move |m: Log| {
            s(Update::Log(
                Level::from_ros(m.level),
                format!("[{}] {}", m.name, m.msg),
            ));
        },
    )?));
    Ok(Kept(kept))
}

/// Every subscription [`Which`] asks for on `node`, each message into `sink`, with the QoS
/// `rules` give. Subscriptions only: nothing is published, called or served.
///
/// # Errors
///
/// rclrs refused a subscription.
#[expect(clippy::too_many_lines)]
pub fn subscribe(
    node: &Node,
    topics: &Topics,
    rules: Rules,
    which: &Which,
    sink: &Sink,
) -> Result<Kept, RclrsError> {
    let mut kept: Vec<Box<dyn Any + Send + Sync>> = Vec::new();
    let all = matches!(which, Which::All { .. });
    let q = |class: Class| rules.qos(class);
    let poses = Arc::new(Mutex::new(PoseBuffer::new(Duration::from_secs(5))));
    let waiting = Arc::new(Mutex::new(Waiting::default()));

    kept.push(Box::new(node.create_subscription(
        topics.local_odom.as_str().qos(q(Class::Sensor)),
        {
            let (sink, poses, waiting) =
                (Arc::clone(sink), Arc::clone(&poses), Arc::clone(&waiting));
            let plot = Throttle::new(PLOT_GAP);
            move |m: Odometry| {
                if plot.due() {
                    sink(Update::Sample(Signal::EkfSpeed, m.twist.twist.linear.x));
                }
                let p = pose(&m.pose.pose);
                let mut buffer = poses.lock().unwrap_or_else(PoisonError::into_inner);
                buffer.push(stamp(&m.header.stamp), p);
                sink(Update::CarInOdom(p));
                if !all {
                    return;
                }
                let mut waiting = waiting.lock().unwrap_or_else(PoisonError::into_inner);
                if let Some(cloud) = waiting.cubes.take() {
                    waiting.cubes = try_place(cloud, &buffer, Update::Cubes, &sink);
                }
                if let Some(cloud) = waiting.road.take() {
                    waiting.road = try_place(cloud, &buffer, Update::Road, &sink);
                }
            }
        },
    )?));
    if let Which::All { picture, camera } = which {
        kept.push(Box::new(node.create_subscription(
            topics.cubes.as_str().qos(q(Class::Newest)),
            {
                let (sink, poses, waiting) =
                    (Arc::clone(sink), Arc::clone(&poses), Arc::clone(&waiting));
                move |m: PointCloud2| {
                    let buffer = poses.lock().unwrap_or_else(PoisonError::into_inner);
                    let left = try_place(m, &buffer, Update::Cubes, &sink);
                    waiting.lock().unwrap_or_else(PoisonError::into_inner).cubes = left;
                }
            },
        )?));
        kept.push(Box::new(node.create_subscription(
            topics.road.as_str().qos(q(Class::Newest)),
            {
                let (sink, poses, waiting) =
                    (Arc::clone(sink), Arc::clone(&poses), Arc::clone(&waiting));
                move |m: PointCloud2| {
                    let buffer = poses.lock().unwrap_or_else(PoisonError::into_inner);
                    let left = try_place(m, &buffer, Update::Road, &sink);
                    waiting.lock().unwrap_or_else(PoisonError::into_inner).road = left;
                }
            },
        )?));
        for (topic, what, slot) in [
            (&topics.picture, "the picture", Some(picture)),
            (&topics.camera, "the camera", camera.as_ref()),
        ] {
            let Some(slot) = slot else { continue };
            kept.push(Box::new(node.create_subscription(
                topic.as_str().qos(q(Class::Sensor)),
                {
                    let (sink, slot) = (Arc::clone(sink), Arc::clone(slot));
                    move |m: Box<Image>| match Picture::from_image(
                        &m.encoding,
                        m.width,
                        m.height,
                        m.step,
                        &m.data,
                    ) {
                        Ok(p) => *slot.lock().unwrap_or_else(PoisonError::into_inner) = Some(p),
                        Err(e) => sink(Update::Log(Level::Warn, format!("{what}: {e}"))),
                    }
                },
            )?));
        }
        if camera.is_some() {
            kept.push(Box::new(node.create_subscription(
                topics.detections.as_str().qos(q(Class::Newest)),
                {
                    let sink = Arc::clone(sink);
                    move |m: Detection2DArray| sink(Update::Seen(seen(&m)))
                },
            )?));
        }
        // The map is latched; our global costmap is sent again each second, volatile: a
        // latched reader never heard it (20 Dec: RUN ALL's lot showed no fence). A volatile
        // reader hears a latched sender too.
        for (topic, wrap, what, class) in [
            (
                &topics.map,
                Update::Map as fn(Grid) -> Update,
                "the map",
                Class::Latched,
            ),
            (
                &topics.costmap,
                Update::Costmap,
                "the costmap",
                Class::Newest,
            ),
        ] {
            let sink = Arc::clone(sink);
            kept.push(Box::new(node.create_subscription(
                topic.as_str().qos(q(class)),
                move |m: Box<OccupancyGrid>| match grid(&m) {
                    Ok(g) => sink(wrap(g)),
                    Err(e) => sink(Update::Log(Level::Warn, format!("{what}: {e}"))),
                },
            )?));
        }
        let s = Arc::clone(sink);
        kept.push(Box::new(node.create_subscription(
            topics.local_costmap.as_str().qos(q(Class::Newest)),
            move |m: Box<OccupancyGrid>| match grid(&m) {
                Ok(g) => s(Update::LocalCostmap(g)),
                Err(e) => s(Update::Log(Level::Warn, format!("the local costmap: {e}"))),
            },
        )?));
        let (s, throttle) = (Arc::clone(sink), Throttle::new(ROW_GAP));
        kept.push(Box::new(node.create_subscription(
            topics.truth.as_str().qos(q(Class::Sensor)),
            move |m: Odometry| {
                if throttle.due() {
                    s(estimate(Localizer::Truth, &m.header.frame_id, &m.pose.pose));
                }
            },
        )?));
    }
    let s = Arc::clone(sink);
    kept.push(Box::new(node.create_subscription(
        topics.global_odom.as_str().qos(q(Class::Sensor)),
        move |m: Odometry| s(Update::CarInMap(pose(&m.pose.pose))),
    )?));
    let s = Arc::clone(sink);
    kept.push(Box::new(node.create_subscription(
        topics.ndt_pose.as_str().qos(q(Class::Reliable)),
        move |m: PoseWithCovarianceStamped| s(Update::NdtPose(pose(&m.pose.pose))),
    )?));
    let s = Arc::clone(sink);
    kept.push(Box::new(node.create_subscription(
        topics.ndt_status.as_str().qos(q(Class::Sensor)),
        move |m: DiagnosticStatus| {
            s(Update::Ndt(NdtStatus::from_message(
                m.level,
                &m.message,
                values(&m),
            )));
        },
    )?));
    let s = Arc::clone(sink);
    kept.push(Box::new(node.create_subscription(
        topics.log.as_str().qos(q(Class::Busy)),
        move |m: Log| {
            s(Update::Log(
                Level::from_ros(m.level),
                format!("[{}] {}", m.name, m.msg),
            ));
        },
    )?));
    for (topic, class, wrap) in [
        (
            &topics.plan,
            Class::Newest,
            Update::Plan as fn(Vec<Point>) -> Update,
        ),
        (&topics.route, Class::Latched, Update::Route),
    ] {
        let s = Arc::clone(sink);
        kept.push(Box::new(node.create_subscription(
            topic.as_str().qos(q(class)),
            move |m: Path| {
                let points = m
                    .poses
                    .iter()
                    .map(|p| Point::new(p.pose.position.x, p.pose.position.y))
                    .collect();
                s(wrap(points));
            },
        )?));
    }
    let s = Arc::clone(sink);
    kept.push(Box::new(node.create_subscription(
        topics.road_ahead.as_str().qos(q(Class::Newest)),
        move |m: RoadAheadMsg| {
            let points: Vec<_> =
                m.x.iter()
                    .zip(&m.y)
                    .zip(&m.heading)
                    .zip(&m.speed_limit)
                    .map(|(((&x, &y), &heading), &limit)| {
                        (
                            f64::from(x),
                            f64::from(y),
                            f64::from(heading),
                            f64::from(limit),
                        )
                    })
                    .collect();
            let stops: Vec<_> = m
                .stops
                .iter()
                .map(|s| (f64::from(s.along), s.reason.clone()))
                .collect();
            let road =
                RoadAhead::from_parts(&points, f64::from(m.spacing), f64::from(m.end), &stops);
            s(Update::RoadAhead(road));
        },
    )?));
    let s = Arc::clone(sink);
    kept.push(Box::new(node.create_subscription(
        topics.things.as_str().qos(q(Class::Newest)),
        move |m: Things| s(Update::Things(things(&m))),
    )?));
    if all {
        let s = Arc::clone(sink);
        kept.push(Box::new(node.create_subscription(
            topics.virtual_things.as_str().qos(q(Class::Newest)),
            move |m: Things| s(Update::VirtualThings(things(&m))),
        )?));
    }
    for (topic, class, wrap) in [
        (
            &topics.ghost,
            Class::Newest,
            Update::Ghost as fn(Option<marker::Outline>) -> Update,
        ),
        (&topics.keep_out, Class::Latched, Update::KeepOut),
    ] {
        let s = Arc::clone(sink);
        kept.push(Box::new(node.create_subscription(
            topic.as_str().qos(q(class)),
            move |m: Marker| s(wrap(marker_outline(&m))),
        )?));
    }
    let s = Arc::clone(sink);
    kept.push(Box::new(node.create_subscription(
        topics.stop_box.as_str().qos(q(Class::Newest)),
        move |m: PolygonStamped| {
            let corners = m
                .polygon
                .points
                .iter()
                .map(|p| (f64::from(p.x), f64::from(p.y)))
                .collect();
            s(Update::StopBox(m.header.frame_id, corners));
        },
    )?));
    let s = Arc::clone(sink);
    kept.push(Box::new(node.create_subscription(
        topics.stop_state.as_str().qos(q(Class::Newest)),
        move |m: CollisionMonitorState| s(Update::StopAction(ZoneAction::from_code(m.action_type))),
    )?));
    let s = Arc::clone(sink);
    kept.push(Box::new(node.create_subscription(
        topics.source.as_str().qos(q(Class::Announcements)),
        move |m: DataSource| s(Update::Origin(announcement(&m))),
    )?));
    let s = Arc::clone(sink);
    kept.push(Box::new(node.create_subscription(
        topics.status.as_str().qos(q(Class::Sensor)),
        move |m: VehicleStatusMsg| s(Update::Vehicle(vehicle(&m))),
    )?));
    for (topic, wrap) in [
        (&topics.gate, Update::Gate as fn(String) -> Update),
        (&topics.watchdog, Update::Watchdog),
    ] {
        let s = Arc::clone(sink);
        kept.push(Box::new(node.create_subscription(
            topic.as_str().qos(q(Class::Sensor)),
            move |m: StringMsg| s(wrap(m.data)),
        )?));
    }
    let s = Arc::clone(sink);
    kept.push(Box::new(node.create_subscription(
        topics.driving.as_str().qos(q(Class::Sensor)),
        move |m: DiagnosticStatus| s(Update::Driving(m.message)),
    )?));
    // The trajectory line: all four in base_link, 10 Hz (aav_ego's ego and look_ahead).
    for (topic, wrap) in [
        (
            &topics.trace,
            Update::Trace as fn(Vec<(f64, f64)>) -> Update,
        ),
        (&topics.plan_ahead, Update::PlanAhead),
    ] {
        let s = Arc::clone(sink);
        kept.push(Box::new(node.create_subscription(
            topic.as_str().qos(q(Class::Newest)),
            move |m: Path| s(wrap(path_points(&m))),
        )?));
    }
    let s = Arc::clone(sink);
    kept.push(Box::new(node.create_subscription(
        topics.stop_point.as_str().qos(q(Class::Newest)),
        move |m: PoseStamped| {
            let p = pose(&m.pose);
            s(Update::StopPoint(StopMark {
                x: p.position.x,
                y: p.position.y,
                yaw: p.yaw,
            }));
        },
    )?));
    let s = Arc::clone(sink);
    kept.push(Box::new(node.create_subscription(
        topics.ahead.as_str().qos(q(Class::Newest)),
        move |m: DiagnosticStatus| {
            s(Update::Ahead(Summary::from_status(
                m.level,
                &m.message,
                values(&m),
            )));
        },
    )?));

    // The world view's pages (wrap-up step 4): what the debug screen read. Listened to only.
    let (s, throttle) = (Arc::clone(sink), Throttle::new(ROW_GAP));
    kept.push(Box::new(node.create_subscription(
        topics.tf.as_str().qos(q(Class::Busy)),
        move |m: TFMessage| {
            let found = m.transforms.iter().find(|t| {
                frame_name(&t.header.frame_id) == "map" && frame_name(&t.child_frame_id) == "odom"
            });
            if let Some(t) = found.filter(|_| throttle.due()) {
                let (at, r) = (&t.transform.translation, &t.transform.rotation);
                let q = Quaternion {
                    x: r.x,
                    y: r.y,
                    z: r.z,
                    w: r.w,
                };
                let odom_in_map = Pose::from_ros(at.x, at.y, q);
                s(Update::Debug(DebugUpdate::MapToOdom(odom_in_map)));
            }
        },
    )?));
    let (s, throttle) = (Arc::clone(sink), Throttle::new(ROW_GAP));
    kept.push(Box::new(node.create_subscription(
        topics.imu.as_str().qos(q(Class::Sensor)),
        move |m: Imu| {
            if throttle.due() {
                s(heard(Source::Imu, words::imu(m.angular_velocity.z)));
            }
        },
    )?));
    let s = Arc::clone(sink);
    kept.push(Box::new(node.create_subscription(
        topics.gps.as_str().qos(q(Class::Sensor)),
        move |m: NavSatFix| {
            let c = &m.position_covariance;
            s(heard(Source::Gps, words::gps(m.status.status, c[0], c[4])));
        },
    )?));
    let (s, throttle) = (Arc::clone(sink), Throttle::new(ROW_GAP));
    kept.push(Box::new(node.create_subscription(
        topics.wheels.as_str().qos(q(Class::Sensor)),
        move |m: WheelSpeeds| {
            if throttle.due() {
                let speeds = [m.front_left, m.front_right, m.rear_left, m.rear_right];
                s(heard(Source::Wheels, words::wheels(speeds)));
            }
        },
    )?));
    let (s, throttle, plot) = (
        Arc::clone(sink),
        Throttle::new(ROW_GAP),
        Throttle::new(PLOT_GAP),
    );
    kept.push(Box::new(node.create_subscription(
        topics.wheel_odom.as_str().qos(q(Class::Sensor)),
        move |m: Odometry| {
            let v = m.twist.twist.linear.x;
            if plot.due() {
                s(Update::Sample(Signal::WheelSpeed, v));
            }
            if throttle.due() {
                s(heard(Source::WheelOdom, words::speed(v)));
            }
        },
    )?));
    let s = Arc::clone(sink);
    kept.push(Box::new(node.create_subscription(
        topics.amcl.as_str().qos(q(Class::Reliable)),
        move |m: PoseWithCovarianceStamped| {
            s(estimate(Localizer::Amcl, &m.header.frame_id, &m.pose.pose));
        },
    )?));
    let s = Arc::clone(sink);
    kept.push(Box::new(node.create_subscription(
        topics.amcl_particles.as_str().qos(q(Class::Sensor)),
        move |m: ParticleCloud| {
            let poses = m.particles.iter().map(|p| pose(&p.pose)).collect();
            let frame = m.header.frame_id;
            s(Update::Debug(DebugUpdate::Particles { poses, frame }));
        },
    )?));
    let s = Arc::clone(sink);
    kept.push(Box::new(node.create_subscription(
        topics.health.as_str().qos(q(Class::Sensor)),
        move |m: StringMsg| {
            let verdict = Verdict::parse(&m.data);
            s(Update::Debug(DebugUpdate::LocalizationHealth(verdict)));
        },
    )?));
    let s = Arc::clone(sink);
    kept.push(Box::new(node.create_subscription(
        topics.voxels_status.as_str().qos(q(Class::Sensor)),
        move |m: DiagnosticStatus| {
            let status = VoxelStatus::from_message(m.level, &m.message, values(&m));
            s(Update::Debug(DebugUpdate::VoxelsStatus(status)));
        },
    )?));
    let s = Arc::clone(sink);
    kept.push(Box::new(node.create_subscription(
        topics.track_status.as_str().qos(q(Class::Sensor)),
        move |m: DiagnosticStatus| {
            let status = TrackStatus::from_values(&m.message, values(&m));
            s(Update::Debug(DebugUpdate::Track(status)));
        },
    )?));

    // What Foxglove's layouts and `pixi run view` showed (28 Nov). Listened to only.
    let (s, plot) = (Arc::clone(sink), Throttle::new(PLOT_GAP));
    kept.push(Box::new(node.create_subscription(
        topics.cmd_vel.as_str().qos(q(Class::Sensor)),
        move |m: TwistStamped| {
            if plot.due() {
                s(Update::Sample(Signal::CommandSpeed, m.twist.linear.x));
            }
        },
    )?));
    let (s, plot) = (Arc::clone(sink), Throttle::new(PLOT_GAP));
    kept.push(Box::new(node.create_subscription(
        topics.steering.as_str().qos(q(Class::Sensor)),
        move |m: ActuatorState| {
            if plot.due() {
                s(Update::Sample(
                    Signal::SteeringCommand,
                    f64::from(m.command),
                ));
                s(Update::Sample(
                    Signal::SteeringMeasured,
                    f64::from(m.measured),
                ));
            }
        },
    )?));
    let s = Arc::clone(sink);
    kept.push(Box::new(node.create_subscription(
        topics.watchdog_lock.as_str().qos(q(Class::Sensor)),
        move |m: Bool| {
            let (level, words) = events::lock_words(m.data);
            s(Update::State(
                Channel::WatchdogLock,
                level,
                words.to_owned(),
            ));
        },
    )?));
    let s = Arc::clone(sink);
    kept.push(Box::new(node.create_subscription(
        topics.sensor_mux.as_str().qos(q(Class::Sensor)),
        move |m: SourceCheck| {
            let (level, words) = events::sensor_mux_words(m.ok, &m.problems, &m.doubts);
            s(Update::State(Channel::SensorMux, level, words));
        },
    )?));
    let s = Arc::clone(sink);
    kept.push(Box::new(node.create_subscription(
        topics.behaviour.as_str().qos(q(Class::Sensor)),
        move |m: DiagnosticStatus| {
            let value = |key: &str| values(&m).find(|(k, _)| *k == key).map(|(_, v)| v);
            let words = events::behaviour_words(value("state"), value("reason"), &m.message);
            let level = events::diagnostic_level(m.level);
            s(Update::State(Channel::Behaviour, level, words));
        },
    )?));
    let s = Arc::clone(sink);
    kept.push(Box::new(node.create_subscription(
        topics.diagnostics.as_str().qos(q(Class::Busy)),
        move |m: DiagnosticArray| {
            let statuses = m.status.iter().map(status).collect();
            s(Update::Diagnostics(statuses));
        },
    )?));
    let radar_mount = radar::mount().unwrap_or_else(|e| {
        let why = format!("the radar's mount (vehicle.yaml): {e}; drawn at base_link");
        sink(Update::Log(Level::Warn, why));
        radar::Mount::BASE
    });
    let s = Arc::clone(sink);
    kept.push(Box::new(node.create_subscription(
        topics.radar_points.as_str().qos(q(Class::Sensor)),
        move |m: PointCloud2| match radar_xy(&m) {
            Ok(read) => {
                let mount = radar_mount.for_frame(&m.header.frame_id);
                let xy: Vec<_> = read.into_iter().map(|(p, _)| p).collect();
                s(Update::RadarPoints(radar::points(mount, &xy)));
            }
            Err(e) => s(Update::Log(Level::Warn, format!("the radar: {e}"))),
        },
    )?));
    let s = Arc::clone(sink);
    kept.push(Box::new(node.create_subscription(
        topics.radar_clusters.as_str().qos(q(Class::Sensor)),
        move |m: PointCloud2| match radar_xy(&m) {
            Ok(read) => {
                let mount = radar_mount.for_frame(&m.header.frame_id);
                let with_id: Vec<_> = read
                    .into_iter()
                    .map(|(p, id)| (p, id.unwrap_or(0)))
                    .collect();
                s(Update::RadarClusters(radar::clusters(mount, &with_id)));
            }
            Err(e) => s(Update::Log(Level::Warn, format!("the radar clusters: {e}"))),
        },
    )?));
    // Latched, one message from each sender (robot_state_publisher, static publishers).
    let s = Arc::clone(sink);
    kept.push(Box::new(node.create_subscription(
        topics.tf_static.as_str().qos(q(Class::Static)),
        move |m: TFMessage| {
            let transforms: Vec<StaticTransform> = m
                .transforms
                .iter()
                .map(|t| {
                    let (at, r) = (&t.transform.translation, &t.transform.rotation);
                    (
                        t.header.frame_id.clone(),
                        t.child_frame_id.clone(),
                        [at.x, at.y, at.z],
                        Quaternion {
                            x: r.x,
                            y: r.y,
                            z: r.z,
                            w: r.w,
                        },
                    )
                })
                .collect();
            s(Update::StaticFrames(transforms));
        },
    )?));
    Ok(Kept(kept))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_names_are_the_config_files() {
        let topics = Topics::builtin().expect("config/dev_window.yaml reads");
        assert_eq!(topics.log, "/rosout");
        assert_eq!(topics.global_odom, "/localization/odom/global");
    }

    #[test]
    fn it_only_subscribes() {
        // aav_web runs it on other cars' domains: nothing here may write to ROS.
        let file = include_str!("lib.rs");
        let code = file.split("#[cfg(test)]").next().unwrap_or(file);
        for writes in [
            "create_publisher",
            "create_client",
            "create_service",
            "create_action",
        ] {
            assert!(!code.contains(writes), "feed-ros has {writes}");
        }
    }

    #[test]
    fn watch_only_is_best_effort_but_where_a_virtual_car_latches() {
        use rclrs::QoSReliabilityPolicy::{BestEffort, Reliable};
        let classes = [
            Class::Newest,
            Class::Latched,
            Class::Sensor,
            Class::Reliable,
            Class::Busy,
            Class::Static,
            Class::Announcements,
        ];
        let real = Rules::WatchOnly {
            reliable_latched: false,
        };
        for class in classes {
            assert_eq!(real.qos(class).reliability, BestEffort, "{class:?}");
        }
        let virtual_car = Rules::WatchOnly {
            reliable_latched: true,
        };
        for class in classes {
            let wanted = if matches!(class, Class::Latched | Class::Static | Class::Announcements) {
                Reliable
            } else {
                BestEffort
            };
            assert_eq!(virtual_car.qos(class).reliability, wanted, "{class:?}");
        }
    }

    /// Every announcer's latched `/system/source` message is kept, own or watch-only: a
    /// late joiner is handed them all at once.
    #[test]
    fn announcements_keep_one_from_every_announcer() {
        use rclrs::{QoSDurabilityPolicy::TransientLocal, QoSHistoryPolicy::KeepLast};
        for rules in [
            Rules::Own,
            Rules::WatchOnly {
                reliable_latched: false,
            },
            Rules::WatchOnly {
                reliable_latched: true,
            },
        ] {
            let qos = rules.qos(Class::Announcements);
            assert_eq!(qos.durability, TransientLocal, "{rules:?}");
            assert!(
                matches!(qos.history, KeepLast { depth } if depth >= 18),
                "{rules:?}: {:?}",
                qos.history
            );
        }
        assert_eq!(
            Rules::Own.qos(Class::Announcements).reliability,
            rclrs::QoSReliabilityPolicy::Reliable
        );
    }
}
