//! things' node, as a library: the `things` program (`main.rs`) and the lidar group
//! (`aav_lidar_group`, the four lidar and radar nodes in one program) both build it from
//! here, so the two answer the same. The program's own docstring (`main.rs`) says what the
//! node subscribes, publishes and declares.

mod params;

use std::{
    any::Any,
    path::PathBuf,
    time::{Duration, Instant, SystemTime},
};

use anyhow::{Context as _, Result};
use behaviour_core::tf::Buffer;
use car_timer::CarTime;
use ego_core::frames::Transform;
use params::Declarer;
use rclrs::*;
use ros_env::aav_interfaces::msg::{Thing, ThingAhead, Things};
use ros_env::builtin_interfaces::msg::Time;
use ros_env::geometry_msgs::msg::Point as PointMsg;
use ros_env::nav_msgs::msg::{OccupancyGrid, Odometry};
use ros_env::sensor_msgs::msg::{CameraInfo, PointCloud2};
use ros_env::std_msgs::msg::{ColorRGBA, Header};
use ros_env::tf2_msgs::msg::TFMessage;
use ros_env::vision_msgs::msg::{Detection2DArray, ObjectHypothesisWithPose};
use ros_env::visualization_msgs::msg::{Marker, MarkerArray};
use scene_core::Scene;
use things_core::{
    ahead::{ahead, HORIZONS},
    background::{new_only, Background, ChunkBackground},
    camera_people::{self, CameraPeople, Guess, Held, Shape, Spotted},
    cloud::{read_columns, CloudView, Field},
    group, looks,
    naming::{rotation, Axes, Camera, CameraMount, Lens, Namer, Place, Seen, Standing, STILL},
    radar::{clusters, RadarPoint},
    tf_wait::{Look, Step, Waiting},
    to_frame,
    whole::Wholes,
    yaw_of, CubesFrom, GroupShape, MemoryShape, Outline, Pose2, Track, Tracker, TrackerShape,
};
use voxel_map_core::{Grid, Level, Still};
use watch_rclrs::Watch;

const ODOM: &str = "odom";
const BASE: &str = "base_link";

/// The node's settings, from its parameters.
struct Settings {
    groups: GroupShape,
    tracker: TrackerShape,
    radar: bool,
    rate: f64,
    background: bool,
    slack: f64,
    chunks: String,
    min_z: f64,
    below: Option<f64>,
    scene: String,
    names: bool,
    /// People only the camera sees join the things (`camera_people`).
    people: Option<Shape>,
    namer: Namer,
    min_score: f64,
    camera_topics: Vec<String>,
    cubes_from: CubesFrom,
}

fn settings(d: &mut Declarer<'_>) -> Result<Settings> {
    let g = GroupShape::default();
    let t = TrackerShape::default();
    let groups = GroupShape {
        size: d.number("size", g.size)?,
        gap: d.number("gap", g.gap)?,
        min_cubes: d.count("min_cubes", g.min_cubes as u32)? as usize,
        max_size: d.number("max_size", g.max_size)?,
        beam_step: d.number("beam_step", g.beam_step)?,
        graze: d.number("graze", g.graze)?,
        max_reach: d.number("max_reach", g.max_reach)?,
        split_gap: d.number("split_gap", g.split_gap)?,
    };
    let tracker = TrackerShape {
        gate: d.number("gate", t.gate)?,
        position_noise: d.number("position_noise", t.position_noise)?,
        accel_noise: d.number("accel_noise", t.accel_noise)?,
        radar_noise: d.number("radar_noise", t.radar_noise)?,
        radar_gate: d.number("radar_gate", t.radar_gate)?,
        confirm: d.count("confirm", t.confirm)?,
        keep: d.number("keep", t.keep)?,
        keep_blind: d.number("keep_blind", t.keep_blind)?,
        blind_range: d.number("blind_range", t.blind_range)?,
        keep_tentative: d.number("keep_tentative", t.keep_tentative)?,
        start_speed_sigma: d.number("start_speed_sigma", t.start_speed_sigma)?,
        still_speed: d.number("still_speed", t.still_speed)?,
        gate_chi2: d.number("gate_chi2", t.gate_chi2)?,
        shape_ratio: d.number("shape_ratio", t.shape_ratio)?,
        shape_slack: d.number("shape_slack", t.shape_slack)?,
        small_size: d.number("small_size", t.small_size)?,
        small_speed: d.number("small_speed", t.small_speed)?,
        small_slack: d.number("small_slack", t.small_slack)?,
        moving_chi2: d.number("moving_chi2", t.moving_chi2)?,
        mover_keep_ratio: d.number("mover_keep_ratio", t.mover_keep_ratio)?,
        grow_slack: d.number("grow_slack", t.grow_slack)?,
        memory: MemoryShape {
            move_speed: d.number("move_speed", t.memory.move_speed)?,
            move_time: d.number("move_time", t.memory.move_time)?,
            move_distance: d.number("move_distance", t.memory.move_distance)?,
            creep_speed: d.number("creep_speed", t.memory.creep_speed)?,
            creep_distance: d.number("creep_distance", t.memory.creep_distance)?,
            inherit_gate: d.number("inherit_gate", t.memory.inherit_gate)?,
            inherit_for: d.number("inherit_for", t.memory.inherit_for)?,
            inherit_across: d.number("inherit_across", t.memory.inherit_across)?,
        },
    };
    let radar = d.flag("radar", false)?;
    let rate = d.number("rate", 10.0)?;
    anyhow::ensure!(rate > 0.0, "rate:={rate}: needs to be above 0 (Hz)");
    let background = d.flag("background", false)?;
    let slack = d.number("background_slack", 0.25)?;
    let chunks = d.text("background_chunks", "")?;
    let min_z = d.number("background_min_z", 0.3)?;
    // m: only cubes lower than this drop (0: any height).
    let below = d.number("background_below", 0.0)?;
    // A baked scene (the Lab page): its still cells taken out first; empty: none.
    let scene = d.text("background_scene", "")?;
    // voxels (the live cloud's cubes) or voxel_map (only those not on the baked map).
    let cubes_from =
        CubesFrom::parse(&d.text("cubes_from", "voxels")?).map_err(anyhow::Error::msg)?;
    let names = d.flag("names", false)?;
    let mut namer = Namer::default();
    namer.min_iou = d.number("name_min_iou", namer.min_iou)?;
    namer.hold = d.number("name_hold", namer.hold)?;
    // A still thing's name: kept longer, and taken by a new thing in its place (17 Dec).
    namer.still_hold = d.number("name_still_hold", namer.still_hold)?;
    namer.place_slack = d.number("name_place_slack", namer.place_slack)?;
    namer.min_side = d.number("name_min_side", namer.min_side)?;
    // The voxels' max_height: a thing reaching it has an unseen top.
    namer.ceiling = d.number("name_ceiling", namer.ceiling)?;
    let min_score = d.number("name_min_score", 0.5)?;
    namer.min_score = min_score;
    namer.still_vehicle_score = d.number("name_still_vehicle_score", namer.still_vehicle_score)?;
    // A piece of a car is never named one (19 Dec).
    namer.vehicle_side = d.number("name_vehicle_side", namer.vehicle_side)?;
    let shape = Shape::default();
    let people = d.flag("camera_people", false)?.then_some(Shape {
        max_range: d.number("camera_people_range", shape.max_range)?,
        confirm: d.count("camera_people_confirm", shape.confirm)?,
        keep_tentative: shape.keep_tentative,
        keep: d.number("camera_people_keep", shape.keep)?,
        keep_near: d.number("camera_people_keep_near", shape.keep_near)?,
        doubt: d.number("camera_people_doubt", shape.doubt)?,
    });
    let camera_topics = if names || people.is_some() {
        let default: Vec<String> = ["front_left", "front_right", "rear"]
            .iter()
            .map(|c| format!("/sensors/camera/{c}/camera_info"))
            .collect();
        let refs: Vec<&str> = default.iter().map(String::as_str).collect();
        d.names("camera_info_topics", &refs)?
    } else {
        Vec::new()
    };
    Ok(Settings {
        groups,
        tracker,
        radar,
        rate,
        background,
        slack,
        chunks,
        min_z,
        below: (below > 0.0).then_some(below),
        scene,
        names,
        people,
        namer,
        min_score,
        camera_topics,
        cubes_from,
    })
}

/// Where one of the node's clouds comes from.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Source {
    /// Its topic: a subscription, as the `things` program has.
    Topic,
    /// In memory, from a node in the same program (the lidar group): no subscription;
    /// the program calls [`ThingsNode::add_cubes`] or [`ThingsNode::add_radar`] on the
    /// worker.
    InMemory,
}

/// Where the node's two clouds come from: the cubes (`/perception/voxels/cubes`) and the
/// radar's clusters (`/perception/radar/clusters`, only with radar:=true).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Sources {
    /// The voxels' cubes.
    pub cubes: Source,
    /// The radar's clusters.
    pub radar: Source,
}

impl Sources {
    /// Both from their topics: the `things` program.
    pub const TOPICS: Self = Self {
        cubes: Source::Topic,
        radar: Source::Topic,
    };
}

/// The running node: its worker, and everything it keeps alive (parameters,
/// subscriptions, the timer).
pub struct Running {
    /// The worker that holds the node's state; the lidar group runs the in-memory clouds
    /// on it.
    pub worker: Worker<ThingsNode>,
    /// Whether the radar's speeds are used (radar:=true).
    pub radar: bool,
    /// Whether it takes the cubes handed over in memory ([`Source::InMemory`] and
    /// `cubes_from:=voxels`); with `voxel_map` it reads its topic whatever it was given.
    pub cubes_in_memory: bool,
    _keep: Vec<Box<dyn Any>>,
}

/// Builds the node: declares its parameters, makes its publishers, subscriptions and
/// timer.
///
/// # Errors
///
/// A bad parameter, a background folder that can't be read, or a subscription, publisher
/// or timer that can't be made.
pub fn build(node: &Node, sources: Sources) -> Result<Running> {
    let mut d = Declarer::new(node);
    let s = settings(&mut d)?;
    let logger = node.logger().clone();
    let chunks = if s.background && !s.chunks.is_empty() {
        Some(
            ChunkBackground::open(&PathBuf::from(&s.chunks), s.slack, s.min_z)
                .with_context(|| format!("background_chunks:={}", s.chunks))?,
        )
    } else {
        None
    };
    let background_says = match (s.background, &chunks) {
        (false, _) => "off".to_string(),
        (true, Some(_)) => format!("on: the NDT chunks in {}", s.chunks),
        (true, None) => "on: /map".to_string(),
    };
    log_info!(
        &logger,
        "things (Rust): cubes within {:.2} m make a thing; kept {:.0} s unseen ({:.0} s within \
         {:.1} m); radar {}; the saved map as background {background_says}; cubes from {}",
        s.groups.gap,
        s.tracker.keep,
        s.tracker.keep_blind,
        s.tracker.blind_range,
        if s.radar { "on" } else { "off" },
        s.cubes_from.topic()
    );
    let use_map = s.background && chunks.is_none();
    let state = ThingsNode {
        groups: s.groups,
        tracker: Tracker::new(s.tracker),
        tf: Buffer::new(),
        car: [0.0, 0.0],
        car_velocity: [0.0, 0.0],
        cubes: Waiting::default(),
        radar: Waiting::default(),
        behind: 0.0,
        background: None,
        chunks,
        below: s.below,
        slack: s.slack,
        use_background: s.background,
        dropped_background: 0,
        scene_loaded: (!s.scene.is_empty())
            .then(|| map_loaded::Speaker::new(node, map_loaded::Kind::Scene))
            .transpose()?,
        scene: (!s.scene.is_empty()).then(|| SceneFile::new(PathBuf::from(&s.scene))),
        names: s.names,
        people: s.people.map(CameraPeople::new),
        namer: s.namer,
        wholes: Wholes::new(s.groups.beam_step),
        min_score: s.min_score,
        lenses: Vec::new(),
        things: node.create_publisher("/world/things".keep_last(10))?,
        markers: node.create_publisher("/world/things/markers".keep_last(10))?,
        clock: node.get_clock(),
        logger,
    };
    let watch = Watch::new(node)?;
    let worker = node.create_worker(state);
    let mut keep: Vec<Box<dyn Any>> = Vec::new();
    let cubes_in_memory = sources.cubes == Source::InMemory && s.cubes_from.in_memory();
    if !cubes_in_memory {
        keep.push(Box::new(worker.create_subscription(
            s.cubes_from.topic().keep_last(1).reliable(),
            watch.worker_sub(
                s.cubes_from.topic(),
                |n: &mut ThingsNode, msg: PointCloud2| n.add_cubes(msg),
            ),
        )?));
    }
    keep.push(Box::new(worker.create_subscription(
        "/localization/odom/local".keep_last(10),
        watch.worker_sub(
            "/localization/odom/local",
            |n: &mut ThingsNode, msg: Odometry| n.on_odom(&msg),
        ),
    )?));
    if s.radar && sources.radar == Source::Topic {
        keep.push(Box::new(worker.create_subscription(
            "/perception/radar/clusters".sensor_data_qos(),
            watch.worker_sub(
                "/perception/radar/clusters",
                |n: &mut ThingsNode, msg: PointCloud2| n.add_radar(msg),
            ),
        )?));
    }
    if s.names || s.people.is_some() {
        for topic in &s.camera_topics {
            keep.push(Box::new(worker.create_subscription(
                topic.as_str().keep_last(10),
                watch.worker_sub(topic.as_str(), |n: &mut ThingsNode, msg: CameraInfo| {
                    n.on_camera_info(&msg)
                }),
            )?));
        }
        keep.push(Box::new(worker.create_subscription(
            "/perception/detections".keep_last(10),
            watch.worker_sub(
                "/perception/detections",
                |n: &mut ThingsNode, msg: Detection2DArray| n.on_detections(&msg),
            ),
        )?));
    }
    if use_map {
        keep.push(Box::new(worker.create_subscription(
            "/map".keep_last(1).reliable().transient_local(),
            watch.worker_sub("/map", |n: &mut ThingsNode, msg: OccupancyGrid| {
                n.on_map(&msg)
            }),
        )?));
    }
    // As tf2's listener: /tf keep last 100; /tf_static latched.
    keep.push(Box::new(worker.create_subscription(
        "/tf".keep_last(100).reliable(),
        watch.worker_sub("/tf", |n: &mut ThingsNode, msg: TFMessage| {
            n.on_tf(&msg, false)
        }),
    )?));
    keep.push(Box::new(worker.create_subscription(
        "/tf_static".keep_last(100).reliable().transient_local(),
        watch.worker_sub("/tf_static", |n: &mut ThingsNode, msg: TFMessage| {
            n.on_tf(&msg, true)
        }),
    )?));
    keep.push(Box::new(worker.create_timer_repeating(
        Duration::from_secs_f64(1.0 / s.rate).car_time(node),
        watch.worker_timer(
            "publish",
            Duration::from_secs_f64(1.0 / s.rate),
            |n: &mut ThingsNode| n.publish(),
        ),
    )?));
    keep.push(Box::new(watch));
    keep.extend(d.finish());
    Ok(Running {
        worker,
        radar: s.radar,
        cubes_in_memory,
        _keep: keep,
    })
}

/// The worker's payload: the tracker, TF, the clouds waiting for it, the publishers.
pub struct ThingsNode {
    groups: GroupShape,
    tracker: Tracker,
    tf: Buffer,
    /// base_link in odom at the last cloud (m).
    car: [f64; 2],
    /// m/s in odom.
    car_velocity: [f64; 2],
    /// Each stream's clouds waiting for their transform, oldest first.
    cubes: Waiting<PointCloud2>,
    radar: Waiting<PointCloud2>,
    /// s: the last waiting cloud's lead over the newest transform.
    behind: f64,
    background: Option<Background>,
    chunks: Option<ChunkBackground>,
    below: Option<f64>,
    slack: f64,
    use_background: bool,
    dropped_background: u64,
    /// The baked scene (`background_scene`), read again when its file changes.
    scene: Option<SceneFile>,
    /// Says which scene is in use, each time it is read (`/system/maps_loaded`).
    scene_loaded: Option<map_loaded::Speaker>,
    names: bool,
    people: Option<CameraPeople>,
    namer: Namer,
    /// Each named vehicle's box, grown the way first chosen while it stays still.
    wholes: Wholes,
    min_score: f64,
    /// Each camera's lens by its frame.
    lenses: Vec<(String, Lens)>,
    things: Publisher<Things>,
    markers: Publisher<MarkerArray>,
    clock: Clock,
    logger: Logger,
}

/// Which stream a waiting cloud is in.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Stream {
    Cubes,
    Radar,
}

impl Stream {
    fn name(self) -> &'static str {
        match self {
            Self::Cubes => "cubes",
            Self::Radar => "radar",
        }
    }
}

fn ns(t: &Time) -> i64 {
    i64::from(t.sec) * 1_000_000_000 + i64::from(t.nanosec)
}

fn seconds(t: &Time) -> f64 {
    f64::from(t.sec) + f64::from(t.nanosec) * 1e-9
}

/// A time in s as a stamp, as the Python's `stamp_of`.
fn stamp_of(t: f64) -> Time {
    let sec = t.floor();
    Time {
        sec: sec as i32,
        nanosec: ((t - sec) * 1e9) as u32,
    }
}

fn pose_of(t: &Transform) -> Pose2 {
    let [x, y, z, w] = t.rotation;
    Pose2 {
        x: t.translation[0],
        y: t.translation[1],
        yaw: yaw_of(x, y, z, w),
    }
}

impl ThingsNode {
    /// One cloud of cubes (base_link): it waits for its transform, then is used.
    pub fn add_cubes(&mut self, msg: PointCloud2) {
        self.cubes.add(seconds(&msg.header.stamp), msg);
        self.drain();
    }

    /// One cloud of the radar's clusters: as the cubes; an empty one is ignored.
    pub fn add_radar(&mut self, msg: PointCloud2) {
        if msg.width * msg.height > 0 {
            self.radar.add(seconds(&msg.header.stamp), msg);
            self.drain();
        }
    }

    /// s, this node's clock (the simulator's with use_sim_time).
    fn now(&self) -> f64 {
        self.clock.now().nsec as f64 * 1e-9
    }

    fn on_tf(&mut self, msg: &TFMessage, fixed: bool) {
        for t in &msg.transforms {
            let r = &t.transform;
            self.tf.set(
                &t.header.frame_id,
                &t.child_frame_id,
                ns(&t.header.stamp),
                Transform {
                    translation: [r.translation.x, r.translation.y, r.translation.z],
                    rotation: [r.rotation.x, r.rotation.y, r.rotation.z, r.rotation.w],
                },
                fixed,
            );
        }
    }

    fn on_odom(&mut self, msg: &Odometry) {
        // The local EKF's twist is in base_link: turn it into odom.
        let q = &msg.pose.pose.orientation;
        let yaw = yaw_of(q.x, q.y, q.z, q.w);
        let v = &msg.twist.twist.linear;
        self.car_velocity = [
            v.x * yaw.cos() - v.y * yaw.sin(),
            v.x * yaw.sin() + v.y * yaw.cos(),
        ];
    }

    fn on_map(&mut self, msg: &OccupancyGrid) {
        let info = &msg.info;
        let (w, h) = (info.width as usize, info.height as usize);
        self.background = Background::from_grid(
            &msg.data,
            w,
            h,
            f64::from(info.resolution),
            [info.origin.position.x, info.origin.position.y],
            self.slack,
        );
        match self.background {
            Some(_) => log_info!(
                &self.logger,
                "background: the saved map, {w} x {h} cells at {:.2} m; walls grown {:.2} m",
                info.resolution,
                self.slack
            ),
            None => log_warn!(
                &self.logger,
                "background: /map has {} cells, not {w} x {h}: ignored",
                msg.data.len()
            ),
        }
    }

    fn on_camera_info(&mut self, msg: &CameraInfo) {
        if let Some(lens) = Lens::from_k(&msg.k, msg.width, msg.height) {
            let frame = msg.header.frame_id.clone();
            match self.lenses.iter_mut().find(|(f, _)| *f == frame) {
                Some((_, slot)) => *slot = lens,
                None => self.lenses.push((frame, lens)),
            }
        }
    }

    /// Keep each camera's newest boxes, with its lens and its mount on the car.
    fn on_detections(&mut self, msg: &Detection2DArray) {
        let frame = &msg.header.frame_id;
        let Some(lens) = self
            .lenses
            .iter()
            .find(|(f, _)| f == frame)
            .map(|(_, l)| *l)
        else {
            return;
        };
        let Ok(t) = self.tf.lookup(BASE, frame, None) else {
            return;
        };
        let [x, y, z, w] = t.rotation;
        let mount = CameraMount {
            position: t.translation,
            rotation: rotation(x, y, z, w),
            axes: Axes::of_frame(frame),
        };
        let seen = msg
            .detections
            .iter()
            .filter_map(|d| {
                // The highest score; the first of equals, as Python's max().
                let mut best: Option<&ObjectHypothesisWithPose> = None;
                for r in &d.results {
                    if best.is_none_or(|b| r.hypothesis.score > b.hypothesis.score) {
                        best = Some(r);
                    }
                }
                let best = best?;
                // Under min_score, only a vehicle box may still name a still thing (the
                // namer decides); the rest go here.
                let vehicle = looks::VEHICLES.contains(&best.hypothesis.class_id.as_str());
                if best.hypothesis.score < self.min_score
                    && !(vehicle && best.hypothesis.score >= self.namer.still_vehicle_score)
                {
                    return None;
                }
                let (cx, cy) = (d.bbox.center.position.x, d.bbox.center.position.y);
                let (hw, hh) = (d.bbox.size_x / 2.0, d.bbox.size_y / 2.0);
                Some(Seen {
                    label: best.hypothesis.class_id.clone(),
                    score: best.hypothesis.score,
                    area: [cx - hw, cy - hh, cx + hw, cy + hh],
                })
            })
            .collect::<Vec<Seen>>();
        let stamp = self.now();
        self.spot_people(ns(&msg.header.stamp), &lens, &mount, &seen, stamp);
        self.namer.set_camera(
            frame,
            Camera {
                lens,
                mount,
                seen,
                stamp,
            },
        );
    }

    /// The car in odom: at `at` (ns), or now where TF hasn't got that far.
    fn car_pose(&self, at: Option<i64>) -> Option<Pose2> {
        let then = at.and_then(|at| self.tf.lookup(ODOM, BASE, Some(at)).ok());
        then.or_else(|| self.tf.lookup(ODOM, BASE, None).ok())
            .map(|t| pose_of(&t))
    }

    /// The picture's people whom the lidar doesn't have, at the picture's own time.
    fn spot_people(
        &mut self,
        taken: i64,
        lens: &Lens,
        mount: &CameraMount,
        seen: &[Seen],
        now: f64,
    ) {
        if self.people.is_none() {
            return;
        }
        let Some(car) = self.car_pose(Some(taken)) else {
            return;
        };
        let held = self.held(now, car);
        let found: Vec<([f64; 2], f64)> = seen
            .iter()
            .filter(|s| s.label == PERSON && s.score >= self.min_score)
            .filter_map(|s| camera_people::stands(lens, mount, &s.area))
            .filter(|g| !held.iter().any(|h| h.is(*g)))
            .map(|g| (to_odom(car, g), g.x.hypot(g.y)))
            .collect();
        if let Some(people) = self.people.as_mut() {
            people.look(&found, now);
        }
    }

    /// The lidar's listed things at `t` (s), as the car at `car` sees them.
    fn held(&self, t: f64, car: Pose2) -> Vec<Held> {
        self.tracker
            .at(t)
            .iter()
            .map(|track| Held {
                at: to_base(car, track.x[0], track.x[1]),
                long: track.length.max(track.width),
                tall: track.height,
                person: track.kind == PERSON,
                unnamed: track.kind == things_core::UNKNOWN,
            })
            .collect()
    }

    /// Everyone only the camera sees, as things, at `t` (s).
    fn camera_only(&mut self, t: f64) -> Vec<Thing> {
        if self.people.is_none() {
            return Vec::new();
        }
        let Some(car) = self.car_pose(None) else {
            return Vec::new();
        };
        let held = self.held(t, car);
        let cameras: Vec<(Lens, CameraMount)> = self
            .namer
            .cameras
            .iter()
            .map(|(_, c)| (c.lens, c.mount))
            .collect();
        let Some(people) = self.people.as_mut() else {
            return Vec::new();
        };
        let listed = people.listed(
            t,
            |x, y| {
                let at = to_base(car, x, y);
                cameras
                    .iter()
                    .any(|(lens, mount)| camera_people::feet_below(lens, mount, at))
            },
            |x, y| {
                let at = to_base(car, x, y);
                held.iter().any(|h| h.is(at))
            },
        );
        if let Some(p) = listed.first() {
            let at = to_base(car, p.x, p.y);
            log_info!(
                self.logger.throttle(Duration::from_secs(5)),
                "a person only the camera sees, about {:.0} m away: listed",
                at.x.hypot(at.y)
            );
        }
        listed.iter().map(|p| thing_of(p, t)).collect()
    }

    /// What TF says about a cloud's stamp (tf_wait's `look`).
    fn look(tf: &Buffer, frame: &str, stamp_ns: i64, behind: &mut f64) -> Look {
        if tf.lookup(ODOM, frame, Some(stamp_ns)).is_ok() {
            return Look {
                found: true,
                newest: None,
            };
        }
        match tf.newest(ODOM, frame) {
            Ok(newest) => {
                let newest = newest.map(|n| n as f64 * 1e-9);
                if let Some(n) = newest {
                    *behind = stamp_ns as f64 * 1e-9 - n;
                }
                Look {
                    found: false,
                    newest,
                }
            }
            Err(_) => Look {
                found: false,
                newest: None,
            },
        }
    }

    /// Use every waiting cloud whose transform has come, oldest first; say the drops.
    fn drain(&mut self) {
        let now = self.now();
        for stream in [Stream::Cubes, Stream::Radar] {
            let (tf, behind) = (&self.tf, &mut self.behind);
            let queue = match stream {
                Stream::Cubes => &mut self.cubes,
                Stream::Radar => &mut self.radar,
            };
            let ready = queue.take(
                |_, msg| Self::look(tf, &msg.header.frame_id, ns(&msg.header.stamp), behind),
                now,
            );
            let dropped = std::mem::take(&mut queue.dropped);
            for (msg, step) in ready {
                let Some(pose) = self.pose(&msg, step) else {
                    continue;
                };
                match stream {
                    Stream::Cubes => self.use_cubes(&msg, pose),
                    Stream::Radar => self.use_clusters(&msg, pose),
                }
            }
            if dropped > 0 {
                log_warn!(
                    self.logger.throttle(Duration::from_secs(5)),
                    "{}: {dropped} cloud(s) dropped, no {ODOM} transform at their stamp (the \
                     newest was {:.2} s behind)",
                    stream.name(),
                    self.behind
                );
            }
        }
    }

    /// The cloud's frame in odom at its stamp, or the newest ([`Step::Newest`]).
    fn pose(&self, msg: &PointCloud2, step: Step) -> Option<Pose2> {
        let at = (step != Step::Newest).then(|| ns(&msg.header.stamp));
        match self.tf.lookup(ODOM, &msg.header.frame_id, at) {
            Ok(t) => Some(pose_of(&t)),
            Err(e) => {
                log_warn!(
                    self.logger.throttle(Duration::from_secs(5)),
                    "no {ODOM} <- {}: {e}",
                    msg.header.frame_id
                );
                None
            }
        }
    }

    /// The cubes not on the baked scene (`background_scene`); all of them without one, or
    /// in another frame than the scene's.
    fn drop_scene(&mut self, points: Vec<[f64; 3]>, frame: &str) -> Vec<[f64; 3]> {
        let Some(file) = self.scene.as_mut() else {
            return points;
        };
        if let Some(said) = file.refresh(Instant::now()) {
            log_info!(&self.logger, "background_scene: {said}");
            if let Some(word) = &self.scene_loaded {
                let path = file.path.to_string_lossy();
                let sent = match &file.scene {
                    Some(s) => word.loaded(&path, &format!("{} still cells", s.cells.len())),
                    None => word.failed(&path, &said),
                };
                if let Err(e) = sent {
                    log_warn!(&self.logger, "{}: {e}", map_loaded::TOPIC);
                }
            }
        }
        let Some(scene) = &file.scene else {
            return points;
        };
        if frame.trim_start_matches('/') != scene.frame {
            log_warn!(
                self.logger.throttle(Duration::from_secs(10)),
                "background_scene is in {}, the cubes in {frame}: not used",
                scene.frame
            );
            return points;
        }
        // The room's voxels when the bake wrote them (they keep the height: a person under
        // a table stays a thing); else its cells.
        let (kept, dropped) = match &file.still {
            Some(still) => still.new_only(points, VOXEL_GROW),
            None => scene.new_only(points, SCENE_GROW),
        };
        file.dropped += dropped as u64;
        log_info!(
            self.logger.throttle(Duration::from_secs(10)),
            "background_scene: {} cubes on the baked scene so far, not things",
            file.dropped
        );
        kept
    }

    /// The cubes not on the saved map; all of them without a map or a map pose.
    fn drop_background(&mut self, points: Vec<[f64; 3]>, frame: &str) -> Vec<[f64; 3]> {
        if !self.use_background
            || (self.background.is_none() && self.chunks.is_none())
            || points.is_empty()
        {
            return points;
        }
        let Ok(t) = self.tf.lookup("map", frame, None) else {
            return points;
        };
        let pose = pose_of(&t);
        if let Some(chunks) = self.chunks.as_mut() {
            let loads = chunks.loads;
            match chunks.update(pose.x, pose.y) {
                Ok(bg) => self.background = Some(bg.clone()),
                Err(e) => {
                    log_warn!(
                        self.logger.throttle(Duration::from_secs(5)),
                        "background: {e}"
                    );
                    return points;
                }
            }
            if chunks.loads != loads {
                if let Some(here) = chunks.here() {
                    log_info!(
                        &self.logger,
                        "background: the NDT chunks round ({}, {})",
                        here.i,
                        here.j
                    );
                }
            }
        }
        let Some(bg) = &self.background else {
            return points;
        };
        let kept = new_only(&points, pose, bg, self.below);
        self.dropped_background += (points.len() - kept.len()) as u64;
        log_info!(
            self.logger.throttle(Duration::from_secs(10)),
            "background: {} cubes on the saved map so far, not things",
            self.dropped_background
        );
        kept
    }

    fn use_cubes(&mut self, msg: &PointCloud2, pose: Pose2) {
        let rows = match read_columns(&view(msg), &["x", "y", "z"]) {
            Ok(rows) => rows,
            Err(e) => {
                log_warn!(
                    self.logger.throttle(Duration::from_secs(5)),
                    "the cubes: {e}"
                );
                return;
            }
        };
        let points: Vec<[f64; 3]> = rows.iter().map(|r| [r[0], r[1], r[2]]).collect();
        let points = self.drop_scene(points, &msg.header.frame_id);
        let points = self.drop_background(points, &msg.header.frame_id);
        let found = to_frame(&group(&points, &self.groups), pose);
        self.car = [pose.x, pose.y];
        self.tracker
            .step(seconds(&msg.header.stamp), &found, self.car);
        if self.names {
            self.name_things();
        }
    }

    /// Each thing's name from the cameras (the Python's Tracker.name hook).
    fn name_things(&mut self) {
        let Ok(t) = self.tf.lookup(ODOM, BASE, None) else {
            return;
        };
        let car = pose_of(&t);
        let (c, s) = (car.yaw.cos(), car.yaw.sin());
        let now = self.now();
        let namer = &mut self.namer;
        self.tracker.rename(|track: &Track| {
            let (dx, dy) = (track.x[0] - car.x, track.x[1] - car.y);
            let thing = Standing {
                x: c * dx + s * dy,
                y: -s * dx + c * dy,
                length: track.length,
                width: track.width,
                height: track.height,
                // Its box lies along odom's axes.
                yaw: -car.yaw,
            };
            let place = Place {
                x: track.x[0],
                y: track.x[1],
                length: track.length,
                width: track.width,
            };
            let still = track.x[2].hypot(track.x[3]) < STILL;
            namer.name_at(track.id, &thing, Some(place), now, still)
        });
    }

    fn use_clusters(&mut self, msg: &PointCloud2, pose: Pose2) {
        let rows = match read_columns(&view(msg), &["x", "y", "velocity", "cluster"]) {
            Ok(rows) => rows,
            Err(e) => {
                log_warn!(
                    self.logger.throttle(Duration::from_secs(5)),
                    "/perception/radar/clusters: {e}"
                );
                return;
            }
        };
        let points: Vec<RadarPoint> = rows
            .iter()
            .map(|r| RadarPoint {
                x: r[0],
                y: r[1],
                velocity: r[2],
                cluster: r[3],
            })
            .collect();
        let found = clusters(&points, pose, self.car_velocity);
        self.tracker.radar(seconds(&msg.header.stamp), &found);
    }

    fn publish(&mut self) {
        self.drain();
        let now = self.clock.now();
        let t = now.nsec as f64 * 1e-9;
        if self.tracker.time.is_none() {
            return;
        }
        self.tracker.expire(t, self.car);
        let shape = self.tracker.shape;
        let header = Header {
            stamp: Time {
                sec: now.nsec.div_euclid(1_000_000_000) as i32,
                nanosec: now.nsec.rem_euclid(1_000_000_000) as u32,
            },
            frame_id: ODOM.into(),
        };
        let camera_only = self.camera_only(t);
        let listed = self.tracker.at(t);
        let ids: Vec<u32> = listed.iter().map(|track| track.id).collect();
        self.wholes.keep_only(&ids);
        let boxes: Vec<Outline> = listed
            .iter()
            .map(|track| {
                self.wholes
                    .outline(track.id, &track.kind, seen_box(track), self.car, t)
            })
            .collect();
        let out = Things {
            header,
            things: listed
                .iter()
                .zip(&boxes)
                .map(|(track, out)| Thing {
                    id: track.id,
                    kind: track.kind.clone(),
                    x: out.x as f32,
                    y: out.y as f32,
                    vx: track.x[2] as f32,
                    vy: track.x[3] as f32,
                    length: out.length as f32,
                    width: out.width as f32,
                    height: track.height as f32,
                    position_sigma: track.position_sigma() as f32,
                    confidence: track.confidence(t, &shape) as f32,
                    last_seen: stamp_of(track.last_seen),
                    seen: track.seen,
                    radar: track.radar,
                    coasting: track.coasting,
                    moved: track.memory.moved,
                    still_for: track.memory.still_for(t) as f32,
                    moved_x: track.memory.moved_at.map_or(f32::NAN, |p| p[0] as f32),
                    moved_y: track.memory.moved_at.map_or(f32::NAN, |p| p[1] as f32),
                    named: track.memory.named.clone(),
                    ahead: ahead(&self.tracker, track, &HORIZONS)
                        .into_iter()
                        .map(|a| ThingAhead {
                            t: a.t.0 as f32,
                            x: a.x as f32,
                            y: a.y as f32,
                            sigma: a.sigma as f32,
                        })
                        .collect(),
                })
                .chain(camera_only)
                .collect(),
        };
        let array = markers(&out);
        if let Err(e) = self.things.publish(out) {
            log_warn!(
                self.logger.throttle(Duration::from_secs(5)),
                "/world/things: {e}"
            );
        }
        if let Err(e) = self.markers.publish(array) {
            log_warn!(
                self.logger.throttle(Duration::from_secs(5)),
                "/world/things/markers: {e}"
            );
        }
    }
}

/// The camera's name for a person.
const PERSON: &str = "person";

/// A place in `base_link` in odom.
fn to_odom(car: Pose2, g: Guess) -> [f64; 2] {
    let (c, s) = (car.yaw.cos(), car.yaw.sin());
    [car.x + c * g.x - s * g.y, car.y + s * g.x + c * g.y]
}

/// A place in odom in `base_link`.
fn to_base(car: Pose2, x: f64, y: f64) -> Guess {
    let (c, s) = (car.yaw.cos(), car.yaw.sin());
    let (dx, dy) = (x - car.x, y - car.y);
    Guess {
        x: c * dx + s * dy,
        y: -s * dx + c * dy,
    }
}

/// Someone only the camera sees as a thing: no speed (their place is a guess), and never
/// still for any time, so the behaviour waits for them and never goes round.
fn thing_of(p: &Spotted, t: f64) -> Thing {
    Thing {
        id: p.id,
        kind: PERSON.into(),
        x: p.x as f32,
        y: p.y as f32,
        length: camera_people::WIDE as f32,
        width: camera_people::WIDE as f32,
        height: camera_people::TALL as f32,
        position_sigma: p.sigma as f32,
        confidence: if p.last < t - 0.5 { 0.5 } else { 1.0 },
        last_seen: stamp_of(p.last),
        seen: p.seen,
        coasting: p.last < t - 0.5,
        moved_x: f32::NAN,
        moved_y: f32::NAN,
        named: PERSON.into(),
        ..Thing::default()
    }
}

/// The box the tracker saw. A named vehicle's goes out grown to a car's length on the
/// side the lidar can't see (`things_core::whole::Wholes`); the tracker keeps what it saw.
fn seen_box(track: &Track) -> Outline {
    Outline {
        x: track.x[0],
        y: track.x[1],
        length: track.length,
        width: track.width,
        vx: track.x[2],
        vy: track.x[3],
    }
}

/// A cloud's layout and bytes, for things_core::cloud.
fn view(msg: &PointCloud2) -> CloudView<'_> {
    CloudView {
        fields: msg
            .fields
            .iter()
            .map(|f| Field {
                name: &f.name,
                offset: f.offset,
                datatype: f.datatype,
                count: f.count,
            })
            .collect(),
        width: msg.width,
        height: msg.height,
        point_step: msg.point_step,
        row_step: msg.row_step,
        is_bigendian: msg.is_bigendian,
        data: &msg.data,
    }
}

fn colour(rgb: [f64; 3], a: f32) -> ColorRGBA {
    ColorRGBA {
        r: rgb[0] as f32,
        g: rgb[1] as f32,
        b: rgb[2] as f32,
        a,
    }
}

/// A box, a speed arrow and the words for each thing; DELETEALL first (the Python's
/// `markers`).
fn markers(things: &Things) -> MarkerArray {
    let header = &things.header;
    let mut out = vec![Marker {
        header: header.clone(),
        action: Marker::DELETEALL,
        ..Marker::default()
    }];
    for th in &things.things {
        let id = (th.id * 3) as i32;
        let (x, y, h) = (f64::from(th.x), f64::from(th.y), f64::from(th.height));
        let mut cube = Marker {
            header: header.clone(),
            ns: "things".into(),
            id,
            type_: Marker::CUBE,
            color: colour(looks::colour(&th.kind, th.coasting), 0.5),
            ..Marker::default()
        };
        cube.pose.position.x = x;
        cube.pose.position.y = y;
        cube.pose.position.z = h / 2.0;
        cube.pose.orientation.w = 1.0;
        cube.scale.x = f64::from(th.length).max(0.1);
        cube.scale.y = f64::from(th.width).max(0.1);
        cube.scale.z = h.max(0.1);
        let mut arrow = Marker {
            header: header.clone(),
            ns: "things".into(),
            id: id + 1,
            type_: Marker::ARROW,
            points: vec![
                PointMsg { x, y, z: h },
                PointMsg {
                    x: f64::from(th.x + th.vx),
                    y: f64::from(th.y + th.vy),
                    z: h,
                },
            ],
            color: colour([0.2, 0.6, 1.0], 1.0),
            ..Marker::default()
        };
        arrow.scale.x = 0.08;
        arrow.scale.y = 0.2;
        arrow.scale.z = 0.2;
        let mut text = Marker {
            header: header.clone(),
            ns: "things".into(),
            id: id + 2,
            type_: Marker::TEXT_VIEW_FACING,
            color: colour([1.0, 1.0, 1.0], 1.0),
            text: looks::caption(
                th.id,
                &th.kind,
                f64::from(th.vx),
                f64::from(th.vy),
                th.radar,
            ),
            ..Marker::default()
        };
        text.pose.position.x = x;
        text.pose.position.y = y;
        text.pose.position.z = h + 0.5;
        text.pose.orientation.w = 1.0;
        text.scale.z = 0.4;
        out.extend([cube, arrow, text]);
    }
    MarkerArray { markers: out }
}

/// Cells round a baked scene's cell whose cubes are the scene's too (the lidar wobbles).
const SCENE_GROW: i32 = 1;

/// Voxels round a baked room's voxel whose cubes are the room's too (0.25 m voxels).
const VOXEL_GROW: i32 = 1;

/// How often the scene's file is looked at for a new bake.
const SCENE_LOOK: Duration = Duration::from_secs(2);

/// The baked scene's file: read at the start and again whenever it changes, so a new bake
/// from the web page is used without a restart. A file that is missing or can't be read
/// leaves no scene (every cube is kept), and says why once.
struct SceneFile {
    path: PathBuf,
    scene: Option<Scene>,
    /// The room's 0.25 m voxels: the `voxels/` folder beside the scene's file, if the bake
    /// wrote one (the Lab's, a hall's).
    still: Option<Still>,
    modified: Option<SystemTime>,
    looked: Option<Instant>,
    dropped: u64,
}

impl SceneFile {
    fn new(path: PathBuf) -> Self {
        Self {
            path,
            scene: None,
            still: None,
            modified: None,
            looked: None,
            dropped: 0,
        }
    }

    /// Reads the file again if it changed (at most every [`SCENE_LOOK`]); what to log.
    fn refresh(&mut self, now: Instant) -> Option<String> {
        if self
            .looked
            .is_some_and(|t| now.duration_since(t) < SCENE_LOOK)
        {
            return None;
        }
        self.looked = Some(now);
        let modified = std::fs::metadata(&self.path)
            .and_then(|m| m.modified())
            .ok();
        if modified == self.modified {
            return None;
        }
        self.modified = modified;
        let read = std::fs::read_to_string(&self.path)
            .map_err(|e| e.to_string())
            .and_then(|text| Scene::from_text(&text).map_err(|e| e.to_string()));
        Some(match read {
            Ok(scene) => {
                let said = format!(
                    "{}: {} still cells of {:.2} m in {}, baked {} from {} passes",
                    self.path.display(),
                    scene.cells.len(),
                    scene.resolution,
                    scene.frame,
                    scene.baked,
                    scene.passes
                );
                self.scene = Some(scene);
                let voxels = self.path.with_file_name("voxels");
                let level = Level::new(1).unwrap_or(Level::FINEST);
                self.still = None;
                let more = if voxels.is_dir() {
                    match Still::load(&voxels, Grid::default(), level) {
                        Ok(still) if !still.is_empty() => {
                            let n = still.len();
                            self.still = Some(still);
                            format!(
                                "; {n} voxels of {:.2} m in {}: used",
                                level.voxel(),
                                voxels.display()
                            )
                        }
                        Ok(_) => format!("; {} is empty: the cells used", voxels.display()),
                        Err(e) => format!("; {}: {e}: the cells used", voxels.display()),
                    }
                } else {
                    String::new()
                };
                said + &more
            }
            Err(e) => {
                self.scene = None;
                format!("{}: not read ({e}); every cube kept", self.path.display())
            }
        })
    }
}
