//! The views' ROS (`--views`, the digital twin, step 8; the screens in the browser, step 4):
//! a node of its own, `web_views`, on a thread of its own, that only listens. Each message
//! goes to [`crate::views::Views`], which makes the `/ws/car/<id>` frames. panel-feed's node
//! stays as it is.
//!
//! | When (world-core's) | Direction | Topic | Type |
//! |---|---|---|---|
//! | always | sub | `/localization/odom/global` (map: the pose) | nav_msgs/Odometry |
//! | selected | sub | `/localization/odom/local` (odom: to move the things onto the map) | nav_msgs/Odometry |
//! | selected | sub | `/plan` (map) | nav_msgs/Path |
//! | selected | sub | `/world/warnings` (map; only with `hints:=true`): what other vehicles see and this one doesn't, shown dashed | aav_interfaces/Warnings |
//! | selected | sub | `/world/things`, `/world/virtual/things` (odom; the second only with `virtual_things:=true`): drawn as one list | aav_interfaces/Things |
//! | selected | sub | `/ego/trace` (base_link; best-effort, keep last 1): the trajectory line's faint line | nav_msgs/Path |
//! | selected | sub | `/ego/ahead`, `/drivers/nav/behaviour/state` (best-effort, keep last 1): its stop and its colour | diagnostic_msgs/DiagnosticStatus |
//! | selected | sub | `/vehicle/sim/entities`, `/vehicle/sim/entity_poses` (reliable, transient local; a virtual car's Ravensim: the other cars' bodies) | MarkerArray, PoseArray |
//! | attached | sub | `/perception/voxels/cubes` (base_link) | sensor_msgs/PointCloud2 |
//! | attached | sub | `/perception/voxel_map/lod` (reliable, depth 1, base_link: x y z size level ground) | sensor_msgs/PointCloud2 |
//! | attached | sub | `/perception/voxel_map/new` (reliable, depth 1, base_link: x y z; only with a baked background): the lod's cubes holding one go out new, orange | sensor_msgs/PointCloud2 |
//! | attached | sub | `/sensors/lidar/points` (best-effort, keep last 1; `lidar_link`, moved to base_link by `vehicle.yaml`'s mount) | sensor_msgs/PointCloud2 |
//! | attached, asked | sub | a real car's `/perception/camera/<c>/preview/compressed` (best-effort, keep last 1), or a virtual car's `/sensors/camera/<c>/image_raw` (reliable, keep last 1, on this computer: the contract's note) | CompressedImage, Image |
//! | attached | sub | the info pages' topics: feed-ros's `Which::Wire`, watch only (`config/dev_window.yaml`'s names but the cubes, the road, the picture, the grids and the truth) | (many) |
//!
//! "Selected": a browser has the car's socket open; "attached": one asked to `attach`, and
//! for 5 s after the last let go ([`crate::views::LINGER`]); [`Attached::follow`] makes and
//! drops them as [`crate::views::Views::wants`] says.
//!
//! It publishes nothing and calls nothing (a test reads this file to check). The same
//! subscriptions ([`subscribe`], [`Attached`]) feed another car's views on a watch-only
//! domain (`cars_ros`, `aav_web --domains`), with that domain's plan's QoS.

use std::{
    sync::{
        atomic::{AtomicBool, Ordering},
        Arc, Mutex, PoisonError,
    },
    thread::{self, JoinHandle},
    time::{Duration, Instant},
};

use std::collections::BTreeMap;

use anyhow::Result;
use cloud_view::{CloudView, Field};
use rclrs::*;
use ros_env::{
    aav_interfaces::msg::{Body, Things, Warning, Warnings},
    diagnostic_msgs::msg::DiagnosticStatus,
    geometry_msgs::msg::PoseArray,
    nav_msgs::msg::{Odometry, Path},
    sensor_msgs::msg::{CompressedImage, Image, PointCloud2},
    visualization_msgs::msg::{Marker, MarkerArray},
};

use views_wire::Hinted;

use crate::views::{self, Heard, HeardThing, Planar, Views, Wants};

/// How long one spin waits before looking at the stop flag.
const SPIN: Duration = Duration::from_millis(100);

fn yaw(q: &ros_env::geometry_msgs::msg::Quaternion) -> f64 {
    (2.0 * (q.w * q.z + q.x * q.y)).atan2(1.0 - 2.0 * (q.y * q.y + q.z * q.z))
}

/// The car model the world sim places (`model://car`): its file's folder in a marker.
const CAR_MODEL: &str = "/models/car/";

/// Each placed model's name, in the list's order; `None` for one that isn't a car.
fn car_names(m: &MarkerArray) -> Vec<Option<String>> {
    m.markers
        .iter()
        .filter(|k| k.action == Marker::ADD && k.type_ == Marker::MESH_RESOURCE)
        .map(|k| k.mesh_resource.contains(CAR_MODEL).then(|| k.ns.clone()))
        .collect()
}

fn planar(m: &Odometry) -> Planar {
    let p = &m.pose.pose;
    Planar {
        x: p.position.x,
        y: p.position.y,
        yaw: yaw(&p.orientation),
    }
}

/// A cloud's x, y and z, finite or not (the frames drop what isn't).
fn view_of(m: &PointCloud2) -> CloudView<'_> {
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

/// The voxel map's rows: x, y, z, size, level, ground (none if one of the first five is
/// missing; ground 0 from a node that sends no ground field).
fn lod_rows(m: &PointCloud2) -> Vec<[f32; 6]> {
    let view = view_of(m);
    let six = cloud_view::read_columns(&view, &["x", "y", "z", "size", "level", "ground"]);
    let rows = six.or_else(|_| {
        cloud_view::read_columns(&view, &["x", "y", "z", "size", "level"]).map(|rows| {
            rows.into_iter()
                .map(|mut r| {
                    r.push(0.0);
                    r
                })
                .collect()
        })
    });
    rows.unwrap_or_default()
        .into_iter()
        .filter_map(|r| <[f64; 6]>::try_from(r).ok())
        .map(|r| r.map(|v| v as f32))
        .collect()
}

fn xyz(m: &PointCloud2) -> Vec<[f32; 3]> {
    cloud_view::xyz(&view_of(m))
        .map(|points| {
            points
                .map(|p| [p[0] as f32, p[1] as f32, p[2] as f32])
                .collect()
        })
        .unwrap_or_default()
}

/// A lidar's cloud in `base_link`: `lidar_link`'s moved by the mount's offset
/// (`vehicle.yaml`: no turn).
pub fn in_base(m: &PointCloud2, mount: [f32; 3]) -> Vec<[f32; 3]> {
    let shift = if m.header.frame_id.ends_with("base_link") {
        [0.0; 3]
    } else {
        mount
    };
    xyz(m)
        .into_iter()
        .map(|p| [p[0] + shift[0], p[1] + shift[1], p[2] + shift[2]])
        .collect()
}

/// The subscriptions a hub is fed by; dropped, they go.
pub struct Kept(#[expect(dead_code)] Vec<Box<dyn std::any::Any + Send + Sync>>);

/// Which QoS each topic gets: today's (the page's own car), or a watch-only plan's.
pub type Qos<'a> = &'a dyn Fn(&'static str) -> QoSProfile;

/// The views' QoS on the page's own car, as before step 2: depth 1, the cubes and
/// Ravensim's two latched topics reliable.
pub fn own_qos(topic: &'static str) -> QoSProfile {
    let depth1 = QoSProfile::topics_default().keep_last(1);
    match topic {
        "/vehicle/sim/entities" | "/vehicle/sim/entity_poses" => {
            depth1.reliable().transient_local()
        }
        // As the HUD reads them: best-effort hears a reliable writer too.
        "/ego/trace" | "/ego/ahead" | "/drivers/nav/behaviour/state" => depth1.best_effort(),
        _ => depth1,
    }
}

/// A warning as the views show it.
fn hinted(w: &Warning) -> Hinted {
    let kind = match w.kind {
        Body::CAR => "car",
        Body::PERSON => "person",
        Body::CYCLIST => "cyclist",
        Body::CONE => "cone",
        Body::DRONE => "drone",
        _ => "other",
    };
    let first = w.observers.first().map_or("", String::as_str);
    Hinted {
        key: format!("{first} {}", w.number),
        kind: kind.to_owned(),
        x: w.pose.position.x,
        y: w.pose.position.y,
        yaw: yaw(&w.pose.orientation),
        l: w.size.x,
        w: w.size.y,
        h: w.size.z,
        sigma: f64::from(w.position_sigma),
        trust: f64::from(w.trust),
        degree: w.degree,
        age: f64::from(w.age),
        by: w.observers.clone(),
        empty: f64::from(w.empty),
    }
}

/// The views' subscriptions on `node`, each message into `views`. `global`: the pose too
/// (a watch-only domain hears it on its listed car's own subscription instead); `entities`:
/// Ravensim's two (a virtual car's).
pub fn subscribe(
    node: &Node,
    qos: Qos<'_>,
    views: &Arc<Mutex<Views>>,
    global: bool,
    entities: bool,
) -> Result<Kept> {
    let mut kept: Vec<Box<dyn std::any::Any + Send + Sync>> = Vec::new();
    let hear = move |views: &Arc<Mutex<Views>>, heard: Heard| {
        views
            .lock()
            .unwrap_or_else(PoisonError::into_inner)
            .hear(heard, Instant::now());
    };
    if global {
        let v = Arc::clone(views);
        kept.push(Box::new(node.create_subscription(
            "/localization/odom/global".qos(qos("/localization/odom/global")),
            move |m: Odometry| hear(&v, global_pose(&m)),
        )?));
    }
    let v = Arc::clone(views);
    kept.push(Box::new(node.create_subscription(
        "/localization/odom/local".qos(qos("/localization/odom/local")),
        move |m: Odometry| hear(&v, Heard::Local(planar(&m))),
    )?));
    let v = Arc::clone(views);
    kept.push(Box::new(node.create_subscription(
        "/plan".qos(qos("/plan")),
        move |m: Path| {
            let xy = m
                .poses
                .iter()
                .map(|p| [p.pose.position.x, p.pose.position.y])
                .collect();
            hear(&v, Heard::Plan(xy));
        },
    )?));
    // The trajectory line (TODO 16): the car model's next 2 s, its stop, its colour.
    let v = Arc::clone(views);
    kept.push(Box::new(node.create_subscription(
        "/ego/trace".qos(qos("/ego/trace")),
        move |m: Path| {
            let xy = m
                .poses
                .iter()
                .map(|p| [p.pose.position.x, p.pose.position.y])
                .collect();
            hear(&v, Heard::Trace(xy));
        },
    )?));
    let values = |m: &DiagnosticStatus| -> Vec<(String, String)> {
        m.values
            .iter()
            .map(|kv| (kv.key.clone(), kv.value.clone()))
            .collect()
    };
    let v = Arc::clone(views);
    kept.push(Box::new(node.create_subscription(
        "/ego/ahead".qos(qos("/ego/ahead")),
        move |m: DiagnosticStatus| {
            let kv = values(&m);
            let pairs = kv.iter().map(|(k, x)| (k.as_str(), x.as_str()));
            let summary = hud_core::ahead::Summary::from_status(m.level, &m.message, pairs);
            hear(&v, Heard::Ahead(summary));
        },
    )?));
    let v = Arc::clone(views);
    kept.push(Box::new(node.create_subscription(
        "/drivers/nav/behaviour/state".qos(qos("/drivers/nav/behaviour/state")),
        move |m: DiagnosticStatus| {
            let kv = values(&m);
            let pairs = kv.iter().map(|(k, x)| (k.as_str(), x.as_str()));
            hear(
                &v,
                Heard::Planner(hud_core::behaviour::Report::from_values(pairs)),
            );
        },
    )?));
    // The real things and, with virtual_things:=true, the P2P world's (ids from 1,000,000):
    // the trajectory line's capsule is whichever the car controls for.
    let heard = |m: Things| -> Vec<HeardThing> {
        m.things
            .into_iter()
            .map(|t| HeardThing {
                id: t.id,
                kind: t.kind,
                x: f64::from(t.x),
                y: f64::from(t.y),
                vx: f64::from(t.vx),
                vy: f64::from(t.vy),
                length: f64::from(t.length),
                width: f64::from(t.width),
            })
            .collect()
    };
    let v = Arc::clone(views);
    kept.push(Box::new(node.create_subscription(
        "/world/things".qos(qos("/world/things")),
        move |m: Things| hear(&v, Heard::Things(heard(m))),
    )?));
    let v = Arc::clone(views);
    kept.push(Box::new(node.create_subscription(
        "/world/virtual/things".qos(qos("/world/virtual/things")),
        move |m: Things| hear(&v, Heard::VirtualThings(heard(m))),
    )?));
    let v = Arc::clone(views);
    kept.push(Box::new(node.create_subscription(
        "/world/warnings".qos(qos("/world/warnings")),
        move |m: Warnings| hear(&v, Heard::Hinted(m.warnings.iter().map(hinted).collect())),
    )?));
    if entities {
        let names = Arc::new(Mutex::new(Vec::<Option<String>>::new()));
        let n = Arc::clone(&names);
        kept.push(Box::new(node.create_subscription(
            "/vehicle/sim/entities".qos(qos("/vehicle/sim/entities")),
            move |m: MarkerArray| *n.lock().unwrap_or_else(PoisonError::into_inner) = car_names(&m),
        )?));
        let v = Arc::clone(views);
        kept.push(Box::new(node.create_subscription(
            "/vehicle/sim/entity_poses".qos(qos("/vehicle/sim/entity_poses")),
            move |m: PoseArray| {
                let names = names.lock().unwrap_or_else(PoisonError::into_inner);
                let cars = names
                    .iter()
                    .zip(&m.poses)
                    .filter_map(|(name, p)| {
                        let pose = Planar {
                            x: p.position.x,
                            y: p.position.y,
                            yaw: yaw(&p.orientation),
                        };
                        name.clone().map(|name| (name, pose))
                    })
                    .collect();
                drop(names);
                hear(&v, Heard::Others(cars));
            },
        )?));
    }
    Ok(Kept(kept))
}

/// `/localization/odom/global` as the views hear it: the pose, the speed, the stamp.
pub fn global_pose(m: &Odometry) -> Heard {
    let stamp = f64::from(m.header.stamp.sec) + f64::from(m.header.stamp.nanosec) * 1e-9;
    Heard::Global {
        pose: planar(m),
        v: m.twist.twist.linear.x,
        stamp,
    }
}

/// How often the attached subscriptions are looked at, and the logs' batch sent.
pub const KEEP_EVERY: Duration = Duration::from_millis(100);

/// The car's kind, for its cameras: the real car's preview, or a virtual car's picture.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Cameras {
    /// `/perception/camera/<c>/preview/compressed`, passed through (best-effort).
    Preview,
    /// `/sensors/camera/<c>/image_raw`, made a 320 px JPEG here.
    Raw,
}

/// The attached subscriptions of one car's domain: made while a browser is attached
/// ([`Views::wants`]), dropped 5 s after the last lets go.
pub struct Attached {
    cameras_kind: Cameras,
    rules: feed_ros::Rules,
    topics: feed_ros::Topics,
    /// The voxels' and the voxel map's QoS: the plan's (best-effort when watch-only), or the page's own.
    voxels_qos: QoSProfile,
    /// The lidar's mount on the car (`vehicle.yaml`): its points into base_link.
    mount: [f32; 3],
    held: Option<Vec<Box<dyn std::any::Any + Send + Sync>>>,
    pages: Option<feed_ros::Kept>,
    cameras: BTreeMap<String, Box<dyn std::any::Any + Send + Sync>>,
}

impl Attached {
    /// For a car whose cameras are `cameras_kind`, its info pages' topics read by `rules`,
    /// its voxels with `voxels_qos`.
    ///
    /// # Errors
    ///
    /// `config/dev_window.yaml` doesn't read (a test checks it does).
    pub fn new(
        cameras_kind: Cameras,
        rules: feed_ros::Rules,
        voxels_qos: QoSProfile,
    ) -> Result<Self> {
        Ok(Self {
            cameras_kind,
            rules,
            topics: feed_ros::Topics::builtin().map_err(anyhow::Error::msg)?,
            voxels_qos,
            mount: world_view::feed::lidar_mount().unwrap_or([0.0, 0.0, 0.0]),
            held: None,
            pages: None,
            cameras: BTreeMap::new(),
        })
    }

    /// Makes what `wants` asks for on `node` and drops the rest.
    ///
    /// # Errors
    ///
    /// rclrs refused a subscription (those made so far stay).
    pub fn follow(&mut self, node: &Node, hub: &Arc<Mutex<Views>>, wants: &Wants) -> Result<()> {
        if !wants.attached {
            self.held = None;
        } else if self.held.is_none() {
            self.held = Some(self.streams(node, hub)?);
        }
        // The info pages' topics: attached, or a console alone (no lidar, no voxels).
        if !wants.pages {
            self.pages = None;
        } else if self.pages.is_none() {
            let sink: feed_ros::Sink = {
                let hub = Arc::clone(hub);
                Arc::new(move |u| {
                    hub.lock()
                        .unwrap_or_else(PoisonError::into_inner)
                        .hear(Heard::Page(u), Instant::now());
                })
            };
            self.pages = Some(feed_ros::subscribe(
                node,
                &self.topics,
                self.rules,
                &feed_ros::Which::Wire,
                &sink,
            )?);
        }
        let wanted: Vec<&String> = if wants.attached {
            wants.cameras.iter().collect()
        } else {
            Vec::new()
        };
        self.cameras.retain(|name, _| wanted.contains(&name));
        for name in wanted {
            if !self.cameras.contains_key(name) {
                let sub = self.camera(node, hub, name)?;
                self.cameras.insert(name.clone(), sub);
            }
        }
        Ok(())
    }

    /// The voxels, the voxel map and the lidar.
    fn streams(
        &self,
        node: &Node,
        hub: &Arc<Mutex<Views>>,
    ) -> Result<Vec<Box<dyn std::any::Any + Send + Sync>>> {
        let v = Arc::clone(hub);
        let voxels = node.create_subscription(
            world_core::guard::VOXELS.qos(self.voxels_qos),
            move |m: PointCloud2| {
                v.lock()
                    .unwrap_or_else(PoisonError::into_inner)
                    .hear(Heard::Voxels(xyz(&m)), Instant::now());
            },
        )?;
        let v = Arc::clone(hub);
        let voxel_map = node.create_subscription(
            "/perception/voxel_map/lod".qos(self.voxels_qos),
            move |m: PointCloud2| {
                v.lock()
                    .unwrap_or_else(PoisonError::into_inner)
                    .hear(Heard::VoxelMap(lod_rows(&m)), Instant::now());
            },
        )?;
        let v = Arc::clone(hub);
        let voxel_map_new = node.create_subscription(
            "/perception/voxel_map/new".qos(self.voxels_qos),
            move |m: PointCloud2| {
                v.lock()
                    .unwrap_or_else(PoisonError::into_inner)
                    .hear(Heard::VoxelMapNew(xyz(&m)), Instant::now());
            },
        )?;
        let (v, mount) = (Arc::clone(hub), self.mount);
        let lidar = node.create_subscription(
            world_core::guard::LIDAR.qos(QoSProfile::topics_default().best_effort().keep_last(1)),
            move |m: PointCloud2| {
                let now = Instant::now();
                // A cloud sooner than 200 ms after the last one sent is dropped unread.
                if !v
                    .lock()
                    .unwrap_or_else(PoisonError::into_inner)
                    .lidar_ready(now)
                {
                    return;
                }
                let points = in_base(&m, mount);
                let stamp =
                    f64::from(m.header.stamp.sec) + f64::from(m.header.stamp.nanosec) * 1e-9;
                v.lock()
                    .unwrap_or_else(PoisonError::into_inner)
                    .hear(Heard::Lidar { points, stamp }, now);
            },
        )?;
        Ok(vec![
            Box::new(voxels),
            Box::new(voxel_map),
            Box::new(voxel_map_new),
            Box::new(lidar),
        ])
    }

    /// One camera's subscription.
    fn camera(
        &self,
        node: &Node,
        hub: &Arc<Mutex<Views>>,
        name: &str,
    ) -> Result<Box<dyn std::any::Any + Send + Sync>> {
        let (v, camera) = (Arc::clone(hub), name.to_owned());
        let stamp_of = |t: &ros_env::builtin_interfaces::msg::Time| {
            f64::from(t.sec) + f64::from(t.nanosec) * 1e-9
        };
        Ok(match self.cameras_kind {
            Cameras::Preview => Box::new(
                node.create_subscription(
                    format!("/perception/camera/{name}/preview/compressed")
                        .as_str()
                        .qos(QoSProfile::topics_default().best_effort().keep_last(1)),
                    move |m: CompressedImage| {
                        // Passed through as it is: the camera stream's JPEG, 320 px wide.
                        let (width, height) = jpeg_size(&m.data).unwrap_or((0, 0));
                        v.lock().unwrap_or_else(PoisonError::into_inner).hear(
                            Heard::Camera {
                                name: camera.clone(),
                                stamp: stamp_of(&m.header.stamp),
                                width,
                                height,
                                jpeg: m.data,
                            },
                            Instant::now(),
                        );
                    },
                )?,
            ),
            Cameras::Raw => Box::new(
                node.create_subscription(
                    format!("/sensors/camera/{name}/image_raw")
                        .as_str()
                        .qos(QoSProfile::topics_default().reliable().keep_last(1)),
                    move |m: Box<Image>| {
                        let now = Instant::now();
                        if !v
                            .lock()
                            .unwrap_or_else(PoisonError::into_inner)
                            .camera_ready(&camera, now)
                        {
                            return;
                        }
                        match views::preview(&m.encoding, m.width, m.height, m.step, &m.data) {
                            Ok((jpeg, width, height)) => {
                                v.lock().unwrap_or_else(PoisonError::into_inner).hear(
                                    Heard::Camera {
                                        name: camera.clone(),
                                        stamp: stamp_of(&m.header.stamp),
                                        width,
                                        height,
                                        jpeg,
                                    },
                                    now,
                                );
                            }
                            Err(e) => eprintln!("aav_web: camera {camera}: {e}"),
                        }
                    },
                )?,
            ),
        })
    }
}

/// A JPEG's width and height, from its start-of-frame marker.
fn jpeg_size(data: &[u8]) -> Option<(u16, u16)> {
    let mut i = 2;
    while i + 9 < data.len() {
        if data[i] != 0xFF {
            return None;
        }
        let marker = data[i + 1];
        let len = usize::from(u16::from_be_bytes([data[i + 2], data[i + 3]]));
        if matches!(marker, 0xC0..=0xC3) {
            let h = u16::from_be_bytes([data[i + 5], data[i + 6]]);
            let w = u16::from_be_bytes([data[i + 7], data[i + 8]]);
            return Some((w, h));
        }
        i += 2 + len;
    }
    None
}

/// The page's own car's cameras: the real car's preview on 42, else a virtual car's.
#[must_use]
pub fn own_cameras(domain: u8) -> Cameras {
    if world_core::cars::Kind::of_domain(domain) == Some(world_core::cars::Kind::Real) {
        Cameras::Preview
    } else {
        Cameras::Raw
    }
}

/// Starts the page's own node `web_views` and its thread; it stops with `stop`. `heard`:
/// told each time the pose comes (the car picker's `heard_s`). A second thread makes and
/// drops the attached subscriptions as browsers attach, and sends the logs' batches.
pub fn start(
    views: Arc<Mutex<Views>>,
    stop: Arc<AtomicBool>,
    domain: u8,
    heard: impl Fn() + Send + Sync + 'static,
) -> Result<JoinHandle<()>> {
    // No command-line arguments: the launch's remaps (__node:=web) are the other node's.
    let context = Context::new(Vec::<String>::new(), InitOptions::new())?;
    let mut executor = context.create_basic_executor();
    let node = executor.create_node("web_views")?;
    let kept = subscribe(&node, &own_qos, &views, false, true)?;
    let v = Arc::clone(&views);
    let global = node.create_subscription(
        "/localization/odom/global".qos(own_qos("/localization/odom/global")),
        move |m: Odometry| {
            heard();
            v.lock()
                .unwrap_or_else(PoisonError::into_inner)
                .hear(global_pose(&m), Instant::now());
        },
    )?;
    // The real car's rules on the info pages' topics even on its own domain: best-effort.
    let cameras = own_cameras(domain);
    let rules = feed_ros::Rules::WatchOnly {
        reliable_latched: cameras == Cameras::Raw,
    };
    let mut attached = Attached::new(cameras, rules, own_qos(world_core::guard::VOXELS))?;
    let (keeper_stop, keeper_node, hub) = (Arc::clone(&stop), node.clone(), Arc::clone(&views));
    thread::Builder::new()
        .name("attach".into())
        .spawn(move || {
            while !keeper_stop.load(Ordering::SeqCst) {
                let now = Instant::now();
                let wants = hub
                    .lock()
                    .unwrap_or_else(PoisonError::into_inner)
                    .wants(now);
                if let Err(e) = attached.follow(&keeper_node, &hub, &wants) {
                    eprintln!("aav_web: the attached subscriptions: {e:#}");
                }
                hub.lock().unwrap_or_else(PoisonError::into_inner).tick(now);
                thread::sleep(KEEP_EVERY);
            }
        })?;
    Ok(thread::Builder::new().name("views".into()).spawn(move || {
        let _keep = (global, kept);
        while !stop.load(Ordering::SeqCst) {
            let _ = executor.spin(SpinOptions::default().timeout(SPIN));
        }
    })?)
}
