//! The world sim's ROS side: one rclrs context per watched domain, each made from its
//! [`Plan`] (world-core's guard) and nothing else, each spinning on its own thread.
//!
//! Per domain (node `aav_world`, rosout and parameter services off, no global arguments):
//!
//! Subscribes  /system/car                  aav_interfaces/CarInfo, transient local: who's who
//!             /system/parts                aav_interfaces/Parts, transient local: each slot's part
//!             /localization/odom/global    nav_msgs/Odometry: the car on the map
//!             /vehicle/sim/truth           nav_msgs/Odometry (a virtual car only): where its
//!                                          body goes in the other virtual cars
//!             and the attached car's only, while attached:
//!             /sensors/lidar/points        sensor_msgs/PointCloud2: its lidar
//!             /perception/voxels/cubes     sensor_msgs/PointCloud2 (base_link): its voxels
//! Publishes   (a virtual car only, never 42, and only with --sky) /vehicle/sim/sky
//!             (aav_interfaces/SkySeed), latched, once: one sky for every virtual car (W2,
//!             sky.yaml's numbers, this run's start as the epoch); only Ravensim reads it.
//! Serves      nothing.
//! Calls       (a virtual car only, never 42) /vehicle/sim/spawn_entity
//!             (simulation_interfaces/SpawnEntity): each other virtual car's body, model://car,
//!             once; /vehicle/sim/set_entity_state (SetEntityState): it, at that car's truth,
//!             twist zero, at 10 Hz (world-core `others`).
//!
//! On the real car's domain (42) every subscription is best-effort; on a virtual car's the
//! two latched ones are reliable. Discovery: 42 SUBNET, 61-80 LOCALHOST, set per context
//! (world-ros: rcl reads `ROS_AUTOMATIC_DISCOVERY_RANGE` at each context's start, and
//! Cyclone DDS makes one DDS domain per domain id, with that range: DQ5, measured 3 Dec).

use std::{
    sync::{
        mpsc::{self, Receiver, SyncSender},
        Arc, Mutex, PoisonError,
    },
    thread,
    time::{Duration, Instant},
};

use debug_core::{
    cloud::{self, CloudView, Field},
    cubes::{CubeScan, Metres},
    frames::{Stamp, StaticFrames},
    poses::PoseBuffer,
    scan::ScanError,
    voxels::{self, VoxelSettings},
};
use map_core::geom::{Pose as MapPose, Quaternion};
use rclrs::*;
use ros_env::aav_interfaces::msg::{CarInfo, Parts, SkySeed};
use ros_env::geometry_msgs::msg::{Point, Pose as PoseMsg, Quaternion as QuaternionMsg};
use ros_env::nav_msgs::msg::Odometry;
use ros_env::sensor_msgs::msg::PointCloud2;
use ros_env::simulation_interfaces::msg::{EntityState, Result as SimResult};
use ros_env::simulation_interfaces::srv::{
    SetEntityState, SetEntityState_Request, SetEntityState_Response, SpawnEntity,
    SpawnEntity_Request, SpawnEntity_Response,
};
use ros_env::std_msgs::msg::Header;
use world_core::{
    cars::{Announcement, Part},
    guard::{self, Plan},
    others::{self, Order},
    pose::{Heard, Pose},
    sky::Sky,
};
use world_view::feed::{self, Update};

use crate::link::{clock, News, Watch};

/// The node's name in every domain.
pub const NODE_NAME: &str = "aav_world";
/// How many messages may wait for the window. More are dropped: the window is stuck.
const QUEUE: usize = 4096;
/// The frame the voxels are made in.
const BASE: &str = "base_link";
/// One voxel's edge, metres: `aav_voxels`' size.
const CUBE_SIZE: f64 = 0.25;
/// The most voxels kept from one cloud: the nearest stay.
const MAX_CUBES: usize = 100_000;
/// The most a lidar scan is passed on a second: the window draws at most a few thousand.
const LIDAR_GAP: Duration = Duration::from_millis(200);
/// A topic's QoS, from the plan (world-ros). `None`: the plan has no such subscription.
pub use world_ros::qos;

/// A subscription the plan has, or an error naming the topic.
fn planned(plan: &Plan, topic: &str) -> Result<QoSProfile, String> {
    qos(plan, topic).ok_or_else(|| format!("the plan for domain {} has no {topic}", plan.domain))
}

fn send(tx: &SyncSender<(u8, News)>, domain: u8, news: News) {
    // Full or closed: the window is stuck or gone, and newer news will follow.
    let _ = tx.try_send((domain, news));
}

fn seconds(stamp: &ros_env::builtin_interfaces::msg::Time) -> f64 {
    f64::from(stamp.sec) + f64::from(stamp.nanosec) * 1e-9
}

fn map_pose(m: &Odometry) -> MapPose {
    let q = &m.pose.pose.orientation;
    MapPose::from_ros(
        m.pose.pose.position.x,
        m.pose.pose.position.y,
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

/// The voxels placed on the map with the car's pose at their stamp.
fn place(m: &PointCloud2, poses: &PoseBuffer) -> Result<CubeScan, ScanError> {
    voxels::place(
        &view(m),
        &m.header.frame_id,
        Stamp::new(m.header.stamp.sec, m.header.stamp.nanosec),
        BASE,
        &StaticFrames::default(),
        poses,
        VoxelSettings {
            size: Metres(CUBE_SIZE),
            max_cubes: MAX_CUBES,
        },
    )
}

/// What one domain's callbacks share.
struct Shared {
    domain: u8,
    tx: SyncSender<(u8, News)>,
    /// The car's poses on the map, for placing its voxels.
    poses: Mutex<PoseBuffer>,
    /// The newest pose, for its lidar.
    newest: Mutex<Option<MapPose>>,
    /// A voxel cloud newer than the newest pose: placed when the pose comes.
    waiting: Mutex<Option<PointCloud2>>,
    /// Where the lidar sits on the car, base_link (`vehicle.yaml`).
    mount: [f32; 3],
    /// When the last lidar scan was passed on.
    last_lidar: Mutex<Option<Instant>>,
}

impl Shared {
    fn voxels(&self, cloud: PointCloud2) {
        let poses = self.poses.lock().unwrap_or_else(PoisonError::into_inner);
        let left = match place(&cloud, &poses) {
            Ok(scan) => {
                send(&self.tx, self.domain, News::View(Update::Cubes(scan)));
                None
            }
            Err(e) if e.is_too_new() => Some(cloud),
            Err(e) => {
                send(
                    &self.tx,
                    self.domain,
                    News::Note(format!("voxels not placed: {e}")),
                );
                None
            }
        };
        *self.waiting.lock().unwrap_or_else(PoisonError::into_inner) = left;
    }

    fn lidar(&self, cloud: &PointCloud2) {
        {
            let mut last = self
                .last_lidar
                .lock()
                .unwrap_or_else(PoisonError::into_inner);
            let now = Instant::now();
            if last.is_some_and(|t| now.saturating_duration_since(t) < LIDAR_GAP) {
                return;
            }
            *last = Some(now);
        }
        let Some(car) = *self.newest.lock().unwrap_or_else(PoisonError::into_inner) else {
            return;
        };
        let points = match cloud::positions(&view(cloud)) {
            Ok(points) => points,
            Err(e) => {
                send(&self.tx, self.domain, News::Note(format!("the lidar: {e}")));
                return;
            }
        };
        let (sin, cos) = (car.yaw.sin() as f32, car.yaw.cos() as f32);
        let (cx, cy) = (car.position.x as f32, car.position.y as f32);
        let [mx, my, mz] = self.mount;
        let on_map = points
            .into_iter()
            .filter(|p| p.iter().all(|v| v.is_finite()))
            .map(|[x, y, z]| {
                let (bx, by) = (x + mx, y + my);
                [cx + bx * cos - by * sin, cy + bx * sin + by * cos, z + mz]
            })
            .collect();
        send(&self.tx, self.domain, News::Lidar(on_map));
    }
}

/// The attached car's two subscriptions.
type Attached = (Subscription<PointCloud2>, Subscription<PointCloud2>);

/// A virtual car's Ravensim: the other cars' bodies go in through these.
struct Bodies {
    spawn: Client<SpawnEntity>,
    set_state: Client<SetEntityState>,
    _truth: Subscription<Odometry>,
}

/// A body's pose on the map, level, `z` m up.
fn body_pose(pose: &Pose, z: f64) -> PoseMsg {
    let half = pose.yaw / 2.0;
    PoseMsg {
        position: Point {
            x: pose.x,
            y: pose.y,
            z,
        },
        orientation: QuaternionMsg {
            x: 0.0,
            y: 0.0,
            z: half.sin(),
            w: half.cos(),
        },
    }
}

fn map_header() -> Header {
    Header {
        frame_id: "map".into(),
        ..Default::default()
    }
}

impl Bodies {
    /// The plan's clients and the truth subscription: only a plan with both (a virtual
    /// car's) gets them. The real car's plan has neither, so this is `None` there.
    fn start(plan: &Plan, node: &Node, shared: &Arc<Shared>) -> Result<Option<Self>, String> {
        let words = |e: RclrsError| format!("domain {}: {e}", plan.domain);
        if !(plan.clients.contains(&guard::SPAWN) && plan.clients.contains(&guard::SET_STATE)) {
            return Ok(None);
        }
        let truth = node
            .create_subscription(guard::TRUTH.qos(planned(plan, guard::TRUTH)?), {
                let shared = Arc::clone(shared);
                move |m: Odometry| {
                    let p = map_pose(&m);
                    let heard = Heard {
                        pose: Pose {
                            x: p.position.x,
                            y: p.position.y,
                            yaw: p.yaw,
                        },
                        stamp: seconds(&m.header.stamp),
                        arrived: clock(),
                    };
                    send(
                        &shared.tx,
                        shared.domain,
                        News::Truth(heard, m.pose.pose.position.z),
                    );
                }
            })
            .map_err(words)?;
        Ok(Some(Self {
            spawn: node
                .create_client::<SpawnEntity>(guard::SPAWN)
                .map_err(words)?,
            set_state: node
                .create_client::<SetEntityState>(guard::SET_STATE)
                .map_err(words)?,
            _truth: truth,
        }))
    }

    /// One order. A refusal, or a Ravensim not there yet, says Lost: spawn again later.
    fn order(&self, order: &Order, shared: &Arc<Shared>) {
        let lost = {
            let shared = Arc::clone(shared);
            let name = order.name().to_owned();
            move || send(&shared.tx, shared.domain, News::Lost(name))
        };
        match order {
            Order::Spawn { name, pose, z, .. } => {
                if !self.spawn.service_is_ready().unwrap_or(false) {
                    lost();
                    return;
                }
                let mut request = SpawnEntity_Request {
                    name: name.clone(),
                    allow_renaming: false,
                    uri: others::MODEL.to_owned(),
                    ..Default::default()
                };
                request.initial_pose.header = map_header();
                request.initial_pose.pose = body_pose(pose, *z);
                let asked = self
                    .spawn
                    .call_then(request, move |r: SpawnEntity_Response| {
                        // There already (the world sim restarted): place it from now on.
                        let fine = r.result.result == SimResult::RESULT_OK
                            || r.result.result == SpawnEntity_Response::NAME_NOT_UNIQUE;
                        if !fine {
                            lost();
                        }
                    });
                if asked.is_err() {
                    send(
                        &shared.tx,
                        shared.domain,
                        News::Lost(order.name().to_owned()),
                    );
                }
            }
            Order::Place { name, pose, z, .. } => {
                if !self.set_state.service_is_ready().unwrap_or(false) {
                    return;
                }
                let request = SetEntityState_Request {
                    entity: name.clone(),
                    state: EntityState {
                        header: map_header(),
                        pose: body_pose(pose, *z),
                        ..Default::default()
                    },
                };
                let _ = self
                    .set_state
                    .call_then(request, move |r: SetEntityState_Response| {
                        if r.result.result == SimResult::RESULT_NOT_FOUND {
                            lost();
                        }
                    });
            }
        }
    }
}

/// One watched domain.
struct Link {
    plan: Plan,
    node: Node,
    shared: Arc<Shared>,
    _car: Subscription<CarInfo>,
    _parts: Subscription<Parts>,
    _pose: Subscription<Odometry>,
    attached: Option<Attached>,
    /// A virtual car's Ravensim, for the other cars' bodies; `None` on the real car.
    bodies: Option<Bodies>,
    /// The sky, latched (a virtual car's, with `--sky`): kept, so late joiners get it.
    _sky: Option<Publisher<SkySeed>>,
}

/// The sky as sent: the same in every domain, `epoch` this run's start (Unix s).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SkySend {
    /// `sky.yaml`'s numbers.
    pub sky: Sky,
    /// Unix s: where the shared drift's grid starts.
    pub epoch: f64,
}

impl SkySend {
    /// The sky with now as its epoch.
    pub fn now(sky: Sky) -> Self {
        Self {
            sky,
            epoch: clock_unix(),
        }
    }

    fn message(&self) -> SkySeed {
        let stamp = time(clock_unix());
        SkySeed {
            header: Header {
                stamp,
                frame_id: String::new(),
            },
            seed: self.sky.seed,
            sigma: self.sky.sigma,
            tau: self.sky.tau,
            shared: self.sky.shared,
            epoch: time(self.epoch),
        }
    }
}

/// The wall clock, Unix seconds.
fn clock_unix() -> f64 {
    std::time::SystemTime::now()
        .duration_since(std::time::UNIX_EPOCH)
        .map_or(0.0, |d| d.as_secs_f64())
}

fn time(unix: f64) -> ros_env::builtin_interfaces::msg::Time {
    let sec = unix.floor();
    ros_env::builtin_interfaces::msg::Time {
        sec: sec as i32,
        nanosec: ((unix - sec) * 1e9) as u32,
    }
}

impl Link {
    fn start(
        plan: Plan,
        tx: SyncSender<(u8, News)>,
        mount: [f32; 3],
        sky: Option<SkySend>,
    ) -> Result<Self, String> {
        let words = |e: RclrsError| format!("domain {}: {e}", plan.domain);
        let context = world_ros::open_context(&plan).map_err(words)?;
        let mut executor = context.create_basic_executor();
        let node = world_ros::plan_node(&executor, &plan, NODE_NAME).map_err(words)?;
        let domain = plan.domain;
        let shared = Arc::new(Shared {
            domain,
            tx,
            poses: Mutex::new(PoseBuffer::new(Duration::from_secs(5))),
            newest: Mutex::new(None),
            waiting: Mutex::new(None),
            mount,
            last_lidar: Mutex::new(None),
        });
        let car = node
            .create_subscription(guard::CAR.qos(planned(&plan, guard::CAR)?), {
                let shared = Arc::clone(&shared);
                move |m: CarInfo| {
                    let said = Announcement {
                        name: m.name,
                        colour: m.colour,
                        kind: m.kind,
                        domain: m.domain,
                        car_file: m.car_file,
                    };
                    send(&shared.tx, shared.domain, News::Car(said));
                }
            })
            .map_err(words)?;
        let parts = node
            .create_subscription(guard::PARTS.qos(planned(&plan, guard::PARTS)?), {
                let shared = Arc::clone(&shared);
                move |m: Parts| {
                    let parts = m
                        .slots
                        .into_iter()
                        .map(|s| Part {
                            slot: s.slot,
                            part: s.part,
                            source: s.source_kind,
                        })
                        .collect();
                    send(&shared.tx, shared.domain, News::Parts(parts));
                }
            })
            .map_err(words)?;
        let pose = node
            .create_subscription(guard::POSE.qos(planned(&plan, guard::POSE)?), {
                let shared = Arc::clone(&shared);
                move |m: Odometry| {
                    let p = map_pose(&m);
                    let heard = Heard {
                        pose: Pose {
                            x: p.position.x,
                            y: p.position.y,
                            yaw: p.yaw,
                        },
                        stamp: seconds(&m.header.stamp),
                        arrived: clock(),
                    };
                    send(&shared.tx, shared.domain, News::Pose(heard));
                    shared
                        .poses
                        .lock()
                        .unwrap_or_else(PoisonError::into_inner)
                        .push(Stamp::new(m.header.stamp.sec, m.header.stamp.nanosec), p);
                    *shared.newest.lock().unwrap_or_else(PoisonError::into_inner) = Some(p);
                    let waiting = shared
                        .waiting
                        .lock()
                        .unwrap_or_else(PoisonError::into_inner)
                        .take();
                    if let Some(cloud) = waiting {
                        shared.voxels(cloud);
                    }
                }
            })
            .map_err(words)?;
        let bodies = Bodies::start(&plan, &node, &shared)?;
        // The sky: only where the plan has its publisher (a virtual car's), only if asked.
        let sky = match (sky, world_ros::publisher_qos(&plan, guard::SKY)) {
            (Some(sky), Some(qos)) => {
                let publisher = node
                    .create_publisher::<SkySeed>(guard::SKY.qos(qos))
                    .map_err(words)?;
                publisher.publish(sky.message()).map_err(words)?;
                Some(publisher)
            }
            _ => None,
        };
        thread::Builder::new()
            .name(format!("ros-{domain}"))
            .spawn(move || {
                // Keeps the context alive with the executor.
                let _context = context;
                for e in executor.spin(SpinOptions::default()) {
                    eprintln!("aav_world: domain {domain}: {e}");
                }
            })
            .map_err(|e| e.to_string())?;
        Ok(Self {
            plan,
            node,
            shared,
            _car: car,
            _parts: parts,
            _pose: pose,
            attached: None,
            bodies,
            _sky: sky,
        })
    }

    /// Starts the attached car's lidar and voxels.
    fn attach(&mut self) -> Result<(), String> {
        let words = |e: RclrsError| format!("domain {}: {e}", self.plan.domain);
        let lidar = self
            .node
            .create_subscription(guard::LIDAR.qos(planned(&self.plan, guard::LIDAR)?), {
                let shared = Arc::clone(&self.shared);
                move |m: PointCloud2| shared.lidar(&m)
            })
            .map_err(words)?;
        let voxels = self
            .node
            .create_subscription(guard::VOXELS.qos(planned(&self.plan, guard::VOXELS)?), {
                let shared = Arc::clone(&self.shared);
                move |m: PointCloud2| shared.voxels(m)
            })
            .map_err(words)?;
        self.attached = Some((lidar, voxels));
        Ok(())
    }
}

/// Every watched domain, as a [`Watch`].
pub struct RosWatch {
    links: Vec<Link>,
    rx: Mutex<Receiver<(u8, News)>>,
}

impl RosWatch {
    /// Joins each domain, by its plan (42 the real car's, 61-80 virtual cars'); with a sky,
    /// sends it to each virtual car (W2).
    pub fn start(domains: &[u8], sky: Option<SkySend>) -> Result<Self, String> {
        let plans = domains
            .iter()
            .map(|&d| guard::plan(d).map_err(|e| e.to_string()))
            .collect::<Result<Vec<_>, _>>()?;
        Self::start_plans(plans, sky)
    }

    /// Joins each plan's domain. [`RosWatch::start`] is the one to use; this is for the DQ5
    /// measurement and tests, which use test domains.
    pub fn start_plans(plans: Vec<Plan>, sky: Option<SkySend>) -> Result<Self, String> {
        for plan in &plans {
            plan.check().map_err(|e| e.to_string())?;
        }
        let mount = feed::lidar_mount().unwrap_or([0.0, 0.0, 0.0]);
        let (tx, rx) = mpsc::sync_channel(QUEUE);
        let links = plans
            .into_iter()
            .map(|plan| Link::start(plan, tx.clone(), mount, sky))
            .collect::<Result<Vec<_>, _>>()?;
        Ok(Self {
            links,
            rx: Mutex::new(rx),
        })
    }

    /// Each domain's node, for counting what it made (tests).
    pub fn nodes(&self) -> impl Iterator<Item = (u8, &Node)> {
        self.links.iter().map(|l| (l.plan.domain, &l.node))
    }
}

impl Watch for RosWatch {
    fn label(&self) -> &'static str {
        "ROS, WATCH ONLY"
    }

    fn drain(&mut self) -> Vec<(u8, News)> {
        self.rx
            .lock()
            .unwrap_or_else(PoisonError::into_inner)
            .try_iter()
            .collect()
    }

    fn attach(&mut self, domain: Option<u8>) -> Result<(), String> {
        for link in &mut self.links {
            if Some(link.plan.domain) != domain {
                link.attached = None;
            }
        }
        let Some(domain) = domain else {
            return Ok(());
        };
        let link = self
            .links
            .iter_mut()
            .find(|l| l.plan.domain == domain)
            .ok_or(format!("domain {domain} isn't watched"))?;
        link.attach()
    }

    fn send(&mut self, orders: &[Order]) {
        for order in orders {
            // Only a link with bodies (a virtual car's plan) takes one: the real car's has
            // none, whatever the order says.
            let link = self.links.iter().find(|l| l.plan.domain == order.into());
            if let Some((bodies, link)) = link.and_then(|l| l.bodies.as_ref().map(|b| (b, l))) {
                bodies.order(order, &link.shared);
            }
        }
    }
}
